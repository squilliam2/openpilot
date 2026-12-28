"""A long recorded review must retain every window and the same content identity."""

import base64
import hashlib
import json
import random
import tempfile
import unittest
from unittest.mock import patch
import zlib

from openpilot.starpilot.flm import offroad_cache as storage


def _document(kind, payload):
  return {'kind': kind, 'assessment': {'version': 1, 'route': {'route_id': 'test'}, 'groups': [{'observations': payload}],
                                      'counts': {'windows': 2}, 'quality_stop_markers': ['retained']}}


def _raw(value):
  return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def _envelope(compressed):
  return b'{"flm_zlib_v1":"' + base64.b64encode(compressed) + b'"}'


class TestLongAssessment(unittest.TestCase):
  def setUp(self):
    directory = tempfile.TemporaryDirectory()
    self.addCleanup(directory.cleanup)
    self.cache = storage.AssessmentCache(directory.name)

  def test_true_limit_long_truncated_drive_restart_and_duplicate(self):
    value = _document('partial_assessment', ['window-evidence'] * 280000)
    value['assessment']['route']['omitted_segments'] = [[333, 'truncated']]
    raw = _raw(value)
    self.assertGreater(len(raw), 4 * 1024 * 1024)
    digest = self.cache.put(value)
    self.assertEqual(hashlib.sha256(raw).hexdigest(), digest)
    path = self.cache.directory / (digest + '.json')
    self.assertLessEqual(path.stat().st_size, storage.MAX_DOCUMENT)
    before = path.read_bytes(), path.stat().st_ino
    restarted = storage.AssessmentCache(self.cache.directory)
    self.assertEqual(restarted.get(digest), value)
    self.assertEqual(restarted.put(value), digest)
    self.assertEqual((path.read_bytes(), path.stat().st_ino), before)
    self.assertEqual(len(list(self.cache.directory.iterdir())), 1)

  def test_exact_plain_boundary_and_existing_object_are_unchanged(self):
    for value in ({'flm_zlib_v1': 'arbitrary old field'}, _document('completed_assessment', '')):
      with patch.object(storage, 'MAX_DOCUMENT', len(_raw(value))):
        digest = self.cache.put(value)
      self.assertEqual((self.cache.directory / (digest + '.json')).read_bytes(), _raw(value))
      self.assertEqual(self.cache.get(digest), value)

  @patch.object(storage, 'MAX_DOCUMENT', 4096)
  @patch.object(storage, 'MAX_REPORT', 8192)
  def test_all_report_paths_are_readable_and_exact(self):
    for kind in ('completed_assessment', 'partial_assessment', 'identity_review', 'next_drive_trial', 'next_drive_outcome'):
      value = _document(kind, 'a' * 5120)
      with self.subTest(kind=kind):
        self.assertEqual(self.cache.get(self.cache.put(value)), value)

  @patch.object(storage, 'MAX_DOCUMENT', 4096)
  @patch.object(storage, 'MAX_REPORT', 8192)
  def test_packed_trial_reference_kept_during_retirement(self):
    original = self.cache.put({'observation': 'original'})
    trial = _document('next_drive_trial', ['x' * 6500, {'sources': [None, [original, original]]}])
    trial_id = self.cache.put(trial)
    outcome = _document('next_drive_outcome', 'y' * 6500)
    outcome['trial_analysis_sha256'] = trial_id
    latest = self.cache.put(outcome)
    self.assertTrue(self.cache.claim_trial(trial_id, 'c' * 32))
    for n in range(storage.MAX_FILES - 3):
      self.cache.put({'index': n})
    self.assertGreater(self.cache.retire([latest], authorized=lambda: True), 0)
    self.assertEqual(storage.trial_origin(self.cache, latest), (trial_id, trial))
    self.assertEqual(self.cache.get(original), {'observation': 'original'})
    self.assertFalse(self.cache.claim_trial(trial_id, 'a' * 32))

  @patch.object(storage, 'MAX_DOCUMENT', 4096)
  @patch.object(storage, 'MAX_REPORT', 8192)
  def test_fails_closed_for_unrelated_oversized_or_incompressible_data(self):
    noisy = base64.b64encode(random.Random(0).randbytes(5000)).decode()
    for value in ({'data': 'x' * 4096}, {'kind': 'completed_assessment', 'assessment': {'data': 'x' * 4096}},
                  _document('backup', 'x' * 4096), _document('completed_assessment', noisy),
                  _document('completed_assessment', 'x' * 8192)):
      with self.assertRaisesRegex(ValueError, 'document bound'):
        self.cache.put(value)
      self.assertEqual(list(self.cache.directory.iterdir()), [])

  @patch.object(storage, 'MAX_DOCUMENT', 4096)
  @patch.object(storage, 'MAX_REPORT', 8192)
  def test_only_the_exact_worker_report_version_can_use_large_storage(self):
    for version in (True, 1.0, '1', 2):
      with self.subTest(version=version):
        doc = _document('completed_assessment', 'x' * 4096)
        doc['assessment']['version'] = version
        with self.assertRaisesRegex(ValueError, 'document bound'):
          self.cache.put(doc)
        body = _raw(doc)
        digest = hashlib.sha256(body).hexdigest()
        (self.cache.directory / (digest + '.json')).write_bytes(_envelope(zlib.compress(body)))
        with self.assertRaisesRegex(ValueError, 'Invalid packed assessment'):
          self.cache.get(digest)

  @patch.object(storage, 'MAX_DOCUMENT', 4096)
  @patch.object(storage, 'MAX_REPORT', 8192)
  def test_cache_capacity_counts_stored_bytes_and_admission_is_atomic(self):
    value = _document('identity_review', 'x' * 4096)
    size = len(_envelope(zlib.compress(_raw(value))))
    with patch.object(storage, 'MAX_TOTAL', size - 1), self.assertRaisesRegex(ValueError, 'cache full'):
      self.cache.put(value)
    self.assertEqual(list(self.cache.directory.iterdir()), [])
    with patch.object(storage, 'MAX_TOTAL', size):
      self.assertEqual(self.cache.get(self.cache.put(value)), value)

  @patch.object(storage, 'MAX_DOCUMENT', 4096)
  @patch.object(storage, 'MAX_REPORT', 8192)
  def test_truncated_appended_substituted_and_bad_encodings_refused(self):
    value = _document('completed_assessment', 'x' * 4096)
    digest = self.cache.put(value)
    path = self.cache.directory / (digest + '.json')
    compressed = zlib.compress(_raw(value))
    for body in (b'{"flm_zlib_v1":"!@@@"}', b'random', _envelope(b'bad'), _envelope(compressed[:-1]),
                 _envelope(compressed + b'trailing'), _envelope(compressed * 2),
                 _envelope(zlib.compress(_raw(_document('completed_assessment', 'y' * 4096))))):
      path.write_bytes(body)
      with self.assertRaises(ValueError):
        self.cache.get(digest)
      with self.assertRaises(ValueError):
        self.cache.put(value)
      self.assertEqual(path.read_bytes(), body)

  @patch.object(storage, 'MAX_DOCUMENT', 4096)
  @patch.object(storage, 'MAX_REPORT', 8192)
  def test_self_consistent_hash_does_not_bypass_logical_or_schema_bounds(self):
    report = _raw(_document('completed_assessment', 'a' * 5000))
    for raw in (b'{}', b'x' * 500000, _raw(_document('completed_assessment', 'x' * 9000)),
                _raw(_document('backup', 'a' * 5000)), b'{"kind":"invalid",' + report[1:]):
      digest = hashlib.sha256(raw).hexdigest()
      (self.cache.directory / (digest + '.json')).write_bytes(_envelope(zlib.compress(raw)))
      with self.assertRaises(ValueError):
        self.cache.get(digest)


if __name__ == '__main__':
  unittest.main()
