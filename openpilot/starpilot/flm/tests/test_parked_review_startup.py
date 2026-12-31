"""Parked startup and reading progress must show only completed review data."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from openpilot.common.params import Params
from openpilot.starpilot.flm import offroad_daemon as daemon
from openpilot.starpilot.flm.offroad_cache import AssessmentCache, directory_for_params
from openpilot.starpilot.flm.offroad_store import KEY, RouteScope


class TestParkedReviewStartup(unittest.TestCase):
  def exercise(self, *, driving=False, revoked=False, mismatch=False):
    with tempfile.TemporaryDirectory() as directory:
      params = Params(directory)
      params.put_bool('IsOffroad', not driving, block=True)
      params.put(KEY, b'unchanged', block=True)
      cache = AssessmentCache(directory_for_params(params))
      report = daemon.StatusReport(path=Path(directory) / 'report.json')
      scope = RouteScope('a' * 64, 'test', 'b' * 64, 'c' * 64, 'generation', 'sonata', 'torque')
      route = {'route_id': 'earlier', 'source_sha256': 'd' * 64, 'completed_wall_ns': 100, 'cp_sha256': scope.cp_sha256}
      digest = cache.put({'kind': 'completed_assessment', 'assessment': {
        'vehicle': 'HYUNDAI_SONATA_HYBRID', 'current_scope': scope.document(), 'route': route}})
      prior = {'status': 'collecting', 'reason': 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application',
               'vehicle': 'HYUNDAI_SONATA_HYBRID', 'completed_route': 'earlier', 'assessment_sha256': digest,
               'source_sha256': '0' * 64 if mismatch else route['source_sha256'], 'recommendations': [
                 {'parameter': 'turn_in_boost_left', 'baseline': .05, 'target': .065, 'whole_windows': 8, 'reason': 'review'}]}
      cache.checkpoint({'input_fingerprint': 'e' * 64, 'result': prior})
      observed = []

      def drive(*args, **kwargs):
        self.assertIsNone(report.review_cache)
        self.assertNotIn('recommendations', report.current)
        params.put_bool('IsOffroad', True, block=True)

      def parked(*args, **kwargs):
        if revoked and report.review_cache is not None:
          params.put_bool('IsOffroad', False, block=True)
        return params.get_bool('IsOffroad')

      def worker(*args, on_progress, **kwargs):
        observed.append(json.loads(report.path.read_bytes()))
        on_progress({'phase': 'reading', 'completed': 0, 'total': 3, 'recording_position': 1, 'recording_total': 4})
        observed.append(json.loads(report.path.read_bytes()))
        params.put_bool('IsOffroad', False, block=True)
        return SimpleNamespace(cache=cache, parked_analysis_due=lambda: False)

      with patch.object(daemon, 'Params', return_value=params), patch.object(daemon, 'StatusReport', return_value=report), \
           patch.object(daemon.messaging, 'SubMaster', return_value=SimpleNamespace(sock={})), \
           patch.object(daemon, 'wait_for_parked', side_effect=parked), \
           patch('openpilot.starpilot.flm.offroad_source.record_drive', side_effect=drive) as recorder, \
           patch('openpilot.starpilot.flm.offroad_worker.OffroadWorker', side_effect=worker) as optimizer, \
           patch('openpilot.starpilot.flm.segment_review.run_pending'):
        self.assertTrue(daemon._run())
      self.assertEqual(params.get(KEY), b'unchanged')
      self.assertEqual(recorder.call_count, int(driving))
      if revoked:
        optimizer.assert_not_called()
        self.assertFalse(report.path.exists())
        return
      self.assertEqual([row['current']['details']['Parked analysis progress'][0] for row in observed], ['preparing', 'reading'])
      for row in observed:
        details = row['current']['details']
        self.assertFalse(row['current']['application']['applied'])
        if mismatch:
          self.assertNotIn('Recorded coordinate recommendations', details)
        else:
          self.assertTrue(details['Earlier analysis shown while updating'])
          self.assertEqual(details['Offroad assessment hash'], digest)
          self.assertEqual(details['Recorded coordinate recommendations'], [['turn_in_boost_left', .05, .065, 8, 'review']])

  def test_parked_startup_with_history(self):
    self.exercise()

  def test_parked_after_recording(self):
    self.exercise(driving=True)

  def test_permission_lost_during_restore(self):
    self.exercise(revoked=True)

  def test_changed_source_is_not_restored(self):
    self.exercise(mismatch=True)
