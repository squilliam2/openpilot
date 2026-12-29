"""Accepting a finding on top of a saved automatic tune, from an earlier or carried review."""
from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace
from typing import Any
import hashlib
import json
import unittest
from unittest.mock import patch

from openpilot.starpilot.flm.manual_coordinates import selected_manual
from openpilot.starpilot.flm.offroad_cache import AssessmentCache, directory_for_params
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.galaxy.flm_acceptance import accept_finding
from openpilot.starpilot.galaxy.tests import test_flm_backup as fixtures
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY
from openpilot.starpilot.saved_source import read_saved


class TestSavedTuneFindingAcceptance(unittest.TestCase):
  def setUp(self):
    self.fixture = fixtures.FlmBackupTest()
    self.fixture.setUp()
    self.addCleanup(self.fixture.doCleanups)
    self.settings, self.params = self.fixture.gateway, self.fixture.params
    self.cp = self.fixture.fixture.context.value.cp
    from openpilot.starpilot.flm.offroad_store import KEY, remember
    self.fixture.row['state'] = 'accepted_after_drive'
    self.fixture.raw = remember(None, self.fixture.row)
    self.params.put(KEY, self.fixture.raw, block=True)
    self.cache = AssessmentCache(directory_for_params(self.params))
    self.source = 'c' * 64
    self.assessment = self.cache.put({'kind': 'completed_assessment', 'assessment': {
      'route': {'cp_sha256': car_params_digest(self.cp), 'source_sha256': self.source}}})
    self.report: dict[str, Any] = {'vehicle': str(self.cp.carFingerprint), 'current': {'fresh': True, 'details': {
      'Original completed route hash': self.source, 'Offroad assessment hash': self.assessment,
      'Recorded coordinate recommendations': [['ff_gain_left', 0., .005, 6, 'recorded_provisional_suggestion']]}}}
    self.reports = SimpleNamespace(snapshot=lambda: deepcopy(self.report))
    def declared_scope(cp, params):
      raw = read_saved(params, DOCUMENT_KEY, 16384)[0]
      return self.fixture.scope if raw is None else replace(self.fixture.scope, persistent_source_epoch=hashlib.sha256(raw).hexdigest())
    scope_patch = patch('openpilot.starpilot.galaxy.flm_acceptance.current_scope', side_effect=declared_scope)
    scope_patch.start()
    self.addCleanup(scope_patch.stop)

  def accept(self, name='ff_gain_left', target=.005, **kwargs):
    return accept_finding(self.settings, self.reports, {'parameter': name, 'target': target, 'assessment': self.assessment},
                          authorized=kwargs.get('authorized', lambda: True))

  def raw(self):
    return read_saved(self.params, DOCUMENT_KEY, 16384)[0]

  def test_acceptance_preserves_other_values_learning_history_and_repeated_readback(self):
    before = self.fixture.stored()
    first = self.accept()
    raw = self.raw()
    self.assertEqual(self.accept(), first)
    self.assertEqual(self.raw(), raw)
    self.assertEqual(self.fixture.stored(), before)
    self.assertTrue(first['for_next_drive'])
    self.assertNotIn('qualified', first)
    self.assertEqual(selected_manual(self.cp, self.params).locked, ())
    selected = dict(selected_manual(self.cp, self.params).values)
    for name in ('friction_threshold_mid', 'friction_threshold_fast', 'friction_threshold_highway'):
      self.assertEqual(selected[name], self.fixture.row['values'][name], 'Accepting one finding must preserve the existing automatic tune')

  def test_same_fingerprint_accepts_older_partial_review_without_retagging_its_recording(self):
    from openpilot.starpilot.flm.review_settings import review_settings

    self.accept()
    self.report.pop('vehicle')
    fingerprint = str(self.cp.carFingerprint)
    for legacy, name in ((True, 'unwind_taper_right'), (False, 'turn_in_boost_left')):
      with self.subTest(legacy=legacy):
        document = self.cache.get(self.assessment)
        origin = replace(self.fixture.scope, cp_sha256='d' * 64, baseline_revision='e' * 64)
        report = document['assessment']
        report.update(current_scope=origin.document(), review_settings_sha256=review_settings(self.cp, self.params))
        report['route'].update(route_id='00000002--a950fb753d', cp_sha256=origin.cp_sha256)
        document['kind'] = 'partial_assessment'
        if not legacy:
          report['vehicle'] = fingerprint
        self.assessment = self.cache.put(document)
        self.report['current']['details'].update({
          'Recorded coordinate recommendations': [[name, 0., .005, 6, 'partial_drive_provisional_only']],
          'Recorded suggestion assessments': [[name, self.assessment, self.source]],
        })
        if legacy:
          self.cache.checkpoint({'input_fingerprint': 'a' * 64, 'result': {
            'vehicle': fingerprint, 'assessment_sha256': self.assessment, 'source_sha256': self.source,
            'completed_route': report['route']['route_id'], 'status': 'collecting', 'reason': 'partial_drive_provisional_only',
          }})
        else:
          wrong_vehicle = deepcopy(document)
          wrong_vehicle['assessment']['vehicle'] = 'another-fingerprint'
          digest = self.cache.put(wrong_vehicle)
          detail = self.report['current']['details']['Recorded suggestion assessments'][0]
          original = self.assessment
          detail[1] = self.assessment = digest
          before = self.raw()
          with self.assertRaisesRegex(ValueError, 'different vehicle fingerprint'):
            self.accept(name)
          self.assertEqual(self.raw(), before)
          detail[1] = self.assessment = original
        self.assertEqual(self.accept(name)['learning'], 'automatic')
        self.assertEqual(self.cache.get(self.assessment), document)
    selected = selected_manual(self.cp, self.params)
    self.assertEqual(set(selected.automatic) & {'ff_gain_left', 'unwind_taper_right', 'turn_in_boost_left'},
                     {'ff_gain_left', 'unwind_taper_right', 'turn_in_boost_left'})

  def test_unavailable_status_cannot_commit_a_previously_displayed_finding(self):
    # The same valid review and source can remain visible when a later recording fails.
    # Check the first read, preflight and every repeated authorization, including under the Params lock.
    self.report['current'].update(status='fitting', reason='analyzing_last_completed_drive')
    failed = deepcopy(self.report)
    failed['current'].update(status='unavailable', reason='waiting_for_fresh_deviceState')
    before, stored = self.raw(), self.fixture.stored()
    for reads in range(5):
      with self.subTest(successful_reads=reads), patch.object(self.reports, 'snapshot', side_effect=[self.report] * reads + [failed]) as read:
        with self.assertRaises(ValueError):
          self.accept()
        self.assertEqual(read.call_count, reads + 1)
        self.assertEqual(self.raw(), before)
        self.assertEqual(self.fixture.stored(), stored)

  def test_source_bound_partial_remains_reviewable_while_a_new_drive_is_checked(self):
    from openpilot.starpilot.flm.review_settings import review_settings

    document = self.cache.get(self.assessment)
    document['kind'] = 'partial_assessment'
    document['assessment'].update(current_scope=self.fixture.scope.document(), vehicle=str(self.cp.carFingerprint),
                                  review_settings_sha256=review_settings(self.cp, self.params), recommendation_policy='recorded_baseline_v2')
    document['assessment']['route'].update(last_intact_wall_ns=1000, original_start_ns=1, original_end_ns=100, truncated_tail=True)
    self.assessment = self.cache.put(document)
    self.report['current'].update(status='fitting', reason='analyzing_last_completed_drive', fresh=False)
    details = self.report['current']['details']
    details['Earlier analysis shown while updating'] = True
    details['Recorded suggestion assessments'] = [['ff_gain_left', self.assessment, self.source]]
    self.assertEqual(self.accept()['status'], 'saved')

  def test_review_keeps_original_sources_when_a_different_drive_becomes_current(self):
    from openpilot.starpilot.flm.review_settings import review_settings

    document = self.cache.get(self.assessment)
    document['assessment'].update(current_scope=self.fixture.scope.document(), review_settings_sha256=review_settings(self.cp, self.params))
    self.assessment = self.cache.put(document)
    details = self.report['current']['details']
    details['Recorded coordinate recommendations'].append(['unwind_taper_right', 0., .005, 4, 'recorded_provisional_suggestion'])
    details['Recorded suggestion assessments'] = [[name, self.assessment, self.source] for name in ('ff_gain_left', 'unwind_taper_right')]
    self.report['current'].update(status='fitting', reason='analyzing_last_completed_drive')
    details['Earlier analysis shown while updating'] = True
    details['Parked recording queue'] = [11, 44]
    details['Offroad assessment hash'] = 'd' * 64
    details['Original completed route hash'] = 'e' * 64
    self.accept()
    details['Parked recording queue'] = [12, 44]
    details['Offroad assessment hash'] = 'f' * 64
    self.accept('unwind_taper_right')
    selected = selected_manual(self.cp, self.params)
    self.assertEqual(selected.locked, ())
    self.assertEqual(dict(selected.values)['ff_gain_left'], .005)
    self.assertEqual(dict(selected.values)['unwind_taper_right'], .005)

  def test_carried_review_does_not_bypass_controller_reset_or_scalar_compatibility(self):
    for change in ('controller_revision', 'reset_generation', 'review_settings_sha256'):
      with self.subTest(change=change):
        document = self.cache.get(self.assessment)
        document['assessment']['current_scope'] = self.fixture.scope.document()
        if change == 'review_settings_sha256':
          document['assessment'][change] = 'f' * 64
        else:
          document['assessment']['current_scope'][change] = 'other-controller' if change == 'controller_revision' else 'f'
        self.assessment = self.cache.put(document)
        self.report['current']['details']['Offroad assessment hash'] = self.assessment
        before = self.raw()
        with self.assertRaises(ValueError):
          self.accept()
        self.assertEqual(self.raw(), before)

  def test_original_finding_source_changes_are_refused(self):
    details = self.report['current']['details']
    for links in ([['ff_gain_left', 'd' * 64, self.source]], [['ff_gain_left', self.assessment, 'd' * 64]],
                  [['ff_gain_left', self.assessment, self.source]] * 2):
      with self.subTest(links=links):
        details['Recorded suggestion assessments'] = links
        before = self.raw()
        with self.assertRaises(ValueError):
          self.accept()
        self.assertEqual(self.raw(), before)

  def test_acceptance_does_not_restart_a_used_unreviewed_automatic_trial(self):
    from openpilot.starpilot.flm.offroad_store import KEY, remember

    pending = remember(None, dict(self.fixture.row, state='ready_for_next_drive'))
    self.params.put(KEY, pending, block=True)
    for started in (False, True):
      with self.subTest(started=started):
        if started:
          self.assertTrue(self.cache.claim_trial(self.fixture.row['analysis_sha256'], 'a' * 32))
        before = self.raw()
        with self.assertRaisesRegex(ValueError, 'next-drive review'):
          self.accept()
        self.assertEqual(self.raw(), before)
        self.assertEqual(self.fixture.stored(), pending)

  def test_pending_review_without_torque_tuning_is_unavailable(self):
    from openpilot.starpilot.flm.review_settings import review_settings
    from opendbc.car import structs

    cp = structs.CarParams.new_message(**self.cp.to_dict())
    cp.lateralTuning.init('pid')
    self.assertIsNone(review_settings(cp, self.params))

  def test_pending_review_identity_ignores_only_coordinate_acceptance(self):
    from openpilot.starpilot.flm.offroad_worker import OffroadWorker

    worker = OffroadWorker.__new__(OffroadWorker)
    worker.params = self.params
    before = worker._review_settings(self.cp)
    self.assertIsNotNone(before)
    self.accept()
    self.assertEqual(worker._review_settings(self.cp), before)
    self.params.put_bool('TurnAssist', True, block=True)
    self.assertNotEqual(worker._review_settings(self.cp), before)

  def test_new_manual_lock_or_changed_baseline_is_not_overwritten_by_an_old_finding(self):
    from openpilot.starpilot.lateral.torque_settings import parse_document, serialize_document

    self.accept()
    self.report['current']['details']['Recorded coordinate recommendations'][0][2] = .006
    before = self.raw()
    with self.assertRaisesRegex(ValueError, 'setting changed'):
      self.accept(target=.006)
    self.assertEqual(self.raw(), before)
    profiles = parse_document(before)
    profile = profiles[str(self.cp.carFingerprint)]
    assert profile.manual_coordinates is not None
    assert profile.manual_coordinates.automatic is not None
    automatic = tuple(name for name in profile.manual_coordinates.automatic if name != 'ff_gain_left')
    cutoffs = tuple(row for row in profile.manual_coordinates.accepted_at_ns if row[0] in automatic)
    edited = replace(profile.manual_coordinates, automatic=automatic, accepted_at_ns=cutoffs)
    profiles[str(self.cp.carFingerprint)] = replace(profile, manual_coordinates=edited)
    self.params.put(DOCUMENT_KEY, json.loads(serialize_document(profiles)), block=True)
    before = self.raw()
    self.report['current']['details']['Recorded coordinate recommendations'][0][2] = .005
    with self.assertRaisesRegex(ValueError, 'manually locked'):
      self.accept()
    self.assertEqual(self.raw(), before)

  def test_backup_roundtrip_preserves_acceptance_and_does_not_turn_it_into_a_manual_lock(self):
    self.accept()
    backup = self.fixture.owner.export()
    selected = selected_manual(self.cp, self.params)
    expected = tuple(name for name in ROUTE_NAMES if name == 'ff_gain_left' or self.fixture.row['values'][name] != 0)
    self.assertEqual(selected.automatic, expected)
    self.params.remove(DOCUMENT_KEY)
    preview = self.fixture.preview(backup, mode='manual')
    result = self.fixture.confirm(preview)
    self.assertTrue(result['manual'])
    restored = selected_manual(self.cp, self.params)
    self.assertEqual(restored, selected)
    self.assertEqual(restored.locked, ())
