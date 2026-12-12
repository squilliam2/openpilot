"""Overall review: a change two or more independent drives agree on is tried automatically.

It still has to pass the controller/encoder checks on the newest drive's own windows and is then a normal
next-drive trial (compared and rolled back if tracking gets worse). One drive, or any disagreeing drive, is
never enough.
"""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import pytest

from openpilot.common.params import Params
from openpilot.starpilot.flm.learned_lifecycle import decode
from openpilot.starpilot.flm.offroad_store import KEY, MAX_BYTES, NAMESPACE
from openpilot.starpilot.flm.offroad_surface import (
  LANE_BIAS, REVISION, ROLL_GAIN, SONATA_CALIBRATION, SONATA_INTEGRAL_NAMES, SONATA_LANE_BIAS_NAMES, SONATA_LEAD_NAMES, SONATA_TURN_PHASES,
)
from openpilot.starpilot.flm.offroad_worker import pooled_agreement_proposals
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy_tests
from openpilot.starpilot.flm.tests.test_offroad_backend import scope, trial, values
from openpilot.starpilot.saved_source import read_saved

SONATA = SimpleNamespace(controller_mode='sonata')
STARPILOT = SimpleNamespace(controller_mode='starpilot')
ZERO = values()
TURN_TESTS = ('sonata_entry_left_10_mph', 'sonata_entry_right_35_mph', 'sonata_exit_left_50_mph', 'sonata_exit_right_90_mph')
# Dec 11: on the Sonata the lane bias by speed learns what the single lane bias used to.
CALIBRATION_TESTS = tuple(name for name in SONATA_CALIBRATION if name != LANE_BIAS)
EXTENSION_TESTS = (ROLL_GAIN, SONATA_LEAD_NAMES[1], SONATA_LANE_BIAS_NAMES[0], SONATA_INTEGRAL_NAMES[-1])
SPECIAL = (*CALIBRATION_TESTS, *TURN_TESTS, *EXTENSION_TESTS)


@pytest.fixture
def review():
  fixture = policy_tests.TestLatestUsefulDriveReport()
  fixture.setUp()
  yield fixture
  fixture.doCleanups()


def drive(review, number, targets, reason='recorded_candidate_requires_automatic_checks', *, profile=None):
  value = review.result(number, windows=6, findings=0, drives=1, profile=profile)
  value['recommendations'] = [{'parameter': name, 'baseline': 0, 'target': target, 'whole_windows': 6, 'reason': reason}
                              for name, target in targets.items()]
  candidates = [{'parameter': name, 'delta': target, 'original_windows': tuple(str(i) * 64 for i in range(1, 7))}
                for name, target in targets.items() if name in SPECIAL]
  if candidates:
    document = review.cache.get(value['assessment_sha256'])
    document['assessment']['observed_profile_reports'] = [{'drive_calibration_candidates': candidates}]
    value['assessment_sha256'] = review.cache.put(document)
  return value


def proposals(review, drives, scope_=STARPILOT, locked=(), step=0.01):
  return pooled_agreement_proposals(review.cache, drives[0], drives, ZERO, set(locked), scope_, step)


def test_two_agreeing_drives_including_this_one_give_a_bounded_proposal(review):
  found = proposals(review, [drive(review, 6, {'friction_threshold_low': .004}), drive(review, 5, {'friction_threshold_low': .006})])
  assert len(found) == 1
  assert found[0]['parameter'] == 'stable:friction_threshold_low' and found[0]['drives'] == 2
  assert found[0]['delta'] == pytest.approx(.005)  # agreed median
  assert {k: v for k, v in found[0]['values'].items() if v} == {'friction_threshold_low': pytest.approx(.005)}
  capped = proposals(review, [drive(review, 6, {'friction_threshold_low': .03}), drive(review, 5, {'friction_threshold_low': .03})])
  assert capped[0]['delta'] == pytest.approx(.01)  # never more than the per-drive step


def test_the_single_lane_bias_no_longer_enters_the_sonata_trial_path(review):
  profile = replace(scope(), controller_mode='sonata')
  drives = [drive(review, n, {LANE_BIAS: .03}, profile=profile) for n in (7, 6)]
  assert proposals(review, drives, SONATA) == []


@pytest.mark.parametrize('name', ['center_response_1_mph', 'center_response_85_mph', 'friction_threshold_90_mph', *CALIBRATION_TESTS,
                                  *EXTENSION_TESTS])
def test_sonata_speed_findings_can_enter_the_existing_trial_path(review, name):
  profile = replace(scope(), controller_mode='sonata')
  drives = [drive(review, n, {name: .03}, profile=profile) for n in (7, 6)]
  assert proposals(review, drives[:1], SONATA) == []
  assert proposals(review, drives, SONATA)[0]['values'][name] == pytest.approx(.01)
  assert proposals(review, drives, SONATA, step=.04)[0]['values'][name] == pytest.approx(.03)
  contrary = drive(review, 5, {name: -.02}, profile=profile)
  assert proposals(review, [*drives, contrary], SONATA) == []


def test_one_drive_or_any_disagreement_is_not_enough(review):
  assert proposals(review, [drive(review, 6, {'friction_threshold_low': .004})]) == []
  split = [drive(review, 7, {'friction_threshold_low': .004}), drive(review, 6, {'friction_threshold_low': .004}),
           drive(review, 5, {'friction_threshold_low': -.004})]
  assert proposals(review, split) == []  # 2-to-1 is shown as agreed in the review, but never auto-applied


def test_this_drive_must_itself_support_the_change(review):
  older = [drive(review, 6, {'friction_threshold_mid': .004}), drive(review, 5, {'friction_threshold_mid': .004})]
  assert proposals(review, [drive(review, 7, {}), *older]) == []
  refused = drive(review, 7, {'friction_threshold_mid': .004}, reason='controller_checks_did_not_support_change')
  assert proposals(review, [refused, *older]) == []


def test_manual_locks_are_never_moved(review):
  drives = [drive(review, 6, {'friction_threshold_fast': .004}), drive(review, 5, {'friction_threshold_fast': .004})]
  assert proposals(review, drives, locked={'friction_threshold_fast'}) == []


def test_pooled_gain_change_preserves_speed_owned_turn_boost(review):
  drives = [drive(review, 6, {'ff_gain_left': .006}), drive(review, 5, {'ff_gain_left': .006})]
  paired = proposals(review, drives, SONATA)[0]['values']
  assert paired['ff_gain_left'] == pytest.approx(.006) and paired['turn_in_boost_left'] == 0
  plain = proposals(review, drives, STARPILOT)[0]['values']
  assert plain['turn_in_boost_left'] == 0
  both = [drive(review, 6, {'ff_gain_left': .006, 'turn_in_boost_left': .004}),
          drive(review, 5, {'ff_gain_left': .006, 'turn_in_boost_left': .004})]
  for proposal in proposals(review, both, SONATA):
    if proposal['parameter'] == 'stable:ff_gain_left':
      assert proposal['values']['turn_in_boost_left'] == 0  # its own agreed evidence wins over the pairing


def test_most_supported_change_is_tried_first(review):
  drives = [drive(review, 7, {'friction_threshold_low': .004, 'friction_threshold_mid': .004}),
            drive(review, 6, {'friction_threshold_low': .004, 'friction_threshold_mid': .004}),
            drive(review, 5, {'friction_threshold_mid': .004})]
  assert [p['parameter'] for p in proposals(review, drives)] == ['stable:friction_threshold_mid', 'stable:friction_threshold_low']


class TestPooledAgreementWorker(unittest.TestCase):
  """The worker saves a pooled change only after checks pass on the newest drive's windows."""

  def assessment(self, route_id, source, completed, delta, name, *, incomplete=None, copy_prefix=False, pooled=False):
    from openpilot.starpilot.flm.offroad_processor import CompletedAssessment
    from openpilot.starpilot.flm.offroad_route import PartialRouteReceipt, RouteReceipt

    declared = trial()
    roles = declared['before']
    baseline = declared['gross_baseline']
    calibration = name in SPECIAL
    active_scope = replace(scope(), controller_mode='sonata') if calibration else scope()
    proposed = None if calibration else {'values': values(delta), 'parameter': name, 'delta': delta}
    phase, side = SONATA_TURN_PHASES.get(name, (None, 'both'))
    maneuver = {'entry': 'turn_in', 'exit': 'unwind'}.get(phase, 'center')
    cohort = dict(roles, cohort=f'2:{side}:{maneuver}', whole_windows=6, proposal=proposed, qualification_roles=roles)
    metadata = {'route_values': tuple(values().items()), 'route_revision': REVISION, 'controller_mode': active_scope.controller_mode,
                'route_scope': active_scope.key(), 'domain': 'lateral_acceleration'}
    if calibration:
      baseline = [dict(row, route=route_id, segment=0, start_ns=i * 3_000_000_000 + 1, end_ns=i * 3_000_000_000 + 2_000_000_001)
                  for i, row in enumerate(baseline)]
    group = {'original_metadata': metadata, 'original_context_sha256': 'f' * 64, 'cohorts': [cohort],
             'qualification_original_windows': baseline, 'selected_original_windows': baseline, 'tracking_source_grade': 'declared-unit-only'}
    if calibration:
      group['observed_original_windows'] = baseline
    cp = SimpleNamespace(carFingerprint='declared-torque-unit')
    if incomplete is None:
      receipt = RouteReceipt(route_id, source, (), 'a' * 64, 1, 2, completed, ())
    else:
      intact = ('e' if copy_prefix else source[0]) * 64
      receipt = PartialRouteReceipt(route_id, source, ((route_id + '--0', intact, 42), (route_id + '--1', 'f' * 64, 19)),
                                    'a' * 64, 1, 2, 0, (), (0,), ((1, 'truncated'),), completed, incomplete)
    if pooled:
      # As a review pooled with the evidence history: the drive is listed among its own evidence sources,
      # with the inventory partial_inventory gives a drive cut off at its end.
      inventory = {'routeId': route_id, 'segmentCount': 2, 'segments': [
        {'number': n, 'segmentName': f'{route_id}--{n}', 'files': {'rlog': True}, 'unavailable': False} for n in (0, 1)]}
      return CompletedAssessment(receipt, (group,), {}, cp, (), inventory,
                                 evidence_sources={route_id: CompletedAssessment(receipt, (), {}, cp, (), inventory)})
    return CompletedAssessment(receipt, (group,), {}, cp, (), {'routeId': route_id})

  def run_drives(self, deltas, *, checks_pass=True, name='center_taper_max', matching_windows=True,
                 incompletes=None, copy_prefix=False, on_save=None, pooled=False):
    calibration = name in SPECIAL
    active_scope = replace(scope(), controller_mode='sonata') if calibration else scope()
    def declared_checks(actual, original, ids, trial_values, root, *, permitted):
      # Declared protocol responses only, not a native qualification claim.
      return [{'window': wid, 'qualified': checks_pass, 'numerical': {'qualified': checks_pass, 'changed_frames': 1},
               'registered_encoder': {'qualified': checks_pass, 'candidate_changed_emissions': 1},
               **({'source_sha256': actual.receipt.source_sha256} if pooled else {})} for wid in ids]

    def refuse_training(*args, **kwargs):
      return None, {'declared_training_refusal': True}

    results = []
    with tempfile.TemporaryDirectory() as directory:
      params = Params(directory)
      from openpilot.starpilot.flm.offroad_worker import OffroadWorker
      for index, delta in enumerate(deltas):
        incomplete = None if incompletes is None else incompletes[index]
        assessment = self.assessment(f'declared-drive-{index}', '%x' % (index + 10) * 64, 10 + index, delta, name,
                                     incomplete=incomplete, copy_prefix=copy_prefix, pooled=pooled)

        def observed(ids, delta=delta):
          witnesses = ids if matching_windows else tuple('abc'[i] * 64 for i in range(3))
          return {'original_windows': ids, 'coordinate_candidates': [
            {'parameter': 'stable:' + name, 'delta': delta, 'values': dict(values(), **{name: delta}), 'original_windows': witnesses},
          ]}

        def assessed(params, root, previous, *, permitted, assessment=assessment):
          previous(assessment.cp)
          return assessment

        with (
          patch('openpilot.starpilot.flm.offroad_worker.latest_route', return_value={'routeId': assessment.receipt.route_id}),
          patch('openpilot.starpilot.flm.offroad_partial.partial_inventory', return_value=assessment.source_inventory),
          patch('openpilot.starpilot.flm.offroad_checks._original_results', new=declared_checks),
          patch('openpilot.starpilot.flm.offroad_checks.fit_training_step', new=refuse_training),
          patch('openpilot.starpilot.flm.runtime_adapter_registry.car_params_digest', return_value='a' * 64),
          patch('openpilot.starpilot.flm.offroad_stable_bridge.StableRouteSelector',
                return_value=SimpleNamespace(observe=observed, propose=lambda *args: (None, {}), rows=None)),
        ):
          worker = OffroadWorker(params, directory, Path(directory) / 'cache', permitted=lambda: True,
                                 assessor=assessed, scope_for=lambda cp, params: active_scope)
          results.append(worker.run_once())
          if on_save is not None:
            on_save(worker, assessment, results[-1])
      saved = read_saved(params, KEY, MAX_BYTES)
    return results, saved

  def test_second_agreeing_drive_saves_a_next_drive_trial(self):
    results, (raw, readable) = self.run_drives([0.005, 0.005])
    self.assertFalse(results[0]['configuration_changed'])  # one drive never applies
    self.assertEqual(results[1]['reason'], 'pooled_agreement_trial_configured_for_next_drive')
    self.assertTrue(results[1]['configuration_changed'])
    self.assertTrue(readable)
    row = decode(raw)[NAMESPACE][scope().key()]
    self.assertEqual(row['state'], 'ready_for_next_drive')
    self.assertAlmostEqual(row['values']['center_taper_max'], 0.005)
    self.assertEqual(sum(value != 0 for value in row['values'].values()), 1)

  def test_disagreeing_drives_or_failed_checks_save_nothing(self):
    for deltas, checks in (([0.005, -0.005], True), ([0.005, 0.005], False)):
      with self.subTest(deltas=deltas, checks=checks):
        results, saved = self.run_drives(deltas, checks_pass=checks)
        self.assertFalse(any(r['configuration_changed'] for r in results))
        self.assertNotEqual(results[-1]['reason'], 'pooled_agreement_trial_configured_for_next_drive')
        self.assertEqual(saved, (None, True))


@pytest.mark.parametrize('name', SPECIAL)
def test_supported_coordinate_can_save_without_an_unrelated_proposal(name):
  results, (raw, readable) = TestPooledAgreementWorker().run_drives([.005, .005], name=name)
  assert not results[0]['configuration_changed']
  assert results[1]['reason'] == 'pooled_agreement_trial_configured_for_next_drive'
  assert results[1]['configuration_changed'] and readable
  row = decode(raw)[NAMESPACE][replace(scope(), controller_mode='sonata').key()]
  assert row['state'] == 'ready_for_next_drive'
  assert {key: value for key, value in row['values'].items() if value} == {name: pytest.approx(.005)}


@pytest.mark.parametrize('checks_pass,matching_windows,deltas', [
  (False, True, [.005, .005]), (True, False, [.005, .005]), (True, True, [.005, -.005]),
])
def test_route_calibration_still_requires_agreement_and_relevant_native_checks(checks_pass, matching_windows, deltas):
  results, saved = TestPooledAgreementWorker().run_drives(
    deltas, name='sonata_highway_midpoint', checks_pass=checks_pass, matching_windows=matching_windows,
  )
  assert not any(result['configuration_changed'] for result in results)
  assert saved == (None, True)


def test_two_agreeing_truncated_drives_can_save_a_bounded_trial():
  from openpilot.starpilot.flm.offroad_store import startup_row
  from openpilot.starpilot.flm.offroad_worker import previously_assessed

  name = 'sonata_entry_left_10_mph'
  active_scope = replace(scope(), controller_mode='sonata')

  def check_repair(worker, assessment, result):
    if not result['configuration_changed']:
      return
    row, _ = startup_row(worker.params, active_scope)
    source = assessment.receipt
    from openpilot.starpilot.flm.offroad_route import RouteReceipt

    # Missing segment placeholders and identical damaged bytes are outside the vote.
    other = replace(source, route_id='00000003--cccccccccc', source_sha256='7' * 64,
                    segments=(('', '', 0), ('00000003--cccccccccc--1', '6' * 64, 42), source.segments[-1]),
                    decoded_segments=(1,))
    assert not previously_assessed(worker.cache, row, other)
    repaired = RouteReceipt(source.route_id, '9' * 64, (source.segments[0], (source.segments[1][0], '8' * 64, 80)),
                            source.cp_sha256, source.original_start_ns, source.original_end_ns + 1, 99, ())
    assert previously_assessed(worker.cache, row, repaired)
    assert worker.cache.get(result['assessment_sha256'])['kind'] == 'partial_assessment'
    assert row['completed_wall_ns'] == source.last_intact_wall_ns

  results, (raw, readable) = TestPooledAgreementWorker().run_drives(
    [.005, .005], name=name, incompletes=[True, True], on_save=check_repair,
  )
  assert not results[0]['configuration_changed']
  assert results[1]['partial_drive'] and results[1]['truncated_tail']
  assert results[1]['reason'] == 'pooled_agreement_trial_configured_for_next_drive'
  assert results[1]['configuration_changed'] and readable
  assert decode(raw)[NAMESPACE][active_scope.key()]['values'][name] == pytest.approx(.005)


def test_two_agreeing_truncated_drives_pooled_with_the_evidence_history_can_save_a_bounded_trial():
  # A cut-off drive is checked against its own sections before the save, never the complete-route list (owner, Dec 12).
  name = 'sonata_entry_left_10_mph'
  active_scope = replace(scope(), controller_mode='sonata')
  results, (raw, readable) = TestPooledAgreementWorker().run_drives([.005, .005], name=name, incompletes=[True, True], pooled=True)
  assert not results[0]['configuration_changed']
  assert results[1]['truncated_tail'] and results[1]['reason'] == 'pooled_agreement_trial_configured_for_next_drive'
  assert results[1]['configuration_changed'] and readable
  assert decode(raw)[NAMESPACE][active_scope.key()]['values'][name] == pytest.approx(.005)


@pytest.mark.parametrize('incompletes,copy_prefix,checks_pass', [
  ([False, True], False, True), ([True, True], True, True), ([True, True], False, False),
])
def test_truncated_drive_still_needs_original_disjoint_votes_and_native_acceptance(incompletes, copy_prefix, checks_pass):
  results, saved = TestPooledAgreementWorker().run_drives(
    [.005, .005], name='sonata_entry_left_10_mph', incompletes=incompletes, copy_prefix=copy_prefix, checks_pass=checks_pass,
  )
  assert not any(result['configuration_changed'] for result in results)
  assert saved == (None, True)


def test_carried_completed_review_retains_its_original_type_after_a_truncated_drive(review):
  name = 'friction_threshold_low'
  completed = drive(review, 5, {name: .004})
  tail = drive(review, 6, {name: .006})
  document = review.cache.get(tail['assessment_sha256'])
  document['kind'] = 'partial_assessment'
  receipt = document['assessment']['route']
  receipt.update(truncated_tail=True, completed_wall_ns=0, last_intact_wall_ns=6_000_000_000,
                 segments=[[tail['completed_route'] + '--0', '1' * 64, 42]], decoded_segments=[0])
  tail = dict(tail, partial_drive=True, truncated_tail=True, assessment_sha256=review.cache.put(document),
              drive_recommendations=tail['recommendations'], recommendations=completed['recommendations'],
              recommendation_assessments=[[name, completed['assessment_sha256'], completed['source_sha256']]],
              recommendation_sources=[[name, completed['completed_route']]])
  found = proposals(review, [tail])
  assert len(found) == 1 and found[0]['drives'] == 2
  assert found[0]['delta'] == pytest.approx(.005)


def test_a_refused_sonata_point_does_not_block_the_next_agreed_change():
  # Review (Dec 10): one refused calibration or turn-point trial ended the search, so a lower-ranked agreed
  # change that passes its own checks was never tried on that drive.
  calibration, delay, other = 'sonata_highway_midpoint', 'sonata_predictor_delay', 'center_taper_max'
  harness = TestPooledAgreementWorker()
  assessment = harness.assessment('declared-drive-0', 'a1' * 32, 10, .005, calibration)
  group = assessment.groups[0]
  cohort = group['cohorts'][0]
  cohort['proposal'] = {'values': values(.005), 'parameter': other, 'delta': .005}
  active_scope = replace(scope(), controller_mode='sonata')
  pooled = [
    {'values': dict(ZERO, **{calibration: .005}), 'parameter': 'stable:' + calibration, 'delta': .005, 'policy': 'pooled', 'drives': 3},
    {'values': dict(ZERO, **{delay: .005}), 'parameter': 'stable:' + delay, 'delta': .005, 'policy': 'pooled', 'drives': 2},
    {'values': dict(ZERO, **{other: .005}), 'parameter': 'stable:' + other, 'delta': .005, 'policy': 'pooled', 'drives': 2},
  ]
  tried = []

  def declared_checks(actual, original, ids, trial_values, root, *, permitted):
    tried.append(next(name for name in (calibration, delay, other) if trial_values[name]))
    passed = trial_values[calibration] == trial_values[delay] == 0
    return [{'window': wid, 'qualified': passed, 'numerical': {'qualified': passed, 'changed_frames': 1},
             'registered_encoder': {'qualified': passed, 'candidate_changed_emissions': 1}} for wid in ids]

  def assessed(params, root, previous, *, permitted):
    previous(assessment.cp)
    return assessment

  with tempfile.TemporaryDirectory() as directory:
    params = Params(directory)
    from openpilot.starpilot.flm.offroad_worker import OffroadWorker
    with (
      patch('openpilot.starpilot.flm.offroad_worker.latest_route', return_value={'routeId': assessment.receipt.route_id}),
      patch('openpilot.starpilot.flm.offroad_checks._original_results', new=declared_checks),
      patch('openpilot.starpilot.flm.offroad_checks.fit_training_step', new=lambda *args, **kwargs: (None, {'declared_training_refusal': True})),
      patch('openpilot.starpilot.flm.runtime_adapter_registry.car_params_digest', return_value='a' * 64),
      patch('openpilot.starpilot.flm.offroad_stable_bridge.StableRouteSelector',
            return_value=SimpleNamespace(observe=lambda ids: {'original_windows': ids, 'coordinate_candidates': []},
                                         propose=lambda *args: (None, {}), rows=None)),
      patch('openpilot.starpilot.flm.offroad_worker.pooled_agreement_proposals', return_value=pooled),
      patch('openpilot.starpilot.flm.offroad_worker.drive_coordinate_support', return_value=[{'original_windows': ['w' * 64]}]),
      patch('openpilot.starpilot.flm.offroad_worker.coordinate_guard', return_value=(group, cohort)),
    ):
      worker = OffroadWorker(params, directory, Path(directory) / 'cache', permitted=lambda: True,
                             assessor=assessed, scope_for=lambda cp, params: active_scope)
      result = worker.run_once()
      report = worker.cache.get(result['assessment_sha256'])['assessment']
    raw, readable = read_saved(params, KEY, MAX_BYTES)
  assert tried[-3:] == [calibration, delay, other], tried
  assert report['refused_parameters'] == [calibration, delay]
  assert result['reason'] == 'pooled_agreement_trial_configured_for_next_drive', result['reason']
  row = decode(raw)[NAMESPACE][active_scope.key()]
  assert {key: value for key, value in row['values'].items() if value} == {other: pytest.approx(.005)}
