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
from openpilot.starpilot.flm.offroad_surface import REVISION
from openpilot.starpilot.flm.offroad_worker import pooled_agreement_proposals
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy_tests
from openpilot.starpilot.flm.tests.test_offroad_backend import scope, trial, values
from openpilot.starpilot.saved_source import read_saved

SONATA = SimpleNamespace(controller_mode='sonata')
STARPILOT = SimpleNamespace(controller_mode='starpilot')
ZERO = values()


@pytest.fixture
def review():
  fixture = policy_tests.TestLatestUsefulDriveReport()
  fixture.setUp()
  yield fixture
  fixture.doCleanups()


def drive(review, number, targets, reason='recorded_candidate_requires_automatic_checks'):
  value = review.result(number, windows=6, findings=0, drives=1)
  value['recommendations'] = [{'parameter': name, 'baseline': 0, 'target': target, 'whole_windows': 6, 'reason': reason}
                              for name, target in targets.items()]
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


def test_sonata_pairing_follows_the_agreed_change_only_on_the_sonata_controller(review):
  drives = [drive(review, 6, {'ff_gain_left': .006}), drive(review, 5, {'ff_gain_left': .006})]
  paired = proposals(review, drives, SONATA)[0]['values']
  assert paired['ff_gain_left'] == pytest.approx(.006) and paired['turn_in_boost_left'] == pytest.approx(-.006)
  plain = proposals(review, drives, STARPILOT)[0]['values']
  assert plain['turn_in_boost_left'] == 0
  both = [drive(review, 6, {'ff_gain_left': .006, 'turn_in_boost_left': .004}),
          drive(review, 5, {'ff_gain_left': .006, 'turn_in_boost_left': .004})]
  for proposal in proposals(review, both, SONATA):
    if proposal['parameter'] == 'stable:ff_gain_left':
      assert proposal['values']['turn_in_boost_left'] == 0  # its own agreed evidence wins over the pairing


@pytest.mark.parametrize(('cutoff', 'paired'), [(99, True), (100, False), (101, False), (102, False)])
def test_accepted_companion_requires_fresh_votes_for_the_full_offset(cutoff, paired):
  from openpilot.starpilot.flm import manual_coordinates as manual
  from openpilot.starpilot.flm.tests import test_wander_trials as fixtures
  from openpilot.starpilot.flm.tests.test_sonata_missing_trial import recorded_hybrid

  other = 'turn_in_boost_left'
  selected = manual.ManualCoordinates(('a' * 64, 'sonata', 'b' * 64), tuple(ZERO.items()), automatic=(other,),
                                      accepted_at_ns=((other, cutoff),)).validate()
  original = fixtures.assessment
  saved = {}

  def sample(number, prior, *args):
    observation = original(number, prior, *args)
    observation.groups[0]['cohorts'][0]['proposal'] = {
      'values': dict(ZERO, ff_gain_left=.005), 'parameter': 'ff_gain_left', 'delta': .005,
    }
    return observation

  def collect(params, _cache):
    saved.update(fixtures.saved_rows(params)[fixtures.OWNER.key()]['values'])

  # The independent original recordings start at 100 and 101. Their arrival
  # order, checkpoint time and pooled review completion cannot make either newer.
  with patch.object(manual, 'selected_manual', return_value=selected), patch.object(fixtures, 'assessment', sample):
    history = recorded_hybrid([dict(fixtures.QUIET), dict(fixtures.QUIET)], after=collect)
  assert history[-1][1] == 'pooled_agreement_trial_configured_for_next_drive'
  assert saved == dict(ZERO, ff_gain_left=.005, turn_in_boost_left=-.005 if paired else 0.)


@pytest.mark.parametrize(('older', 'expected'), [(None, -.006), (0, 0.), (400, 0.), (401, -.006)])
def test_pairing_checks_all_recorded_sources_across_compact_vote_rotation(review, older, expected):
  drives = [drive(review, n, {'ff_gain_left': .006}) for n in (6, 5)]
  for index, row in enumerate(drives):
    doc = review.cache.get(row['assessment_sha256'])
    original = doc['assessment']['route']
    original.update(original_start_ns=1, original_end_ns=101)
    if index == 1 and older is not None:
      doc['assessment']['evidence_sources'] = [dict(original, completed_wall_ns=older + 100)]
    row['assessment_sha256'] = review.cache.put(doc)
    if index:
      review.cache.remember_review(dict(row, drive_recommendations=row['recommendations']))
      (review.cache.directory / (row['assessment_sha256'] + '.json')).unlink()
  drives[0]['accepted_at_ns'] = {'turn_in_boost_left': 400}
  values_ = proposals(review, drives, SONATA)[0]['values']
  assert values_['ff_gain_left'] == .006 and values_['turn_in_boost_left'] == expected


@pytest.mark.parametrize('now', [4999999999, 5000000000, 5999999999, 6000000000, 6000000001])
@pytest.mark.parametrize('accepted', ['ff_gain_left', 'turn_in_boost_left'])
def test_automatic_proposal_respects_the_device_clock_for_either_coordinate(review, accepted, now):
  drives = [drive(review, n, {'ff_gain_left': .006}) for n in (6, 5)]
  for row in drives:
    doc = review.cache.get(row['assessment_sha256'])
    doc['assessment']['route'].update(original_start_ns=1, original_end_ns=101)
    row['assessment_sha256'] = review.cache.put(doc)
  drives[0]['accepted_at_ns'] = {accepted: 400}
  with patch('openpilot.starpilot.flm.review_settings.time.time_ns', return_value=now):
    result = proposals(review, drives, SONATA)
  if accepted == 'ff_gain_left' and now < 6000000000:
    assert result == []
  else:
    assert result[0]['values']['ff_gain_left'] == .006
    assert result[0]['values']['turn_in_boost_left'] == (-.006 if now >= 6000000000 else 0.)


def test_most_supported_change_is_tried_first(review):
  drives = [drive(review, 7, {'friction_threshold_low': .004, 'friction_threshold_mid': .004}),
            drive(review, 6, {'friction_threshold_low': .004, 'friction_threshold_mid': .004}),
            drive(review, 5, {'friction_threshold_mid': .004})]
  assert [p['parameter'] for p in proposals(review, drives)] == ['stable:friction_threshold_mid', 'stable:friction_threshold_low']


class TestPooledAgreementWorker(unittest.TestCase):
  """The worker saves a pooled change only after checks pass on the newest drive's windows."""

  def assessment(self, route_id, source, completed, delta):
    from openpilot.starpilot.flm.offroad_processor import CompletedAssessment
    from openpilot.starpilot.flm.offroad_route import RouteReceipt

    declared = trial()
    roles = declared['before']
    baseline = declared['gross_baseline']
    proposed = {'values': values(delta), 'parameter': 'center_taper_max', 'delta': delta}
    cohort = dict(roles, cohort='2:both:center', whole_windows=6, proposal=proposed, qualification_roles=roles)
    metadata = {'route_values': tuple(values().items()), 'route_revision': REVISION, 'controller_mode': 'starpilot', 'route_scope': scope().key()}
    group = {'original_metadata': metadata, 'original_context_sha256': 'f' * 64, 'cohorts': [cohort],
             'qualification_original_windows': baseline, 'selected_original_windows': baseline, 'tracking_source_grade': 'declared-unit-only'}
    cp = SimpleNamespace(carFingerprint='declared-torque-unit')
    receipt = RouteReceipt(route_id, source, (), 'a' * 64, 1, 2, completed, ())
    return CompletedAssessment(receipt, (group,), {}, cp, (), {'routeId': route_id})

  def run_drives(self, deltas, *, checks_pass=True, wander=False, guard='2:both:center'):
    def declared_checks(actual, original, ids, trial_values, root, *, permitted):
      # Declared protocol responses only, not a native qualification claim.
      return [{'window': wid, 'qualified': checks_pass, 'numerical': {'qualified': checks_pass, 'changed_frames': 1},
               'registered_encoder': {'qualified': checks_pass, 'candidate_changed_emissions': 1}} for wid in ids]

    # Bind the independent reader to the real vehicle digest before this
    # fixture temporarily mocks the registry for its synthetic CarParams.
    from openpilot.starpilot.flm import offroad_prior_inputs, runtime_adapter_registry
    from openpilot.starpilot.flm.offroad_checks import fit_training_step

    def refuse_training(*args, **kwargs):
      if args[3].get('policy') == 'pooled_agreement_v1':
        return fit_training_step(*args, **kwargs)
      return None, {'declared_training_refusal': True}

    results = []
    owner = replace(scope(), controller_mode='sonata') if wander else scope()
    with tempfile.TemporaryDirectory() as directory:
      params = Params(directory)
      from openpilot.starpilot.flm.offroad_worker import OffroadWorker
      for index, delta in enumerate(deltas):
        assessment = self.assessment(f'declared-drive-{index}', '%x' % (index + 10) * 64, 10 + index, delta)
        if wander:
          assessment.cp.brand = 'hyundai'
          assessment.cp.flags = 0
          assessment.cp.lateralTuning = SimpleNamespace(which=lambda: 'torque')
          group = assessment.groups[0]
          group['original_metadata'].update(domain='lateral_acceleration', controller_mode='sonata', route_scope=owner.key())
          group['cohorts'][0].update(proposal=None, cohort=guard)
          for window in group['qualification_original_windows']:
            window['demand'].update(speed_low=12., speed_high=12.)
          receipt = replace(assessment.receipt, segments=((str(index), assessment.receipt.source_sha256, 1),))
          assessment = replace(assessment, receipt=receipt, steering_calibration={'initial_initial': 100},
                               diagnostic_groups=({'tracking_center_runs': [[{}]], 'cohorts': []},))

        def observations(*args, delta=delta, **kwargs):
          return [{'original_windows': list('abcdef'), 'source_baseline': values(),
                   'center_runs': [list('abcdef')], 'center_chatter_events': 0, 'center_wander_events': 3,
                   'center_run_speeds': [12.0] * 30, 'center_wander_speeds': [12.0] * 3,
                   'coordinate_candidates': [{'values': dict(values(), friction_threshold_mid=delta),
                                              'symptoms': [['center_wander', 'center']]}]}]

        def assessed(params, root, previous, *, permitted, assessment=assessment):
          previous(assessment.cp)
          return assessment

        with (
          patch('openpilot.starpilot.flm.offroad_worker.latest_route', return_value={'routeId': assessment.receipt.route_id}),
          patch('openpilot.starpilot.flm.offroad_checks._original_results', new=declared_checks),
          patch('openpilot.starpilot.flm.offroad_checks.fit_training_step', new=refuse_training),
          patch('openpilot.starpilot.flm.offroad_stable_bridge.StableRouteSelector.propose', return_value=(None, {})),
          patch('openpilot.starpilot.flm.offroad_worker.observed_profile_reports', new=observations),
          patch('openpilot.starpilot.flm.runtime_adapter_registry.car_params_digest', return_value='a' * 64),
        ):
          worker = OffroadWorker(params, directory, Path(directory) / 'cache', permitted=lambda: True,
                                 assessor=assessed, scope_for=lambda cp, params: owner)
          results.append(worker.run_once())
      saved = read_saved(params, KEY, MAX_BYTES)
    assert offroad_prior_inputs.car_params_digest is runtime_adapter_registry.car_params_digest
    return results, saved

  def test_verified_wander_votes_require_independent_center_checks(self):
    # friction_threshold_mid acts from 5 to 15 m/s: only a straight cohort in that speed band (1) can validate its vote.
    for guard, checks, expected in [('1:both:center', True, True), ('1:both:center', False, False),
                                    ('1:left:steady', True, False), ('2:both:center', True, False)]:
      results, (raw, _) = self.run_drives([-.005, -.005], checks_pass=checks, wander=True, guard=guard)
      assert not results[0]['configuration_changed']
      assert results[1]['configuration_changed'] == expected, results[1]['reason']
      if expected:
        row = decode(raw)[NAMESPACE][replace(scope(), controller_mode='sonata').key()]
        assert row['state'] == 'ready_for_next_drive'
        assert row['values']['friction_threshold_mid'] == -.005
      else:
        assert raw is None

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
