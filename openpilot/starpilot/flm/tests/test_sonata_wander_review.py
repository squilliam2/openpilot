"""Parked worker decisions with synthetic drives. The test fixtures declare native results."""
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.starpilot.flm import offroad_worker as worker
from openpilot.starpilot.flm import sonata_wander_review as review
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, RouteSurfaceEffects
from openpilot.starpilot.flm.tests import test_wander_trials as fx

INITIAL = {'initial_initial': 150}
LEARNED = {'learned_estimated': 180}
MIXED = {**INITIAL, **LEARNED}
MPH = .44704
SOFTEN = {'events': 6, 'step': .005, 'motion': 72, 'exposure': 72, 'calibration': INITIAL, 'speed': 40 * MPH}
QUIET = dict(SOFTEN, events=0)
WEAK = dict(SOFTEN, events=12, step=-.005, over=0)
CHATTER = dict(SOFTEN, wander=0, chatter=6, over=0, symptoms=(('center_chatter', 'center'),))


def drive(plan, *, setting='center_taper_max', **options):
  decisions = []
  with patch.object(fx, 'NAME', setting):
    history, rows = fx.run(plan, decisions=decisions, **options)
  return history, rows, decisions


@pytest.mark.parametrize('setting', ['center_deadband_fast_deg', 'center_taper_max'])
def test_no_credit_if_one_wander_type_replaces_another(setting):
  history, _, _ = drive([SOFTEN, SOFTEN, WEAK], setting=setting)
  assert history[1][0] == 'ready_for_next_drive'
  assert history[2] == ('rolled_back', 'wander_not_reduced_after_drive', 0.)


@pytest.mark.parametrize('withdrawn', [True, False])
def test_repair_cannot_repeat_evidence_but_a_recovered_stop_withdraws_the_map(withdrawn):
  history, rows, decisions = drive([SOFTEN, SOFTEN, dict(QUIET, tail=True), dict(QUIET, withdrawn=withdrawn, repair=True)])
  assert history[2][0] == 'accepted_after_drive'
  assert bool(decisions[3]['quality_stop_markers']) == withdrawn
  assert rows[fx.OWNER.key()]['state'] == ('rolled_back' if withdrawn else 'accepted_after_drive')
  assert history[3][1] == ('onroad_quality_guard_withdrew_map' if withdrawn else 'this_completed_drive_already_assessed')


def test_conflict_stays_in_history_without_becoming_an_automatic_vote():
  disputed = dict(CHATTER, wander=4)
  history, rows, decisions = drive([disputed, *([QUIET] * 10), CHATTER, CHATTER])
  assert decisions[0]['straight_conflicts'] == ['center_taper_max']
  assert history[-2][0] == 'collecting'
  assert history[-1][0] == 'ready_for_next_drive'
  assert decisions[-1]['pooled_agreement']['drives'] == 2
  assert rows[fx.OWNER.key()]['values']['center_taper_max'] > 0


def test_center_taper_cannot_be_qualified_by_a_turn_alone():
  _, rows, _ = drive([CHATTER, CHATTER], guard='1:left:turn_in', turn_proposal=True)
  assert not rows


@pytest.mark.parametrize('missing', [None, {}, {'initial_initial': 0}, {'unrecognized': 1}, MIXED])
def test_unknown_calibration_cannot_start_or_confirm_a_trial(missing):
  history, rows, _ = drive([SOFTEN, dict(SOFTEN, calibration=missing), dict(QUIET, calibration=MIXED)])
  assert history[1][0] == 'collecting' and not rows
  history, _, _ = drive([SOFTEN, SOFTEN, dict(QUIET, calibration=missing), QUIET])
  assert history[2][1] == 'steering_calibration_changed'
  assert history[3][0] == 'accepted_after_drive'


def test_unmatched_drives_after_learning_do_not_blacklist_the_direction():
  missing = dict(fx.ABSENT, calibration=LEARNED)
  fresh = dict(fx.LOUD, calibration=LEARNED)
  history, _, _ = drive([fx.LOUD] * 2 + [missing] * 3 + [fresh] * 2, setting=fx.NAME)
  assert history[4] == ('rolled_back', 'steering_calibration_trial_expired', 0.)
  assert history[-1][0] == 'ready_for_next_drive'


def test_quiet_miles_at_other_speeds_cannot_confirm_a_40_mph_change():
  history, _, _ = drive([SOFTEN, SOFTEN, dict(QUIET, speed=70 * MPH), QUIET])
  assert history[2][0] == 'ready_for_next_drive'
  assert history[3][0] == 'accepted_after_drive'
  # A quieter highway cannot mask a regression near 40 mph.
  assert review.compare([[6, 72], [6, 72]], [[7, 72], [0, 720]], worker.wander_reduced) == 'worse'
  assert review.compare([[6, 72], [6, 72]], [[5, 72], [0, 720]], worker.wander_reduced) == 'improved'
  assert review.compare([[6, 72], [3, 72]], [[5, 72], [0, 720]], worker.wander_reduced) == 'pending'


def test_small_matched_reviews_accumulate_across_a_calibration_gap():
  brief = dict(QUIET, motion=18, exposure=18)
  history, _, _ = drive([SOFTEN, SOFTEN, brief, dict(QUIET, calibration=LEARNED), brief, brief])
  assert history[4][0] == "ready_for_next_drive"  # Two 18-window reviews are still insufficient.
  assert history[2][0] == 'ready_for_next_drive'
  assert history[3][1] == 'steering_calibration_changed'
  assert history[-1][0] == 'accepted_after_drive'


@pytest.mark.parametrize('setting,mph', [('center_taper_max', 70.), ('highway_center_taper_max', 53.), ('center_taper_max', 40.)])
def test_speed_review_includes_material_center_taper_effects(setting, mph):
  def scale(amount):
    values = dict.fromkeys(ROUTE_NAMES, 0.)
    values[setting] = amount
    surface = RouteSurfaceEffects({setting: amount}, 'a' * 64, accumulated=values, controller_mode='sonata')
    return surface._scale(SimpleNamespace(speed=mph * MPH, setpoint=.06, jerk=0.))

  change = abs(scale(0.) - scale(.024))
  assert change >= .005
  assert review.affected(setting, worker.wander_speeds(setting), mph * MPH, .06)
  before = dict(SOFTEN, speed=mph * MPH)
  guard = '1:both:center' if mph * MPH < 20 else '2:both:center'
  history, _, _ = drive([before, before, dict(before, events=0)], guard=guard, setting=setting)
  assert history[-1][0] == 'accepted_after_drive'


def test_taper_counts_use_demand_and_speed_and_require_matching_windows():
  name = 'highway_center_taper_max'
  zone = worker.wander_speeds(name)
  proof = {'source_baseline': {}, 'center_run_speeds': [53 * MPH, 53 * MPH, 20 * MPH], 'center_run_demands': [.06, .30, .02],
               'center_wander_speeds': [53 * MPH], 'center_wander_demands': [.06]}
  assert worker.wander_measure({'observed_profile_reports': [proof]}, {}, zone, name=name) == (1, 1)
  group = {'selected_original_windows': [{'identity': i, 'demand': {'goal_rms': .06, 'speed_low': v, 'speed_high': v}}
                                         for i, v in enumerate([17., 12.])]}
  cohort = {'cohort': '1:both:center', 'training': {'windows': [0]}, 'heldout': {'windows': [1]}}
  assert not worker.center_windows_match(name, group, cohort)


def test_pending_pre_update_totals_are_preserved_without_inventing_speeds():
  tag = {'parameter': 'center_taper_max', 'motion': True, 'zone': [0, 25], 'before': [6, 72]}
  older = {'wander_after': [4, 60]}
  # A calibration transition must not drop or count the previous evidence again.
  pending = worker.wander_record(tag, worker.wander_progress(older))
  assert pending['wander_after'] == [4, 60] and pending['wander_by_speed'] == {'original_zone': [4, 60]}
  def drive_report(value, events):
    return {'observed_profile_reports': [{'source_baseline': value, 'center_run_speeds': [18.] * 72,
                                          'center_motion_checked_speeds': [18.] * 72, 'center_motion_speeds': [18.] * events,
                                          'center_wander_speeds': [18.] * events}]}

  trial = {'wander_trial': tag, 'previous': {}, 'assessment': drive_report({}, 6)}
  values = {'center_taper_max': .005}
  result, _, progress = worker.wander_outcome(trial, {'outcome': 'accepted_after_drive'}, [], pending, drive_report(values, 0), values, 1)
  assert result['outcome'] == 'pending'  # Four previous events still leave the drop inconclusive.
  assert worker.wander_record(tag, progress)['wander_after'] == [4, 132]
  assert review.combined(progress['motion']) == (0, 72)
  with pytest.raises(ValueError):
    worker.wander_progress({'wander_after': [0, -1]})


def test_quiet_fallback_model_cannot_confirm_a_jetlink_wander_trial():
  def drive(values, events, model):
    proof = {'source_baseline': values, 'center_run_speeds': [18.] * 72, 'center_run_models': [model] * 72,
             'center_wander_speeds': [18.] * events, 'center_wander_models': [model] * events}
    return {'observed_profile_reports': [proof]}

  trial = {'wander_trial': {'parameter': 'center_taper_max'}, 'previous': {}, 'assessment': drive({}, 12, 'big')}
  values = {'center_taper_max': -.005}
  outcome = {'outcome': 'accepted_after_drive'}
  first, attempts, progress = worker.wander_outcome(trial, outcome, [], {}, drive(values, 0, 'small'), values, 0)
  assert first['outcome'] == 'pending'
  assert review.combined(progress['total:big']) == (0, 0)
  prior = worker.wander_record(trial['wander_trial'], progress)
  kept, _, _ = worker.wander_outcome(trial, outcome, [], prior, drive(values, 0, 'big'), values, attempts)
  assert kept['outcome'] == 'accepted_after_drive'
  rejected, _, _ = worker.wander_outcome(trial, outcome, [], prior, drive(values, 15, 'big'), values, attempts)
  assert rejected['outcome'] == 'rolled_back'


@pytest.mark.parametrize('phase', ['turn_in', 'steady', 'unwind'])
def test_turn_regression_can_only_veto_a_straight_trial(phase):
  from dataclasses import asdict
  from openpilot.starpilot.flm.offroad_tracking import TrackingEstimate

  name = '1:left:' + phase
  def group(values, route, worse):
    roles = {}
    for role in ('training', 'heldout'):
      peak = .5 if role in worse else .1
      roles[role] = asdict(TrackingEstimate('context', 'lateral_acceleration', name, 1., 0, 0., (1., 1.), (0, 0), (0., 0.),
                                           .7, .01, (route + role,), route, .1, 0., peak))
    return {'original_metadata': {'route_scope': 'car', 'domain': 'lateral_acceleration', 'route_values': tuple(values.items()),
                                  'route_revision': fx.REVISION}, 'cohorts': [dict(cohort=name, **roles)]}

  before = dict.fromkeys(ROUTE_NAMES, 0.)
  after = dict(before, center_taper_max=.005)
  trial = {'previous': before, 'values': after, 'assessment': {'groups': [group(before, 'a', [])]}}
  check = worker._wander_curve_regression
  worse = group(after, 'b', ['training', 'heldout'])
  assert check(trial, [worse], 'car') == name
  assert check(trial, [worse], 'different') is None
  assert check(trial, [group(after, 'b', ['training'])], 'car') is None
  assert check(trial, [group(after, 'a', ['training', 'heldout'])], 'car') is None


@pytest.mark.parametrize("legacy", [True, False])
def test_live_sonata_source_rebuild_checks_complete_scope(legacy):
  from dataclasses import replace

  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.offroad_store import RouteScope
  from openpilot.starpilot.flm.offroad_surface import REVISION
  from openpilot.starpilot.flm.runtime_adapter_registry import ControllerDescriptor, baseline_revision, car_params_digest

  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  numeric = (1., 2.45, .01, .08, 0., -1., 1., 1., .15)
  descriptor = ControllerDescriptor('torque', 'sonata', 'policy', 'new', 'stage', car_params_digest(cp), 'conversion', True)
  scope = RouteScope(descriptor.cp_sha256, 'new', baseline_revision(descriptor, numeric), 'b' * 64, 'generation', 'sonata', 'torque')

  def recording(selector, numbers=numeric):
    digest = descriptor.cp_sha256
    if selector is not None:
      digest = car_params_digest(SimpleNamespace(to_dict=lambda: dict(cp.to_dict(), hyundaiCameraRadarTracks=selector)))
    old = replace(descriptor, cp_sha256=digest, controller_revision='previous')
    return replace(scope, cp_sha256=digest, controller_revision='previous', baseline_revision=baseline_revision(old, numbers))

  old_scope = recording(0 if legacy else None)
  metadata = {'controller_mode': 'sonata', 'controller_revision': 'previous', 'baseline_values': worker.sonata_fixed_baseline(numeric),
              'cp_sha256': scope.cp_sha256, 'route_scope': old_scope.key(), 'route_revision': REVISION,
              'baseline_revision': old_scope.baseline_revision, 'domain': 'lateral_acceleration', 'sonata_live_torque': True}
  with (patch.object(worker, '_current_configuration', return_value=(scope, descriptor, numeric)),
        patch('openpilot.starpilot.flm.manual_coordinates.selected_manual', return_value=None)):
    result = worker.recorded_source_contract(cp, metadata, scope, None)
    assert result['kind'] == 'original_inputs_require_current_controller_native_requalification_v1'
    assert result['original_scope'] == old_scope.document() and result['current_scope'] == scope.document()
    assert not result['stored_tune_migrated']
    for altered in (recording(1), recording(2), recording(0 if legacy else None, (1., 2.65, *numeric[2:])),
                    replace(old_scope, reset_generation='reset'), replace(old_scope, persistent_source_epoch='c'*64)):
      wrong = dict(metadata, baseline_revision=altered.baseline_revision, route_scope=altered.key())
      assert worker.recorded_source_contract(cp, wrong, scope, None) is None
    for changes in ({'cp_sha256': '0'*64}, {'sonata_live_torque': False}, {'baseline_values': (1., 0., 1., .2)},
                    {'domain': 'steering_angle'}, {'controller_mode': 'starpilot'}, {'route_revision': 'other'}):
      assert worker.recorded_source_contract(cp, dict(metadata, **changes), scope, None) is None


def test_40_mph_needs_repeat_evidence_in_the_same_speed_band():
  # All three are in the same broad 10-20 m/s cohort and affect the same taper.
  history, rows, decisions = drive([dict(SOFTEN, speed=32 * MPH), SOFTEN, dict(SOFTEN, speed=42 * MPH)])
  assert history[1][0] == 'collecting'
  assert history[2][0] == 'ready_for_next_drive'
  assert decisions[-1]['pooled_agreement']['drives'] == 2
  assert rows[fx.OWNER.key()]['values']['center_taper_max'] > 0


def test_40_mph_training_and_validation_both_have_to_exercise_that_band():
  name = 'center_taper_max'
  zone = worker.wander_speeds(name)
  report = {'observed_profile_reports': [{'source_baseline': {}, 'center_run_speeds': [32 * MPH, 40 * MPH],
                                         'center_motion_checked_speeds': [40 * MPH], 'center_motion_speeds': [40 * MPH]}]}
  band = review.event_band(report, {}, name, zone, motion=True)
  assert review.band_zone(zone, band) == (35 * MPH, 45 * MPH)
  group = {'selected_original_windows': [{'identity': i, 'demand': {'goal_rms': .06, 'speed_low': mph * MPH, 'speed_high': mph * MPH}}
                                         for i, mph in enumerate([32, 39, 41])]}
  cohort = {'cohort': '1:both:center', 'training': {'windows': [1]}, 'heldout': {'windows': [0]}}
  assert worker.center_windows_match(name, group, cohort)
  assert not worker.center_windows_match(name, group, cohort, band=band)
  cohort['heldout']['windows'] = [2]
  assert worker.center_windows_match(name, group, cohort, band=band)
  cohort['training']['windows'] = [0]
  assert not worker.center_windows_match(name, group, cohort, band=band)
