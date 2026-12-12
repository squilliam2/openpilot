"""Findings stay inside StarPilot's combined 25% route envelope, so an offered finding can be accepted (besttest)."""
from dataclasses import replace
from itertools import product
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm.combined_limit import STEP, limit_issue, refusal_message, within_combined_limit
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, RouteSurfaceEffects
from openpilot.starpilot.flm.offroad_worker import recent_findings
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy_tests
from openpilot.starpilot.flm.torque_stages import StageFrame

ZERO = dict.fromkeys(ROUTE_NAMES, 0.0)
FF_ERROR = 'Composed route FF envelope exceeds 25%'
REVERSE_ERROR = 'Sonata route FF would reverse steering direction'
SONATA_TUNE = ZERO | {
  'ff_gain_left': .02, 'turn_in_boost_left': .063, 'unwind_taper_left': .0375,
  'curvy_unwind_floor_relief_left': .04649, 'curvy_unwind_extra_reduction_left': .05249,
  'crawl_turn_in_ff_boost_left': .024,
}
SONATA_FINDINGS = {'turn_in_boost_left': .087, 'unwind_taper_left': .0475}


def test_the_reported_refusal_is_starpilots_combined_ff_check():
  # The owner's Dec 8 case: Left turn-in boost 6.3% -> 8.7% refused with this message when the left side was nearly full.
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063}
  assert limit_issue(current) is None
  assert limit_issue(current | {'turn_in_boost_left': .087}) == FF_ERROR


def test_a_finding_that_fits_is_unchanged():
  current = ZERO | {'turn_in_boost_left': .063}
  assert within_combined_limit(current, 'turn_in_boost_left', .087) == .087
  assert within_combined_limit(current, 'turn_in_boost_left', .05) == .05


def test_a_finding_past_the_limit_is_held_to_the_largest_step_that_fits():
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063}
  offered = within_combined_limit(current, 'turn_in_boost_left', .087)
  assert offered is not None and .063 < offered < .087
  assert limit_issue(current | {'turn_in_boost_left': offered}) is None
  assert limit_issue(current | {'turn_in_boost_left': round(offered + STEP, 12)}) == FF_ERROR
  assert offered == pytest.approx(.08, abs=STEP + 1e-12)  # .17 + .08 is the 25% total


def test_no_room_holds_the_finding_back():
  current = ZERO | {'ff_gain_left': .185, 'turn_in_boost_left': .0645}
  assert limit_issue(current) is None
  assert within_combined_limit(current, 'turn_in_boost_left', .087) is None


def test_the_other_side_and_lowering_a_setting_are_not_affected():
  current = ZERO | {'ff_gain_left': .185, 'turn_in_boost_left': .0645}
  assert within_combined_limit(current, 'turn_in_boost_right', .04) == .04
  assert within_combined_limit(current, 'ff_gain_left', .15) == .15


def test_the_threshold_curve_check_is_applied_too():
  current = ZERO | {'unwind_threshold_increase_left': .1, 'friction_threshold_low': .1}
  assert limit_issue(current) is None
  assert limit_issue(current | {'friction_threshold_low': .14}).startswith('Composed route threshold profile')
  offered = within_combined_limit(current, 'friction_threshold_low', .14)
  assert offered is not None and .1 < offered < .14 and limit_issue(current | {'friction_threshold_low': offered}) is None


def test_an_already_refused_profile_only_offers_a_target_that_validates():
  current = ZERO | {'ff_gain_left': .2, 'turn_in_boost_left': .1}
  assert limit_issue(current) == FF_ERROR
  assert within_combined_limit(current, 'turn_in_boost_left', .11) is None
  assert within_combined_limit(current, 'turn_in_boost_left', .05) == .05


def test_refusal_messages_say_what_to_do():
  message = refusal_message(FF_ERROR, 'turn_in_boost_left')
  assert 'left-side' in message and '25%' in message and 'nothing was changed' in message
  assert 'right-side' in refusal_message(FF_ERROR, 'ff_gain_right')
  assert 'left or right-side' in refusal_message(FF_ERROR, 'center_taper_max')
  assert 'threshold' in refusal_message('Composed route threshold profile exceeds original 25% envelope', 'friction_threshold_low')
  assert refusal_message('Exactly thirty ordered manual coordinates required', 'ff_gain_left') is None


@pytest.fixture
def review():
  fixture = policy_tests.TestLatestUsefulDriveReport()
  fixture.setUp()
  yield fixture
  fixture.doCleanups()


def drive(review, number, current, targets, *, profile=None):
  value = review.result(number, windows=6, findings=0, drives=1, profile=profile)
  value['review_values'] = dict(current)
  value['recommendations'] = [{'parameter': name, 'baseline': current[name], 'target': target, 'whole_windows': 6,
                               'reason': 'partial_drive_provisional_only'} for name, target in targets.items()]
  return value


def test_overall_review_offers_only_findings_that_fit(review):
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063}
  drives = [drive(review, 6, current, {'turn_in_boost_left': .087, 'turn_in_boost_right': .02}),
            drive(review, 5, current, {'turn_in_boost_left': .087, 'turn_in_boost_right': .02})]
  result = recent_findings(review.cache, drives, drives[0])
  rows = {row['parameter']: row for row in result['recommendations']}
  left = rows['turn_in_boost_left']['target']
  assert .063 < left < .087 and limit_issue(current | {'turn_in_boost_left': left}) is None
  assert rows['turn_in_boost_right']['target'] == pytest.approx(.02)
  assert result['combined_limit_held'] == [['turn_in_boost_left', .063, .087, left, drives[0]['completed_route'], 6]]
  assert {name: state for name, _, _, state in result['overall_review']['coordinates']}['turn_in_boost_left'] == 'agreed'


def test_overall_review_holds_back_a_finding_with_no_room(review):
  current = ZERO | {'ff_gain_left': .185, 'turn_in_boost_left': .0645}
  drives = [drive(review, 6, current, {'turn_in_boost_left': .087}), drive(review, 5, current, {'turn_in_boost_left': .087})]
  result = recent_findings(review.cache, drives, drives[0])
  assert all(row['parameter'] != 'turn_in_boost_left' for row in result['recommendations'])
  assert result['combined_limit_held'] == [['turn_in_boost_left', .0645, .087, None, drives[0]['completed_route'], 6]]
  assert ['turn_in_boost_left', 2, 0, 'combined_limit'] in result['overall_review']['coordinates']


def test_every_offered_finding_passes_the_combined_check(review):
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063, 'unwind_threshold_increase_right': .1, 'friction_threshold_low': .1}
  targets = {'turn_in_boost_left': .1, 'friction_threshold_low': .14, 'ff_gain_right': .03, 'crawl_turn_in_ff_boost_left': .02}
  drives = [drive(review, 6, current, targets), drive(review, 5, current, targets)]
  result = recent_findings(review.cache, drives, drives[0])
  assert result['recommendations']
  for row in result['recommendations']:
    assert limit_issue(current | {row['parameter']: row['target']}) is None, row


def test_sonata_findings_above_the_sum_limit_stay_inside_the_frame_limit():
  values = SONATA_TUNE | SONATA_FINDINGS
  assert limit_issue(values) == FF_ERROR
  source = RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode='sonata')
  frames = product((0, .45, 3, 7, 15, 29, 40.3, 50, 90), (-3, -.4, 0, .05, .4, 1.2, 3), (-4, -.3, 0, .3, 4))
  for tick, (speed, setpoint, jerk) in enumerate(frames, 1):
    source.begin_frame(tick)
    frame = StageFrame(speed, setpoint, jerk, .4, .2, True, False, False)
    ff, threshold = source.selected_stage(frame, original_anchor=source.original_effect_anchor)
    assert .3 <= ff <= .5
    assert threshold == .2
  source.begin_frame(tick + 1)
  frame = StageFrame(7, 1.2, 4, .4, .2, True, False, True)
  assert source.selected_stage(frame, original_anchor=source.original_effect_anchor) == (.4, .2)


PAST_THE_OLD_PHASE_BOUND = [
  {'ff_gain_left': .17, 'turn_in_boost_left': .087, 'crawl_turn_in_ff_boost_left': .05},
  {'ff_gain_right': -.10, 'unwind_taper_right': .16, 'curvy_unwind_extra_reduction_right': .12},
  {'ff_gain_left': -.21, 'turn_in_boost_left': .25, 'curvy_turn_in_trim_left': .04},
]


@pytest.mark.parametrize('values', PAST_THE_OLD_PHASE_BOUND)
def test_sonata_has_no_composed_ff_cap_but_other_controllers_keep_it(values):
  assert limit_issue(ZERO | values, controller_mode='sonata') is None
  assert limit_issue(ZERO | values) == FF_ERROR


def sweep(source, base=1.0):
  frames = product([x * .5 for x in range(0, 91)], (-4, -1, -.2, .2, 1, 4), (-10, -1, 0, 1, 10))
  for tick, (speed, setpoint, jerk) in enumerate(frames, 1):
    source.begin_frame(tick)
    yield source.selected_stage(StageFrame(speed, setpoint, jerk, base, .2, True, False, False), original_anchor=source.original_effect_anchor)


def test_sonata_delivers_feedforward_past_the_old_frame_limit_without_falling_back_to_stock():
  from openpilot.starpilot.flm.selected_effects import apply_selected_stage
  values = ZERO | PAST_THE_OLD_PHASE_BOUND[0]
  source = RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode='sonata')
  delivered = [ff for ff, _ in sweep(source)]
  assert max(delivered) > 1.25 and min(delivered) > 0
  # The production boundary passes it through instead of using stock FF for the frame.
  source = RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode='sonata')
  source.begin_frame(1)
  ff, _ = apply_selected_stage(SimpleNamespace(automatic_flm_effects=source), StageFrame(10, 1.5, 4, 1.0, .2, True, False, False))
  assert ff > 1.25


def test_every_sonata_coordinate_at_its_bound_keeps_the_steering_direction():
  from openpilot.starpilot.flm.offroad_surface import route_bounds
  for side in ('left', 'right'):
    names = ('ff_gain_', 'turn_in_boost_', 'unwind_taper_', 'curvy_turn_in_trim_', 'curvy_unwind_floor_relief_',
             'curvy_unwind_extra_reduction_', 'crawl_turn_in_ff_boost_')
    for pick in (0, 1):  # every push coordinate at its lower bound, then at its upper bound
      values = ZERO | {name + side: route_bounds(name + side)[pick] for name in names}
      values |= {name: route_bounds(name)[1 - pick] for name in ('center_taper_max', 'highway_center_taper_max')}
      assert limit_issue(values, controller_mode='sonata') is None
      for base in (1.0, -1.0):
        source = RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode='sonata')
        assert all(ff * base > 0 for ff, _ in sweep(source, base))


def test_a_sonata_profile_that_would_reverse_the_push_is_refused():
  from openpilot.starpilot.flm.offroad_surface import _sonata_ff_keeps_direction
  assert not _sonata_ff_keeps_direction(ZERO | {'ff_gain_left': -1.2}, 'left')
  assert _sonata_ff_keeps_direction(ZERO | {'ff_gain_left': -.25, 'turn_in_boost_left': -.25}, 'left')


def test_sonata_review_can_restore_findings_held_by_the_old_check(review):
  profile = replace(policy_tests.scope(), controller_mode='sonata')
  drives = [drive(review, number, SONATA_TUNE, SONATA_FINDINGS, profile=profile) for number in (6, 5)]
  for item in drives:
    item['drive_recommendations'] = item.pop('recommendations')
    item['recommendations'] = []
  result = recent_findings(review.cache, drives, drives[0])
  assert {row['parameter']: row['target'] for row in result['recommendations']} == SONATA_FINDINGS
  assert result['combined_limit_held'] == []


# The owner's exported tune (Dec 9, Sonata controller, 35 coordinates, full precision).
OWNER_TUNE = ZERO | {
  'ff_gain_left': 0.02, 'ff_gain_right': 0.035311414809, 'turn_in_boost_left': 0.063, 'turn_in_boost_right': 0.05725,
  'unwind_taper_left': 0.0375, 'unwind_taper_right': 0.0325, 'center_deadband_highway_deg': 0.024,
  'turn_in_threshold_reduction_left': 0.12, 'turn_in_threshold_reduction_right': 0.095506643188,
  'crawl_turn_in_ff_boost_left': 0.024, 'crawl_turn_in_ff_boost_right': 0.072, 'low_speed_angle_assist_max_torque': 0.048,
  'curvy_speed_min': -0.024, 'curvy_speed_max': 0.016744186047, 'curvy_turn_in_trim_speed_max': 0.02168292683,
  'curvy_unwind_floor_relief_left': 0.046488054582, 'curvy_unwind_floor_relief_right': 0.022891363638,
  'curvy_unwind_extra_reduction_left': 0.052488054582, 'curvy_unwind_extra_reduction_right': 0.015391363638,
  'friction_threshold_crawl': -0.0144, 'friction_threshold_low': -0.024, 'friction_threshold_mid': 0.009,
  'friction_threshold_fast': 0.0261, 'friction_threshold_highway': 0.0671,
}


def test_the_owners_exported_tune_takes_both_full_findings_on_sonata_inside_the_frame_limit():
  both = OWNER_TUNE | SONATA_FINDINGS
  assert limit_issue(OWNER_TUNE) is None and limit_issue(both) == FF_ERROR
  assert within_combined_limit(OWNER_TUNE, 'turn_in_boost_left', .087, controller_mode='sonata') == .087
  assert within_combined_limit(OWNER_TUNE | {'turn_in_boost_left': .087}, 'unwind_taper_left', .0475, controller_mode='sonata') == .0475
  source = RouteSurfaceEffects({'ff_gain_left': both['ff_gain_left']}, 'a' * 64, accumulated=both, controller_mode='sonata')
  speeds = [x * .5 for x in range(0, 91)]
  for tick, (speed, setpoint, jerk) in enumerate(product(speeds, (-4, -1, -.2, .2, 1, 4), (-10, -1, 0, 1, 10)), 1):
    source.begin_frame(tick)
    ff, _ = source.selected_stage(StageFrame(speed, setpoint, jerk, 1.0, .2, True, False, False), original_anchor=source.original_effect_anchor)
    assert .75 <= ff <= 1.25


def test_sonata_refusal_names_the_side_and_what_to_do():
  message = refusal_message(REVERSE_ERROR, 'unwind_taper_right')
  assert 'right-side steering push to nothing' in message
  assert 'nothing was changed' in message and 'Raise another right-side steering setting' in message


def old_check(monkeypatch):
  """Reviews as the device made them before the Sonata phase check: the sum check cut findings down."""
  import openpilot.starpilot.flm.combined_limit as module
  original = module.within_combined_limit
  monkeypatch.setattr(module, 'within_combined_limit', lambda current, name, target, **_: original(current, name, target))
  return lambda: monkeypatch.setattr(module, 'within_combined_limit', original)


@pytest.mark.parametrize('first_version', [False, True])
def test_sonata_review_restores_a_finding_the_old_check_cut_down_and_a_later_review_carried(review, monkeypatch, first_version):
  profile = replace(policy_tests.scope(), controller_mode='sonata')
  restore = old_check(monkeypatch)
  # Drive 5 found 6.3% -> 8.7%; the old check cut the pooled finding to what fit under the 25% sum.
  five = drive(review, 5, SONATA_TUNE, {'turn_in_boost_left': .087}, profile=profile)
  five = recent_findings(review.cache, [five], five)
  cut = five['recommendations'][0]['target']
  assert .063 < cut < .087 and five['drive_recommendations'][0]['target'] == .087
  if first_version:  # the first held format had no source drive or windows
    five['combined_limit_held'] = [row[:4] for row in five['combined_limit_held']]
  # Drive 6 had no finding of its own and carried drive 5's cut-down copy forward. The old code saw a copy that fit
  # and recorded nothing, so its stored review has no trace of the cut.
  six = drive(review, 6, SONATA_TUNE, {}, profile=profile)
  six = recent_findings(review.cache, [six, five], six)
  assert [(row['parameter'], row['target']) for row in six['recommendations']] == [('turn_in_boost_left', cut)]
  assert six['recommendation_sources'] == [['turn_in_boost_left', five['completed_route']]]
  six['combined_limit_held'] = []
  restore()
  seven = drive(review, 7, SONATA_TUNE, {}, profile=profile)
  result = recent_findings(review.cache, [seven, six, five], seven)
  assert [(row['parameter'], row['target']) for row in result['recommendations']] == [('turn_in_boost_left', .087)]
  assert result['recommendation_sources'] == [['turn_in_boost_left', five['completed_route']]]
  assert result['combined_limit_held'] == []


def test_a_restored_original_is_cut_again_when_the_current_check_still_has_no_room(review, monkeypatch):
  # The original is restored as the vote only; the current check still decides what is offered.
  restore = old_check(monkeypatch)
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063}
  five = drive(review, 5, current, {'turn_in_boost_left': .087})
  five = recent_findings(review.cache, [five], five)
  six = drive(review, 6, current, {})
  six = recent_findings(review.cache, [six, five], six)
  restore()
  seven = drive(review, 7, current, {})
  result = recent_findings(review.cache, [seven, six, five], seven)
  offered = result['recommendations'][0]['target']
  assert offered == five['recommendations'][0]['target'] and limit_issue(current | {'turn_in_boost_left': offered}) is None
  assert result['combined_limit_held'] == [['turn_in_boost_left', .063, .087, offered, five['completed_route'], 6]]


def test_a_finding_cut_for_one_drive_does_not_change_another_drives_vote(review, monkeypatch):
  profile = replace(policy_tests.scope(), controller_mode='sonata')
  restore = old_check(monkeypatch)
  five = drive(review, 5, SONATA_TUNE, {'turn_in_boost_left': .087}, profile=profile)
  five = recent_findings(review.cache, [five], five)
  cut = five['recommendations'][0]['target']
  restore()
  # Drive 6 found exactly the cut-down value on its own: its own vote is not rewritten.
  six = drive(review, 6, SONATA_TUNE, {'turn_in_boost_left': cut}, profile=profile)
  result = recent_findings(review.cache, [six, five], six)
  votes = sorted(entry for entry in [cut, .087])
  assert result['recommendations'][0]['target'] == pytest.approx(sum(votes) / 2)  # median of the two drives' own values


@pytest.mark.parametrize('mode', ['sonata', 'starpilot'])
def test_a_typed_manual_tune_in_the_older_format_has_no_cap_only_on_the_sonata(mode):
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.canonical_surface_adapter import NAMES as CANONICAL
  from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, ManualEffects, context
  from openpilot.starpilot.flm.selected_effects import apply_selected_stage
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  values = dict.fromkeys(CANONICAL, 0.0) | {'ff_gain_left': .25, 'turn_in_boost_left': .25, 'crawl_turn_in_ff_boost_left': .25}
  profile = ManualCoordinates(context(cp, mode), tuple(values.items())).validate()
  assert not profile.route_format
  effect = ManualEffects(profile)
  delivered = []
  for speed, setpoint, jerk in product((.5, 1, 2, 3, 10, 20, 30), (.2, 1, 3), (0, 1, 4, 10)):
    effect.begin_frame()
    delivered.append(apply_selected_stage(SimpleNamespace(manual_flm_effects=effect), StageFrame(speed, setpoint, jerk, 1.0, .2, True, False, False))[0])
  if mode == 'sonata':
    assert max(delivered) > 1.25
  else:  # other controllers still use stock FF on a frame past 25%
    assert max(delivered) <= 1.25
