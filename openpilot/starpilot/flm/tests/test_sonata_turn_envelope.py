"""Sonata turn points count only at the speeds where they act (the 25% per-frame limit itself is unchanged)."""
import pytest

from openpilot.starpilot.flm.combined_limit import limit_issue, refusal_message, within_combined_limit
from openpilot.starpilot.flm.offroad_surface import HIGHWAY_MIDPOINT, HIGHWAY_WIDTH, SONATA_TURN_CURVES, RouteSurfaceEffects
from openpilot.starpilot.flm.tests.test_combined_limit import OWNER_TUNE, PHASE_ERROR, SONATA_FINDINGS, ZERO
from openpilot.starpilot.flm.torque_stages import StageFrame
from openpilot.starpilot.lateral.sonata_shaping import get_center_taper_scale

# The owner's exported tune with both accepted Dec 9 findings and a small learned highway centering midpoint (+1.6 mph).
CALIBRATED = OWNER_TUNE | SONATA_FINDINGS | {HIGHWAY_MIDPOINT: .05}


@pytest.mark.parametrize('name', SONATA_TURN_CURVES['entry', 'right'])
def test_a_full_turn_entry_step_fits_where_highway_centering_does_not_act(name):
  # The all-speed check multiplied every point by the highway centering peak near 52 mph and the crawl boost
  # below 12 mph, leaving 1.6% for every right turn-entry point. Each fits a full 4% step per speed band.
  assert limit_issue(CALIBRATED, controller_mode='sonata') is None
  assert within_combined_limit(CALIBRATED, name, .04, controller_mode='sonata') == .04


def test_admitted_turn_points_keep_every_frame_inside_25_percent():
  names = SONATA_TURN_CURVES['entry', 'right']
  values = CALIBRATED | dict.fromkeys(names, .04)
  assert limit_issue(values, controller_mode='sonata') is None
  source = RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode='sonata')
  midpoint = values[HIGHWAY_MIDPOINT] * 32 * .44704
  width = values[HIGHWAY_WIDTH] * 12 * .44704
  tick = 0
  for speed in [i * .25 for i in range(181)]:
    for accel in (.02, .1, .2, .4, 1., 3.):
      ratio = get_center_taper_scale(accel, speed, midpoint, width) / get_center_taper_scale(accel, speed)
      for jerk in (.5, 30., -.5, -30.):
        tick += 1
        source.begin_frame(tick)
        ff, _ = source.selected_stage(StageFrame(speed, -accel, -jerk, 1., .2, True, False, False), original_anchor=source.original_effect_anchor)
        assert .75 <= ff * ratio * ratio <= 1.25


@pytest.mark.parametrize(('side', 'demand'), [('left', 1.), ('right', -1.)])
def test_crawl_boost_only_consumes_room_during_entry(side, demand):
  entry = SONATA_TURN_CURVES['entry', side][1]
  release = SONATA_TURN_CURVES['exit', side][1]
  values = ZERO | {'ff_gain_' + side: .14, 'crawl_turn_in_ff_boost_' + side: .08, release: -.06}
  assert limit_issue(values, controller_mode='sonata') is None
  assert limit_issue(values | {entry: .06}, controller_mode='sonata') == PHASE_ERROR
  source = RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode='sonata')
  for tick, jerk in enumerate((demand, -demand), 1):
    source.begin_frame(tick)
    frame = StageFrame(5 * .44704, demand, jerk, 1., .2, True, False, False)
    ff, _ = source.selected_stage(frame, original_anchor=source.original_effect_anchor)
    if tick == 2:
      assert ff == pytest.approx(1.20, abs=1e-6)
    else:
      assert 1.20 < ff <= 1.25


def test_a_point_is_still_limited_where_the_other_terms_act():
  # Crawl boost acts below about 12 mph: the 1 mph point has no room, the 90 mph point keeps its own.
  values = ZERO | {'ff_gain_right': .12, 'turn_in_boost_right': .05, 'crawl_turn_in_ff_boost_right': .06}
  slow, fast = SONATA_TURN_CURVES['entry', 'right'][0], SONATA_TURN_CURVES['entry', 'right'][-1]
  assert limit_issue(values, controller_mode='sonata') is None
  assert limit_issue(values | {slow: .06}, controller_mode='sonata') == PHASE_ERROR
  assert 'right-side curve entry' in refusal_message(PHASE_ERROR, slow)
  assert limit_issue(values | {fast: .06}, controller_mode='sonata') is None
