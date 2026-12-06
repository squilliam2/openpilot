"""Sonata Hybrid: below Turn Signal Guidance's 20 mph a nudge with a straight wheel changes lanes; a signal alone stays a turn."""
import pytest

from opendbc.car.structs import CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.tests.test_desire_helper_preferences import car
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy

S = log.LaneChangeState
D = log.Desire


def helper(nudge=True, **policy):
  return DesireHelper(LaneChangePolicy(**policy), nudge_below_guidance=nudge)


def run(h, states, **kwargs):
  out = []
  for cs in states:
    h.update(cs, True, 1.0, **kwargs)
    out.append((h.lane_change_state, h.desire))
  return out


@pytest.mark.parametrize('mph', [6, 12, 19])
@pytest.mark.parametrize('left', [True, False])
def test_nudge_with_straight_wheel_changes_lanes_below_20_mph(mph, left):
  v = mph * CV.MPH_TO_MS
  sig = {'leftBlinker': left, 'rightBlinker': not left, 'vEgo': v}
  h = helper()
  seq = run(h, [car(**sig)] * 10)
  assert all(s == (S.off, D.none) for s in seq), 'a signal alone is a turn: no lane-change prompt or desire'
  assert not h.waiting_for_lane(car(**sig)), 'Automatic Turn Initiation keeps the signal below 20 mph'
  nudge = car(**sig, steeringPressed=True, steeringTorque=150.0 if left else -150.0, steeringAngleDeg=4.0 if left else -4.0)
  run(h, [nudge])
  assert h.lane_change_state == S.laneChangeStarting
  assert h.desire == (D.laneChangeLeft if left else D.laneChangeRight)


def test_below_owner_minimum_speed_nothing_happens():
  h = helper(minimum_speed_mps=10 * CV.MPH_TO_MS)
  nudge = car(leftBlinker=True, vEgo=8 * CV.MPH_TO_MS, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=2.0)
  assert run(h, [nudge] * 5)[-1] == (S.off, D.none)


@pytest.mark.parametrize('blocked', ['turning', 'away', 'blindspot', 'no_press'])
def test_turns_and_unsafe_nudges_do_not_start_a_lane_change(blocked):
  kw = {'leftBlinker': True, 'vEgo': 12 * CV.MPH_TO_MS, 'steeringPressed': True, 'steeringTorque': 150.0, 'steeringAngleDeg': 3.0}
  if blocked == 'turning':
    kw['steeringAngleDeg'] = 35.0      # helping the car through an intersection turn
  elif blocked == 'away':
    kw['steeringTorque'] = -150.0
  elif blocked == 'blindspot':
    kw['leftBlindspot'] = True
  else:
    kw['steeringPressed'] = False
  assert run(helper(), [car(**kw)] * 10)[-1] == (S.off, D.none)


def test_one_lane_change_per_signal_below_20_mph():
  h = helper(one_per_signal=True)
  sig = {'leftBlinker': True, 'vEgo': 12 * CV.MPH_TO_MS}
  nudge = car(**sig, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=2.0)
  run(h, [nudge])
  assert h.lane_change_state == S.laneChangeStarting
  for _ in range(12):
    h.update(car(**sig), True, 0.0)   # lane change completes
  run(h, [nudge] * 5)
  assert h.lane_change_state == S.off, 'a second nudge on the same signal does nothing'
  run(h, [car(vEgo=12 * CV.MPH_TO_MS)])
  run(h, [nudge])
  assert h.lane_change_state == S.laneChangeStarting, 'a new signal allows another lane change'


def test_at_and_above_20_mph_and_on_other_cars_behaviour_is_unchanged():
  sig = {'leftBlinker': True, 'vEgo': 25 * CV.MPH_TO_MS}
  for h in (helper(), helper(nudge=False)):
    assert run(h, [car(**sig)])[-1] == (S.preLaneChange, D.none)
  other = helper(nudge=False)
  nudge = car(leftBlinker=True, vEgo=12 * CV.MPH_TO_MS, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=2.0)
  assert run(other, [nudge] * 5)[-1] == (S.off, D.none), 'other cars keep the 20 mph floor'
  assert other.lane_change_speed() == helper().signal_lane_change_speed() == 20 * CV.MPH_TO_MS


def test_guidance_off_keeps_ordinary_signal_lane_changes_down_to_the_slider():
  h = helper(turn_signal_guidance=False)
  assert run(h, [car(leftBlinker=True, vEgo=12 * CV.MPH_TO_MS)])[-1] == (S.preLaneChange, D.none)


@pytest.mark.parametrize('mph', [5, 6, 12, 19])
@pytest.mark.parametrize('left', [True, False])
def test_automatic_turns_off_shows_the_lane_change_prompt_below_20_mph(mph, left):
  sig = {'leftBlinker': left, 'rightBlinker': not left, 'vEgo': mph * CV.MPH_TO_MS}
  h = helper()
  seq = run(h, [car(**sig)] * 10, automatic_turns=False)
  assert all(s == (S.preLaneChange, D.none) for s in seq), 'the signal shows "Steer ... to Start Lane Change", as above 20 mph'
  assert h.lane_change_direction == (log.LaneChangeDirection.left if left else log.LaneChangeDirection.right)
  nudge = car(**sig, steeringPressed=True, steeringTorque=150.0 if left else -150.0, steeringAngleDeg=4.0 if left else -4.0)
  run(h, [nudge], automatic_turns=False)
  assert h.lane_change_state == S.laneChangeStarting
  assert h.desire == (D.laneChangeLeft if left else D.laneChangeRight)


@pytest.mark.parametrize('left', [True, False])
@pytest.mark.parametrize('minimum_mph', [5, 14])
def test_held_signal_needs_a_new_signal_at_the_configured_speed(left, minimum_mph):
  below, threshold = (minimum_mph - 0.1) * CV.MPH_TO_MS, minimum_mph * CV.MPH_TO_MS
  signal = {'leftBlinker': left, 'rightBlinker': not left}
  torque = {'steeringPressed': True, 'steeringTorque': 150.0 if left else -150.0}
  h = helper(minimum_speed_mps=threshold)
  assert run(h, [car(**signal, **torque, vEgo=below)] * 2, automatic_turns=False)[-1] == (S.off, D.none)
  held = [car(**signal, vEgo=threshold), car(**signal, **torque, vEgo=threshold)]
  assert run(h, held, automatic_turns=False) == [(S.off, D.none)] * 2
  run(h, [car(vEgo=threshold)], automatic_turns=False)
  assert run(h, [car(**signal, vEgo=threshold)], automatic_turns=False)[-1] == (S.preLaneChange, D.none)
  desire = D.laneChangeLeft if left else D.laneChangeRight
  assert run(h, [car(**signal, **torque, vEgo=threshold)], automatic_turns=False)[-1] == (S.laneChangeStarting, desire)
  assert run(h, [car(**signal, vEgo=below)], automatic_turns=False)[-1] == (S.off, D.none)
  assert run(h, [car(**signal, **torque, vEgo=threshold)] * 2, automatic_turns=False)[-1] == (S.off, D.none)


@pytest.mark.parametrize('left', [True, False])
def test_turn_signaled_at_a_stop_does_not_arm_when_lateral_control_returns(left):
  signal = {'leftBlinker': left, 'rightBlinker': not left}
  h = helper()
  observed = []
  for tick in range(60):
    v = tick * 0.25 * CV.MPH_TO_MS
    state = car(**signal, vEgo=v, steeringPressed=tick >= 25, steeringAngleDeg=3.0,
                steeringTorque=150.0 if left else -150.0)
    h.update(state, v > 0.3, 1.0, automatic_turns=False)
    observed.append((h.lane_change_state, h.desire))
  assert all(desire == D.none for _, desire in observed)
  assert all(state == S.off for state, _ in observed)


def test_serialized_speed_prompts_at_five_mph():
  state = CarState.new_message(canValid=True, vEgo=5 * CV.MPH_TO_MS)
  assert state.vEgo < 5 * CV.MPH_TO_MS  # The wire rounds this value down.
  h = helper()
  assert run(h, [state.as_reader()], automatic_turns=False)[-1] == (S.off, D.none)
  state.leftBlinker = True
  assert run(h, [state.as_reader()], automatic_turns=False)[-1] == (S.preLaneChange, D.none)


@pytest.mark.parametrize('cancel', [
  {'rightBlindspot': True},
  {'steeringPressed': True, 'steeringTorque': 150.0},
  {'rightBlinker': False, 'leftBlinker': True},
  {'leftBlinker': True},
  {'canValid': False},
])
@pytest.mark.parametrize('mph', [12, 45])
def test_sonata_drops_the_lane_change_desire_when_conditions_change(cancel, mph):
  signal = {'rightBlinker': True, 'vEgo': mph * CV.MPH_TO_MS}
  h = helper()
  run(h, [car(**signal)], automatic_turns=False)
  run(h, [car(**signal, steeringPressed=True, steeringTorque=-150.0)], automatic_turns=False)
  assert h.desire == D.laneChangeRight
  assert run(h, [car(**(signal | cancel))], automatic_turns=False)[-1] == (S.off, D.none)
  assert run(h, [car(**signal, steeringPressed=True, steeringTorque=-150.0)] * 2, automatic_turns=False)[-1] == (S.off, D.none)


@pytest.mark.parametrize('blocked', ['turning', 'away', 'blindspot', 'below_minimum'])
def test_automatic_turns_off_prompt_never_starts_an_unsafe_lane_change(blocked):
  kw = {'leftBlinker': True, 'vEgo': 12 * CV.MPH_TO_MS, 'steeringPressed': True, 'steeringTorque': 150.0, 'steeringAngleDeg': 3.0}
  policy = {}
  if blocked == 'turning':
    kw['steeringAngleDeg'] = 35.0      # helping the car through a signalled intersection turn
  elif blocked == 'away':
    kw['steeringTorque'] = -150.0
  elif blocked == 'blindspot':
    kw['leftBlindspot'] = True
  else:
    policy['minimum_speed_mps'] = 15 * CV.MPH_TO_MS
  h = helper(**policy)
  run(h, [car(leftBlinker=True, vEgo=kw['vEgo'])], automatic_turns=False)
  end = run(h, [car(**kw)] * 10, automatic_turns=False)[-1]
  assert end[1] == D.none and h.lane_change_state != S.laneChangeStarting
  if blocked == 'below_minimum':
    assert end == (S.off, D.none), 'no prompt below the owner minimum speed'


def test_automatic_turns_off_other_cars_keep_the_20_mph_floor():
  h = helper(nudge=False)
  assert run(h, [car(leftBlinker=True, vEgo=12 * CV.MPH_TO_MS)] * 5, automatic_turns=False)[-1] == (S.off, D.none)


def test_above_20_mph_a_turned_wheel_still_starts_a_nudged_lane_change():
  sig = {'leftBlinker': True, 'vEgo': 40 * CV.MPH_TO_MS}
  h = helper()
  run(h, [car(**sig)])
  run(h, [car(**sig, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=15.0)])
  assert h.lane_change_state == S.laneChangeStarting, 'highway behaviour is StarPilot\'s (no wheel-angle condition)'


@pytest.mark.parametrize('automatic_turns', [True, False])
def test_a_lane_change_started_below_20_mph_ends_when_the_signal_switches_off(automatic_turns):
  # Automatic Turn Initiation off: the driver starting an intersection turn pushes the wheel while it is still
  # nearly straight, which reads as a nudge. When the turn is done the stalk cancels the signal; the lane-change
  # desire must end there and not carry on into the road after the turn.
  sig = {'leftBlinker': True, 'vEgo': 12 * CV.MPH_TO_MS}
  h = helper()
  run(h, [car(**sig)], automatic_turns=automatic_turns)
  run(h, [car(**sig, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=3.0)], automatic_turns=automatic_turns)
  assert h.lane_change_state == S.laneChangeStarting
  run(h, [car(**sig, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=a) for a in (40, 120, 200, 90)],
      automatic_turns=automatic_turns)
  assert run(h, [car(vEgo=12 * CV.MPH_TO_MS)], automatic_turns=automatic_turns)[-1] == (S.off, D.none)


def test_a_lane_change_keeps_going_while_the_signal_stays_on_below_20_mph():
  sig = {'leftBlinker': True, 'vEgo': 12 * CV.MPH_TO_MS}
  h = helper()
  run(h, [car(**sig)], automatic_turns=False)
  run(h, [car(**sig, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=3.0)], automatic_turns=False)
  assert all(s == (S.laneChangeStarting, D.laneChangeLeft) for s in run(h, [car(**sig)] * 20, automatic_turns=False))


def test_above_20_mph_a_cancelled_signal_keeps_stock_lane_change_behaviour():
  sig = {'leftBlinker': True, 'vEgo': 40 * CV.MPH_TO_MS}
  for h in (helper(), helper(nudge=False)):
    run(h, [car(**sig)])
    run(h, [car(**sig, steeringPressed=True, steeringTorque=150.0, steeringAngleDeg=3.0)])
    assert run(h, [car(vEgo=40 * CV.MPH_TO_MS)])[-1] == (S.laneChangeStarting, D.laneChangeLeft)
