from types import SimpleNamespace as NS

from openpilot.starpilot.navigation.signal_turn_side import CONFIRM_FRAMES, SideTurn, side_room


def model(left_line=-1.8, right_line=1.8, left_edge=-5.5, right_edge=5.5):
  lines = [NS(y=[left_line - 3.6]), NS(y=[left_line]), NS(y=[right_line]), NS(y=[right_line + 3.6])]
  return NS(laneLines=lines, roadEdges=[NS(y=[left_edge]), NS(y=[right_edge])])


def run(frame, frames=CONFIRM_FRAMES, v=11.0, a=-0.6, left=False, right=True, standstill=False):
  side = SideTurn()
  return [side.update(frame, v, a, left, right, standstill) for _ in range(frames)]


def test_room_is_measured_on_the_signaled_side():
  frame = model(right_line=2.3, right_edge=3.2, left_line=-1.5, left_edge=-6.0)
  assert side_room(frame, 1) == 3.2 - 2.3
  assert side_room(frame, -1) == 6.0 - 1.5


def test_slowing_toward_a_side_with_no_lane_is_a_turn_after_confirm():
  results = run(model(right_line=2.3, right_edge=3.2))
  assert not any(results[:-1]) and results[-1]


def test_lane_on_signaled_side_speed_coasting_or_two_blinkers_is_not_a_turn():
  assert not any(run(model(right_edge=5.6)))
  assert not any(run(model(right_line=2.3, right_edge=3.2), v=15.0))
  assert not any(run(model(right_line=2.3, right_edge=3.2), a=-0.1))
  assert not any(run(model(right_line=2.3, right_edge=3.2), left=True))
  assert not any(run(model(right_line=2.3, right_edge=3.2), standstill=True))
  assert not any(run(model(right_line=float('nan'))))


def test_no_turn_for_reversed_boundaries_or_merged_signal_histories():
  assert not any(run(model(right_line=2.3, right_edge=2.1)))
  assert not any(run(model(right_line=-.3, right_edge=.6)))
  side, tight = SideTurn(), model(left_edge=-2.1, right_edge=2.1)
  for i in range(CONFIRM_FRAMES - 1):
    assert not side.update(tight, 10., -.5, True, False, False)
  assert not side.update(tight, 10., -.5, False, True, False)


def test_recheck_pending_hint_against_new_car_state_and_camera_time():
  side, tight = SideTurn(), model(left_edge=-2.1, right_edge=2.1)
  cs = NS(vEgo=10., aEgo=-.5, leftBlinker=True, rightBlinker=False, standstill=False)
  for tick in range(1, CONFIRM_FRAMES + 1):
    stamp = tick * 50_000_000
    side.update(tight, 10., -.5, True, False, False, capture_ns=stamp)
  assert side.current(cs, stamp + 50_000_000)
  assert not side.current(cs, stamp + 150_000_001)
  for change in (dict(leftBlinker=False, rightBlinker=True), dict(rightBlinker=True), dict(standstill=True),
                 dict(aEgo=0.), dict(vEgo=15.)):
    assert not side.current(NS(**(vars(cs) | change)), stamp + 50_000_000)
  assert not side.update(tight, 10., -.5, True, False, False, capture_ns=stamp)
  assert not side.current(cs, stamp + 50_000_000)
  for tick in range(1, CONFIRM_FRAMES):
    assert not side.update(tight, 10., -.5, True, False, False, capture_ns=stamp + tick * 50_000_000)
  assert not side.update(tight, 10., -.5, True, False, False, capture_ns=stamp + 1_000_000_000)


def test_any_break_restarts_confirmation():
  side, tight = SideTurn(), model(right_line=2.3, right_edge=3.2)
  for _ in range(CONFIRM_FRAMES - 1):
    side.update(tight, 11.0, -0.6, False, True, False)
  assert not side.update(tight, 11.0, 0.0, False, True, False)
  assert not side.update(tight, 11.0, -0.6, False, True, False)


def test_pending_hint_rejects_future_clock_and_invalid_or_reversed_capture():
  side, tight = SideTurn(), model(left_edge=-2.1, right_edge=2.1)
  cs = NS(vEgo=10., aEgo=-.5, leftBlinker=False, rightBlinker=True, standstill=False)
  for tick in range(1, CONFIRM_FRAMES + 1):
    stamp = tick * 50_000_000
    side.update(tight, 10., -.5, False, True, False, capture_ns=stamp)
  assert side.current(cs, stamp)
  assert not side.current(cs, stamp - 1)
  assert side.current(cs, stamp + 150_000_000)
  assert not side.update(tight, 10., -.5, False, True, False, capture_ns=stamp - 1)
  assert not side.current(cs, stamp + 1)
  for tick in range(1, CONFIRM_FRAMES):
    assert not side.update(tight, 10., -.5, False, True, False, capture_ns=stamp + tick * 50_000_000)
  assert not side.update(tight, 10., -.5, False, True, False, capture_ns=0)
  assert not side.update(tight, 10., -.5, False, True, False, capture_ns=stamp + CONFIRM_FRAMES * 50_000_000)
