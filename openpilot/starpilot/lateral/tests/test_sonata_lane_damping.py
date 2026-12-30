"""Sonata lane damping: takes the slow swing out, never pulls to a place in the lane, and lets go whenever it cannot be sure."""
from contextlib import contextmanager
import json
import math
import os
from types import SimpleNamespace
from unittest import mock

import numpy as np
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_JERK
from openpilot.starpilot.lateral import sonata_lane_damping as damping
from openpilot.starpilot.lateral.controller_selection import DOCUMENT_KEY, ControllerMode, replace_mode
from openpilot.starpilot.lateral.sonata_lane_damping import SonataLaneDamping
from openpilot.starpilot.lateral.tests.test_lane_runtime import feed

X = [192.0 * (i / 32) ** 2 for i in range(33)]
T = [10.0 * (i / 32) ** 2 for i in range(33)]
START_NS = 1_000_000_000
LIMIT = damping.LANE_DAMPING_LIMIT + damping.PLAN_LEAD_LIMIT
DRIFT = 0.007  # rad: 0.21 m/s at 30 m/s, below the limit of the damping (it is reached at 0.29 m/s)


@pytest.fixture(autouse=True)
def gains(monkeypatch):
  """A shipped gain of 0 means off. What the damping does is then tested with the gain it was developed with."""
  monkeypatch.setattr(damping, 'LANE_DAMPING', damping.LANE_DAMPING or 0.3)
  monkeypatch.setattr(damping, 'PLAN_LEAD_S', damping.PLAN_LEAD_S or 0.1)


def picture(place=0.0, heading=0.0, bend=0.0, prob=0.95, widening=0.0, plan_rate=None, v_ego=30.0):
  """Model output of a car `place` m right of the lane middle, turned `heading` rad to the right, lane curvature `bend`."""
  x = np.array(X)
  middle = -place - heading * x + bend * x ** 2 / 2.0
  half = 1.8 + widening * x / 2.0
  lines = [SimpleNamespace(x=X, y=list(middle + side)) for side in (-3 * half, -half, half, 3 * half)]
  rate = [0.0] * 33 if plan_rate is None else plan_rate
  return SimpleNamespace(laneLines=lines, laneLineProbs=[0.5, prob, prob, 0.5], orientationRate=SimpleNamespace(t=T, z=rate), heading=heading,
                         orientation=SimpleNamespace(t=T, z=[-heading + bend * v_ego * t for t in T]))  # the plan goes along the lane


class Drive:
  def __init__(self, v_ego=30.0):
    self.damper = SonataLaneDamping()
    self.v_ego = v_ego
    self.frame = 0
    self.now = START_NS
    self.model_ns = 0
    self.model = None
    self.drifted = 0.0  # m to the right

  def step(self, model=None, *, curvature=0.0, commanded=None, requested=None, active=True, steady=True, changing=False, moving=False,
           v_ego=None, model_age_ns=2_000_000):
    """One 100 Hz frame; a new picture every fifth frame when model is given."""
    # A car turned to the right in its lane also moves to the right: the damping compares the two.
    self.drifted += getattr(model, 'heading', 0.0) * (self.v_ego if v_ego is None else v_ego) * 0.01
    if hasattr(model, 'heading'):
      try:
        moved = [SimpleNamespace(x=line.x, y=[y - self.drifted for y in line.y]) for line in model.laneLines]
        model = SimpleNamespace(**{**vars(model), 'laneLines': moved})
      except (AttributeError, TypeError):
        pass  # one of the broken pictures
    if model is not None and self.frame % 5 == 0:
      self.model, self.model_ns = model, self.now - model_age_ns
    self.frame += 1
    correction = self.damper.update(
      self.model, self.model_ns, self.now, v_ego=self.v_ego if v_ego is None else v_ego, curvature=curvature,
      commanded=curvature if commanded is None else commanded, requested=curvature if requested is None else requested,
      delay=0.3, active=active, steady=steady, changing=changing, moving=moving)
    self.now += 10_000_000
    assert math.isfinite(correction) and abs(self.damper.correction) <= LIMIT + 1e-9
    return correction * (self.v_ego if v_ego is None else v_ego) ** 2

  def settle(self, model, frames=400, **kwargs):
    for _ in range(frames):
      out = self.step(model, **kwargs)
    return out


@pytest.mark.parametrize('side', [-1.0, 1.0])
def test_sideways_speed_is_damped_and_the_place_is_not_corrected(side):
  # 0.21 m/s toward one side is answered by a push to the other side.
  assert Drive().settle(picture(heading=side * DRIFT)) == pytest.approx(-side * damping.LANE_DAMPING * DRIFT * 30.0, rel=0.02)
  # Driving straight beside the middle of the lane gives nothing.
  assert Drive().settle(picture(place=side * 0.6)) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('side', [-1.0, 1.0])
def test_a_movement_the_model_plans_is_damped_less(side):
  model = picture(heading=side * DRIFT)
  model.orientation.z = [0.0] * 33  # the model means to go on like this
  assert Drive().settle(model) == pytest.approx(-side * damping.LANE_DAMPING * DRIFT * 30.0 * (1.0 - damping.PLANNED_SHARE), rel=0.02)
  slow = Drive(damping.TRACKING_RANGE[0])
  assert slow.settle(model) == pytest.approx(-side * damping.LANE_DAMPING * DRIFT * slow.v_ego, rel=0.02)  # only at road speed


def test_nothing_in_a_steady_bend_even_with_a_wrong_steering_angle():
  drive, bend = Drive(), 0.8 / 30.0 ** 2
  assert drive.settle(picture(bend=bend), curvature=bend, frames=1000) == pytest.approx(0.0, abs=0.01)
  # The steering angle reads a little too much for ever: the lane lines take that out.
  drive = Drive()
  assert drive.settle(picture(), curvature=5e-5, commanded=0.0, frames=1500) == pytest.approx(0.0, abs=0.04 * damping.LANE_DAMPING)


def test_plan_lead_adds_what_the_plan_asks_for_later():
  drive = Drive()
  rate = [0.01 * t for t in T]  # the plan turns 0.3 m/s^2 more every second at 30 m/s
  assert drive.settle(picture(plan_rate=rate)) == pytest.approx(30.0 * 0.01 * damping.PLAN_LEAD_S, rel=0.1)
  assert drive.settle(picture(plan_rate=[2.0 * t for t in T])) == pytest.approx(damping.PLAN_LEAD_LIMIT, rel=0.01)


def test_the_correction_is_limited():
  assert Drive().settle(picture(heading=0.2)) == pytest.approx(-damping.LANE_DAMPING_LIMIT, rel=0.01)


@pytest.mark.parametrize('reason', [
  {'steady': False}, {'changing': True}, {'requested': 2.5 / 30.0 ** 2}, {'model': picture(heading=DRIFT, prob=0.1)},
  {'model': picture(heading=DRIFT, prob=0.35)},
  {'model': picture(heading=DRIFT, widening=0.05)}, {'model': None},
])
def test_it_lets_go_smoothly(reason):
  drive = Drive()
  before = drive.settle(picture(heading=DRIFT))
  assert abs(before) > 0.05
  model = reason.get('model', picture(heading=DRIFT))
  others = {k: v for k, v in reason.items() if k != 'model'}
  seen = [before] + [drive.step(model, **others) for _ in range(100)]
  assert seen[-1] == 0.0
  assert max(abs(np.diff(seen))) < 0.01  # m/s^2 per 10 ms


def test_in_a_lane_change_it_waits_for_the_new_lane():
  drive, rolling, out_of_sight = Drive(), picture(heading=DRIFT), picture(heading=DRIFT, prob=0.05)
  drive.settle(rolling)
  # Signal and start of the change: off as long as the old lane is in sight, and while no lane is.
  assert drive.settle(rolling, frames=100, changing=True) == 0.0
  assert drive.settle(rolling, frames=100, changing=True, moving=True) == 0.0
  assert [drive.step(out_of_sight, changing=True, moving=True) for _ in range(200)] == [0.0] * 200
  # Both lines of the new lane: back after a short look, smoothly, before the change is over.
  back = [0.0] + [drive.step(rolling, changing=True, moving=True) for _ in range(200)]
  assert back[int(damping.NEW_LANE_CLEAR_S * 100) - 5] == 0.0
  assert max(abs(np.diff(back))) < 0.01
  assert back[-1] == pytest.approx(-damping.LANE_DAMPING * DRIFT * 30.0, rel=0.02)
  # It stays while only the signal is still on. A hand on the wheel ends it there too.
  assert abs(drive.settle(rolling, frames=100, changing=True)) > 0.05
  assert drive.settle(rolling, frames=100, changing=True, steady=False) == 0.0
  # A second change with the same signal starts without it.
  assert abs(drive.settle(rolling, frames=100, changing=True)) > 0.05
  assert drive.settle(rolling, frames=100, changing=True, moving=True) == 0.0


def test_a_signal_without_a_lane_change_keeps_it_off():
  drive, rolling = Drive(), picture(heading=DRIFT)
  drive.settle(rolling)
  assert drive.settle(picture(heading=DRIFT, prob=0.05), frames=200, changing=True) == 0.0
  assert drive.settle(rolling, frames=300, changing=True) == 0.0


def test_a_change_given_up_before_the_old_lane_was_out_of_sight():
  drive, rolling = Drive(), picture(heading=DRIFT)
  assert drive.settle(rolling, frames=300, changing=True, moving=True) == 0.0
  assert drive.settle(rolling, frames=200) == pytest.approx(-damping.LANE_DAMPING * DRIFT * 30.0, rel=0.02)


@pytest.mark.parametrize('unclear', [{'prob': 0.3}, {'widening': 0.05}])
def test_unclear_lines_of_the_old_lane_are_not_out_of_sight(unclear):
  drive, rolling = Drive(), picture(heading=DRIFT)
  drive.settle(rolling)
  assert drive.settle(rolling, frames=100, changing=True, moving=True) == 0.0
  assert drive.settle(picture(heading=DRIFT, **unclear), frames=100, changing=True, moving=True) == 0.0
  assert drive.settle(rolling, frames=300, changing=True, moving=True) == 0.0


def test_steering_off_ends_it_at_once_and_it_comes_back_smoothly():
  drive = Drive()
  assert abs(drive.settle(picture(heading=DRIFT))) > 0.05
  assert [drive.step(picture(heading=DRIFT), active=False) for _ in range(30)] == [0.0] * 30
  back = [0.0] + [drive.step(picture(heading=DRIFT)) for _ in range(150)]
  assert max(abs(np.diff(back))) < 0.01
  assert back[-1] == pytest.approx(-damping.LANE_DAMPING * DRIFT * 30.0, rel=0.02)


def test_a_picture_published_just_after_the_car_state_counts():
  assert Drive().settle(picture(heading=DRIFT), model_age_ns=-8_000_000) == pytest.approx(-damping.LANE_DAMPING * DRIFT * 30.0, rel=0.02)
  assert Drive().settle(picture(heading=DRIFT), model_age_ns=-1_000_000_000) == 0.0


def test_low_speed_is_untouched_and_the_start_is_smooth():
  assert Drive(v_ego=7.5).settle(picture(heading=0.05)) == 0.0
  drive = Drive()
  first = [drive.step(picture(heading=DRIFT)) for _ in range(150)]
  assert max(abs(np.diff(first))) < 0.01
  assert drive.step(v_ego=1.0) == 0.0
  assert drive.damper.weight == 0.0


def broken(**kwargs):
  model = picture(heading=DRIFT)
  for name, value in kwargs.items():
    setattr(model, name, value)
  return model


@pytest.mark.parametrize('model', [
  broken(laneLines=[]), broken(laneLineProbs=[]), broken(orientationRate=SimpleNamespace(t=[], z=[])), broken(laneLineProbs=[math.nan] * 4),
  broken(laneLines=[SimpleNamespace(x=X, y=[math.nan] * 33)] * 4), broken(laneLines=[SimpleNamespace(x=[], y=[])] * 4), SimpleNamespace(),
  messaging.new_message('modelV2').modelV2,
])
def test_broken_model_data_fades_out_and_recovers(model):
  drive = Drive()
  drive.settle(picture(heading=DRIFT))
  assert drive.settle(model, frames=100) == 0.0
  assert drive.settle(picture(heading=DRIFT)) == pytest.approx(-damping.LANE_DAMPING * DRIFT * 30.0, rel=0.02)


def test_broken_car_data_gives_nothing():
  drive = Drive()
  drive.settle(picture(heading=DRIFT))
  assert drive.step(picture(heading=DRIFT), curvature=math.nan, commanded=0.0, requested=0.0) == 0.0


def exit_picture(leave):
  """The right line leaves for an exit by `leave` rad, the left one goes on straight."""
  model = picture()
  model.laneLines[2].y = list(np.array(model.laneLines[2].y) + leave * np.array(X))
  return model


@pytest.mark.parametrize('leave', [0.03, 0.05, 0.1])
def test_an_exit_does_not_bend_the_lane_direction(leave):
  drive = Drive()
  drive.settle(picture())
  drive.settle(exit_picture(leave), frames=200)
  assert max(abs(drive.step(picture())) for _ in range(300)) < 0.005


@pytest.mark.parametrize('v_ego,build_up_s,most', [(9.0, 1.5, 0.08), (12.0, 1.5, 0.08), (20.0, 1.5, 0.08), (25.0, 3.0, 0.12), (30.0, 3.0, 0.12),
                                                   (30.0, 1.5, 0.18)])
def test_bend_entry_followed_exactly_gives_little(v_ego, build_up_s, most):
  """A bend of 1 m/s^2. From 50 mph on the damping pushes into it while it builds up: the price of looking 0.35 to 0.45 s ahead."""
  drive, bends = Drive(v_ego), [min(i / (100.0 * build_up_s), 1.0) / v_ego ** 2 for i in range(700)]
  drive.settle(picture(), frames=600)
  seen = [drive.step(picture(bend=bend, v_ego=v_ego), curvature=bend) for bend in bends]
  assert -0.03 < min(seen) and max(seen) < most  # into the bend, hardly ever out of it
  assert abs(seen[-1]) < 0.02


def test_one_bad_picture_in_a_bend_is_bridged():
  drive, bend = Drive(20.0), 1.0 / 20.0 ** 2
  before = drive.settle(picture(bend=bend, heading=DRIFT), curvature=bend, frames=600)
  seen = [before] + [drive.step(picture(bend=bend, heading=DRIFT, prob=0.95 if i >= 5 else 0.1), curvature=bend) for i in range(100)]
  assert max(np.abs(np.array(seen) - before)) < 0.12 * abs(before)


def test_a_jumping_plan_moves_the_request_by_the_limit_at_most():
  drive = Drive()
  drive.settle(picture())
  seen = [drive.step(picture(plan_rate=[(0.5 if (i // 5) % 2 else -0.5) * t for t in T])) for i in range(300)]
  assert max(np.abs(seen)) <= damping.PLAN_LEAD_LIMIT + 1e-6 <= 0.1 + 2e-6


def weave(damped, v_ego=30.0, answer_s=0.35, noise=0.012):
  """A driving model that acts like a spring and a damper, seen through a picture, with a steering that answers late."""
  rng = np.random.default_rng(3)
  drive = Drive(v_ego)
  place = heading = curvature = request = disturbance = 0.0
  commands, seen, places = [0.0] * 200, [(0.0, 0.0)] * 20, []
  for frame in range(12000):
    seen.append((place, heading))
    model = None
    if frame % 5 == 0:
      disturbance += 0.05 / 1.5 * -disturbance + rng.normal(0.0, noise)
      old_place, old_heading = seen[-7]
      request = (-0.65 * old_place - 1.25 * v_ego * old_heading + disturbance) / v_ego ** 2
      model = picture(old_place, old_heading + rng.normal(0.0, 0.0008))
    correction = drive.step(model, curvature=curvature, commanded=commands[-1], requested=request) / v_ego ** 2
    commands.append(request + (correction if damped else 0.0))
    curvature += (commands[-1 - int(answer_s * 70)] - curvature) * 0.01 / (0.3 * answer_s)
    heading += curvature * v_ego * 0.01
    place += heading * v_ego * 0.01
    places.append(place)
  return float(np.std(places[1000:]))


@pytest.mark.parametrize('v_ego,answer_s', [(16.0, 0.35), (30.0, 0.25), (30.0, 0.35), (30.0, 0.5), (38.0, 0.35)])
def test_the_car_weaves_less(v_ego, answer_s):
  assert weave(True, v_ego, answer_s) < 0.93 * weave(False, v_ego, answer_s)


@contextmanager
def controls_for(name, mode):
  with OpenpilotPrefix(), mock.patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1',
       'LANE_CENTERING_REPLAY_RUNTIME': '0', 'AOL_REPLAY_RUNTIME': '0'}), \
       mock.patch('openpilot.selfdrive.controls.controlsd.messaging.PubMaster'):
    params = Params()
    cp = interfaces[name].get_non_essential_params(name)
    params.put('CarParams', cp.to_bytes(), block=True)
    params.put(DOCUMENT_KEY, json.loads(replace_mode(None, cp, mode)), block=True)
    yield Controls()


def drive_controls(controls, ticks, start=0, heading=0.0, **kwargs):
  def straight_road():
    model = messaging.new_message('modelV2').modelV2
    seen = picture(heading=heading)
    model.init('laneLines', 4)
    for line, source in zip(model.laneLines, seen.laneLines, strict=True):
      line.x, line.y = source.x, [float(y) for y in source.y]
    model.laneLineProbs = seen.laneLineProbs
    model.orientationRate.t, model.orientationRate.z = T, [0.0] * 33
    model.orientation.t, model.orientation.z = T, seen.orientation.z
    return model

  with mock.patch('openpilot.starpilot.lateral.tests.test_lane_runtime.model', side_effect=straight_road):
    for tick in range(start, start + ticks):
      feed(controls, 2_000_000_000 + tick * 10_000_000, tick, **kwargs)
      controls.state_control()


@pytest.mark.parametrize('name,mode', [
  (HYUNDAI.HYUNDAI_SONATA_HYBRID, ControllerMode.STANDARD), (HYUNDAI.HYUNDAI_SONATA_HYBRID, ControllerMode.STARPILOT),
  (HYUNDAI.HYUNDAI_SONATA, ControllerMode.STARPILOT), (HYUNDAI.HYUNDAI_IONIQ_6, ControllerMode.STARPILOT),
  (HONDA.HONDA_ACCORD, ControllerMode.STANDARD),
])
def test_every_other_car_and_controller_never_runs_it(name, mode):
  with mock.patch.object(SonataLaneDamping, '__init__', side_effect=AssertionError), controls_for(name, mode) as controls:
    assert controls.lane_damping is None
    drive_controls(controls, 20)


@pytest.mark.parametrize('lane_damping,plan_lead_s', [(0.0, 0.0), (0.3, 0.0), (0.0, 0.1)])
def test_gains_of_zero_leave_it_out(monkeypatch, lane_damping, plan_lead_s):
  monkeypatch.setattr(damping, 'LANE_DAMPING', lane_damping)
  monkeypatch.setattr(damping, 'PLAN_LEAD_S', plan_lead_s)
  with controls_for(HYUNDAI.HYUNDAI_SONATA_HYBRID, ControllerMode.SONATA) as controls:
    assert (controls.lane_damping is not None) == (lane_damping != 0.0 or plan_lead_s != 0.0)
    drive_controls(controls, 200, heading=DRIFT)
    if controls.lane_damping is None:
      assert controls.desired_curvature == pytest.approx(2e-4, rel=1e-6)


def test_controlsd_adds_it_to_the_request_under_the_same_limits():
  with controls_for(HYUNDAI.HYUNDAI_SONATA_HYBRID, ControllerMode.SONATA) as controls:
    with mock.patch.object(SonataLaneDamping, 'update', return_value=1e-4) as update:
      drive_controls(controls, 200)
      assert controls.desired_curvature == pytest.approx(3e-4, rel=0.01)
      asked = update.call_args.kwargs
      assert (asked['active'], asked['steady'], asked['requested']) == (True, True, pytest.approx(2e-4))
      # A correction out of all proportion still moves the request no faster than any request may move, and never past the largest one.
      update.return_value = 1.0
      before = controls.desired_curvature
      drive_controls(controls, 1, start=200)
      assert controls.desired_curvature - before == pytest.approx(MAX_LATERAL_JERK / 20.0 ** 2 * 0.01, rel=0.01)
      drive_controls(controls, 300, start=201)
      assert controls.desired_curvature <= MAX_LATERAL_ACCEL_NO_ROLL / 20.0 ** 2 + 1e-9
      update.return_value = 0.0
      drive_controls(controls, 1, start=501, override=True)
      assert not update.call_args.kwargs['steady']
      drive_controls(controls, 1, start=502, signal=True)
      assert update.call_args.kwargs['changing']
      drive_controls(controls, 1, start=503, active=False, enabled=False)
      assert not update.call_args.kwargs['active']


def test_controlsd_damps_the_side_speed_from_the_real_messages():
  with controls_for(HYUNDAI.HYUNDAI_SONATA_HYBRID, ControllerMode.SONATA) as controls:
    # Rolling 0.14 m/s to the right in a straight lane at 20 m/s, with the blinker on: only the model's request counts.
    drive_controls(controls, 500, heading=DRIFT, signal=True)
    assert controls.desired_curvature == pytest.approx(2e-4, rel=0.01)
    drive_controls(controls, 150, start=500, heading=DRIFT)
    correction = controls.lane_damping.correction
    assert -damping.LANE_DAMPING_LIMIT <= correction < -0.75 * damping.LANE_DAMPING * DRIFT * 20.0
    assert controls.desired_curvature == pytest.approx(2e-4 + correction / 20.0 ** 2, abs=1e-7)
    # Steering off: the request is the measured curvature again in the same cycle.
    drive_controls(controls, 1, start=650, heading=DRIFT, active=False, enabled=False)
    assert controls.lane_damping.correction == 0.0


def test_nan_on_second_line_never_arms_damping():
  drive = Drive()
  model = picture(heading=DRIFT)
  model.laneLineProbs[2] = math.nan
  assert drive.settle(model) == 0.0


def test_malformed_picture_cannot_prove_the_old_lane_disappeared():
  drive = Drive()
  drive.settle(picture(heading=DRIFT), frames=150, changing=True, moving=True)
  drive.settle(broken(laneLines=[]), frames=10, changing=True, moving=True)
  assert drive.settle(picture(heading=DRIFT), frames=150, changing=True, moving=True) == 0.0


@pytest.mark.parametrize('unclear', [{'prob': 0.3}, {'widening': 0.05}])
def test_only_consecutive_clear_pictures_count_toward_the_new_lane(unclear):
  drive = Drive()
  drive.settle(picture(heading=DRIFT), frames=100, changing=True, moving=True)
  drive.settle(picture(heading=DRIFT, prob=0.05), frames=50, changing=True, moving=True)
  drive.settle(picture(heading=DRIFT, **unclear), frames=100, changing=True, moving=True)
  assert drive.step(picture(heading=DRIFT), changing=True, moving=True) == 0.0


def test_duplicate_horizontal_samples_cannot_crash_damping():
  drive = Drive()
  model = picture(heading=DRIFT)
  for line in model.laneLines:
    line.x = [5.0] * 33
  assert drive.settle(model, frames=30) == 0.0


def test_a_broken_plan_cannot_create_new_steering_during_fade():
  drive = Drive()
  drive.settle(picture())
  bad = picture(plan_rate=[math.sin(t) for t in T])
  bad.orientation.z = [math.nan] * len(T)
  assert drive.step(bad) == 0.0


def test_corrupt_lane_geometry_is_not_proof_of_a_lane_crossing():
  drive = Drive()
  drive.settle(picture(heading=DRIFT), frames=150, changing=True, moving=True)
  corrupt = picture(prob=0.05)
  corrupt.laneLines[0].y[0] = math.nan
  drive.settle(corrupt, frames=10, changing=True, moving=True)
  assert drive.settle(picture(heading=DRIFT), frames=150, changing=True, moving=True) == 0.0


@pytest.mark.parametrize('line', [0, 1, 2, 3])
@pytest.mark.parametrize('fault', ['shift', 'short', 'nan'])
def test_mismatched_lane_stations_cannot_confirm_lane_loss(line, fault):
  drive = Drive()
  moving = {'changing': True, 'moving': True}
  drive.settle(picture(), frames=50, **moving)
  lost = picture(prob=0.05)
  bad = X.copy()
  if fault == 'shift':
    bad[8] += 0.25  # still increasing, but no longer the same distances
  elif fault == 'short':
    bad.pop()
  else:
    bad[8] = math.nan
  lost.laneLines[line].x = bad
  drive.settle(lost, frames=10, **moving)
  assert drive.damper.stage == 1
  assert drive.settle(picture(heading=DRIFT), frames=150, **moving) == 0.0
  drive.settle(picture(prob=0.05), frames=10, **moving)
  assert drive.settle(picture(heading=DRIFT), frames=150, **moving) < 0.0


@pytest.mark.parametrize('source, times', [
  ('orientationRate', [0.4, 0.6]),  # starts after the requested action
  ('orientationRate', [0.0, 0.5]),  # lead reaches beyond the end
  ('orientation', [0.0, 0.75]),
  ('orientation', [0.85, 1.0]),
])
def test_partial_plan_cannot_supply_a_clamped_endpoint(source, times):
  drive = Drive()
  model = picture(heading=DRIFT)
  plan = getattr(model, source)
  plan.t, plan.z = times, [0.0, 0.02]
  assert drive.settle(model, frames=150) == 0.0
  assert drive.damper.clear_pictures == 0
  assert drive.settle(picture(heading=DRIFT), frames=150) < 0.0


def test_broken_station_grid_breaks_confirmation_and_allows_recovery():
  drive = Drive()
  moving = {'changing': True, 'moving': True}
  drive.settle(picture(), frames=50, **moving)
  drive.settle(picture(prob=0.05), frames=10, **moving)
  drive.settle(picture(), frames=25, **moving)
  bad = picture(heading=DRIFT)
  bad.laneLines[2].x = [x * 1.2 for x in X]
  drive.settle(bad, frames=5, **moving)
  assert drive.damper.clear_pictures == 0
  assert drive.settle(picture(heading=DRIFT), frames=25, **moving) == 0.0
  assert drive.settle(picture(heading=DRIFT), frames=150, **moving) < 0.0


def test_older_frame_breaks_the_run_of_clear_pictures_after_lane_loss():
  drive = Drive()
  options = {'changing': True, 'moving': True}
  drive.settle(picture(), frames=100, **options)
  drive.settle(picture(prob=0.05), frames=20, **options)
  drive.settle(picture(heading=DRIFT), frames=25, **options)
  assert drive.damper.clear_pictures == 5
  drive.step(picture(), model_age_ns=60_000_000, **options)
  assert drive.damper.clear_pictures == 0


def test_controlsd_rejects_a_well_formed_picture_when_model_service_checks_fail():
  with controls_for(HYUNDAI.HYUNDAI_SONATA_HYBRID, ControllerMode.SONATA) as controls:
    drive_controls(controls, 150)
    lane = controls.lane_damping
    assert lane.clear_pictures > 0
    accepted = lane.model_ns

    original = feed

    def invalid_feed(*args, **kwargs):
      original(*args, **kwargs)
      controls.sm.valid['modelV2'] = False

    with mock.patch(__name__ + '.feed', side_effect=invalid_feed):
      drive_controls(controls, 10, start=150, heading=DRIFT)
    assert lane.clear_pictures == 0
    assert lane.model_ns == accepted
    drive_controls(controls, 5, start=160)
    assert lane.clear_pictures == 1


def test_heading_history_interpolates_at_the_requested_time_and_clamps_at_ends():
  damper = SonataLaneDamping(dt=0.1)
  values = damper.headings
  values.extend([0.1, 0.3, 0.6])
  assert damper._past(values, -0.1) == 0.6
  assert damper._past(values, 0.0) == 0.6
  assert damper._past(values, 0.025) == pytest.approx(0.525)
  assert damper._past(values, 0.1) == 0.3
  assert damper._past(values, 0.175) == pytest.approx(0.15)
  assert damper._past(values, 1.0) == damper._past(values, 2.5) == 0.0


@pytest.mark.parametrize('side', [-1.0, 1.0])
@pytest.mark.parametrize('v_ego', [21.13, 26.0])
def test_steady_bend_does_not_jump_when_exposure_straddles_half_a_tick(side, v_ego):
  bend = side * 0.75 / v_ego ** 2
  model = picture(bend=bend, v_ego=v_ego)
  outputs = [Drive(v_ego).settle(model, frames=650, curvature=bend, model_age_ns=age) for age in (4_999_999, 5_000_001)]
  assert abs(outputs[0] - outputs[1]) < 1e-7
