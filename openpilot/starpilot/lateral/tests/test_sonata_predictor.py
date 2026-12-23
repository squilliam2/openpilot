"""Low-speed response predictor in the Sonata controller (Smith predictor on the identified plant)."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.controller_selection import ControllerMode


def test_predictor_reports_only_response_still_to_come():
  predictor = shaping.ResponsePredictor(DT_CTRL)
  assert predictor.step(0.0, 3.0) == 0.0
  corrections = [predictor.step(0.3, 3.0) for _ in range(800)]
  assert corrections[0] > 0.0  # torque sent, response not measured yet
  assert max(corrections) == pytest.approx(max(corrections[:150]))  # largest while the slow path is still building
  assert abs(corrections[-1]) < 1e-3 * max(corrections)  # steady torque: nothing left to come
  predictor.reset()
  assert predictor.step(0.0, 3.0) == 0.0


def test_predictor_matches_the_identified_steady_gain():
  for speed in (2.0, 5.0, 12.0, 25.0, 35.0):
    fast, _, slow, _, delay = shaping.plant_parameters(speed)
    assert fast + slow == pytest.approx(float(np.interp(speed, shaping.SONATA_PLANT_DC_SPEEDS, shaping.SONATA_PLANT_DC)))
    assert 0.1 < delay < 0.2


def test_predictor_is_strongest_at_low_speed_and_off_on_the_highway():
  weights = [shaping.predictor_weight(v) for v in np.linspace(0.0, 40.0, 81)]
  assert all(0.0 <= w <= 1.5 for w in weights)
  assert shaping.predictor_weight(4.5) == max(weights) and shaping.predictor_weight(1.0) <= 0.05
  assert shaping.predictor_weight(30.0) == shaping.predictor_weight(40.0) <= 0.02  # negligible on the highway


OFF = [0.0] * len(shaping.SONATA_PREDICTOR_SPEEDS)


def controller():
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  ci = interfaces[CAR.HYUNDAI_SONATA_HYBRID](cp)
  return LatControlTorque(cp.as_reader(), ci, DT_CTRL, controller_mode=ControllerMode.SONATA), VehicleModel(cp)


def drive(speed, frames=300, pressed_at=None, weight=None, monkeypatch=None, pressed_until=None, report=True):
  if weight is not None:
    assert monkeypatch is not None
    monkeypatch.setattr(shaping, 'SONATA_PREDICTOR_WEIGHT', weight)
  lac, vm = controller()
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  outputs, logs = [], []
  for frame in range(frames):
    cs = structs.CarState.new_message()
    cs.vEgo = speed
    cs.steeringAngleDeg = 2.0 * math.sin(frame * 0.05)
    cs.steeringPressed = pressed_at is not None and frame >= pressed_at and (pressed_until is None or frame < pressed_until)
    curvature = 0.01 * math.sin(frame * 0.03)
    lac.reported_steering_torque = outputs[-1] if report and outputs else None
    output, _, log = lac.update(True, cs, vm, params, False, curvature, False, 0.3)
    outputs.append(output)
    logs.append(log)
  return lac, outputs, logs


@pytest.mark.parametrize('curvature', [0.0, 0.025])
@pytest.mark.parametrize('mph', [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0])
def test_command_settles_when_the_wheel_is_held(mph, curvature):
  """The reported torque feeds straight back into the command through the predictor, a few frames late and without the
  car in between. Below 5 mph the error gain is so high that this loop used to oscillate by itself at 4-6 Hz."""
  up, down, late = 3.0 / 384.0, 7.0 / 384.0, 3  # car torque rate limits per frame; frames until the output is reported
  speed = mph * 0.44704
  lac, vm = controller()
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  held = math.degrees(vm.get_steer_from_curvature(-curvature, speed, 0.0))
  applied = [0.0] * (late + 1)
  for frame in range(900):
    cs = structs.CarState.new_message()
    cs.vEgo = speed
    cs.steeringAngleDeg = held
    lac.reported_steering_torque = applied[-late]
    push = 0.01 if 100 < frame < 160 else 0.0
    output = lac.update(True, cs, vm, params, False, curvature + push, False, 0.3)[0]
    last = applied[-1]
    low = last - (down if last > 0.0 else up)
    high = last + (up if last >= 0.0 else down)
    applied.append(float(np.clip(output, low, high)))
  tail = np.array(applied[-300:])
  assert np.ptp(tail) < 0.02  # it used to swing by about 0.12


def test_off_on_the_highway_is_essentially_the_controller_without_it(monkeypatch):
  _, on, _ = drive(32.0)
  _, off, _ = drive(32.0, weight=OFF, monkeypatch=monkeypatch)
  assert max(abs(a - b) for a, b in zip(on, off, strict=True)) < 5e-3  # under 0.5 % of full steering torque


def test_low_speed_changes_the_command_but_never_the_logged_measurement(monkeypatch):
  lac, on, logs_on = drive(3.0)
  _, off, logs_off = drive(3.0, weight=OFF, monkeypatch=monkeypatch)
  assert on != off and all(math.isfinite(x) and abs(x) <= lac.steer_max for x in on)
  # Auto Learn reads actualLateralAccel: it must stay the car's measured response, not the prediction.
  assert [l.actualLateralAccel for l in logs_on] == [l.actualLateralAccel for l in logs_off]


def test_driver_override_resets_the_prediction():
  lac, _, _ = drive(3.0, frames=200, pressed_at=150)
  policy = lac.starpilot_extension.policy
  assert policy.predictor.step(0.0, 3.0) == 0.0


def test_a_bump_blip_is_not_a_takeover():
  # A 0.15 s pressed blip (a speed bump jolting the column): the predictor keeps tracking the torque still sent.
  lac, _, _ = drive(3.0, frames=165, pressed_at=150)
  policy = lac.starpilot_extension.policy
  assert policy.predictor.step(0.0, 3.0) != 0.
  # Held longer than SONATA_PRESS_RESET_S it is a real takeover and the prediction restarts.
  lac, _, _ = drive(3.0, frames=150 + int(shaping.SONATA_PRESS_RESET_S / DT_CTRL) + 5, pressed_at=150)
  assert lac.starpilot_extension.policy.predictor.step(0.0, 3.0) == 0.


def test_predictor_uses_reported_torque_and_rejects_a_high_angle():
  lac, _ = controller()
  policy = lac.starpilot_extension.policy
  cs = SimpleNamespace(vEgo=4., steeringAngleDeg=5.)
  lac.reported_steering_torque = -.3
  assert policy._predicted_correction(cs, reset=False) == 0.
  lac.reported_steering_torque = -.4
  assert policy._predicted_correction(cs, reset=False) > 0.
  cs.steeringAngleDeg = 130.
  assert policy._predicted_correction(cs, reset=False) == 0.
  cs.steeringAngleDeg = 5.
  lac.reported_steering_torque = None
  assert policy._predicted_correction(cs, reset=False) == 0.
  assert policy.predictor.step(0., 4.) == 0.
  lac.reported_steering_torque = -.3
  assert policy._predicted_correction(cs, reset=False) == 0.


@pytest.mark.parametrize('direction', (-1., 1.))
def test_unwind_releases_integral_in_both_directions(direction):
  lac, vm = controller()
  policy = lac.starpilot_extension.policy
  cs = structs.CarState.new_message(vEgo=8.)
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  desired = direction * .1 / cs.vEgo**2
  policy.curvature_buffer.extend([desired] * policy.buffer_len)
  policy.previous_setpoint = direction * .25
  lac.pid.i = direction * .2
  lac.update(True, cs, vm, params, False, desired, False, .3)
  assert lac.pid.i == pytest.approx(direction * .18)
  policy.previous_setpoint = direction * .05
  lac.update(True, cs, vm, params, False, desired, False, .3)
  assert abs(lac.pid.i) >= .18 - 1e-9


def test_setpoint_echo_smoothing_removes_the_delayed_jump(monkeypatch):
  # A one-frame jump in the request returns one actuator delay later as a sharp setpoint jump (the echo);
  # with the smoothing on, the setpoint changes no faster than the filtered jerk allows.
  def run(smooth):
    monkeypatch.setattr(shaping, 'SONATA_EXPECTED_SMOOTH', [smooth] * len(shaping.SONATA_EXPECTED_SMOOTH_SPEEDS))
    lac, vm = controller()
    params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
    setpoints = []
    for frame in range(120):
      cs = structs.CarState.new_message()
      cs.vEgo = 6.0
      cs.steeringAngleDeg = 0.0
      _, _, log = lac.update(True, cs, vm, params, False, 0.003 if frame >= 40 else 0.0, False, 0.3)
      setpoints.append(log.desiredLateralAccel)
    return max(abs(b - a) for a, b in zip(setpoints[60:], setpoints[61:], strict=False))
  assert run(1.0) < 0.5 * run(0.0)


def test_turn_torque_boost_is_off_while_and_just_after_the_driver_touches_the_wheel():
  lac, _, _ = drive(4.0, frames=50)
  policy = lac.starpilot_extension.policy
  assert policy.released_time >= shaping.SONATA_TURN_DEMAND_PRESS_HOLD
  boosted = policy.feedforward(1.0, 2.0, 0.0, 4.0)
  lac, _, _ = drive(4.0, frames=60, pressed_at=40, pressed_until=45)
  policy = lac.starpilot_extension.policy
  assert 0.0 < policy.released_time < shaping.SONATA_TURN_DEMAND_PRESS_HOLD
  plain = policy.feedforward(1.0, 2.0, 0.0, 4.0)
  assert plain < boosted
  assert plain == pytest.approx(boosted / shaping.turn_demand_scale(2.0, 4.0))


def largest_step(outputs):
  return max(abs(b - a) for a, b in zip(outputs, outputs[1:], strict=False))


def test_crawl_torque_smoothing_steadies_the_command_and_is_off_from_10_mph(monkeypatch):
  assert shaping.output_smoothing(1.0) > 0.02 and shaping.output_smoothing(0.0) == shaping.output_smoothing(1.0)
  assert shaping.output_smoothing(4.5) == shaping.output_smoothing(30.0) == 0.0
  lac, smoothed, _ = drive(1.0)
  monkeypatch.setattr(shaping, 'SONATA_OUTPUT_SMOOTH', [0.0] * len(shaping.SONATA_OUTPUT_SMOOTH_SPEEDS))
  _, plain, _ = drive(1.0)
  assert largest_step(smoothed) < largest_step(plain)
  assert all(math.isfinite(x) and abs(x) <= lac.steer_max for x in smoothed)
  # From 10 mph up nothing changes.
  _, faster_plain, _ = drive(4.5)
  monkeypatch.undo()
  _, faster_now, _ = drive(4.5)
  assert faster_now == faster_plain


def test_crawl_torque_smoothing_lets_go_at_once_when_the_driver_takes_over():
  lac, _, _ = drive(1.0, frames=150 + int(shaping.SONATA_PRESS_RESET_S / DT_CTRL) + 5, pressed_at=150)
  assert lac.starpilot_extension.policy.output_filter is None
  lac, vm = controller()
  policy = lac.starpilot_extension.policy
  cs = structs.CarState.new_message()
  cs.vEgo = 1.0
  lac.update(True, cs, vm, SimpleNamespace(angleOffsetDeg=0.0, roll=0.0), False, 0.01, False, 0.3)
  assert policy.output_filter is not None
  lac.update(False, cs, vm, SimpleNamespace(angleOffsetDeg=0.0, roll=0.0), False, 0.01, False, 0.3)
  assert policy.output_filter is None  # disengaged: nothing carried over to the next engagement


def test_curve_look_ahead_only_in_curves_and_only_above_city_speeds():
  assert shaping.curve_lead(30.0, 0.0) < 0.05 * max(shaping.SONATA_CURVE_LEAD)  # straight road: (almost) off
  assert shaping.curve_lead(30.0, 1.0) == pytest.approx(float(np.interp(30.0, shaping.SONATA_CURVE_LEAD_SPEEDS, shaping.SONATA_CURVE_LEAD)), rel=0.01)
  assert shaping.curve_lead(5.0, 2.0) < 0.005  # town speeds: under 5 ms of look-ahead
  assert all(0.0 <= shaping.curve_lead(v, a) <= 0.05 for v in (0.0, 10.0, 20.0, 40.0) for a in (-3.0, 0.5, 3.0))


def test_straight_road_predictor_scale_is_full_strength_in_turns():
  for v in (1.0, 4.5, 7.0):
    low = float(np.interp(v, shaping.SONATA_PREDICTOR_SPEEDS, shaping.SONATA_PREDICTOR_STRAIGHT_SCALE))
    assert low <= shaping.predictor_demand_scale(0.0, v) <= low + 0.05 * (1.0 - low)  # straight road: (almost) the knot
    assert shaping.predictor_demand_scale(0.05 * v * v, v) > 0.999  # a tight turn (20 m radius)
  assert shaping.predictor_demand_scale(0.0, 20.0) == 1.0


def test_look_ahead_on_slow_changes_is_bounded():
  for v in np.linspace(0.0, 40.0, 41):
    assert 0.0 <= shaping.expected_lead(v) <= 0.2


def test_full_torque_is_available():
  """Dec 2 drives: the strongest command was 0.93 of the allowed torque (the limit was set before the lateral
  acceleration factor was scaled), pinned there through most turns and unwinds."""
  lac, _ = controller()
  assert lac.pid.pos_limit == pytest.approx(lac.lateral_accel_from_torque(lac.steer_max, lac.torque_params))
  assert lac.torque_from_lateral_accel(lac.pid.pos_limit, lac.torque_params) == pytest.approx(lac.steer_max, rel=1e-6)
