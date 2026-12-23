"""Dec 22 road law: above 38 mph the Sonata controller is openpilot's torque law with firmer gains, plus
friction help in the direction the request moves (SONATA.md, "Dec 22"). The owner's ask: stay centered without
ping-pong, and turn the wheel in one motion in curves instead of in steps."""
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_torque import INTERP_SPEEDS, KP_INTERP, LatControlTorque
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.controller_selection import ControllerMode

MPH = 0.44704


@pytest.fixture
def follow_help(monkeypatch):
  """The help is tested with the share it was developed with when it ships switched off (all shares 0)."""
  if not any(shaping.SONATA_FOLLOW_SHARE):
    monkeypatch.setattr(shaping, 'SONATA_FOLLOW_SHARE', [0.0, 0.0, 0.0, 0.5, 1.0])


def controller():
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  ci = interfaces[CAR.HYUNDAI_SONATA_HYBRID](cp)
  return LatControlTorque(cp.as_reader(), ci, DT_CTRL, controller_mode=ControllerMode.SONATA), VehicleModel(cp)


def drive(requests, speed, angle=0.0, sign=1.0, active=lambda i: True, state=None):
  """Feed lateral acceleration requests (m/s^2); the wheel stays at `angle`."""
  lac, vm = state or controller()
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  out, speeds = [], np.broadcast_to(speed, len(requests))
  for i, (request, v) in enumerate(zip(requests, speeds, strict=True)):
    cs = structs.CarState.new_message(vEgo=float(v), steeringAngleDeg=sign * angle)
    lac.reported_steering_torque = out[-1] if out else 0.0
    out.append(lac.update(active(i), cs, vm, params, False, sign * float(request) / float(v) ** 2, False, 0.3)[0])
  return np.array(out), lac, vm


def test_the_road_law_fades_in_between_25_and_38_mph():
  assert shaping.road_weight(24.0 * MPH) == 0.0 and shaping.road_weight(38.1 * MPH) == 1.0
  weights = [shaping.road_weight(v) for v in np.linspace(0.0, 40.0, 401)]
  assert weights == sorted(weights) and max(np.diff(weights)) < 0.02


def test_road_gains_are_a_little_below_openpilots_up_to_60_mph_firmer_above_and_bounded():
  for mph in (40, 50, 60, 70, 80, 90):
    kp, ki, kd = shaping.gains(mph * MPH)
    kp_openpilot = np.interp(mph * MPH, INTERP_SPEEDS, KP_INTERP)
    assert 1.0 < kp / shaping.SONATA_BASE_LAT_ACCEL_FACTOR_MULT <= 1.65  # 2 and more gets busy on an easier wheel
    # Lower from 38 to 60 mph: with 0.9 times openpilot's, a steering that sticks 40 % less than this one swung on by itself.
    assert kp / shaping.SONATA_BASE_LAT_ACCEL_FACTOR_MULT > kp_openpilot * (1.25 if mph >= 70 else 0.85 if mph >= 60 else 0.7)
    assert ki / shaping.SONATA_BASE_LAT_ACCEL_FACTOR_MULT == pytest.approx(0.35) and kd == 0.0  # openpilot: 0.15


def test_nothing_is_taken_away_near_center_on_the_road():
  """The old tune passed about 30 % of the request on near center, too little to move this car's wheel."""
  lac, _ = controller()
  policy = lac.starpilot_extension.policy
  for v in (40 * MPH, 75 * MPH):
    for a in (0.0, 0.05, -0.05, 0.5, -0.5):
      assert policy.feedforward(1.0, a, 0.0, v) == pytest.approx(policy.FACTOR_MULT)
      assert policy.output(1.0, a, v) == pytest.approx(1.0)
      assert policy.friction(a, 0.0, v) == (pytest.approx(np.interp(v, shaping.SONATA_ROAD_FRICTION_SPEEDS, shaping.SONATA_ROAD_FRICTION_THRESHOLD)), 1.0)


def test_below_the_road_speeds_the_low_speed_tune_is_untouched():
  lac, _ = controller()
  policy = lac.starpilot_extension.policy
  for v in (3.0, 7.0, 11.0):
    for a in (0.0, 0.1, -1.0, 2.0):
      taper = shaping.get_center_taper_scale(a, v)
      assert policy.feedforward(1.0, a, 0.0, v) == pytest.approx(shaping.get_ff_scale(a, 0.0, v) * taper)
      assert policy.output(1.0, a, v) == pytest.approx(taper * shaping.get_center_output_scale(a, v))
      assert policy.friction(a, 0.0, v)[0] == pytest.approx(shaping.get_friction_threshold(v, a))


@pytest.mark.parametrize('mph', (8, 20, 32, 45, 75))
def test_left_and_right_are_mirror_images(mph):
  t = np.arange(600) * DT_CTRL
  request = 0.5 * np.sin(2 * np.pi * t / 5.0) + 0.05 * np.sin(2 * np.pi * t * 1.3)
  left, right = drive(request, mph * MPH, angle=1.0)[0], drive(request, mph * MPH, angle=1.0, sign=-1.0)[0]
  if mph >= 38:
    np.testing.assert_allclose(left, -right, atol=1e-6)
  else:  # the low-speed tune keeps a little more feed-forward in right curves
    assert np.max(np.abs(left + right)) < 0.1


def follow(requests, v):
  lac, _ = controller()
  policy = lac.starpilot_extension.policy
  return np.array([policy._follow(r / v ** 2, v) for r in requests])


def test_follow_help_builds_with_a_steady_turn_in_and_turns_around_with_the_unwind(follow_help):
  v, travel = 60 * MPH, float(np.interp(60 * MPH, shaping.SONATA_FOLLOW_SPEEDS, shaping.SONATA_FOLLOW_TRAVEL))
  turn_in = np.linspace(0.0, 1.5, 300)
  help_ = follow(np.concatenate([turn_in, turn_in[::-1]]), v)
  share = float(np.interp(v, shaping.SONATA_FOLLOW_SPEEDS, shaping.SONATA_FOLLOW_SHARE))
  full = share * min(0.5 * shaping.SONATA_FOLLOW_FADE_S / travel, 1.0)  # it settles where the request (0.5 m/s^2 per second) brings as much as fades
  assert full > 0.3 and help_[0] == 0.0 and np.all(np.diff(help_[:300]) >= 0.0)
  assert help_[299] == pytest.approx(full, rel=0.05) and help_[-1] == pytest.approx(-full, rel=0.05)
  assert follow(turn_in * 3.0, v)[-1] > 0.95 * share  # a quick turn-in gets all of it
  assert np.max(np.abs(np.diff(help_))) < 0.05  # never a jump


def test_follow_help_ignores_jitter_and_a_constant_request(follow_help):
  v, t = 60 * MPH, np.arange(1000) * DT_CTRL
  jitter = follow(0.3 + 0.02 * np.sin(2 * np.pi * 1.5 * t), v)
  assert np.max(np.abs(jitter)) < 0.15
  assert np.all(follow(np.full(500, 0.8), v) == 0.0)


def test_follow_help_fades_once_the_request_stands_still(follow_help):
  """Kept for good, it held the car 3 to 5 inches beside its line for 20 s and more after a curve."""
  v = 60 * MPH
  help_ = follow(np.concatenate([np.linspace(0.0, 1.5, 300), np.full(600, 1.5)]), v)
  assert help_[299] > 0.3 and np.all(np.diff(help_[301:]) <= 0.0)
  assert help_[359] < 0.06 and 0.0 <= help_[-1] < 0.001  # gone after half a second


def test_follow_help_is_off_in_parking_and_slow_turns(follow_help):
  for v in (1.0, 3.0, 6.0, 10.0):
    assert np.all(follow(np.linspace(0.0, 2.0, 200), v) == 0.0)


def test_friction_help_never_exceeds_the_cars_friction(monkeypatch, follow_help):
  """The follow help shares the normal friction allowance. A rising request may not get more than that in total."""
  v, request = 60 * MPH, np.concatenate([np.zeros(100), np.linspace(0.0, 1.2, 200), np.full(100, 1.2)])
  with_help, lac, _ = drive(request, v)
  friction = lac.torque_params.friction
  monkeypatch.setattr(shaping, 'SONATA_FOLLOW_SHARE', [0.0] * len(shaping.SONATA_FOLLOW_SPEEDS))
  without = drive(request, v)[0]
  difference = np.abs(with_help - without)
  assert 0.0 < np.max(difference) <= friction + 1e-6
  np.testing.assert_allclose(with_help[:100], without[:100])


def test_follow_help_and_command_restart_from_zero_after_steering_was_off():
  _, lac, vm = drive(np.linspace(0.0, 1.0, 150), 60 * MPH)
  policy = lac.starpilot_extension.policy
  assert policy.follow > 0.5
  off, _, _ = drive(np.concatenate([np.linspace(1.0, 0.0, 60), np.zeros(60)]), 60 * MPH, active=lambda i: False, state=(lac, vm))
  assert np.all(off == 0.0) and policy.follow == 0.0 and policy.follow_curvature is None
  again, _, _ = drive(np.zeros(20), 60 * MPH, state=(lac, vm))
  assert policy.follow == 0.0 and np.max(np.abs(again)) < 0.05


def test_no_jump_while_speed_crosses_the_blend():
  n = 1200
  for request in (0.0, 0.4, -0.4):
    for speeds in (np.linspace(20 * MPH, 45 * MPH, n), np.linspace(45 * MPH, 20 * MPH, n)):
      out, _, _ = drive(np.full(n, request), speeds)
      assert np.max(np.abs(np.diff(out[100:]))) < 0.02  # per 10 ms, of full torque


def test_a_small_request_reaches_this_wheels_breakaway_force():
  """The wheel starts to turn at about 30-36 of 384 (8-9 %) beyond the steady pull. A 0.15 m/s^2 correction on the
  highway must reach that; the old tune gave 4-5 %."""
  out, _, _ = drive(np.concatenate([np.zeros(50), np.full(100, 0.15)]), 70 * MPH)
  assert 0.09 < np.max(np.abs(out)) < 0.3


def test_bends_get_slightly_less_than_the_model_asks_for_and_straights_all_of_it():
  """The driving models cut bends to the inside. The earlier tune delivered about 95 % there; full delivery went further in."""
  v = 60 * MPH
  start, full = shaping.SONATA_BEND_EASE_LAT
  assert all(shaping.bend_ease(a, v) == 1.0 for a in (0.0, 0.1, -start))
  assert all(shaping.bend_ease(a, v) == pytest.approx(1.0 - shaping.SONATA_BEND_EASE) for a in (full, -full - 0.1, 2.5))
  assert 0.0 <= shaping.SONATA_BEND_EASE <= 0.1
  assert all(shaping.bend_ease(a, 24 * MPH) == 1.0 for a in (0.5, -2.0))  # the low-speed tune is untouched
  requests = np.linspace(-3.0, 3.0, 601)
  passed = np.array([a * shaping.bend_ease(a, v) for a in requests])
  slope = np.diff(passed) / np.diff(requests)
  assert np.all(slope > 0.7) and np.all(slope < 1.0 + 1e-9)  # never flat, never reversed, never more than asked
  np.testing.assert_allclose(passed, -passed[::-1], atol=1e-12)


@pytest.mark.parametrize('request_, share', ((0.15, 1.0), (1.5, 1.0 - shaping.SONATA_BEND_EASE)))
def test_the_eased_request_is_what_the_controller_follows(request_, share):
  v = 60 * MPH
  _, lac, _ = drive(np.full(300, request_), v)
  policy = lac.starpilot_extension.policy
  assert policy.previous_setpoint == pytest.approx(share * request_, rel=1e-3)


def test_bend_share_fades_in_with_speed():
  shares = [shaping.bend_ease(1.5, v) for v in np.linspace(5.0, 25.0, 401)]
  assert shares == sorted(shares, reverse=True) and np.max(np.abs(np.diff(shares))) < 0.001
  assert shaping.bend_ease(1.5, 14.0) == pytest.approx(1.0 - shaping.SONATA_BEND_EASE / 2.0)


def test_engaging_in_a_bend_starts_from_the_eased_request():
  v, request = 60 * MPH, 1.5
  _, lac, vm = drive(np.full(50, request), v, active=lambda i: False)
  policy = lac.starpilot_extension.policy
  for _ in range(3):
    drive([request], v, state=(lac, vm))
    assert policy.previous_setpoint == pytest.approx((1.0 - shaping.SONATA_BEND_EASE) * request, rel=1e-3)


def test_output_stays_finite_and_within_the_torque_limit():
  rng = np.random.default_rng(1)
  for mph in (0.5, 5, 15, 30, 50, 80):
    out, lac, _ = drive(np.clip(np.cumsum(rng.normal(0.0, 0.1, 800)), -4.0, 4.0), mph * MPH, angle=20.0)
    assert np.all(np.isfinite(out)) and np.max(np.abs(out)) <= lac.steer_max + 1e-9
