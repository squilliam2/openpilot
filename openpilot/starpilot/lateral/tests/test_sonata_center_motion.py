"""Isolate friction and damping from the rest of the Sonata steering law."""
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from openpilot.starpilot.lateral import sonata_policy as policy
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.tests.test_sonata_road_law import controller, drive


def wheel_terms(monkeypatch, rows):
  samples = []
  lac, vm = controller()
  monkeypatch.setattr(shaping, 'wheel_damping', lambda movement, speed: samples.append(movement) or 0.0)
  for speed, angle, offset, roll, pressed in rows:
    cs = structs.CarState.new_message(vEgo=speed, steeringAngleDeg=angle, steeringPressed=pressed)
    lac.reported_steering_torque = 0.0
    params = SimpleNamespace(angleOffsetDeg=offset, roll=roll)
    lac.update(True, cs, vm, params, False, 0.0, False, 0.3)
  return np.array(samples)


def test_no_wheel_motion_when_only_speed_and_calibration_change(monkeypatch):
  samples = wheel_terms(monkeypatch, [(29.0 - i * .01, -3.5, -3.4 + i * .002, i * .0001, False) for i in range(100)])
  assert len(samples) > 50
  np.testing.assert_array_equal(samples, np.zeros_like(samples))


def test_damping_reacquires_only_after_a_complete_window_without_driver_input(monkeypatch):
  n = shaping.SONATA_WHEEL_DAMPING_FRAMES
  rows = [(25.0, 1.5, 0.0, 0.0, True)] * 10 + [(25.0, 0.0, 0.0, 0.0, False)] * (n + 1)
  np.testing.assert_array_equal(wheel_terms(monkeypatch, rows), [0.])


@pytest.mark.parametrize('speed', [20., 31.])
def test_center_friction_keeps_the_jerk_deadzone_at_speed(monkeypatch, speed):
  # The existing center gate already removes all jerk below 0.18 m/s^3.
  monkeypatch.setattr(policy.SonataTorquePolicy, "_follow", lambda *args: 0.0)
  requests = 0.005 * np.sin(np.arange(300) * 0.09)
  normal = drive(requests, speed)[0]
  monkeypatch.setattr(policy, 'center_chatter_friction_jerk_deadzone', lambda *args: 0.0)
  raw = drive(requests, speed)[0]
  assert np.max(np.abs(normal - raw)) > 1e-5
  monkeypatch.setattr(shaping, 'SONATA_ROAD_JERK_GAIN', 0.0)
  np.testing.assert_allclose(normal, drive(requests, speed)[0], atol=1e-8)


def test_no_center_deadzone_change_for_established_bends(monkeypatch):
  requests = 0.8 + 0.01 * np.sin(np.arange(400) * 0.07)
  normal = drive(requests, 27.)[0]
  original = policy.center_chatter_friction_jerk_deadzone

  def check(speed, demand, vehicle):
    deadzone = original(speed, demand, vehicle)
    if abs(demand) >= .35:
      assert deadzone == 0.0
    return deadzone

  monkeypatch.setattr(policy, 'center_chatter_friction_jerk_deadzone', check)
  np.testing.assert_array_equal(normal, drive(requests, 27.)[0])


def test_small_alternating_requests_need_less_friction_help(monkeypatch):
  requests = 0.015 * np.sin(np.arange(400) * 0.3)

  def only_jerk_context(speed, demand, vehicle):
    # Remove the attenuation of follow alone. The jerk term is disabled in both comparison runs.
    return 0.0

  monkeypatch.setattr(shaping, 'SONATA_ROAD_JERK_GAIN', 0.0)
  normal = drive(requests, 30.)[0]
  bend = drive(requests + .8, 30.)[0]
  monkeypatch.setattr(policy, 'center_chatter_friction_jerk_deadzone', only_jerk_context)
  raw = drive(requests, 30.)[0]
  assert np.std(np.diff(normal[100:])) < np.std(np.diff(raw[100:]))
  np.testing.assert_allclose(bend, drive(requests + .8, 30.)[0], atol=1e-8)


@pytest.mark.parametrize("speed", [23., 30., 34.])
@pytest.mark.parametrize("direction", [-1., 1.])
def test_center_reversals_preserve_intentional_turn_and_sign(speed, direction):
  t = np.arange(550)
  request = direction * np.where(t < 250, .015 * np.sin(.3 * t), np.minimum(.9, .015 * (t - 250)))
  sent = drive(request, speed)[0]
  opposite = drive(-request, speed)[0]
  np.testing.assert_allclose(sent, -opposite, atol=1e-6)
  assert np.isfinite(sent).all()
  assert abs(sent[-1]) > 5 * np.max(np.abs(sent[100:245]))
