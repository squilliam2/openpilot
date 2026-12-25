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


def test_steady_radius_speed_change_and_one_way_turn_do_not_arm_reversal_damping():
  damp = policy.ReversalDamping(.01)
  for i in range(300):
    speed = 24. + 4. * np.sin(i / 15.)
    assert damp.correction(min(1., i / 100.) * .002, speed, np.sin(i / 4.), False) == 0.


def test_alternating_requests_are_bounded_symmetric_and_release_at_steady_demand():
  left, right = policy.ReversalDamping(.01), policy.ReversalDamping(.01)
  values = []
  for i in range(300):
    target, effort = .02 * np.sin(i * .15), .6 * np.sin(i * .2)
    a = left.correction(target / 900., 30., effort, False)
    b = right.correction(-target / 900., 30., -effort, False)
    assert abs(a) <= .04 and a == pytest.approx(-b)
    values.append(a)
  assert max(values) > .005
  for _ in range(400):
    v = left.correction(.001, 30., .3, False)
  assert v == 0.


@pytest.mark.parametrize('speed,pressed', [(6., False), (30., True)])
def test_steering_override_and_low_speed_clear_reversal_state(speed, pressed):
  damp = policy.ReversalDamping(.01)
  for i in range(100):
    damp.correction((-1.)**i / 9000., 30., (-1.)**i, False)
  assert damp.recent > 0.
  assert damp.correction(0., speed, .5, pressed) == 0.
  assert damp.correction(.002, 30., -.2, False) == 0.
  assert damp.recent == 0.


def test_inactive_steering_clears_reversal_history():
  _, lac, vm = drive(.02 * np.sin(np.arange(200) * .25), 30.)
  damp = lac.starpilot_extension.policy.reversals
  assert damp.recent > 0.
  drive([0.], 30., active=lambda _: False, state=(lac, vm))
  assert damp.last_curvature is None and damp.recent == 0.


def test_reversal_history_only_arms_at_road_speed_and_fades_out_at_low_speed():
  damp = policy.ReversalDamping(.01)
  for speed in (8., 10.5, 10.9):
    for i in range(50):
      assert damp.correction((-1.)**i * .001, speed, (-1.)**i, False) == 0.
    assert damp.last_curvature is None
  for i in range(50):
    damp.correction((-1.)**i * .001, 12., (-1.)**i, False)
  assert damp.correction(.001, 10., .5, False) != 0.
  assert damp.correction(.001, 7., .5, False) == 0.
  assert damp.last_curvature is None


def test_active_reversal_replay_restores_the_next_command():
  from openpilot.starpilot.flm.controller_replay import capture_snapshot, restore_snapshot

  _, lac, vm = drive(.025 * np.sin(np.arange(300) * .15), 30.)
  assert lac.starpilot_extension.policy.reversals.recent > 0.
  snap = capture_snapshot(lac, vm)
  restored, vm2 = controller()
  restore_snapshot(restored, vm2, snap)
  assert vars(restored.starpilot_extension.policy.reversals) == vars(lac.starpilot_extension.policy.reversals)
  requests = .02 * np.sin(np.arange(120) * .13)
  expected = drive(requests, 30., state=(lac, vm))[0]
  actual = drive(requests, 30., state=(restored, vm2))[0]
  np.testing.assert_array_equal(expected, actual)
