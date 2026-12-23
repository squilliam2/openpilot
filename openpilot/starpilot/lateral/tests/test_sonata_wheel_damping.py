"""The force against the wheel's own speed (sonata_shaping.SONATA_WHEEL_DAMPING) in the real controller."""
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.tests.test_sonata_road_law import controller

ROAD = [20.0, 25.0, 30.0, 35.0]


@pytest.mark.parametrize('v_ego', ROAD)
def test_it_pushes_against_the_movement_and_is_nothing_at_rest(v_ego):
  assert shaping.wheel_damping(0.0, v_ego) == 0.0
  assert 0.0 < shaping.wheel_damping(0.5, v_ego) == -shaping.wheel_damping(-0.5, v_ego)


@pytest.mark.parametrize('v_ego', ROAD)
def test_it_is_limited(v_ego):
  assert shaping.wheel_damping(100.0, v_ego) == shaping.wheel_damping(1e9, v_ego) == shaping.SONATA_WHEEL_DAMPING_LIMIT


def test_parking_and_slow_turns_are_untouched():
  assert all(shaping.wheel_damping(3.0, v_ego) == 0.0 for v_ego in np.linspace(0.0, shaping.SONATA_ROAD_SPEEDS[0], 12))


def test_the_window_is_short():
  # A 2 Hz filter let a loose wheel swing by itself at 2 Hz; the movement over 0.05 s did not.
  assert shaping.SONATA_WHEEL_DAMPING_FRAMES * 0.01 <= 0.05


def command(monkeypatch, angles, v_ego=27.0, request=0.0, pressed=False, on=True):
  """The controller's output for a wheel that is where `angles` says, 100 Hz."""
  if not on:
    monkeypatch.setattr(shaping, 'wheel_damping', lambda jerk, v: 0.0)
  lac, vm = controller()
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  out = []
  for angle in angles:
    cs = structs.CarState.new_message(vEgo=v_ego, steeringAngleDeg=float(angle), steeringPressed=pressed)
    lac.reported_steering_torque = out[-1] if out else 0.0
    out.append(lac.update(True, cs, vm, params, False, request / v_ego ** 2, False, 0.3)[0])
  monkeypatch.undo()
  return np.array(out)


STILL, MOVING = np.zeros(60), np.r_[np.zeros(40), 0.02 * np.arange(1, 21)]  # 2 deg/s


@pytest.mark.parametrize('side', [-1.0, 1.0])
def test_the_command_holds_a_moving_wheel_back(monkeypatch, side):
  change = command(monkeypatch, side * MOVING) - command(monkeypatch, side * MOVING, on=False)
  assert np.all(change[:40] == 0.0) and abs(change[-1]) > 0.005
  # The other way round than a request for the turn the wheel is moving into.
  into = np.sign(command(monkeypatch, STILL + 1.0)[-1] - command(monkeypatch, STILL)[-1])  # what a wheel too far on this side gets
  assert np.sign(change[-1]) == side * into


@pytest.mark.parametrize('v_ego', ROAD)
def test_alone_it_never_moves_a_resting_wheel(monkeypatch, v_ego):
  """However fast the wheel turned, the force stays below the 30 to 36 of 384 this wheel needs to break loose."""
  fast = np.r_[np.zeros(40), 0.5 * np.arange(1, 21)]  # 50 deg/s
  change = command(monkeypatch, fast, v_ego) - command(monkeypatch, fast, v_ego, on=False)
  assert 0.0 < np.max(np.abs(change)) < 30.0 / 384.0


def test_never_against_the_driver(monkeypatch):
  np.testing.assert_array_equal(command(monkeypatch, MOVING, pressed=True), command(monkeypatch, MOVING, pressed=True, on=False))
