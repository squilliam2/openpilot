"""Sonata controller calibration: bounded, continuous and side/speed scheduled."""

import numpy as np

from openpilot.starpilot.lateral import sonata_shaping as shaping


def test_low_speed_turns_have_no_side_reduction():
  for side in (1.2, -1.2):
    assert shaping.ff_reduction(side, 5.0) == 0.0
    assert np.isclose(shaping.get_ff_scale(side, 0.0, 5.0), shaping.ff_gain(5.0))


def test_left_and_right_are_nearly_symmetric():
  # The identified steering is symmetric; StarPilot's 9 % / 26 % split made right curves drift wide.
  for v in (14.0, 20.0, 30.0):
    assert abs(shaping.ff_reduction(0.8, v) - shaping.ff_reduction(-0.8, v)) < 0.015


def test_feedforward_gain_follows_the_identified_plant():
  # Steady-state steering gain at speed exceeds the learned factor, so feedforward is trimmed there.
  assert shaping.ff_gain(5.0) == shaping.ff_gain(8.0) == 0.90
  assert 0.6 < shaping.ff_gain(18.0) < shaping.ff_gain(30.0) < shaping.ff_gain(8.0)
  assert shaping.ff_gain(40.0) == shaping.ff_gain(30.0)


def test_scales_are_bounded_and_finite():
  for v in np.linspace(0.0, 40.0, 41):
    for a in np.linspace(-3.0, 3.0, 61):
      for j in (-2.0, 0.0, 2.0):
        ff = shaping.get_ff_scale(a, j, v)
        assert np.isfinite(ff) and 0.0 <= ff <= 1.2
      assert 0.85 <= shaping.get_center_taper_scale(a, v) <= 1.0
      assert 0.95 <= shaping.get_center_output_scale(a, v) <= 1.0
      assert 0.29 <= shaping.get_friction_threshold(v, a) <= 0.35


def test_request_smoothing_is_off_by_default():
  for v in np.linspace(0.0, 40.0, 41):
    assert shaping.request_tau(v, 0.0, 0.0) == 0.0


def test_request_smoothing_gates_when_enabled(monkeypatch):
  monkeypatch.setattr(shaping, 'SONATA_REQUEST_TAU', [0.0, 0.12, 0.18])
  assert shaping.request_tau(8.0, 0.0, 0.0) == 0.0
  assert shaping.request_tau(30.0, 0.0, 0.0) > 0.1
  assert shaping.request_tau(30.0, 1.0, 0.0) == 0.0  # curve
  assert shaping.request_tau(30.0, 0.0, 1.0) == 0.0  # turn-in / unwind
  assert shaping.request_tau(30.0, 0.0, 0.0, 0.2) == 0.0  # real manoeuvre


def test_gains_are_monotonic_schedules():
  kp, ki, kd = zip(*(shaping.gains(v) for v in (0, 10, 20, 30, 40)), strict=True)
  assert all(k > 0 for k in kp) and kd[0] == 0.0 and kd[-1] > 0.0
  assert list(ki) == sorted(ki, reverse=True)
  assert list(kp) == sorted(kp)  # firmer feedback at speed carries what the trimmed feedforward no longer does
