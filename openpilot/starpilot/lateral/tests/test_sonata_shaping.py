"""Sonata controller calibration: bounded, continuous and side/speed scheduled."""

import numpy as np

from openpilot.starpilot.lateral import sonata_shaping as shaping


def test_low_speed_turns_have_no_side_reduction():
  for side in (1.2, -1.2):
    assert shaping.ff_reduction(side, 5.0) == 0.0
    assert np.isclose(shaping.get_ff_scale(side, 0.0, 5.0), shaping.ff_gain(5.0))


def test_right_curves_keep_more_feedforward_and_both_sides_stay_small():
  # The car's own Auto Learn asked for more right-side feed-forward; StarPilot's 26 % right cut drifted wide.
  for v in (14.0, 20.0, 30.0):
    left, right = shaping.ff_reduction(0.8, v), shaping.ff_reduction(-0.8, v)
    assert 0.0 <= right < left <= 0.12


def test_feedforward_gain_follows_the_identified_plant():
  # The identified steady-state gain rises to ~21 m/s and eases off at highway speed; feed-forward mirrors it.
  assert shaping.ff_gain(8.0) > shaping.ff_gain(18.0) > shaping.ff_gain(24.0) < shaping.ff_gain(30.0)
  assert shaping.ff_gain(5.0) < shaping.ff_gain(8.0)  # below ~11 mph feedback and the predictor carry more
  assert shaping.ff_gain(0.0) == shaping.ff_gain(5.0) and shaping.ff_gain(40.0) == shaping.ff_gain(30.0)
  assert all(0.5 < shaping.ff_gain(v) < 1.0 for v in np.linspace(0.0, 40.0, 81))


def test_scales_are_bounded_and_finite():
  for v in np.linspace(0.0, 40.0, 41):
    for a in np.linspace(-3.0, 3.0, 61):
      for j in (-2.0, 0.0, 2.0):
        ff = shaping.get_ff_scale(a, j, v)
        assert np.isfinite(ff) and 0.0 <= ff <= 1.2
      assert 0.75 <= shaping.get_center_taper_scale(a, v) <= 1.0
      assert 0.85 <= shaping.get_center_output_scale(a, v) <= 1.0
      assert 0.29 <= shaping.get_friction_threshold(v, a) <= 0.35


def test_request_smoothing_is_negligible_by_default():
  for v in np.linspace(0.0, 40.0, 41):
    assert 0.0 <= shaping.request_tau(v, 0.0, 0.0) < 0.02


def test_request_smoothing_gates_when_enabled(monkeypatch):
  monkeypatch.setattr(shaping, 'SONATA_REQUEST_TAU', [0.0, 0.12, 0.18])
  assert shaping.request_tau(8.0, 0.0, 0.0) == 0.0
  assert shaping.request_tau(30.0, 0.0, 0.0) > 0.1
  assert shaping.request_tau(30.0, 1.0, 0.0) == 0.0  # curve
  assert shaping.request_tau(30.0, 0.0, 1.0) == 0.0  # turn-in / unwind
  assert shaping.request_tau(30.0, 0.0, 0.0, 0.2) == 0.0  # real manoeuvre


def test_gains_are_bounded_schedules():
  kp, ki, kd = zip(*(shaping.gains(v) for v in (0, 10, 20, 30, 40)), strict=True)
  assert all(0.5 < k < 3.0 for k in kp) and all(0.3 < k < 0.8 for k in ki) and all(k == 0.0 for k in kd)
  assert list(kp) == sorted(kp, reverse=True)  # low speed leans on feedback (with the response predictor)
