"""Sonata controller calibration: bounded, continuous and side/speed scheduled."""

import numpy as np

from openpilot.starpilot.lateral import sonata_shaping as shaping


def test_low_speed_turns_have_no_side_reduction():
  for side in (1.2, -1.2):
    assert shaping.ff_reduction(side, 5.0) == 0.0
    assert np.isclose(shaping.get_ff_scale(side, 0.0, 5.0), shaping.ff_gain(5.0) * shaping.turn_demand_scale(side, 5.0))


def test_right_curves_keep_more_feedforward_and_both_sides_stay_small():
  # The car's own Auto Learn asked for more right-side feed-forward; StarPilot's 26 % right cut drifted wide.
  for v in (14.0, 20.0, 30.0):
    left, right = shaping.ff_reduction(0.8, v), shaping.ff_reduction(-0.8, v)
    assert 0.0 <= right < left <= 0.12


def test_feedforward_gain_is_a_bounded_speed_schedule():
  # Round 6: full feed-forward around 18 mph (where the identified plant gain peaks relative to the learned factor),
  # less at highway speed where feedback and the plant's higher gain carry it.
  assert shaping.ff_gain(8.0) > shaping.ff_gain(18.0) > shaping.ff_gain(24.0) < shaping.ff_gain(30.0)
  assert shaping.ff_gain(0.0) == shaping.ff_gain(5.0) and shaping.ff_gain(40.0) == shaping.ff_gain(30.0)
  assert all(0.45 < shaping.ff_gain(v) < 1.1 for v in np.linspace(0.0, 40.0, 81))


def test_scales_are_bounded_and_finite():
  for v in np.linspace(0.0, 40.0, 41):
    for a in np.linspace(-3.0, 3.0, 61):
      for j in (-2.0, 0.0, 2.0):
        ff = shaping.get_ff_scale(a, j, v)
        # Up to ~1.6x only in real low-speed turns (turn torque boost); the EPS torque limit still caps the output.
        assert np.isfinite(ff) and 0.0 <= ff <= 1.7
        if abs(a) < 0.5:
          assert ff <= 1.3
      assert 0.70 <= shaping.get_center_taper_scale(a, v) <= 1.0  # Dec 5 tune: up to ~26 % near center at highway speed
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
  assert all(0.5 < k < 3.0 for k in kp) and all(0.2 < k < 0.8 for k in ki) and all(0.0 <= k < 0.06 for k in kd)
  assert kp[0] == max(kp)  # crawling leans on feedback (with the response predictor)
  assert kd[0] < 0.01 and kd[1] < 0.01  # only light derivative action below ~22 mph, where the measured rate is noisiest


def test_turn_demand_boost_adds_torque_only_in_real_turns():
  low = shaping.SONATA_TURN_DEMAND_LAT - 3 * shaping.SONATA_TURN_DEMAND_LAT_WIDTH
  for v in np.linspace(0.0, 40.0, 41):
    boost = float(np.interp(v, shaping.SONATA_TURN_DEMAND_SPEEDS, shaping.SONATA_TURN_DEMAND_BOOST))
    assert 0.0 <= boost <= 1.0
    scales = [shaping.turn_demand_scale(a, v) for a in np.linspace(0.0, 4.0, 81)]
    assert all(1.0 <= s <= 1.0 + boost + 1e-9 for s in scales)
    assert scales == sorted(scales)  # more request, never less torque
    assert shaping.turn_demand_scale(-2.0, v) == shaping.turn_demand_scale(2.0, v)  # same both directions
    for a in np.linspace(0.0, max(low, 0.0), 10):
      assert shaping.turn_demand_scale(a, v) <= 1.0 + 0.05 * boost  # lane keeping and centering unchanged


def test_setpoint_echo_smoothing_is_a_bounded_blend():
  for v in np.linspace(0.0, 40.0, 81):
    assert 0.0 <= shaping.expected_smoothing(v) <= 1.0


def test_steering_strength_set_points_fit_the_live_learning_check():
  """flm/runtime_adapter_registry.baseline_values takes at most 32 numbers: 7 plus 4 per set point (speed and value
  for the proportional and catch-up tables), so at most 6 set points. 8 made every Sonata controller test fail."""
  from openpilot.starpilot.flm.runtime_adapter_registry import BASELINE_MAX
  n = len(shaping.SONATA_GAIN_SPEEDS)
  assert len(shaping.SONATA_KP) == len(shaping.SONATA_KI) == len(shaping.SONATA_KD) == n
  assert 7 + 4 * n <= BASELINE_MAX
  assert list(shaping.SONATA_GAIN_SPEEDS) == sorted(set(shaping.SONATA_GAIN_SPEEDS))
