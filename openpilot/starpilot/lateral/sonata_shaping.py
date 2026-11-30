"""Sonata controller calibration for the 2020-2023 Hyundai Sonata Hybrid.

Pure math only. Values were derived from recorded drives of a 2022 Sonata Hybrid
Limited (stock-size Michelin CrossClimate 2 tires) running the StarPilot
controller with live torque learning:

* Above ~12 m/s, steady-curve tracking was already within 2 % of the request, so
  the original StarPilot left/right feedforward asymmetry is kept at speed.
* Below ~12 m/s, right turns reached only ~85 % of the requested lateral
  acceleration and left turns ~94 %. The fixed 26 %/9 % feedforward reductions
  are therefore faded out at low speed and the integrator is stronger there.
* On straights the request itself carried most of the 0.5-2 Hz content that the
  wheel followed (wheel "ping-pong"), so the request is gently low-passed near
  center at speed instead of relying on Highway Smoothing. Curves, turn-in and
  unwinding bypass the filter.
* The 14 % output taper near center reduced centering authority; it is cut to
  4 %, with light derivative damping on the measured lateral acceleration rate.
"""

import math

import numpy as np

from openpilot.starpilot.lateral.torque_shaping import get_standard_friction_threshold

SONATA_BASE_LAT_ACCEL_FACTOR_MULT = 1.05

# Speed-scheduled PID (m/s breakpoints).
SONATA_GAIN_SPEEDS = [0.0, 10.0, 20.0, 30.0]
SONATA_KP = [0.6, 0.6, 0.62, 0.65]
SONATA_KI = [0.5, 0.45, 0.38, 0.35]
SONATA_KD = [0.0, 0.0, 0.02, 0.04]

# Side-dependent feedforward reduction, faded out at low speed.
SONATA_FF_SPEEDS = [5.0, 9.0, 14.0, 20.0, 27.0]
SONATA_FF_REDUCTION_LEFT = [0.0, 0.01, 0.07, 0.08, 0.09]
SONATA_FF_REDUCTION_RIGHT = [0.0, 0.04, 0.20, 0.24, 0.26]
SONATA_FF_ONSET = 0.18
SONATA_FF_ONSET_WIDTH = 0.08
SONATA_FF_CUTOFF = 1.35
SONATA_FF_CUTOFF_WIDTH = 0.40

SONATA_TRANSITION_SPEED = 8.0
SONATA_PHASE_SCALE = 0.12
SONATA_TURN_IN_BOOST_LEFT = 0.12
SONATA_TURN_IN_BOOST_RIGHT = 0.10
SONATA_UNWIND_TAPER_LEFT = 0.18
SONATA_UNWIND_TAPER_RIGHT = 0.10

SONATA_CENTER_TAPER_MAX = 0.06
SONATA_CENTER_TAPER_LAT = 0.16
SONATA_CENTER_TAPER_LAT_WIDTH = 0.025
SONATA_CENTER_TAPER_SPEED = 22.0
SONATA_CENTER_TAPER_SPEED_WIDTH = 2.5
SONATA_LOW_SPEED_CENTER_TAPER_MAX = 0.08
SONATA_LOW_SPEED_CENTER_TAPER_LAT = 0.10
SONATA_LOW_SPEED_CENTER_TAPER_LAT_WIDTH = 0.02
SONATA_LOW_SPEED_CENTER_TAPER_SPEED_MAX = 7.5
SONATA_LOW_SPEED_CENTER_TAPER_SPEED_WIDTH = 1.0
SONATA_CENTER_OUTPUT_TAPER_MAX = 0.04
SONATA_CENTER_OUTPUT_TAPER_LAT = 0.18
SONATA_CENTER_OUTPUT_TAPER_LAT_WIDTH = 0.05
SONATA_CENTER_OUTPUT_TAPER_SPEED = 12.5
SONATA_CENTER_OUTPUT_TAPER_SPEED_WIDTH = 2.5

SONATA_CHATTER_THRESHOLD_SPEED_BP = [0.0, 4.5, 7.5, 11.0, 20.0]
SONATA_CHATTER_THRESHOLD_BUMP = [0.02, 0.04, 0.04, 0.02, 0.0]
SONATA_CHATTER_THRESHOLD_CENTER = 0.20
SONATA_CHATTER_THRESHOLD_CENTER_WIDTH = 0.05

# Request smoothing near center (replaces Highway Smoothing for this controller).
SONATA_REQUEST_TAU_SPEEDS = [12.0, 20.0, 28.0]
SONATA_REQUEST_TAU = [0.0, 0.12, 0.18]
SONATA_REQUEST_CENTER_LAT = [0.30, 0.70]
SONATA_REQUEST_JERK = [0.25, 0.6]
# A real manoeuvre moves the request away from its smoothed value much faster
# than model jitter (~0.02 m/s^2 RMS); bypass the filter for those.
SONATA_REQUEST_DEVIATION = [0.03, 0.08]


def _sigmoid(x: float) -> float:
  if x >= 0.0:
    return 1.0 / (1.0 + math.exp(-x))
  z = math.exp(x)
  return z / (1.0 + z)


def _side(desired_lateral_accel: float, left: float, right: float) -> float:
  return left if desired_lateral_accel >= 0.0 else right


def _low_speed_factor(v_ego: float) -> float:
  return 1.0 / (1.0 + (max(v_ego, 0.0) / SONATA_TRANSITION_SPEED) ** 2)


def gains(v_ego: float) -> tuple[float, float, float]:
  v = max(float(v_ego), 0.0)
  return (float(np.interp(v, SONATA_GAIN_SPEEDS, SONATA_KP)), float(np.interp(v, SONATA_GAIN_SPEEDS, SONATA_KI)),
          float(np.interp(v, SONATA_GAIN_SPEEDS, SONATA_KD)))


def ff_reduction(desired_lateral_accel: float, v_ego: float) -> float:
  table = SONATA_FF_REDUCTION_LEFT if desired_lateral_accel >= 0.0 else SONATA_FF_REDUCTION_RIGHT
  return float(np.interp(max(v_ego, 0.0), SONATA_FF_SPEEDS, table))


def get_ff_scale(desired_lateral_accel: float, desired_lateral_jerk: float, v_ego: float) -> float:
  if desired_lateral_accel == 0.0:
    return 1.0
  abs_accel = abs(desired_lateral_accel)
  onset = _sigmoid((abs_accel - SONATA_FF_ONSET) / SONATA_FF_ONSET_WIDTH)
  cutoff = _sigmoid((SONATA_FF_CUTOFF - abs_accel) / SONATA_FF_CUTOFF_WIDTH)
  base_reduction = ff_reduction(desired_lateral_accel, v_ego) * onset * cutoff
  phase = math.tanh((desired_lateral_accel * desired_lateral_jerk) / SONATA_PHASE_SCALE)
  low_speed = _low_speed_factor(v_ego)
  turn_in = 1.0 + _side(desired_lateral_accel, SONATA_TURN_IN_BOOST_LEFT, SONATA_TURN_IN_BOOST_RIGHT) * max(phase, 0.0) * low_speed
  unwind = 1.0 - (_side(desired_lateral_accel, SONATA_UNWIND_TAPER_LEFT, SONATA_UNWIND_TAPER_RIGHT) *
                  max(-phase, 0.0) * (0.35 + 0.65 * low_speed))
  return (1.0 - base_reduction) * turn_in * max(unwind, 0.0)


def get_center_taper_scale(desired_lateral_accel: float, v_ego: float) -> float:
  abs_accel = abs(desired_lateral_accel)
  reduction = (SONATA_CENTER_TAPER_MAX *
               _sigmoid((v_ego - SONATA_CENTER_TAPER_SPEED) / SONATA_CENTER_TAPER_SPEED_WIDTH) *
               _sigmoid((SONATA_CENTER_TAPER_LAT - abs_accel) / SONATA_CENTER_TAPER_LAT_WIDTH))
  reduction += (SONATA_LOW_SPEED_CENTER_TAPER_MAX *
                _sigmoid((SONATA_LOW_SPEED_CENTER_TAPER_SPEED_MAX - v_ego) / SONATA_LOW_SPEED_CENTER_TAPER_SPEED_WIDTH) *
                _sigmoid((SONATA_LOW_SPEED_CENTER_TAPER_LAT - abs_accel) / SONATA_LOW_SPEED_CENTER_TAPER_LAT_WIDTH))
  return 1.0 - reduction


def get_center_output_scale(desired_lateral_accel: float, v_ego: float) -> float:
  weight = (_sigmoid((v_ego - SONATA_CENTER_OUTPUT_TAPER_SPEED) / SONATA_CENTER_OUTPUT_TAPER_SPEED_WIDTH) *
            _sigmoid((SONATA_CENTER_OUTPUT_TAPER_LAT - abs(desired_lateral_accel)) / SONATA_CENTER_OUTPUT_TAPER_LAT_WIDTH))
  return 1.0 - SONATA_CENTER_OUTPUT_TAPER_MAX * weight


def get_friction_threshold(v_ego: float, desired_lateral_accel: float) -> float:
  bump = np.interp(max(v_ego, 0.0), SONATA_CHATTER_THRESHOLD_SPEED_BP, SONATA_CHATTER_THRESHOLD_BUMP)
  center = _sigmoid((SONATA_CHATTER_THRESHOLD_CENTER - abs(desired_lateral_accel)) / SONATA_CHATTER_THRESHOLD_CENTER_WIDTH)
  return float(get_standard_friction_threshold(v_ego) + bump * center)


def request_tau(v_ego: float, requested_lateral_accel: float, raw_jerk: float, deviation: float = 0.0) -> float:
  """Low-pass time constant for the lateral request; zero in curves and turn transitions."""
  base = float(np.interp(max(v_ego, 0.0), SONATA_REQUEST_TAU_SPEEDS, SONATA_REQUEST_TAU))
  center = float(np.interp(abs(requested_lateral_accel), SONATA_REQUEST_CENTER_LAT, [1.0, 0.0]))
  steady = float(np.interp(abs(raw_jerk), SONATA_REQUEST_JERK, [1.0, 0.0]))
  settled = float(np.interp(abs(deviation), SONATA_REQUEST_DEVIATION, [1.0, 0.0]))
  return base * center * steady * settled
