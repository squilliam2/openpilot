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

SONATA_BASE_LAT_ACCEL_FACTOR_MULT = 0.994

# Speed-scheduled PID (m/s breakpoints). Values below come from the closed-loop optimisation on the
# identified Sonata Hybrid plant (see SONATA.md: 23 logged segments, frequency-response validated), scored
# jointly against the owner's actual StarPilot setup across 3-83 mph and straight/curved/S/weaving roads.
SONATA_GAIN_SPEEDS = [0.0, 10.0, 20.0, 30.0]
SONATA_KP = [0.835, 0.893, 0.983, 1.093]
SONATA_KI = [0.551, 0.496, 0.419, 0.386]
SONATA_KD = [0.0, 0.0, 0.029, 0.058]

# Feedforward reduction, faded out at low speed. The identified steering is symmetric, so left and
# right are now nearly equal (StarPilot's right side cut 26 % and right curves drifted wide).
SONATA_FF_SPEEDS = [5.0, 9.0, 14.0, 20.0, 27.0]
SONATA_FF_REDUCTION_LEFT = [0.0, 0.012, 0.086, 0.098, 0.110]
SONATA_FF_REDUCTION_RIGHT = [0.0, 0.015, 0.076, 0.091, 0.098]
# Speed-dependent feedforward gain. The identified steering plant's torque->lateral-accel gain
# changes with speed while the learned factor is a single number; this table carries the difference.
SONATA_FF_GAIN_SPEEDS = [8.0, 18.0, 30.0]
# The car's steady-state gain at speed is ~1.3-1.5x what the learned factor implies (logged highway
# feedforward is only 35-65 % of the request with good tracking), so full feedforward overshoots and
# the model corrects back: ping-pong. Feedback (KP/KI above) carries the rest.
SONATA_FF_GAIN = [0.90, 0.650, 0.752]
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

# Request smoothing near center. Off: with the car's real response modelled, any smoothing lag made
# the model's lane-keeping loop overshoot more (highway ping-pong +12 % at 0.28 s). The mechanism stays
# for experiments; keep Highway Smoothing at 0 % with this controller.
SONATA_REQUEST_TAU_SPEEDS = [12.0, 20.0, 28.0]
SONATA_REQUEST_TAU = [0.0, 0.0, 0.0]
SONATA_REQUEST_CENTER_LAT = [0.237, 0.554]
SONATA_REQUEST_JERK = [0.284, 0.681]
# A real manoeuvre moves the request away from its smoothed value much faster
# than model jitter (~0.02 m/s^2 RMS); bypass the filter for those.
SONATA_REQUEST_DEVIATION = [0.03, 0.08]

# Low-speed response predictor (a Smith predictor on the identified steering plant). Below ~10 mph most of
# the car's response to steering torque arrives through a slow (~1 s) path after a ~0.12 s dead time, so the
# feedback kept pushing for response that was already on its way, then overshot: slow wander and wobble.
# The feedback now sees the measured lateral accel plus what the identified plant says is still coming from
# torque already sent. Simulated as implemented here on the identified plant (2-83 mph, five road shapes,
# ten plant variants incl. +-30 % gain, +0.08 s delay and a 0.6-1.8x slow path): below 10 mph centering
# error -11 to -46 %, wobble -34 to -63 %, tracking error -18 to -53 %; 10-16 mph blends it out (centering
# -7 to -14 %); from 16 mph up it is off, so nothing changes there; no new instability. Weight 0 disables it.
SONATA_PREDICTOR_SPEEDS = [4.5, 7.0]
SONATA_PREDICTOR_WEIGHT = [1.0, 0.0]
# Identified torque -> lateral-accel plant (frequency-response fit, 23 logged segments, Nov 30):
# [fast-path gain, fast-path tau (s), slow-path gain, slow-path tau (s), dead time (s)], below 21 m/s and from 31 m/s.
SONATA_PLANT_MID = [0.42787197715050634, 6.635198443483153e-07, 3.540521284160145, 1.064050434358237, 0.12074471096458399]
SONATA_PLANT_HIGH = [0.5861790360476435, 3.958305098975342e-06, 2.7592119180995818, 1.0022862535935404, 0.1542331426674396]
# Steady-state gain (m/s^2 per unit torque) by speed; the last two follow the fitted paths.
SONATA_PLANT_DC_SPEEDS = [5.0, 12.0, 21.0, 31.0]
SONATA_PLANT_DC = [2.1, 2.4, SONATA_PLANT_MID[0] + SONATA_PLANT_MID[2], SONATA_PLANT_HIGH[0] + SONATA_PLANT_HIGH[2]]
PREDICTOR_MAX_DELAY_FRAMES = 64


def predictor_weight(v_ego: float) -> float:
  return float(np.interp(max(float(v_ego), 0.0), SONATA_PREDICTOR_SPEEDS, SONATA_PREDICTOR_WEIGHT))


def plant_parameters(v_ego: float) -> tuple[float, float, float, float, float]:
  """(fast gain, fast tau, slow gain, slow tau, dead time) of the identified plant at this speed."""
  v = max(float(v_ego), 0.0)
  w = min(max((v - 21.0) / 10.0, 0.0), 1.0)
  fast, fast_tau, slow, slow_tau, delay = [(1.0 - w) * m + w * h for m, h in zip(SONATA_PLANT_MID, SONATA_PLANT_HIGH, strict=True)]
  scale = float(np.interp(v, SONATA_PLANT_DC_SPEEDS, SONATA_PLANT_DC)) / (fast + slow)
  return fast * scale, max(fast_tau, 0.02), slow * scale, slow_tau, delay


class ResponsePredictor:
  """Lateral accel still to come from torque already sent: undelayed model minus delayed model."""

  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.history = [0.0] * PREDICTOR_MAX_DELAY_FRAMES
    self.delayed_fast = self.delayed_slow = 0.0
    self.now_fast = self.now_slow = 0.0

  def step(self, torque: float, v_ego: float) -> float:
    fast, fast_tau, slow, slow_tau, delay = plant_parameters(v_ego)
    self.history.append(float(torque))
    self.history.pop(0)
    delayed = self.history[-1 - min(int(round(delay / self.dt)), len(self.history) - 1)]
    fast_alpha = min(self.dt / fast_tau, 1.0)
    slow_alpha = self.dt / slow_tau
    self.delayed_fast += (fast * delayed - self.delayed_fast) * fast_alpha
    self.delayed_slow += (slow * delayed - self.delayed_slow) * slow_alpha
    self.now_fast += (fast * torque - self.now_fast) * fast_alpha
    self.now_slow += (slow * torque - self.now_slow) * slow_alpha
    return (self.now_fast + self.now_slow) - (self.delayed_fast + self.delayed_slow)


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


def ff_gain(v_ego: float) -> float:
  return float(np.interp(max(float(v_ego), 0.0), SONATA_FF_GAIN_SPEEDS, SONATA_FF_GAIN))


def get_ff_scale(desired_lateral_accel: float, desired_lateral_jerk: float, v_ego: float) -> float:
  if desired_lateral_accel == 0.0:
    return ff_gain(v_ego)
  abs_accel = abs(desired_lateral_accel)
  onset = _sigmoid((abs_accel - SONATA_FF_ONSET) / SONATA_FF_ONSET_WIDTH)
  cutoff = _sigmoid((SONATA_FF_CUTOFF - abs_accel) / SONATA_FF_CUTOFF_WIDTH)
  base_reduction = ff_reduction(desired_lateral_accel, v_ego) * onset * cutoff
  phase = math.tanh((desired_lateral_accel * desired_lateral_jerk) / SONATA_PHASE_SCALE)
  low_speed = _low_speed_factor(v_ego)
  turn_in = 1.0 + _side(desired_lateral_accel, SONATA_TURN_IN_BOOST_LEFT, SONATA_TURN_IN_BOOST_RIGHT) * max(phase, 0.0) * low_speed
  unwind = 1.0 - (_side(desired_lateral_accel, SONATA_UNWIND_TAPER_LEFT, SONATA_UNWIND_TAPER_RIGHT) *
                  max(-phase, 0.0) * (0.35 + 0.65 * low_speed))
  return (1.0 - base_reduction) * turn_in * max(unwind, 0.0) * ff_gain(v_ego)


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
