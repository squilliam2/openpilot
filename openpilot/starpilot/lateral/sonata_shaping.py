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
* Near-center tapers (feedforward and output) and light derivative damping on the
  measured lateral acceleration rate were first set by hand from those drives and
  have since been re-fit in the closed-loop simulator (SONATA.md); the constants
  below are the current values.
"""

import math

import numpy as np

from openpilot.starpilot.lateral.torque_shaping import get_standard_friction_threshold

SONATA_BASE_LAT_ACCEL_FACTOR_MULT = 1.07455

# Round 5 tune (Dec 1). Every value below comes from a joint optimization in the simulator built on the
# identified Sonata Hybrid plant (SONATA.md), scored worst-area-first against the owner's StarPilot setup
# (with its learned Auto Learn values) over 1-90 mph, straights, curves, S-bends, weaving roads, intersection
# turns and road crown, on four plant variants; validated on ten more (+-30 % gain, +0.08 s delay, slow path
# 0.6-1.8x and combinations). Low speed leans on feedback plus the response predictor rather than
# feed-forward; derivative action turned out not to help at any speed.
SONATA_GAIN_SPEEDS = [0.0, 3.0, 10.0, 17.0, 25.0]
SONATA_KP = [2.1282307, 1.2707041352, 0.558550338, 1.4, 1.1]  # 1.72 at 38 mph let a loose wheel swing on by itself
SONATA_KI = [0.21674016627243745, 0.5387907456, 0.30592276715000005, 0.3760925, 0.3760925]
SONATA_KD = [0.00375, 0.00292532292, 0.00495549702648, 0.0, 0.0]

# Road law (Dec 22). At road speeds the controller is openpilot's standard torque law: full feed-forward, no center tapers,
# the error taken from the delayed request itself. The proportional gain is 0.7-0.9 times openpilot's up to 60 mph (more let a
# loose steering swing on by itself) and firmer above (1.3 times at 70 mph). The integral is firmer everywhere (0.35, openpilot
# 0.15): it holds the car on its line against road crown and wind; the weave does not depend on it.
# Weight 0 below the first speed (the low-speed tune above), 1 from the second.
SONATA_ROAD_SPEEDS = [11.0, 17.0]
# Full friction help from this error on (m/s^2, at the speeds below; StarPilot 0.3, openpilot 0.2). 0.2 with a gain of 1.29 from
# 56 mph up left little reserve at 75-90 mph: a steering that sticks 40 % less than this one does today could keep shaking
# (SONATA.md, Dec 22). Up to 65 mph the full help comes later: small errors then leave the wheel at rest instead of sending it
# back and forth, and a loose wheel starts to swing by itself first at 40 to 50 mph.
SONATA_ROAD_FRICTION_THRESHOLD = [0.45, 0.4, 0.3]
SONATA_ROAD_FRICTION_SPEEDS = [22.0, 29.0, 33.0]
SONATA_ROAD_JERK_GAIN = 0.1
SONATA_ROAD_REQUEST_TAU = 0.0  # longer swings further past the new lane and adds sway, shorter works the motor harder
# Help past the steering's friction in the direction the request is moving. This car's wheel sticks: it waits, then
# jumps, so a steady turn-in or unwind became a staircase. The help is full once the request has moved this far
# (m/s^2 of lateral acceleration, by speed) in one direction, so jitter around a constant request adds nothing lasting.
SONATA_FOLLOW_SPEEDS = [3.0, 6.0, 10.0, 17.0, 27.0]
SONATA_FOLLOW_TRAVEL = [0.03, 0.06, 0.14, 0.1375, 0.22]
SONATA_FOLLOW_SHARE = [0.0, 0.0, 0.0, 0.4, 0.8]  # none below 22 mph: there it brings the wheel closer to rocking
SONATA_FOLLOW_FADE_S = 0.2  # it fades once the request stands still, or the car would sit beside its line after a curve
# Force against the wheel's own speed at road speeds. This wheel sticks, breaks loose and runs past the place it was sent to; the
# way back was most of its small back-and-forth. This stops it sooner. The speed is what the wheel moved in the last 0.05 s: a
# slower filter answers too late, and a loose wheel then swings by itself at 2 Hz (SONATA.md, Dec 23).
SONATA_WHEEL_DAMPING_SPEEDS = [17.0, 22.0, 29.0, 34.0]
SONATA_WHEEL_DAMPING = [0.15, 0.2, 0.2, 0.15]  # m/s^2 of lateral acceleration per m/s^3; zeros = off
SONATA_WHEEL_DAMPING_FRAMES = 5
SONATA_WHEEL_DAMPING_LIMIT = 0.2  # m/s^2
# Share of the request held back in bends. On the recorded drives the earlier tune delivered about 95 % of a bend's request,
# and the driving models, the big one most of all, cut bends to the inside. Following them in full put the car over the
# inner line in two 48 mph bends in simulation. More than this makes it run wide in strong bends (SONATA.md, Dec 22).
SONATA_BEND_EASE = 0.03
SONATA_BEND_EASE_LAT = [0.6, 1.2]  # m/s^2 of requested lateral acceleration; from 0.2 on, the car ran wide where a bend begins and ends

# Feedforward reduction in curves, faded out at low speed. Right curves keep more feed-forward (the car's
# own Auto Learn found the same: +4.5 % right gain on the StarPilot controller).
SONATA_FF_SPEEDS = [5.0, 9.0, 14.0, 20.0, 27.0]
SONATA_FF_REDUCTION_LEFT = [0.0, 0.0037398337270415794, 0.024531993644574812, 0.01976136658290128, 0.05067039]
SONATA_FF_REDUCTION_RIGHT = [0.0, 0.0017419437566775, 0.022616108368689505, 0.012535509499999998, 0.0122293]
# Speed-dependent feedforward gain. The identified steering plant's torque->lateral-accel gain
# changes with speed while the learned factor is a single number; this table carries the difference.
SONATA_FF_GAIN_SPEEDS = [5.0, 8.0, 12.0, 18.0, 24.0, 30.0]
# The car's steady-state gain at speed is ~1.3-1.5x what the learned factor implies, so full feed-forward
# overshoots and the model corrects back (ping-pong); feedback carries the rest.
SONATA_FF_GAIN = [0.839475, 0.76093365576, 0.94353475, 0.71726932992, 0.65060056104192, 0.6718376693787348]
SONATA_FF_ONSET = 0.18
SONATA_FF_ONSET_WIDTH = 0.08
SONATA_FF_CUTOFF = 1.35
SONATA_FF_CUTOFF_WIDTH = 0.40

SONATA_TRANSITION_SPEED = 8.0
SONATA_PHASE_SCALE = 0.12
SONATA_TURN_IN_BOOST_LEFT = 0.18506745645
SONATA_TURN_IN_BOOST_RIGHT = 0.055465380653503545
SONATA_UNWIND_TAPER_LEFT = 0.13893541759256847
SONATA_UNWIND_TAPER_RIGHT = 0.0
# Turn demand boost: extra feedforward only when the request is a real turn (well above lane-keeping
# levels), so torque builds toward the EPS limit as fast as the torque rate allows. It is zero below
# about SONATA_TURN_DEMAND_LAT, so centering and straight-road behavior are unchanged.
SONATA_TURN_DEMAND_SPEEDS = [2.0, 5.0, 9.0, 14.0, 22.0, 32.0]
SONATA_TURN_DEMAND_BOOST = [0.58578685, 0.18702618481107, 0.03859648048, 0.0026071756200000003, 0.013488074500372307, 0.00328536]
SONATA_TURN_DEMAND_LAT = 0.919080875
# Share of the turn demand boost dropped while the request is unwinding (0 = kept through the exit).
SONATA_TURN_DEMAND_UNWIND_CUT = 0.125
SONATA_TURN_DEMAND_LAT_WIDTH = 0.2
# The boost only follows a turn the driving model already asks for; it never starts one. It is also off while the
# driver is touching the wheel and for this long afterwards, so it never adds force against the driver.
SONATA_TURN_DEMAND_PRESS_HOLD = 1.0
# Setpoint echo smoothing. The predictive setpoint is the request from one actuator delay ago plus the filtered
# request jerk times the delay. A sudden 20 Hz jump in the model's request (the camera bounce after a speed bump)
# therefore comes back one delay later as a sharp jump of almost the same size, because the delayed request jumps
# at once while the filtered jerk only falls slowly. In the owner's drive (Nov 30, 13 mph bump) those echoes made
# the steering torque swing every 0.1-0.2 s for ~2 s. Blending the delayed request through the same filter as
# the jerk removes the echo (0 = StarPilot's setpoint, 1 = fully smoothed), scheduled by speed.
SONATA_EXPECTED_SMOOTH_SPEEDS = [3.0, 8.0, 14.0, 25.0]
SONATA_EXPECTED_SMOOTH = [0.53695845, 0.3732168, 0.33, 0.9450000000000001]
# Scale on StarPilot's low-speed error boost ((LOW_SPEED_Y / v)^2, ~3x at 13 mph), which multiplies every small
# setpoint jump into torque at parking-lot speeds. 1.0 = StarPilot's boost.
SONATA_LOW_SPEED_FACTOR_SCALE = 1.0343676
# A steering-pressed blip shorter than this (a bump jolting the column) is not a driver takeover: the response
# predictor keeps tracking the torque the car is still sending instead of restarting from zero.
SONATA_PRESS_RESET_S = 0.3
# Yielding to the driver. Below 20 mph the low-speed error boost turns any gap between the model's path and the
# car's path into near-full torque, so when the driver steered a turn the model did not know about yet (or tighter
# than its path), the controller pushed back at up to 100 % (Dec 4 drives: against the driver for 0.7-5.8 s in every
# signaled turn, and a 1.2 s full-torque fight in a 10 mph left turn ended in a temporary EPS fault and a chime).
# While the driver is pressing the wheel, torque against the driver's push fades out over SONATA_YIELD_ENGAGE_S and
# comes back over SONATA_YIELD_RELEASE_S after the driver lets go. Torque in the driver's direction is untouched.
# Full yield up to 20 mph, none from 30 mph (lane keeping at speed is unchanged).
SONATA_YIELD_SPEEDS = [20 * 0.44704, 30 * 0.44704]
SONATA_YIELD = [1.0, 0.0]
SONATA_YIELD_ENGAGE_S = 0.25
SONATA_YIELD_RELEASE_S = 0.5

SONATA_CENTER_TAPER_MAX = 0.28788895394999997
SONATA_CENTER_TAPER_LAT = 0.16
SONATA_CENTER_TAPER_LAT_WIDTH = 0.025
SONATA_CENTER_TAPER_SPEED = 22.0
SONATA_CENTER_TAPER_SPEED_WIDTH = 2.5
SONATA_LOW_SPEED_CENTER_TAPER_MAX = 0.06964371300095999
SONATA_LOW_SPEED_CENTER_TAPER_LAT = 0.10
SONATA_LOW_SPEED_CENTER_TAPER_LAT_WIDTH = 0.02
SONATA_LOW_SPEED_CENTER_TAPER_SPEED_MAX = 7.5
SONATA_LOW_SPEED_CENTER_TAPER_SPEED_WIDTH = 1.0
# Mid-speed center taper (16-45 mph): the two tapers above only act below ~17 mph and above ~45 mph, so
# between them the feed-forward gain had to serve both near-center jitter and curves. This one softens only
# small requests there, leaving curve feed-forward at full gain. Zero = no effect.
SONATA_MID_CENTER_TAPER_SPEEDS = [6.0, 9.0, 14.0, 20.0, 24.0]
SONATA_MID_CENTER_TAPER_MAX = [0.0, 8.575022235e-05, 0.04911342705360002, 0.06080515714637499, 0.00196]
SONATA_MID_CENTER_TAPER_LAT = 0.14
SONATA_MID_CENTER_TAPER_LAT_WIDTH = 0.03
SONATA_CENTER_OUTPUT_TAPER_MAX = 0.088284
SONATA_CENTER_OUTPUT_TAPER_LAT = 0.18
SONATA_CENTER_OUTPUT_TAPER_LAT_WIDTH = 0.05
SONATA_CENTER_OUTPUT_TAPER_SPEED = 12.5
SONATA_CENTER_OUTPUT_TAPER_SPEED_WIDTH = 2.5

SONATA_CHATTER_THRESHOLD_SPEED_BP = [0.0, 4.5, 7.5, 11.0, 20.0]
SONATA_CHATTER_THRESHOLD_BUMP = [0.02090102, 0.04, 0.0176, 0.016659999999999998, 0.0]
SONATA_CHATTER_THRESHOLD_CENTER = 0.04803
SONATA_CHATTER_THRESHOLD_CENTER_WIDTH = 0.05

# Request smoothing near center. Off: with the car's real response modeled, any smoothing lag made
# the model's lane-keeping loop overshoot more (highway ping-pong +12 % at 0.28 s). The mechanism stays
# for experiments; keep Highway Smoothing at 0 % with this controller.
SONATA_REQUEST_TAU_SPEEDS = [12.0, 20.0, 28.0]
SONATA_REQUEST_TAU = [0.0, 0.0030533240639999994, 0.0013584254249999997]
SONATA_REQUEST_CENTER_LAT = [0.3833, 0.4033]
SONATA_REQUEST_JERK = [0.452978, 0.5401]
# A real maneuver moves the request away from its smoothed value much faster
# than model jitter (~0.02 m/s^2 RMS); bypass the filter for those.
SONATA_REQUEST_DEVIATION = [0.03, 0.08]

# Low-speed response predictor (a Smith predictor on the identified steering plant). Below ~10 mph most of
# the car's response to steering torque arrives through a slow (~1 s) path after a ~0.12 s dead time, so the
# feedback kept pushing for response that was already on its way, then overshot: slow wander and wobble.
# The feedback now sees the measured lateral accel plus what the identified plant says is still coming from
# torque already sent. Strongest around 10 mph; round 5 also uses a light weight around 27-45 mph. Weights
# come from the round-5 optimization (see above); weight 0 disables it.
# Round 7: the reported torque runs straight back into the command through this correction, 2-3 frames late and without
# the car in between, and at low speed the error gain is very high. With 0.48 at 1 m/s and 0.52 at 4.5 m/s that loop
# oscillated by itself at 4-6 Hz, below 5 mph on every road and up to 8 mph in bends, and held the wheel back. Weights
# at 1 and 4.5 m/s stay at half the limit or less; the straight-road scale at 4.5 m/s keeps weight * scale as it was.
SONATA_PREDICTOR_SPEEDS = [1.0, 4.5, 7.0, 12.0, 20.0, 30.0]
SONATA_PREDICTOR_WEIGHT = [0.0, 0.25, 0.041694624, 0.000563776410229344, 0.0, 0.0]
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


# Round 7: the predictor's delay compensation is what lets slow turns track tightly, but on a near-straight road it
# also answers every small wiggle in the request and adds a slow weave around 10 mph. When the request is close to
# straight (curvature under about SONATA_PREDICTOR_STRAIGHT_CURV, i.e. a radius over ~80 m) it is scaled by
# SONATA_PREDICTOR_STRAIGHT_SCALE (per SONATA_PREDICTOR_SPEEDS knot; 1 = the same as in turns), blending back to
# full strength in curves and turns.
SONATA_PREDICTOR_STRAIGHT_SCALE = [0.5433117000000001, 0.41, 0.34882623666696966, 1.0, 1.0, 1.0]
SONATA_PREDICTOR_STRAIGHT_CURV = 0.0100371
SONATA_PREDICTOR_STRAIGHT_CURV_WIDTH = 0.003


def predictor_demand_scale(desired_lateral_accel: float, v_ego: float) -> float:
  v = max(float(v_ego), 0.0)
  low = float(np.clip(np.interp(v, SONATA_PREDICTOR_SPEEDS, SONATA_PREDICTOR_STRAIGHT_SCALE), 0.0, 1.0))
  if low == 1.0:
    return 1.0
  curvature = abs(float(desired_lateral_accel)) / max(v * v, 1.0)
  turning = _sigmoid((curvature - SONATA_PREDICTOR_STRAIGHT_CURV) / SONATA_PREDICTOR_STRAIGHT_CURV_WIDTH)
  return low + (1.0 - low) * turning


# Round 8: in curves (not on straights, where it would only follow the request's jitter), look further ahead on
# the filtered jerk so the car is not late into and out of bends. Seconds, per SONATA_CURVE_LEAD_SPEEDS knot, blended
# in above SONATA_CURVE_LEAD_LAT m/s^2 of request. 0 = off.
SONATA_CURVE_LEAD_SPEEDS = [8.0, 14.0, 25.0, 32.0]
SONATA_CURVE_LEAD = [0.00375, 0.006278755782661989, 0.007256258579882811, 0.004088584218749998]
SONATA_CURVE_LEAD_LAT = 0.35
SONATA_CURVE_LEAD_WIDTH = 0.1


def curve_lead(v_ego: float, desired_lateral_accel: float) -> float:
  lead = float(np.clip(np.interp(max(float(v_ego), 0.0), SONATA_CURVE_LEAD_SPEEDS, SONATA_CURVE_LEAD), 0.0, 0.5))
  if lead == 0.0:
    return 0.0
  return lead * _sigmoid((abs(float(desired_lateral_accel)) - SONATA_CURVE_LEAD_LAT) / SONATA_CURVE_LEAD_WIDTH)


# Round 8: at a crawl (1-10 mph) the torque command can change quickly for little gain in accuracy; a short smoothing
# of the final torque (time constant in seconds, per SONATA_OUTPUT_SMOOTH_SPEEDS knot) makes it steadier. 0 = off.
SONATA_OUTPUT_SMOOTH_SPEEDS = [1.0, 2.5, 4.5]
SONATA_OUTPUT_SMOOTH = [0.030630907403249995, 0.002592, 0.0]


def output_smoothing(v_ego: float) -> float:
  return float(np.clip(np.interp(max(float(v_ego), 0.0), SONATA_OUTPUT_SMOOTH_SPEEDS, SONATA_OUTPUT_SMOOTH), 0.0, 0.3))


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

  def reset(self, torque: float = 0.0, v_ego: float = 0.0) -> None:
    self.history = [torque] * PREDICTOR_MAX_DELAY_FRAMES
    fast, slow = 0.0, 0.0
    if torque:
      fast, _, slow, _, _ = plant_parameters(v_ego)
    self.delayed_fast = self.now_fast = fast * torque
    self.delayed_slow = self.now_slow = slow * torque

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


def bend_ease(lateral_accel, speed):
  """Share of the request that is passed on (1 on straights and below the road speeds)."""
  return 1.0 - SONATA_BEND_EASE * road_weight(speed) * float(np.interp(abs(lateral_accel), SONATA_BEND_EASE_LAT, [0.0, 1.0]))


def wheel_damping(lateral_jerk: float, v_ego: float) -> float:
  """Lateral acceleration taken from the command while the wheel is moving."""
  damping = float(np.interp(v_ego, SONATA_WHEEL_DAMPING_SPEEDS, SONATA_WHEEL_DAMPING)) * road_weight(v_ego) * lateral_jerk
  return min(max(damping, -SONATA_WHEEL_DAMPING_LIMIT), SONATA_WHEEL_DAMPING_LIMIT)


def road_weight(v_ego: float) -> float:
  return float(np.interp(v_ego, SONATA_ROAD_SPEEDS, [0.0, 1.0]))


def ff_reduction(desired_lateral_accel: float, v_ego: float) -> float:
  table = SONATA_FF_REDUCTION_LEFT if desired_lateral_accel >= 0.0 else SONATA_FF_REDUCTION_RIGHT
  return float(np.interp(max(v_ego, 0.0), SONATA_FF_SPEEDS, table))


def ff_gain(v_ego: float) -> float:
  return float(np.interp(max(float(v_ego), 0.0), SONATA_FF_GAIN_SPEEDS, SONATA_FF_GAIN))


def get_ff_scale(desired_lateral_accel: float, desired_lateral_jerk: float, v_ego: float, turn_boost: bool = True) -> float:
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
  boost = turn_demand_scale(desired_lateral_accel, v_ego) if turn_boost else 1.0
  if SONATA_TURN_DEMAND_UNWIND_CUT:
    boost = 1.0 + (boost - 1.0) * max(1.0 - SONATA_TURN_DEMAND_UNWIND_CUT * max(-phase, 0.0), 0.0)
  return (1.0 - base_reduction) * turn_in * max(unwind, 0.0) * ff_gain(v_ego) * boost


def turn_demand_scale(desired_lateral_accel: float, v_ego: float) -> float:
  boost = float(np.interp(max(float(v_ego), 0.0), SONATA_TURN_DEMAND_SPEEDS, SONATA_TURN_DEMAND_BOOST))
  if boost == 0.0:
    return 1.0
  return 1.0 + boost * _sigmoid((abs(desired_lateral_accel) - SONATA_TURN_DEMAND_LAT) / SONATA_TURN_DEMAND_LAT_WIDTH)


def get_center_taper_scale(desired_lateral_accel: float, v_ego: float) -> float:
  abs_accel = abs(desired_lateral_accel)
  reduction = (SONATA_CENTER_TAPER_MAX *
               _sigmoid((v_ego - SONATA_CENTER_TAPER_SPEED) / SONATA_CENTER_TAPER_SPEED_WIDTH) *
               _sigmoid((SONATA_CENTER_TAPER_LAT - abs_accel) / SONATA_CENTER_TAPER_LAT_WIDTH))
  reduction += (SONATA_LOW_SPEED_CENTER_TAPER_MAX *
                _sigmoid((SONATA_LOW_SPEED_CENTER_TAPER_SPEED_MAX - v_ego) / SONATA_LOW_SPEED_CENTER_TAPER_SPEED_WIDTH) *
                _sigmoid((SONATA_LOW_SPEED_CENTER_TAPER_LAT - abs_accel) / SONATA_LOW_SPEED_CENTER_TAPER_LAT_WIDTH))
  mid = float(np.interp(max(v_ego, 0.0), SONATA_MID_CENTER_TAPER_SPEEDS, SONATA_MID_CENTER_TAPER_MAX))
  if mid:
    reduction += mid * _sigmoid((SONATA_MID_CENTER_TAPER_LAT - abs_accel) / SONATA_MID_CENTER_TAPER_LAT_WIDTH)
  return 1.0 - reduction


def get_center_output_scale(desired_lateral_accel: float, v_ego: float) -> float:
  weight = (_sigmoid((v_ego - SONATA_CENTER_OUTPUT_TAPER_SPEED) / SONATA_CENTER_OUTPUT_TAPER_SPEED_WIDTH) *
            _sigmoid((SONATA_CENTER_OUTPUT_TAPER_LAT - abs(desired_lateral_accel)) / SONATA_CENTER_OUTPUT_TAPER_LAT_WIDTH))
  return 1.0 - SONATA_CENTER_OUTPUT_TAPER_MAX * weight


def get_friction_threshold(v_ego: float, desired_lateral_accel: float) -> float:
  bump = np.interp(max(v_ego, 0.0), SONATA_CHATTER_THRESHOLD_SPEED_BP, SONATA_CHATTER_THRESHOLD_BUMP)
  center = _sigmoid((SONATA_CHATTER_THRESHOLD_CENTER - abs(desired_lateral_accel)) / SONATA_CHATTER_THRESHOLD_CENTER_WIDTH)
  return float(get_standard_friction_threshold(v_ego) + bump * center)


def expected_smoothing(v_ego: float) -> float:
  return float(np.clip(np.interp(max(float(v_ego), 0.0), SONATA_EXPECTED_SMOOTH_SPEEDS, SONATA_EXPECTED_SMOOTH), 0.0, 1.0))


# Round 7: blending the delayed request through the 1.2 Hz filter (above) makes slow changes arrive a little late
# (about smoothing x 0.13 s), which adds a slow weave at 10-27 mph. Looking ahead by that much more on the filtered
# jerk gives the time back for slow changes, while a sudden jump (a bump) stays smoothed because the jerk is filtered.
# Per speed knot of SONATA_EXPECTED_SMOOTH_SPEEDS: 0 = off, 1 = the whole lag given back.
SONATA_EXPECTED_SMOOTH_TAU = 1.0 / (2.0 * math.pi * 1.2)
SONATA_EXPECTED_LEAD = [0.0331695, 0.23753113999999997, 0.19209195365524595, 0.08551935279645273]


def expected_lead(v_ego: float) -> float:
  lead = float(np.clip(np.interp(max(float(v_ego), 0.0), SONATA_EXPECTED_SMOOTH_SPEEDS, SONATA_EXPECTED_LEAD), 0.0, 2.0))
  return lead * expected_smoothing(v_ego) * SONATA_EXPECTED_SMOOTH_TAU


def request_tau(v_ego: float, requested_lateral_accel: float, raw_jerk: float, deviation: float = 0.0) -> float:
  """Low-pass time constant for the lateral request; zero in curves and turn transitions."""
  base = float(np.interp(max(v_ego, 0.0), SONATA_REQUEST_TAU_SPEEDS, SONATA_REQUEST_TAU))
  center = float(np.interp(abs(requested_lateral_accel), SONATA_REQUEST_CENTER_LAT, [1.0, 0.0]))
  steady = float(np.interp(abs(raw_jerk), SONATA_REQUEST_JERK, [1.0, 0.0]))
  settled = float(np.interp(abs(deviation), SONATA_REQUEST_DEVIATION, [1.0, 0.0]))
  return base * center * steady * settled


def driver_yield(v_ego: float) -> float:
  """How much of the torque against a pressing driver is taken away at this speed (1 = all, 0 = none)."""
  if not math.isfinite(v_ego):
    return 0.0
  return float(np.interp(v_ego, SONATA_YIELD_SPEEDS, SONATA_YIELD))
