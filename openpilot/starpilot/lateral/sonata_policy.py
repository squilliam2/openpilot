"""Sonata controller: StarPilot torque control specialized for the Sonata Hybrid.

Built on the StarPilot HKG torque policy (predictive setpoint, low-speed error
scaling, unwind integrator freeze, roll-offset fade and center chatter
deadzone) with the calibration in ``sonata_shaping``. All StarPilot Auto Learn
(FLM) stage hooks are called in the same order as the StarPilot controller, so
automatic tuning keeps working with this controller.
"""

from collections import deque
import math

import numpy as np

from opendbc.car.hyundai.carcontroller import MAX_ANGLE
from opendbc.car.hyundai.values import CAR, CarControllerParams
from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.starpilot.flm import torque_stages as auto_stages
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.hkg_torque_policy import HKGShapedTorquePolicy, supported_torque_cp
from openpilot.starpilot.lateral.torque_extension import apply_turn_assist
from openpilot.starpilot.lateral.torque_shaping import (
  FF_ROLL_OFFSET_FADE_BP,
  FF_ROLL_OFFSET_FADE_V,
  JERK_GAIN,
  LOW_SPEED_X,
  LOW_SPEED_Y,
  MAX_LAT_JERK_UP,
  MIN_SPEED,
  UNWIND_D_DES_THRESHOLD,
  UNWIND_LAT_ACCEL_NEAR_ZERO,
  center_chatter_friction_jerk_deadzone,
)

SONATA_CARS = frozenset((CAR.HYUNDAI_SONATA_HYBRID,))
POLICY = 'sonata_hybrid_controller'  # == controller_selection.SONATA_POLICY
UNWIND_INTEGRAL_RELEASE_RATE = 2.0  # m/s^3 of lateral acceleration contribution


def supported_cp(cp):
  return supported_torque_cp(cp, SONATA_CARS)


class ReversalDamping:
  """Damp alternating requests without delaying the first move into a bend."""

  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.last_curvature = None
    self.rising = self.falling = self.recent = self.mean = 0.

  def correction(self, curvature, speed, effort, pressed):
    if pressed or speed <= 7. or not all(map(math.isfinite, (curvature, speed, effort))):
      self.reset()
      return 0.
    if self.last_curvature is None:
      # Arm only at road speeds. Keep the history as speed falls through
      # the blend, avoiding repeated resets in stop-and-go traffic.
      if speed < 11.:
        return 0.
      self.last_curvature = curvature
      self.mean = effort
    # Accumulate travel in each direction over a quarter second. Convert
    # curvature differences at the current speed so acceleration alone
    # cannot turn a constant-radius bend into a steering reversal.
    change = (curvature - self.last_curvature) * speed ** 2
    self.last_curvature = curvature
    decay = 1. - self.dt / .25
    self.rising = self.rising * decay + max(0., change)
    self.falling = self.falling * decay + max(0., -change)
    travel = max(0., min(self.rising, self.falling) - .001)
    # Fade out between bursts instead of switching at each zero crossing.
    self.recent = max(min(1., travel / .002), self.recent - self.dt / .8)
    weight = min(1., self.recent * 2.) * min(1., (speed - 7.) / 10.)
    residual = effort - self.mean
    self.mean += residual * self.dt / (.2 + self.dt)
    # Decays to zero at steady demand. Soft bound of 0.04 m/s^2 even
    # when the request changes sharply. No scaling of the integral term.
    return weight * .2 * residual / math.hypot(1., residual / .2)


class SonataTorquePolicy(HKGShapedTorquePolicy):
  FACTOR_MULT = shaping.SONATA_BASE_LAT_ACCEL_FACTOR_MULT
  # LatControlTorque installs this proportional table after creating the
  # extension; a saved custom KP (gain_runtime) then scales it as usual.
  KP_TABLE = (tuple(shaping.SONATA_GAIN_SPEEDS), tuple(shaping.SONATA_KP))
  supported_cp = staticmethod(supported_cp)

  def __init__(self, parent, cp):
    super().__init__(parent, cp)
    # The base class sets the torque limit before scaling latAccelFactor by FACTOR_MULT, which left the Sonata's
    # strongest command at 1 / 1.0745 = 93 % of the allowed torque (Dec 2 drives: pinned at 0.93 through most turns
    # and unwinds). Set the limit again with the factor actually used, so full torque is available.
    parent.update_limits()
    parent.sonata_press_threshold = CarControllerParams(cp).STEER_THRESHOLD
    self.request = 0.0
    self.request_initialized = False
    self.last_jerk = 0.0
    self.predictor = shaping.ResponsePredictor(self.dt)
    self.predictor_receiving_torque = False
    self.pressed_time = 0.0
    self.released_time = shaping.SONATA_TURN_DEMAND_PRESS_HOLD  # since the driver last touched the wheel
    self.expected_filter = None
    self.output_filter = None
    self.yield_level = 0.0  # 0..1: share of torque against a pressing driver that is being withheld
    self.yield_sign = 0.0   # direction of the driver's last push
    self.follow = 0.0
    self.follow_curvature = None
    self.wheel = deque(maxlen=shaping.SONATA_WHEEL_DAMPING_FRAMES + 1)  # physical wheel angle in degrees
    self.reversals = ReversalDamping(self.dt)
    self._apply_gains()

  def _predicted_correction(self, cs, reset):
    """Use the encoder's last reported request. At high angles the request bit can drop independently."""
    torque = getattr(self.parent, 'reported_steering_torque', None)
    if (reset or torque is None or not math.isfinite(torque) or abs(torque) > 1.0 or not math.isfinite(cs.vEgo) or
        not math.isfinite(cs.steeringAngleDeg) or abs(cs.steeringAngleDeg) >= MAX_ANGLE):
      if self.predictor_receiving_torque:
        self.predictor.reset()
        self.predictor_receiving_torque = False
      return 0.0
    if not self.predictor_receiving_torque:
      self.predictor_receiving_torque = True
      self.predictor.reset(-torque, cs.vEgo)
    correction = self.predictor.step(-torque, cs.vEgo)
    return shaping.predictor_weight(cs.vEgo) * correction

  def _apply_gains(self):
    pid = self.parent.pid
    speeds = shaping.SONATA_GAIN_SPEEDS
    pid._k_p = [list(speeds), list(shaping.SONATA_KP)]
    pid._k_i = [list(speeds), list(shaping.SONATA_KI)]
    pid._k_d = [list(speeds), list(shaping.SONATA_KD)]

  # Shaping hooks (also used by replay helpers that call the HKG base methods).
  def feedforward(self, value, setpoint, jerk, speed):
    boost = self.released_time >= shaping.SONATA_TURN_DEMAND_PRESS_HOLD
    scale = shaping.get_ff_scale(setpoint, jerk, speed, turn_boost=boost) * shaping.get_center_taper_scale(setpoint, speed)
    return value * (scale + shaping.road_weight(speed) * (self.FACTOR_MULT - scale))

  def friction(self, setpoint, jerk, speed):
    threshold = shaping.get_friction_threshold(speed, setpoint)
    road = float(np.interp(speed, shaping.SONATA_ROAD_FRICTION_SPEEDS, shaping.SONATA_ROAD_FRICTION_THRESHOLD))
    return threshold + shaping.road_weight(speed) * (road - threshold), 1.0

  def output(self, value, setpoint, speed):
    scale = shaping.get_center_taper_scale(setpoint, speed) * shaping.get_center_output_scale(setpoint, speed)
    return value * (scale + shaping.road_weight(speed) * (1.0 - scale))

  def _follow(self, curvature, speed):
    """-1..1: which way, and how far, the request has been moving (see SONATA_FOLLOW_TRAVEL)."""
    if self.follow_curvature is not None:
      travel = float(np.interp(speed, shaping.SONATA_FOLLOW_SPEEDS, shaping.SONATA_FOLLOW_TRAVEL))
      kept = self.follow * (1.0 - self.dt / shaping.SONATA_FOLLOW_FADE_S)
      self.follow = float(np.clip(kept + (curvature - self.follow_curvature) * speed ** 2 / travel, -1.0, 1.0))
    self.follow_curvature = curvature
    return self.follow * float(np.interp(speed, shaping.SONATA_FOLLOW_SPEEDS, shaping.SONATA_FOLLOW_SHARE))

  def _smoothed_curvature(self, active, curvature, v_ego):
    requested = curvature * v_ego ** 2
    if not active or not self.request_initialized or v_ego < 1.0:
      self.request = requested
      self.request_initialized = active
      return curvature * shaping.bend_ease(requested, v_ego)
    tau = max(shaping.request_tau(v_ego, requested, self.last_jerk, requested - self.request),
              shaping.road_weight(v_ego) * shaping.SONATA_ROAD_REQUEST_TAU)
    alpha = 1.0 if tau <= 0.0 else self.dt / (tau + self.dt)
    self.request += alpha * (requested - self.request)
    return self.request * shaping.bend_ease(self.request, v_ego) / (v_ego ** 2)

  def _yield_to_driver(self, command, cs, *, starting):
    """Fade out torque that pushes against the driver while they press the wheel at low speed (sonata_shaping)."""
    torque = cs.steeringTorque if math.isfinite(cs.steeringTorque) else 0.0
    if cs.steeringPressed and torque != 0.0:
      self.yield_sign = math.copysign(1.0, torque)
    against = command * self.yield_sign < 0.0
    target = shaping.driver_yield(cs.vEgo) if cs.steeringPressed and against else 0.0
    step = self.dt / (shaping.SONATA_YIELD_ENGAGE_S if target > self.yield_level else shaping.SONATA_YIELD_RELEASE_S)
    self.yield_level = float(np.clip(self.yield_level + np.clip(target - self.yield_level, -step, step), 0.0, 1.0))
    # On engagement from neutral, steeringPressed can outlast a push. Require current effort too.
    # Scale the earned fade up to one ordinary step at full torque so a tiny opposing request
    # does not leave a full release tail.
    if (starting and target > self.yield_level and abs(torque) > self.parent.sonata_press_threshold and
        self.pressed_time >= shaping.SONATA_YIELD_ENGAGE_S and getattr(self.parent, 'reported_steering_torque', None) == 0.0):
      retained = abs(command) * (1.0 - self.yield_level)
      self.yield_level = max(self.yield_level, target * min(1.0, retained / step))
    if self.yield_level <= 0.0:
      self.yield_sign = self.yield_sign if cs.steeringPressed else 0.0
      return command
    return command * (1.0 - self.yield_level) if against else command

  def update(self, active, cs, vm, params, safety_limited, curvature, curvature_limited, delay):
    parent = self.parent
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = 2
    starting = not self.request_initialized
    curvature = self._smoothed_curvature(active, curvature, cs.vEgo)
    actual = -vm.calc_curvature(math.radians(cs.steeringAngleDeg - params.angleOffsetDeg), cs.vEgo, params.roll) * cs.vEgo**2
    # Feedback (not the log) sees the measured response plus what is still coming from torque already sent.
    self.pressed_time = self.pressed_time + self.dt if cs.steeringPressed else 0.0
    self.released_time = 0.0 if cs.steeringPressed else self.released_time + self.dt
    # A short pressed blip (a bump jolting the column) keeps the predictor running; a real takeover resets it.
    takeover = cs.steeringPressed and self.pressed_time > shaping.SONATA_PRESS_RESET_S
    correction = self._predicted_correction(cs, reset=not active or takeover)
    measurement = actual + correction
    future = curvature * cs.vEgo**2
    if not active:
      parent.pid.reset()
      self.reversals.reset()
      self.expected_filter = None
      self.output_filter = None
      self.yield_level = self.yield_sign = 0.0
      self.curvature_buffer.append(curvature)
      self.previous_measurement = measurement
      self.measurement_filter.x = self.jerk_filter.x = 0.0
      self.previous_setpoint = future
      self.previous_pressed = cs.steeringPressed
      self.last_jerk = 0.0
      self.follow = 0.0
      self.follow_curvature = None
      self.wheel.clear()
      if parent.accord_center_friction:
        self.accord_feedforward.initialized = False
      pid_log.active = False
      return 0.0, 0.0, pid_log
    if self.previous_pressed and not cs.steeringPressed:
      parent.pid.i *= 0.8
    fade = np.interp(cs.vEgo, FF_ROLL_OFFSET_FADE_BP, FF_ROLL_OFFSET_FADE_V)
    roll = params.roll * ACCELERATION_DUE_TO_GRAVITY * fade
    deadzone = abs(vm.calc_curvature(math.radians(parent.steering_angle_deadzone_deg), cs.vEgo, 0.0)) * cs.vEgo**2
    deadzone = auto_stages.apply_selected_deadzone(parent, cs, vm, float(deadzone), curvature,
      active=active, limited=safety_limited or curvature_limited, curvature_limited=curvature_limited)
    delay_frames = int(np.clip(delay / self.dt, 1, self.buffer_len))
    expected = self.curvature_buffer[-delay_frames] * cs.vEgo**2
    if self.expected_filter is None:
      self.expected_filter = type(self.jerk_filter)(expected, 1 / (2 * np.pi * 1.2), self.dt)
      self.expected_filter.alpha = self.jerk_filter.alpha
    delayed = expected
    smoothed_expected = self.expected_filter.update(expected)
    expected += shaping.expected_smoothing(cs.vEgo) * (smoothed_expected - expected)
    self.curvature_buffer.append(curvature)
    road = shaping.road_weight(cs.vEgo)
    raw_jerk = np.clip((future - expected - road * (delayed - expected)) / max(delay, self.dt), -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    jerk = np.clip(self.jerk_filter.update(raw_jerk), -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    self.last_jerk = float(jerk)
    setpoint = expected + jerk * (delay + shaping.expected_lead(cs.vEgo) + shaping.curve_lead(cs.vEgo, expected))
    measurement = actual + correction * shaping.predictor_demand_scale(setpoint, cs.vEgo)
    previous = self.previous_setpoint
    previous_magnitude = abs(previous)
    # Project onto the outgoing turn so a left exit and its mirrored right exit release the same integral.
    remaining = max(setpoint * math.copysign(1.0, previous), 0.0)
    unwind = road < 0.5 and (remaining - previous_magnitude) / self.dt < UNWIND_D_DES_THRESHOLD and remaining < UNWIND_LAT_ACCEL_NEAR_ZERO
    if unwind and parent.pid.i * previous > 0.0:
      released = abs(parent.pid.i) * (1.0 - remaining / previous_magnitude)
      parent.pid.i -= math.copysign(min(released, UNWIND_INTEGRAL_RELEASE_RATE * self.dt), parent.pid.i)
    self.previous_setpoint = setpoint
    rate = np.clip(self.measurement_filter.update((measurement - self.previous_measurement) / self.dt), -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    self.previous_measurement = measurement
    lsf = (np.interp(cs.vEgo, LOW_SPEED_X, LOW_SPEED_Y) / max(cs.vEgo, MIN_SPEED)) ** 2 * shaping.SONATA_LOW_SPEED_FACTOR_SCALE
    kp = np.interp(cs.vEgo, parent.pid._k_p[0], parent.pid._k_p[1])
    goal = setpoint + road * (delayed - setpoint)
    error = (goal - measurement) * (1 + lsf / max(kp, 1e-3))
    gravity_adjusted = self._accord_feedforward(future, setpoint, cs, curvature_limited) - roll
    ff = gravity_adjusted - parent.torque_params.latAccelOffset * fade
    ff = self.feedforward_context(ff, setpoint, jerk, measurement, cs.vEgo)
    threshold, friction_scale = self.friction_context(setpoint, jerk, measurement, cs.vEgo)
    jerk_deadzone = center_chatter_friction_jerk_deadzone(cs.vEgo, setpoint, self.jerk_deadzone(setpoint, jerk, measurement, cs.vEgo))
    friction_jerk = math.copysign(max(abs(jerk) - jerk_deadzone, 0.0), jerk)
    ff, threshold = auto_stages.apply_stages(parent, cs, setpoint, jerk, ff, threshold,
      active=active, limited=safety_limited or curvature_limited, curvature_limited=curvature_limited)
    # Apply the same on-center deadzone through the road-speed blend. Using raw jerk in
    # the second term put all of the small alternating friction requests back above 17 m/s.
    friction_lead = (1.0 - road) * JERK_GAIN * friction_jerk + road * shaping.SONATA_ROAD_JERK_GAIN * friction_jerk
    selected_friction = friction_scale * parent.friction(error + friction_lead, deadzone, threshold, cs, setpoint)
    full_friction = abs(parent.torque_params.friction * parent.torque_params.latAccelFactor)
    follow = self._follow(curvature, cs.vEgo)
    # The optional friction help follows *every* change of request, including tiny
    # alternating ones. Attenuate only this term for small on-center movements.
    # Keep full help through a purposeful change or as the bend builds. No added lag.
    center = center_chatter_friction_jerk_deadzone(cs.vEgo, max(abs(future), abs(delayed), abs(setpoint)), 0.0)
    quiet = max(0.0, 1.0 - abs(self.follow) / 0.85)
    # The two friction terms can already be cancelling each other. Only
    # attenuate when they add. Use a smooth overlap instead of a hard
    # minimum that switches sides when the contributions cross. The
    # overlap never exceeds the smaller term, and selected is positive.
    if follow * selected_friction > 0.0:
      following, selected = abs(follow) * full_friction, abs(selected_friction)
      overlap = following * selected / math.hypot(following, selected)
      relief = 0.85 * road * min(center / 0.18, 1.0) * quiet * overlap
      selected_friction -= math.copysign(relief, follow)
    selected_friction = np.clip(selected_friction + follow * full_friction, -full_friction, full_friction)
    before_friction = ff
    ff += auto_stages.apply_selected_friction(parent, cs, setpoint, float(selected_friction),
      active=active, limited=safety_limited or curvature_limited, curvature_limited=curvature_limited)
    before_wheel = ff
    # Against the wheel's own movement, so that it does not run past its place after breaking loose. Never against the driver.
    if cs.steeringPressed:
      self.wheel.clear()
    else:
      self.wheel.append(cs.steeringAngleDeg)
    if len(self.wheel) == self.wheel.maxlen and road > 0.0:
      # Only motion of the wheel counts. Differencing two lateral accelerations also
      # responded to changing roll, angle-offset estimates and speed at a fixed wheel.
      moved = math.radians(cs.steeringAngleDeg - self.wheel[0])
      wheel_delta = -vm.calc_curvature(moved, cs.vEgo, 0.0) * cs.vEgo**2
      ff -= shaping.wheel_damping(wheel_delta / (shaping.SONATA_WHEEL_DAMPING_FRAMES * self.dt), cs.vEgo)
    before_reversal = ff
    ff -= self.reversals.correction(curvature, cs.vEgo, ff + kp * error, cs.steeringPressed)
    if cs.vEgo < self.low_speed_reset_threshold:
      parent.pid.reset()
    freeze = safety_limited or curvature_limited or cs.steeringPressed or cs.vEgo < self.low_speed_reset_threshold or unwind
    pid_log.error = float(self.pid_error_context(error, setpoint, cs.vEgo))
    output = parent.torque_from_lateral_accel(
      parent.pid.update(pid_log.error, error_rate=-rate, speed=cs.vEgo, feedforward=ff, freeze_integrator=freeze), parent.torque_params
    )
    output = apply_turn_assist(parent, cs, vm, params, curvature, output)
    output = self.output_context(output, setpoint, jerk, measurement, cs.vEgo)
    tau = shaping.output_smoothing(cs.vEgo)
    if tau > 0.0 and not takeover and self.output_filter is not None:
      output = self.output_filter + (output - self.output_filter) * self.dt / (tau + self.dt)
    self.output_filter = None if takeover else output
    self.previous_pressed = cs.steeringPressed
    command = self._yield_to_driver(-float(output), cs, starting=starting)
    output = -command
    pid_log.active = True
    pid_log.p, pid_log.i, pid_log.d, pid_log.f = map(float, (parent.pid.p, parent.pid.i, parent.pid.d, parent.pid.f))
    pid_log.output = float(-output)
    pid_log.actualLateralAccel, pid_log.desiredLateralAccel, pid_log.desiredLateralJerk = map(float, (actual, setpoint, jerk))
    pid_log.saturated = bool(parent._check_saturation(parent.steer_max - abs(output) < 1e-3, cs, safety_limited, curvature_limited))
    # Keep diagnostic values outside the policy (its fields are Auto Tune checkpoint state).
    # Use the actual intermediate values. Never run a stateful correction twice for logging.
    if hasattr(parent, 'sonata_terms'):
      parent.sonata_terms = (self.predictor_receiving_torque, measurement, actual, delayed, future,
                             before_friction, before_wheel, before_reversal, ff, freeze)
    return -float(output), 0.0, pid_log
