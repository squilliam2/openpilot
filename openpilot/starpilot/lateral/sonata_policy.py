"""Sonata controller: StarPilot torque control specialised for the Sonata Hybrid.

Built on the StarPilot HKG torque policy (predictive setpoint, low-speed error
scaling, unwind integrator freeze, roll-offset fade and center chatter
deadzone) with the calibration in ``sonata_shaping``. All StarPilot Auto Learn
(FLM) stage hooks are called in the same order as the StarPilot controller, so
automatic tuning keeps working with this controller.
"""

import math

import numpy as np

from opendbc.car.hyundai.carcontroller import MAX_ANGLE
from opendbc.car.hyundai.values import CAR
from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.starpilot.flm import torque_stages as auto_stages
from openpilot.starpilot.flm.selected_effects import sonata_calibration, sonata_extension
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
# The acceleration coupling scales feedforward by at most this many m/s² of braking or acceleration.
ACCEL_COUPLING_LIMIT = 2.5
NO_EXTENSION = (0.0,) * 7


def supported_cp(cp):
  return supported_torque_cp(cp, SONATA_CARS)


# The learned calibration ramps back in after a limit or driver override. A
# manual calibration can fade out during a press while it still has authority.
# Switching it in one frame stepped the output by up to 18% (FF up to 39%) on a single bump.
CALIBRATION_FADE_S = 0.5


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
    self.request = 0.0
    self.request_initialized = False
    self.last_jerk = 0.0
    self.predictor = shaping.ResponsePredictor(self.dt)
    self.predictor_receiving_torque = False
    self.pressed_time = 0.0
    self.released_time = shaping.SONATA_TURN_DEMAND_PRESS_HOLD  # since the driver last touched the wheel
    self.expected_filter = None
    self.output_filter = None
    self.calibration_weight = 0.0  # 0..1: share of the learned calibration in use
    self.yield_level = 0.0  # 0..1: share of torque against a pressing driver that is being withheld
    self.yield_sign = 0.0   # direction of the driver's last push
    self._apply_gains()

  def _predicted_correction(self, cs, reset, delay_offset_s=0.0):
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
    correction = self.predictor.step(-torque, cs.vEgo, delay_offset_s)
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
    return value * shaping.get_ff_scale(setpoint, jerk, speed, turn_boost=boost) * shaping.get_center_taper_scale(setpoint, speed)

  def friction(self, setpoint, jerk, speed):
    return shaping.get_friction_threshold(speed, setpoint), 1.0

  def output(self, value, setpoint, speed):
    return value * shaping.get_center_taper_scale(setpoint, speed) * shaping.get_center_output_scale(setpoint, speed)

  def _smoothed_curvature(self, active, curvature, v_ego):
    requested = curvature * v_ego ** 2
    if not active or not self.request_initialized or v_ego < 1.0:
      self.request = requested
      self.request_initialized = active
      return curvature
    tau = shaping.request_tau(v_ego, requested, self.last_jerk, requested - self.request)
    alpha = 1.0 if tau <= 0.0 else self.dt / (tau + self.dt)
    self.request += alpha * (requested - self.request)
    return self.request / (v_ego ** 2)

  def _yield_to_driver(self, command, cs):
    """Fade out torque that pushes against the driver while they press the wheel at low speed (sonata_shaping)."""
    torque = cs.steeringTorque if math.isfinite(cs.steeringTorque) else 0.0
    if cs.steeringPressed and torque != 0.0:
      self.yield_sign = math.copysign(1.0, torque)
    against = command * self.yield_sign < 0.0
    target = shaping.driver_yield(cs.vEgo) if cs.steeringPressed and against else 0.0
    step = self.dt / (shaping.SONATA_YIELD_ENGAGE_S if target > self.yield_level else shaping.SONATA_YIELD_RELEASE_S)
    self.yield_level = float(np.clip(self.yield_level + np.clip(target - self.yield_level, -step, step), 0.0, 1.0))
    if self.yield_level <= 0.0:
      self.yield_sign = self.yield_sign if cs.steeringPressed else 0.0
      return command
    return command * (1.0 - self.yield_level) if against else command

  def update(self, active, cs, vm, params, safety_limited, curvature, curvature_limited, delay):
    parent = self.parent
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = 2
    # Limited frames must send the original command and record no route effects.
    # Ramp in again when the limiter or the driver's override clears.
    step = self.dt / CALIBRATION_FADE_S
    if not active or safety_limited or curvature_limited:
      self.calibration_weight = 0.0
    elif cs.steeringPressed:
      self.calibration_weight = max(0.0, self.calibration_weight - step)
    else:
      self.calibration_weight = min(1.0, self.calibration_weight + step)
    # Track eligibility even with a zero tune: same-state replay must test a
    # candidate at the same fade position as the actual controller.
    weight = self.calibration_weight
    predictor_ms, lane_cm, midpoint_mph, width_mph = (
      tuple(value * weight for value in sonata_calibration(parent, cs.vEgo, curvature)) if weight else (0.0,) * 4
    )
    # Every extension term is skipped at exactly zero, so a zero tune runs the original arithmetic.
    extension = sonata_extension(parent) if weight else None
    roll_gain, lane_change_gain, release_gain, accel_coupling, lead_s, lane_bias_cm, integral_gain = (
      NO_EXTENSION if extension is None else extension.at(cs.vEgo, weight)
    )
    if lane_bias_cm:
      lane_cm += lane_bias_cm
    curvature = self._smoothed_curvature(active, curvature, cs.vEgo)
    actual = -vm.calc_curvature(math.radians(cs.steeringAngleDeg - params.angleOffsetDeg), cs.vEgo, params.roll) * cs.vEgo**2
    # Feedback (not the log) sees the measured response plus what is still coming from torque already sent.
    self.pressed_time = self.pressed_time + self.dt if cs.steeringPressed else 0.0
    self.released_time = 0.0 if cs.steeringPressed else self.released_time + self.dt
    # A short pressed blip (a bump jolting the column) keeps the predictor running; a real takeover resets it.
    takeover = cs.steeringPressed and self.pressed_time > shaping.SONATA_PRESS_RESET_S
    correction = self._predicted_correction(cs, reset=not active or takeover, delay_offset_s=predictor_ms / 1000.0)
    measurement = actual + correction
    future = curvature * cs.vEgo**2
    if not active:
      parent.pid.reset()
      self.expected_filter = None
      self.output_filter = None
      self.yield_level = self.yield_sign = 0.0
      self.curvature_buffer.append(curvature)
      self.previous_measurement = measurement
      self.measurement_filter.x = self.jerk_filter.x = 0.0
      self.previous_setpoint = future
      self.previous_pressed = cs.steeringPressed
      self.last_jerk = 0.0
      if parent.accord_center_friction:
        self.accord_feedforward.initialized = False
      pid_log.active = False
      return 0.0, 0.0, pid_log
    if self.previous_pressed and not cs.steeringPressed:
      parent.pid.i *= 0.8
    fade = np.interp(cs.vEgo, FF_ROLL_OFFSET_FADE_BP, FF_ROLL_OFFSET_FADE_V)
    roll = params.roll * ACCELERATION_DUE_TO_GRAVITY * fade
    if roll_gain:
      roll *= 1.0 + roll_gain
    deadzone = abs(vm.calc_curvature(math.radians(parent.steering_angle_deadzone_deg), cs.vEgo, 0.0)) * cs.vEgo**2
    deadzone = auto_stages.apply_selected_deadzone(parent, cs, vm, float(deadzone), curvature,
      active=active, limited=safety_limited or curvature_limited, curvature_limited=curvature_limited)
    delay_frames = int(np.clip(delay / self.dt, 1, self.buffer_len))
    expected = self.curvature_buffer[-delay_frames] * cs.vEgo**2
    if self.expected_filter is None:
      self.expected_filter = type(self.jerk_filter)(expected, 1 / (2 * np.pi * 1.2), self.dt)
      self.expected_filter.alpha = self.jerk_filter.alpha
    smoothed_expected = self.expected_filter.update(expected)
    expected += shaping.expected_smoothing(cs.vEgo) * (smoothed_expected - expected)
    self.curvature_buffer.append(curvature)
    raw_jerk = np.clip((future - expected) / max(delay, self.dt), -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    jerk = np.clip(self.jerk_filter.update(raw_jerk), -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    self.last_jerk = float(jerk)
    if lead_s:
      lead = max(delay + shaping.expected_lead(cs.vEgo) + shaping.curve_lead(cs.vEgo, expected) + lead_s, 0.0)
      setpoint = expected + jerk * lead
    else:
      setpoint = expected + jerk * (delay + shaping.expected_lead(cs.vEgo) + shaping.curve_lead(cs.vEgo, expected))
    measurement = actual + correction * shaping.predictor_demand_scale(setpoint, cs.vEgo)
    previous = self.previous_setpoint
    previous_magnitude = abs(previous)
    # Project onto the outgoing turn so a left exit and its mirrored right exit release the same integral.
    remaining = max(setpoint * math.copysign(1.0, previous), 0.0)
    unwind = (remaining - previous_magnitude) / self.dt < UNWIND_D_DES_THRESHOLD and remaining < UNWIND_LAT_ACCEL_NEAR_ZERO
    if unwind and parent.pid.i * previous > 0.0:
      released = abs(parent.pid.i) * (1.0 - remaining / previous_magnitude)
      rate_limit = UNWIND_INTEGRAL_RELEASE_RATE * (1.0 + release_gain) if release_gain else UNWIND_INTEGRAL_RELEASE_RATE
      parent.pid.i -= math.copysign(min(released, rate_limit * self.dt), parent.pid.i)
    self.previous_setpoint = setpoint
    rate = np.clip(self.measurement_filter.update((measurement - self.previous_measurement) / self.dt), -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    self.previous_measurement = measurement
    lsf = (np.interp(cs.vEgo, LOW_SPEED_X, LOW_SPEED_Y) / max(cs.vEgo, MIN_SPEED)) ** 2 * shaping.SONATA_LOW_SPEED_FACTOR_SCALE
    kp = np.interp(cs.vEgo, parent.pid._k_p[0], parent.pid._k_p[1])
    lane_center = getattr(parent, 'sonata_lane_center', None)
    lane_trim = shaping.lane_bias_accel(lane_cm, lane_center, setpoint, jerk, cs.vEgo)
    error = (setpoint - measurement + lane_trim) * (1 + lsf / max(kp, 1e-3))
    gravity_adjusted = self._accord_feedforward(future, setpoint, cs, curvature_limited) - roll
    ff = gravity_adjusted - parent.torque_params.latAccelOffset * fade
    ff = self.feedforward_context(ff, setpoint, jerk, measurement, cs.vEgo)
    if accel_coupling:
      a_ego = cs.aEgo if math.isfinite(cs.aEgo) else 0.0
      ff *= 1.0 + accel_coupling * float(np.clip(a_ego, -ACCEL_COUPLING_LIMIT, ACCEL_COUPLING_LIMIT))
    if lane_change_gain and getattr(parent, 'sonata_lane_change', False):
      ff *= 1.0 + lane_change_gain
    # The native near-center taper is shared by FF and output. Curves fade out of it.
    if midpoint_mph or width_mph:
      taper = shaping.get_center_taper_scale(setpoint, cs.vEgo, midpoint_mph * 0.44704, width_mph * 0.44704)
      taper_ratio = taper / shaping.get_center_taper_scale(setpoint, cs.vEgo)
      ff *= taper_ratio
    else:
      taper_ratio = 1.0
    threshold, friction_scale = self.friction_context(setpoint, jerk, measurement, cs.vEgo)
    jerk_deadzone = center_chatter_friction_jerk_deadzone(cs.vEgo, setpoint, self.jerk_deadzone(setpoint, jerk, measurement, cs.vEgo))
    friction_jerk = math.copysign(max(abs(jerk) - jerk_deadzone, 0.0), jerk)
    ff, threshold = auto_stages.apply_stages(parent, cs, setpoint, jerk, ff, threshold,
      active=active, limited=safety_limited or curvature_limited, curvature_limited=curvature_limited)
    selected_friction = friction_scale * parent.friction(error + JERK_GAIN * friction_jerk, deadzone, threshold, cs, setpoint)
    ff += auto_stages.apply_selected_friction(parent, cs, setpoint, float(selected_friction),
      active=active, limited=safety_limited or curvature_limited, curvature_limited=curvature_limited)
    if cs.vEgo < self.low_speed_reset_threshold:
      parent.pid.reset()
    freeze = safety_limited or curvature_limited or cs.steeringPressed or cs.vEgo < self.low_speed_reset_threshold or unwind
    pid_log.error = float(self.pid_error_context(error, setpoint, cs.vEgo))
    if integral_gain:
      # Scale only this frame's integral gain; the stored integral keeps its value.
      k_i = parent.pid._k_i
      parent.pid._k_i = [k_i[0], [value * (1.0 + integral_gain) for value in k_i[1]]]
      try:
        command = parent.pid.update(pid_log.error, error_rate=-rate, speed=cs.vEgo, feedforward=ff, freeze_integrator=freeze)
      finally:
        parent.pid._k_i = k_i
      output = parent.torque_from_lateral_accel(command, parent.torque_params)
    else:
      output = parent.torque_from_lateral_accel(
        parent.pid.update(pid_log.error, error_rate=-rate, speed=cs.vEgo, feedforward=ff, freeze_integrator=freeze), parent.torque_params
      )
    output = apply_turn_assist(parent, cs, vm, params, curvature, output)
    output = self.output_context(output, setpoint, jerk, measurement, cs.vEgo)
    if taper_ratio != 1.0:
      output = float(np.clip(output * taper_ratio, -parent.steer_max, parent.steer_max))
    tau = shaping.output_smoothing(cs.vEgo)
    if tau > 0.0 and not takeover and self.output_filter is not None:
      output = self.output_filter + (output - self.output_filter) * self.dt / (tau + self.dt)
    self.output_filter = None if takeover else output
    self.previous_pressed = cs.steeringPressed
    command = self._yield_to_driver(-float(output), cs)
    output = -command
    pid_log.active = True
    pid_log.p, pid_log.i, pid_log.d, pid_log.f = map(float, (parent.pid.p, parent.pid.i, parent.pid.d, parent.pid.f))
    pid_log.output = float(-output)
    pid_log.actualLateralAccel, pid_log.desiredLateralAccel, pid_log.desiredLateralJerk = map(float, (actual, setpoint, jerk))
    pid_log.saturated = bool(parent._check_saturation(parent.steer_max - abs(output) < 1e-3, cs, safety_limited, curvature_limited))
    return -float(output), 0.0, pid_log
