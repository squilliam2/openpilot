"""2022 Sonata Hybrid alpha-longitudinal soft stop (classic CAN SCC).

Measured on routes 00000020-00000022: below about 1 m/s the planner's stopping ramp
drives the request toward stopAccel (-2.0) while the car is still rolling, which can
produce a jolt in the last part of a stop. While the car still rolls, the request
is capped by the G90's CAN-SCC stop-hold table; braking stronger than the cap is
eased toward it. Once the wheels have stopped, the full planner hold comes back at
1 m/s^3 and stays until stopping ends. Requests beyond the normal hold
ramp pass through, as do commands outside the stopping state.
"""

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.g90_longitudinal import HOLD_ACCEL, HOLD_SPEED, RELAX_SPEED, RELAX_STEP
from opendbc.car.hyundai.values import CAR, is_blended
from opendbc.car.structs import CarControl

LongCtrlState = CarControl.Actuators.LongControlState

HOLD_RESTORE_STEP = 1.0 * DT_CTRL


def eligible(cp):
  return bool(cp.carFingerprint == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl and not is_blended(cp))


class SonataSoftStop:
  def __init__(self, stop_accel: float = -2.0):
    self.stop_accel = stop_accel
    self.output = 0.0
    self.stopped = False

  def update(self, accel: float, speed: float, standstill: bool, state, active: bool) -> float:
    if not active or state != LongCtrlState.stopping:
      self.output, self.stopped = accel, False
      return accel
    self.stopped = self.stopped or standstill
    # LongControl's ordinary hold ramp can overshoot stopAccel by one 100 Hz step.
    # Stronger requests are not part of that ramp. Keep them intact, including
    # while the hold is building or the car has started to roll again.
    if accel < self.stop_accel - HOLD_RESTORE_STEP - 1e-6 or (self.stopped and not standstill and abs(speed) > 0.3):
      self.output = accel
      return accel
    if self.stopped:
      # Stopped: return to the planner's hold gently and never weaker than where it is.
      self.output = max(accel, min(self.output, 0.0) - HOLD_RESTORE_STEP)
      return self.output
    if speed > HOLD_SPEED[-1]:
      self.output = accel
      return accel
    target = min(0.0, max(accel, float(np.interp(speed, HOLD_SPEED, HOLD_ACCEL))))
    # Only smooth the extra release introduced by this policy. Never retain
    # more braking than a new, lighter controller request.
    release_step = float(np.interp(speed, RELAX_SPEED, RELAX_STEP))
    self.output = max(min(accel, 0.0), min(self.output + release_step, target))
    return self.output
