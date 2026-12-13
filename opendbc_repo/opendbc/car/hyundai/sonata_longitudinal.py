"""2022 Sonata Hybrid alpha-longitudinal soft stop (classic CAN SCC).

Measured on routes 00000020-00000022: below about 1 m/s the planner's stopping ramp
drives the request toward stopAccel (-2.0) while the car is still rolling, so every
stop ends at about -0.9 m/s^2 and the car jolts. While the car still rolls, the request
is capped by the G90's CAN-SCC stop-hold table; braking stronger than the cap is
eased toward it. Once the wheels have stopped, the full planner hold comes back at
1 m/s^3, which the cabin cannot feel, and stays until stopping ends. A saturated braking
request is never capped, and nothing changes outside the stopping state.
"""

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.g90_longitudinal import HOLD_ACCEL, HOLD_SPEED, RELAX_SPEED, RELAX_STEP
from opendbc.car.hyundai.values import CAR, CarControllerParams, is_blended
from opendbc.car.structs import CarControl

LongCtrlState = CarControl.Actuators.LongControlState

HOLD_RESTORE_STEP = 1.0 * DT_CTRL


def eligible(cp):
  return bool(cp.carFingerprint == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl and not is_blended(cp))


class SonataSoftStop:
  def __init__(self):
    self.output = 0.0
    self.stopped = False

  def update(self, accel: float, speed: float, standstill: bool, state, active: bool) -> float:
    if not active or state != LongCtrlState.stopping:
      self.output, self.stopped = accel, False
      return accel
    if accel <= CarControllerParams.ACCEL_MIN + 1e-3:
      self.output = accel
      return accel
    self.stopped = self.stopped or standstill
    if self.stopped:
      # Stopped: return to the planner's hold gently and never weaker than where it is.
      self.output = max(accel, min(self.output, 0.0) - HOLD_RESTORE_STEP)
      return self.output
    if speed > HOLD_SPEED[-1]:
      self.output = accel
      return accel
    target = min(0.0, max(accel, float(np.interp(speed, HOLD_SPEED, HOLD_ACCEL))))
    if self.output < target:
      self.output = min(self.output + float(np.interp(speed, RELAX_SPEED, RELAX_STEP)), target)
    else:
      self.output = target
    return self.output
