"""2022 Sonata Hybrid alpha-longitudinal soft stop (classic CAN SCC).

Measured on routes 00000020-00000022: below about 1 m/s the planner's stopping ramp
drives the request toward stopAccel (-2.0) while the car is still rolling, which can
produce a jolt in the last part of a stop. While the car still rolls, the request
is capped by the G90's CAN-SCC stop-hold table; braking stronger than the cap is
eased toward it. Once the wheels have stopped, the full planner hold comes back at
1 m/s^3 and stays until stopping ends. Requests beyond the normal hold
ramp pass through, as do commands outside the stopping state.

Route 00000023 showed that the softened request alone does not reach the wheels:
SCC12 StopReq went out with the stopping state at about 1 m/s, and the brake ECU then
ran its own stop and braked harder than requested (-0.9 to -1.3 m/s^2 against a
request easing to -0.3) until the wheels stopped. StopReq is therefore held back while
a soft stop is still rolling and is sent once the car has stood still for
STOP_REQUEST_DELAY, so the ECU only takes over the hold.
"""

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.g90_longitudinal import HOLD_ACCEL, HOLD_SPEED, RELAX_SPEED, RELAX_STEP
from opendbc.car.hyundai.values import CAR, is_blended
from opendbc.car.structs import CarControl

LongCtrlState = CarControl.Actuators.LongControlState

HOLD_RESTORE_STEP = 1.0 * DT_CTRL
# StopReq after a rolling soft stop: once standstill has lasted this long.
STOP_REQUEST_DELAY_FRAMES = round(0.3 / DT_CTRL)
# Fallback if the car crawls without reaching standstill: StopReq after this long below CRAWL_SPEED.
CRAWL_SPEED = 0.3
STOP_REQUEST_CRAWL_FRAMES = round(2.0 / DT_CTRL)


def eligible(cp):
  return bool(cp.carFingerprint == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl and not is_blended(cp))


class SonataSoftStop:
  def __init__(self, stop_accel: float = -2.0):
    self.stop_accel = stop_accel
    self.output = 0.0
    self._reset()

  def _reset(self):
    self.stopped = False
    self.engaged = False
    self.rolled = False
    self.firm = False
    self.stopped_frames = 0
    self.crawl_frames = 0

  def update(self, accel: float, speed: float, standstill: bool, state, active: bool) -> float:
    if not active or state != LongCtrlState.stopping:
      self.output = accel
      self._reset()
      return accel
    self.engaged = True
    self.rolled = self.rolled or not (self.stopped or standstill)
    self.stopped = self.stopped or standstill
    self.stopped_frames = self.stopped_frames + 1 if self.stopped else 0
    self.crawl_frames = self.crawl_frames + 1 if abs(speed) < CRAWL_SPEED else 0
    # LongControl's ordinary hold ramp can overshoot stopAccel by one 100 Hz step.
    # Stronger requests are not part of that ramp. Keep them intact, including
    # while the hold is building or the car has started to roll again.
    if accel < self.stop_accel - HOLD_RESTORE_STEP - 1e-6 or (self.stopped and not standstill and abs(speed) > 0.3):
      self.firm = True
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

  def stop_request(self, stopping: bool) -> bool:
    """SCC12 StopReq for this frame; call after update()."""
    if not stopping or not self.engaged:
      return stopping
    # Firm braking, a stop that began at standstill, or a car that keeps crawling keeps
    # the factory stop. A rolling soft stop hands over only once the wheels stand still.
    return (self.firm or not self.rolled or self.stopped_frames >= STOP_REQUEST_DELAY_FRAMES or
            self.crawl_frames >= STOP_REQUEST_CRAWL_FRAMES)
