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
STOP_REQUEST_DELAY, so the ECU only takes over the hold. On a grade there is no
reason to wait once the wheels have stopped, so the hold is requested at once and the
car cannot start to roll back before the ECU holds it.

Route 00000026 showed two more sources of uneven braking:
- Enhanced Stops handed over to the stopping state at 3 m/s, about 6 m before its line.
  LongControl then ramps toward stopAccel without regard to the planner, and the car
  braked at -1.7 m/s^2 against the -0.85 it had been asked for, stopping well short of
  the line. With no lead ahead, a stop that begins above ENTRY_HOLD_SPEED therefore
  keeps the braking it began with until the hold table is gentler than that.
  With a lead ahead the ramp is untouched.
- Each time the request crossed from braking into drive (12-22 mph), the hybrid
  driveline shoved: measured acceleration left the request by 1.0-1.7 m/s^2 for a
  fraction of a second. While moving, a rising request now passes slowly through
  LASH_LOW..LASH_HIGH. Braking is never delayed by this.

Route 00000029, checked against the seven besttest routes before it (169 segments), showed that
the end of a rolling soft stop eased the request too far. Following the G90 table (-0.18 at
0.16 m/s), the hybrid's creep torque can win: at 396.3-396.7 s the car surged from -0.4 to
+0.7 m/s^2 (device accelerometer) while -0.18 to -0.23 was requested, and at 546 s it swung from
-0.4 to +0.24 to -0.37 m/s^2 at -0.3. On route 26 it crawled at 0.3 m/s for 2 s with -0.30
requested. Requests of -0.43 to -0.53 at 0.4-0.55 m/s gave clean deceleration on routes 26 and 29.
While the wheels still roll, the soft stop therefore never eases below ROLLING_HOLD_MIN. It never
brakes harder than the planner asks.
"""

import math

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.g90_longitudinal import HOLD_ACCEL, HOLD_SPEED, RELAX_SPEED, RELAX_STEP
from opendbc.car.hyundai.values import CAR, is_blended
from opendbc.car.structs import CarControl

LongCtrlState = CarControl.Actuators.LongControlState

HOLD_RESTORE_STEP = 1.0 * DT_CTRL
# Limit the PID-to-stopping transition to the brief crossover observed on
# routes 20-23. These bounds apply only to the additional smoothing.
HANDOFF_TICKS = round(.40 / DT_CTRL)
HANDOFF_FADE_TICKS = round(.20 / DT_CTRL)
MAX_HANDOFF_DELTA = .12  # m/s² relative to the ordinary rolling table
# StopReq after a rolling soft stop: once standstill has lasted this long.
STOP_REQUEST_DELAY_FRAMES = round(0.3 / DT_CTRL)
# Fallback if the car crawls without reaching standstill: StopReq after this long below CRAWL_SPEED.
CRAWL_SPEED = 0.3
STOP_REQUEST_CRAWL_FRAMES = round(2.0 / DT_CTRL)
# On a grade (|pitch| from the calibrated pose) StopReq follows standstill without the delay.
GRADE_HOLD_PITCH = 0.03  # rad, about 3 %
# A stop that starts faster than this with no lead keeps its entry braking (never weaker than
# ENTRY_MIN_BRAKE) instead of LongControl's synthetic ramp toward stopAccel.
ENTRY_HOLD_SPEED = 1.2  # m/s, where the hold table reaches -1.0
ENTRY_MIN_BRAKE = -0.5
# Driveline lash: a rising request crosses this band at LASH_RISE while moving faster than LASH_MIN_SPEED.
LASH_LOW = -0.2
LASH_HIGH = 0.3
LASH_RISE = 0.5  # m/s^3
LASH_MIN_SPEED = 1.0
# A rolling soft stop never eases below this (route 29: creep torque won at the G90 table's lightest values).
ROLLING_HOLD_MIN = -0.45
# Bound the positive rise after the lash band and on moving lead departures.
# Ramp less aggressively near walking speed. Preserve the existing hill launch.
LAUNCH_RISE = .35  # m/s^3
HANDOVER_RISE = 1.0  # m/s^3


def eligible(cp):
  return bool(cp.carFingerprint == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl and not is_blended(cp))


class SonataSoftStop:
  def __init__(self, stop_accel: float = -2.0):
    self.stop_accel = stop_accel
    self.output = 0.0
    self.pid_entry = None
    self.handoff = None
    self.last_request = 0.0
    self.grade = False
    self.pid_last = None
    self._reset()

  def _reset(self):
    self.stopped = False
    self.engaged = False
    self.rolled = False
    self.firm = False
    self.stopped_frames = 0
    self.crawl_frames = 0
    self.crawl_reference = None
    self.no_progress_frames = 0
    self.hold_requested = False
    self.entry_floor = None

  def update(self, accel: float, speed: float, standstill: bool, state, active: bool, *,
             measured_accel: float | None = None, pitch: float | None = None, lead_visible: bool | None = None) -> float:
    self.grade = pitch is not None and math.isfinite(pitch) and abs(pitch) >= GRADE_HOLD_PITCH
    previous, self.last_request = self.last_request, accel
    slowing = measured_accel is not None and -1.2 <= measured_accel <= -0.55
    if not active or state != LongCtrlState.stopping:
      moving = active and state == LongCtrlState.pid and not standstill
      if moving and speed >= LASH_MIN_SPEED and accel > self.output and self.output < LASH_HIGH:
        accel = min(accel, max(self.output, LASH_LOW) + LASH_RISE * DT_CTRL)
      # Route 29/4: the first enabled frame can still report 'off' while carrying
      # the next positive target. Do not transmit it or seed the ramp with it.
      if active and state == LongCtrlState.off and not standstill and speed > .1 and accel > 0.0:
        accel = 0.0
      # The ordinary crossover can finish with a backlog, then jump to the
      # target in one tick. Limit only growing, positive demand once rolling.
      if (moving and speed > 0. and measured_accel is not None and math.isfinite(measured_accel) and
          pitch is not None and math.isfinite(pitch) and pitch < GRADE_HOLD_PITCH and
          accel > max(0.0, self.output)):
        rise = LAUNCH_RISE + (HANDOVER_RISE - LAUNCH_RISE) * min(1., speed / 6.)
        accel = min(accel, max(0.0, self.output) + rise * DT_CTRL)
      self.pid_entry = accel if moving and slowing else None
      self.pid_last = accel if moving else None
      self.handoff = None
      self.output = accel
      self._reset()
      return accel
    if not self.engaged and self.pid_last is not None and speed > ENTRY_HOLD_SPEED:
      self.entry_floor = min(self.pid_last, ENTRY_MIN_BRAKE)
    self.pid_last = None
    self.engaged = True
    # Any lead ahead restores the full stopping ramp for the rest of this stop.
    if lead_visible is not False:
      self.entry_floor = None
    self.rolled = self.rolled or not (self.stopped or standstill)
    # Route 23: the synthetic 1 m/s³ hold ramp briefly deepened an already
    # established stop before the rolling table took over. Bridge only that
    # crossover. A new demand, loss of deceleration or interrupted PID cancels it.
    if self.pid_entry is not None:
      if -1.0 <= self.pid_entry <= -0.65 and 0.8 <= speed <= 1.12:
        self.handoff = (self.pid_entry, 0)
      self.pid_entry = None
    if self.handoff is not None:
      _, ticks = self.handoff
      # Only a normal 100 Hz stop ramp qualifies, allowing for float32 rounding.
      normal_ramp = abs(previous - accel - HOLD_RESTORE_STEP) < 1e-5
      if standstill or not 0.7 <= speed <= 1.12 or ticks >= HANDOFF_TICKS or not slowing or not normal_ramp:
        self.handoff = None
    self.stopped = self.stopped or standstill
    self.stopped_frames = self.stopped_frames + 1 if self.stopped else 0
    # Route 29/6 crossed the crawl boundary again before standstill. Do not
    # let a speed rebound restart the timeout or withdraw an asserted hold.
    if abs(speed) < CRAWL_SPEED or self.crawl_frames:
      self.crawl_frames += 1
    if not self.stopped and (abs(speed) <= .5 or self.crawl_reference is not None):
      if self.crawl_reference is None or abs(speed) <= self.crawl_reference - .025:
        self.crawl_reference = abs(speed)
        self.no_progress_frames = 0
      self.no_progress_frames += 1
      if (abs(speed) >= self.crawl_reference + .05 or self.no_progress_frames >= round(.35 / DT_CTRL)) and accel <= -.5:
        self.hold_requested = True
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
    floor = self.entry_floor if self.entry_floor is not None else -math.inf
    if speed > HOLD_SPEED[-1]:
      self.output = max(accel, floor)
      return self.output
    target = min(0.0, max(accel, min(float(np.interp(speed, HOLD_SPEED, HOLD_ACCEL)), ROLLING_HOLD_MIN), floor))
    # Only smooth the extra release introduced by this policy. Never retain
    # more braking than a new, lighter controller request.
    release_step = float(np.interp(speed, RELAX_SPEED, RELAX_STEP))
    self.output = max(min(accel, 0.0), min(self.output + release_step, target))
    if self.handoff is not None and measured_accel is not None:
      entry, ticks = self.handoff
      # Do not add a second release ramp. Once the existing taper reaches
      # the incoming request, it owns the remainder of this stop.
      if self.output >= entry:
        self.handoff = None
      else:
        self.handoff = (entry, ticks + 1)
        # Blend back over the last 0.2 s or as feedback approaches the
        # qualification boundaries. Never ease beyond the incoming request.
        time_weight = (HANDOFF_TICKS - ticks) / HANDOFF_FADE_TICKS
        feedback_weight = min(-.55 - measured_accel, measured_accel + 1.2) / .10
        return min(entry, self.output + MAX_HANDOFF_DELTA * min(1., time_weight, feedback_weight))
    return self.output

  def stop_request(self, stopping: bool) -> bool:
    """SCC12 StopReq for this frame; call after update()."""
    if not stopping or not self.engaged:
      return stopping
    # Firm braking, a stop that began at standstill, or a car that keeps crawling keeps
    # the factory stop. A rolling soft stop hands over only once the wheels stand still,
    # and at once on a grade.
    delay = 1 if self.grade else STOP_REQUEST_DELAY_FRAMES
    self.hold_requested |= (self.firm or not self.rolled or self.stopped_frames >= delay or
                            self.crawl_frames >= STOP_REQUEST_CRAWL_FRAMES)
    return self.hold_requested
