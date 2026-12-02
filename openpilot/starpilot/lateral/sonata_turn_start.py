"""Sonata (owner's car): has the driver really started a turn toward the signalled side?

Used by the driving model's turn request (navigation/intent.py) and by the controller's slow-turn assist
(controlsd), so neither can start a turn on its own. A turn counts as started only when, at the same moment:
the driver has pushed the wheel toward the signalled side within the last 2 s, the wheel is turned at least
90 degrees that way, and the car has already swung round at least 40 degrees that way (about halfway round a
corner). A lane change or a swerve into a turn lane never does both at once: its heading is greatest exactly when
the wheel passes back through centre, and even a 3.5 m swerve at full steering lock turns the car only about
32 degrees. The turn is over once the wheel has been back within 20 degrees of centre for half a second (the
heading is then measured afresh). Pushing the wheel against the turn cancels it until the signal is switched off
and on again."""
import math

START_ANGLE_DEG = 90.
START_HEADING_DEG = 40.
DRIVER_RECENT_NS = 2_000_000_000
HEADING_FORGET_M = 30.  # forgets heading over distance driven, so a steering-sensor offset cannot add up
DONE_ANGLE_DEG = 20.
DONE_NS = 500_000_000
MAX_STEP_S = .2


class DriverTurnStart:
  def __init__(self, cp=None):
    try:
      self.steer_ratio, self.wheelbase = float(cp.steerRatio), float(cp.wheelbase)
    except (AttributeError, TypeError, ValueError):
      self.steer_ratio = self.wheelbase = 0.
    if not (math.isfinite(self.steer_ratio) and self.steer_ratio > 1. and math.isfinite(self.wheelbase) and self.wheelbase > 1.):
      self.steer_ratio, self.wheelbase = 15.26, 2.84
    self.direction = 0
    self.reset()

  def reset(self):
    self.armed = False
    self.blocked = False
    self.straight_since_ns = None
    self.heading = 0.
    self.last_ns = None
    self.driver_ns = None

  def update(self, cs, now_ns) -> bool:
    """Call every frame (any rate). Returns whether the driver has started a turn that is still going."""
    try:
      direction = -1 if cs.leftBlinker and not cs.rightBlinker else 1 if cs.rightBlinker and not cs.leftBlinker else 0
    except AttributeError:
      direction = 0
    if direction != self.direction:
      self.direction = direction
      self.reset()
    if direction == 0:
      return False
    try:
      now_ns = int(now_ns)
      speed, angle = float(cs.vEgo), float(cs.steeringAngleDeg)
      pressed, torque = bool(cs.steeringPressed), float(cs.steeringTorque)
    except (AttributeError, TypeError, ValueError, OverflowError):
      self.armed = False
      return False
    if not (math.isfinite(speed) and math.isfinite(angle) and math.isfinite(torque)):
      self.armed = False
      return False
    into = angle * -direction  # positive angle and torque are to the left; direction -1 is left
    dt = 0. if self.last_ns is None else min(max((now_ns - self.last_ns) * 1e-9, 0.), MAX_STEP_S)
    self.last_ns = now_ns
    curvature = math.tan(math.radians(into) / self.steer_ratio) / self.wheelbase
    ds = max(speed, 0.) * dt
    self.heading += curvature * ds - self.heading * min(ds / HEADING_FORGET_M, 1.)
    if pressed and torque * direction > 0:  # the driver steers against the turn: cancelled until re-signalled
      self.armed, self.blocked = False, True
    elif pressed and torque * direction < 0:
      self.driver_ns = now_ns
    if into >= DONE_ANGLE_DEG:
      self.straight_since_ns = None
    elif self.straight_since_ns is None:
      self.straight_since_ns = now_ns
    elif now_ns - self.straight_since_ns >= DONE_NS:
      # Driving straight again: any turn is finished (another needs the driver again) and the heading restarts here.
      self.armed, self.heading = False, 0.
    if (not self.armed and not self.blocked and self.driver_ns is not None and now_ns - self.driver_ns <= DRIVER_RECENT_NS and
        into >= START_ANGLE_DEG and self.heading >= math.radians(START_HEADING_DEG)):
      self.armed, self.straight_since_ns = True, None
    return self.armed and not self.blocked
