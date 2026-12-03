"""Sonata (owner's car): when may the car start a signalled turn by itself, and when must it stop?

The turn signal alone never starts a turn (StarPilot asks the driving model to "turn now" the moment the signal is on
below 20 mph, which is what made the car cut across solid lines before the end of the road). With the signal on, the
car starts the turn by itself only when the driving model itself detects the turn: its own forecast (not the signal
fed back to it) says a turn toward the signalled side is happening now and over the next seconds, held for 0.3 s,
below 15 mph, and not stopping (SonataTurnForecast below; StarPilot's own check only looks while braking). Once the
forecast has reached 60 %, a dip to 40 % does not restart the 0.3 s count (the forecast wavers around 60 % in many real
turns). The driver
can also start it: pushing the wheel toward the turn with the wheel at 90 degrees or more and the car already swung
round 40 degrees (a lane change or swerve never does both). Either way the car then finishes the turn.

It stops helping:
- when the turn is done: the car has swung round at least 45 degrees and the wheel has been back within 20 degrees
  of centre for half a second (even if the signal has not cancelled itself);
- when the driver holds the wheel against the turn the car is making for 0.3 s, until the signal is switched off and
  on again (a brief touch, or steering the other way before the turn starts, does not count);
- when nothing happens: 50 m driven since it started (or since a stop) without the car turning 20 degrees (a false
  alarm), until the signal is switched off and on again.
After a finished turn only the driver can start another one on the same signal."""
import math

from openpilot.starpilot.lateral.signal_turn import MAX_AGE_NS, MAX_SPEED_MPS, SignalTurnEvidence

# Owner's drives (Nov 29 - Dec 1): the one model detection that came 15 m early was at 18 mph; turns are taken slower.
MODEL_MAX_SPEED = 15 * 0.44704
# Owner's drives (Nov 28 - Nov 30, 36 signalled turns): looking only while braking or below 10 mph, with the
# forecast held above 60 %, the car would have started 17 of them by itself. Looking at any speed up to 15 mph and
# letting a followed forecast dip to 40 %: 32 of 36, still no start that was not followed by a turn, and all but
# two within 2 s of the turn (those two: 4 m and 9 m before it, at a crawl).
FORECAST_ROLLING_MPS = MODEL_MAX_SPEED
FORECAST_KEEP_PROBABILITY = .4
# Dec 2 drives: 0.5 s; 0.3 s starts turns 0.2 s sooner with the same results on the Nov 28-30 turns (32 of 36, no
# start without a real turn).
MODEL_HOLD_NS = 300_000_000
# A driver steering against a turn the car is making cancels it only when held this long (a brief touch or a
# correction on the approach does not).
AGAINST_NS = 300_000_000
START_ANGLE_DEG = 90.
START_HEADING_DEG = 40.
DRIVER_RECENT_NS = 2_000_000_000
HEADING_FORGET_M = 30.  # forgets heading over distance driven, so a steering-sensor offset cannot add up
DONE_TURNED_DEG = 45.
DONE_ANGLE_DEG = 20.
DONE_NS = 500_000_000
FALSE_ALARM_M = 50.
FALSE_ALARM_TURNED_DEG = 20.
MAX_STEP_S = .2


class SonataTurnStart:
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
    self.reason = None
    self.blocked = False      # cancelled until the signal is switched off and on again
    self.model_used = False   # the model's detection already started a turn on this signal
    self.heading = 0.         # recent heading change toward the signalled side (radians, forgets over distance)
    self.turned = 0.          # heading change since the turn started (radians)
    self.travelled = 0.       # metres since the turn started
    self.straight_since_ns = None
    self.model_since_ns = None
    self.driver_ns = None
    self.against_since_ns = None
    self.last_ns = None
    self.event = None         # 'armed' / 'finished' / 'cancelled' / 'false alarm' on the frame it happened

  def update(self, cs, now_ns, *, model_turn=False) -> bool:
    """Call every frame. model_turn: the driving model's own forecast currently detects the signalled turn."""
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
    if self.last_ns == now_ns:
      return self.armed
    self.event = None
    into = angle * -direction  # positive angle and torque are to the left; direction -1 is left
    dt = 0. if self.last_ns is None else min(max((now_ns - self.last_ns) * 1e-9, 0.), MAX_STEP_S)
    self.last_ns = now_ns
    ds = max(speed, 0.) * dt
    turn = math.tan(math.radians(into) / self.steer_ratio) / self.wheelbase * ds
    self.heading += turn - self.heading * min(ds / HEADING_FORGET_M, 1.)

    against = pressed and torque * direction > 0  # the driver steers against the signalled side
    if against and self.armed:
      if self.against_since_ns is None:
        self.against_since_ns = now_ns
      if now_ns - self.against_since_ns >= AGAINST_NS:  # held against the turn the car is making: cancel it
        self.event = 'cancelled'
        self.armed, self.blocked = False, True
    else:
      self.against_since_ns = None
    if pressed and torque * direction < 0:
      self.driver_ns = now_ns
    if into >= DONE_ANGLE_DEG:
      self.straight_since_ns = None
    elif self.straight_since_ns is None:
      self.straight_since_ns = now_ns
    straight = self.straight_since_ns is not None and now_ns - self.straight_since_ns >= DONE_NS
    if straight and not self.armed:
      self.heading = 0.  # driving straight: heading is measured afresh from here

    if self.armed:
      self.turned += turn
      self.travelled = 0. if speed < .1 else self.travelled + ds  # a stop at the line restarts the count
      if self.turned >= math.radians(DONE_TURNED_DEG) and straight:
        self.armed, self.event, self.heading = False, 'finished', 0.
      elif self.travelled >= FALSE_ALARM_M and self.turned < math.radians(FALSE_ALARM_TURNED_DEG):
        self.armed, self.blocked, self.event = False, True, 'false alarm'
      return self.armed
    if self.blocked:
      return False

    model_ok = bool(model_turn) and not self.model_used and speed <= MODEL_MAX_SPEED
    if model_ok:
      if self.model_since_ns is None:
        self.model_since_ns = now_ns
    else:
      self.model_since_ns = None
    driver = (self.driver_ns is not None and now_ns - self.driver_ns <= DRIVER_RECENT_NS and
              into >= START_ANGLE_DEG and self.heading >= math.radians(START_HEADING_DEG))
    if driver:
      self.reason = 'driver'
    elif model_ok and now_ns - self.model_since_ns >= MODEL_HOLD_NS:
      self.reason, self.model_used = 'model', True
    else:
      return False
    self.armed, self.event = True, 'armed'
    self.turned, self.travelled, self.straight_since_ns = 0., 0., None
    return True


class SonataTurnForecast(SignalTurnEvidence):
  """StarPilot's turn forecast check (the driving model's own prediction, not the signal fed back to it), which only
  looks while braking. On the Sonata it looks at any speed up to 15 mph (turns taken without braking, and pulling away
  from the line), and a forecast it is already following may dip to 40 % without starting the count over."""
  KEEP_PROBABILITY = FORECAST_KEEP_PROBABILITY
  def context(self, sm, now_ns):
    try:
      car, control, device, plan = (sm[name] for name in ('carState', 'carControl', 'deviceState', 'longitudinalPlan'))
      drive = device.startedMonoTime
      for name, age in (('carState', 100_000_000), ('carControl', 100_000_000),
                        ('deviceState', 2_000_000_000), ('longitudinalPlan', MAX_AGE_NS)):
        stamp, received = sm.logMonoTime[name], int(sm.recv_time[name] * 1e9)
        if (not sm.valid[name] or not sm.alive[name] or not 0 < drive <= stamp <= now_ns <= stamp + age or
            not drive <= received <= now_ns <= received + age):
          return None
      direction = -1 if car.leftBlinker and not car.rightBlinker else 1 if car.rightBlinker and not car.leftBlinker else 0
      slowing_or_rolling = math.isfinite(car.aEgo) and (car.aEgo <= -.5 or car.vEgo <= FORECAST_ROLLING_MPS)
      if (not device.started or not control.latActive or not car.canValid or car.canTimeout or car.standstill or
          car.steerFaultTemporary or car.steerFaultPermanent or str(car.gearShifter) != 'drive' or not direction or
          car.leftBlindspot and direction == -1 or car.rightBlindspot and direction == 1 or
          not math.isfinite(car.vEgo) or not .1 < car.vEgo < MAX_SPEED_MPS or
          not slowing_or_rolling or plan.shouldStop or
          not drive <= plan.modelMonoTime <= sm.logMonoTime['longitudinalPlan']):
        return None
      return int(drive), direction
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      return None
