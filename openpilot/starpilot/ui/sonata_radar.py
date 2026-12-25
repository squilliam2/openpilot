"""Display-only check for a persistent, nearer moving return on the Sonata Hybrid.

No planner subscription, fused lead replacement, control input or brake request.
A missing marker is never evidence of a clear lane.
"""
from dataclasses import dataclass
import math
import time

from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA

MAX_AGE = 150_000_000
REQUIRED_SPAN = 700_000_000


@dataclass(frozen=True)
class Return:
  track: int
  distance: float
  lateral: float
  relative: float


def at_distance(line, distance):
  """Interpolate in camera coordinates. Reject an uncovered or folded approach."""
  xs, ys = line.x, line.y
  if len(xs) != 33 or len(ys) != 33 or not xs[0] <= distance <= xs[-1]:
    return math.nan
  x0 = xs[0]
  for i in range(1, len(xs)):
    x = xs[i]
    if not x > x0 or not math.isfinite(x):
      return math.nan
    if x >= distance:
      return ys[i - 1] + (ys[i] - ys[i - 1]) * ((distance - x0) / (x - x0))
    x0 = x
  return math.nan


def centered(offset, left, right):
  # Model y points right and radar y points left. All three values are
  # relative to the return at its own range, not the car's current heading.
  return (abs(offset) <= .8 and left < -.9 and right > .9 and
          2.8 <= right - left <= 4.25 and abs(left + right) <= 1.5)


class ClosingTrack:
  def __init__(self):
    self.reset()

  def reset(self):
    self.last = None
    self.stamp = self.start = self.frames = self.votes = 0
    self.last_vote = 0

  def observe(self, stamp, point, supported):
    if point is None or stamp <= self.stamp:
      self.reset()
      return None
    old = self.last
    dt = (stamp - self.stamp) * 1e-9
    if (old is None or old.track != point.track or stamp - self.stamp > MAX_AGE or
        abs(point.distance - old.distance - dt * old.relative) > .8 or
        abs(point.relative - old.relative) > 1.25 or abs(point.lateral - old.lateral) > .65):
      self.reset()
      self.start = stamp
    self.stamp, self.last = stamp, point
    self.frames += 1
    if stamp - self.last_vote > MAX_AGE:
      self.votes = 0
    if supported:
      self.votes += 1
      self.last_vote = stamp
    if self.frames >= 8 and stamp - self.start >= REQUIRED_SPAN and self.votes >= 4:
      return point
    return None


def candidate(model, radar, speed, covered):
  if not (14. <= speed <= 42. and len(model.laneLines) == len(model.laneLineProbs) == 4 and
          .80 <= model.laneLineProbs[1] <= 1. and .80 <= model.laneLineProbs[2] <= 1. and
          model.meta.laneChangeState == log.LaneChangeState.off and len(model.leadsV3)):
    return None, False
  vision = model.leadsV3[0]
  if not (len(vision.x) and len(vision.y) and len(vision.v)):
    return None, False
  best = None
  for p in radar.points:
    x, y, v = p.dRel, p.yRel, p.vRel
    if not (25. < x < min(85., covered - 8.) and -12. <= v <= -2. and speed + v > 5. and
            x < -14. * v and abs(y) <= 4. and p.trackId > 0):
      continue
    distance = x + RADAR_TO_CAMERA
    if not centered(y + at_distance(model.position, distance),
                    y + at_distance(model.laneLines[1], distance), y + at_distance(model.laneLines[2], distance)):
      continue
    if best is None or x < best.distance:
      best = Return(p.trackId, x, y, v)
  if best is None:
    return None, False
  # A low-confidence camera lead can't establish a range. Use repeated
  # agreement on bearing and speed only to show a distinct advisory.
  x = vision.x[0] - RADAR_TO_CAMERA
  support = (.25 <= vision.prob <= 1. and best.distance + 8. < x < 2.3 * best.distance and
             abs(best.lateral + vision.y[0]) < 1.25 and abs(speed + best.relative - vision.v[0]) < 3.5)
  return best, support


class SonataRadar:
  def __init__(self):
    self.sock = None
    self.check = ClosingTrack()
    self.last_model_ns = 0
    self.visible = None

  def clear(self):
    self.visible = None
    self.check.reset()

  def sample(self, sm, cp, enabled):
    if (not enabled or getattr(cp, 'carFingerprint', None) != 'HYUNDAI_SONATA_HYBRID' or
        getattr(cp, 'radarUnavailable', True) or not getattr(cp, 'openpilotLongitudinalControl', False)):
      self.sock = None
      self.clear()
      return None
    try:
      if self.sock is None:
        self.sock = messaging.sub_sock('radarTracks', conflate=True)
      event = messaging.recv_one_or_none(self.sock)
      return self.update(sm, event, time.monotonic_ns())
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, RuntimeError, OSError, OverflowError):
      self.clear()
      return None

  def update(self, sm, event, now):
    services = ('modelV2', 'radarState', 'carState')
    car, state = sm['carState'], sm['radarState']
    if (not sm.all_checks(list(services)) or not all(0 <= now - sm.logMonoTime[k] <= MAX_AGE for k in services)
        or car.leftBlinker or car.rightBlinker or car.standstill or car.steeringPressed or car.brakePressed
        or sm['modelV2'].meta.laneChangeState != log.LaneChangeState.off):
      self.clear()
      return None
    covered = math.inf
    for lead in (state.leadOne, state.leadTwo):
      if lead.present:
        if not 0. < lead.dRel < 500.:
          self.clear()
          return None
        covered = min(covered, lead.dRel)
    if event is None:
      if (not 0 <= now - self.check.stamp <= MAX_AGE or
          (self.visible is not None and covered <= self.visible.distance + 8.)):
        self.clear()
      return self.visible
    if (not event.valid or not 0 <= now - event.logMonoTime <= MAX_AGE or
        any(event.radarTracks.errors.to_dict().values())):
      self.clear()
      return None
    point, support = candidate(sm['modelV2'], event.radarTracks, car.vEgo, covered)
    # A repeated camera observation cannot confirm a return twice.
    model_ns = sm.logMonoTime['modelV2']
    if model_ns < self.last_model_ns:
      self.clear()
    self.visible = self.check.observe(event.logMonoTime, point, support and model_ns > self.last_model_ns)
    self.last_model_ns = model_ns
    return self.visible
