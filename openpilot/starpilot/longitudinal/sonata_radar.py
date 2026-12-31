"""Shared evidence checks for the Sonata Hybrid. No sockets or control state."""
from dataclasses import dataclass
import math

from openpilot.cereal import log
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
  if not math.isfinite(x0):
    return math.nan
  for i in range(1, len(xs)):
    x = xs[i]
    if not x > x0 or not math.isfinite(x):
      return math.nan
    if x >= distance:
      # A stopping trajectory can flatten beyond the return. Reject it
      # only if the range becomes ambiguous or coverage is unknown.
      for j in range(i + 1, len(xs)):
        later = xs[j]
        if not math.isfinite(later) or later <= distance:
          return math.nan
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
    self.closest = math.inf
    self.progress = 0
    self.stamp = self.last_change = self.start = self.frames = self.votes = 0
    self.last_vote = 0

  def check_camera(self, model):
    # On a bend, a farther car in the next lane can line up laterally
    # with a nearer return. Check the camera lead at its own range in
    # camera coordinates. Revoke camera votes, not the continuous radar
    # history. A return to the lane still needs four independent votes.
    if len(model.leadsV3) and len(model.laneLines) == len(model.laneLineProbs) == 4:
      lead = model.leadsV3[0]
      if len(lead.x) and len(lead.y) and .8 <= model.laneLineProbs[1] <= 1. and .8 <= model.laneLineProbs[2] <= 1.:
        left = at_distance(model.laneLines[1], lead.x[0])
        right = at_distance(model.laneLines[2], lead.x[0])
        if 2.8 <= right - left <= 4.25 and left + .9 < lead.y[0] < right - .9:
          return True
    self.votes = self.last_vote = 0
    return False

  def observe(self, stamp, point, supported, *, now):
    # The Sonata can publish the same return on successive scans. A new
    # packet advances the stream clock, but cannot prove closing motion
    # or refresh the age of a frozen range, bearing and relative speed.
    if point is None or stamp <= self.stamp or (point == self.last and now - self.last_change > MAX_AGE):
      self.reset()
      return None
    old = self.last
    dt = (stamp - self.stamp) * 1e-9
    if (old is None or old.track != point.track or stamp - self.stamp > MAX_AGE or
        abs(point.distance - old.distance - dt * old.relative) > .8 or
        abs(point.relative - old.relative) > 1.25 or abs(point.lateral - old.lateral) > .65):
      self.reset()
      self.start = stamp
    if point != self.last:
      self.last_change = stamp
    # A changing bearing or relative speed alone cannot prove closing.
    # Check net progress on the radar clock, independent of packet age.
    # Allow up to half the qualification period for a new track to settle.
    # Once eligible, require progress within one freshness interval.
    if point.distance <= self.closest - .05:  # half a 0.1 m Mando range bin
      self.closest = point.distance
      self.progress = stamp
    elif stamp - self.progress > (MAX_AGE if stamp - self.start >= REQUIRED_SPAN else REQUIRED_SPAN // 2):
      self.reset()
      return None
    self.frames += 1
    self.stamp, self.last = stamp, point
    if stamp - self.last_vote > MAX_AGE:
      self.votes = 0
    if supported:
      self.votes += 1
      self.last_vote = stamp
    # A fresh packet can change bearing without advancing range, or arrive
    # without another camera vote. Age both observations at consumption.
    if (self.frames >= 8 and stamp - self.start >= REQUIRED_SPAN and self.votes >= 4 and
        now - min(self.last_vote, self.progress) <= MAX_AGE):
      return point
    return None


def candidate(model, radar, speed, covered):
  return candidate_search(model, radar, speed, covered)[:2]


def candidate_search(model, radar, speed, covered):
  # Keep the UI pair unchanged. Report the search stage without scanning the points twice.
  if not (14. <= speed <= 42. and len(model.laneLines) == len(model.laneLineProbs) == 4 and
          .80 <= model.laneLineProbs[1] <= 1. and .80 <= model.laneLineProbs[2] <= 1. and
          model.meta.laneChangeState == log.LaneChangeState.off and len(model.leadsV3)):
    return None, False, 'sceneUnavailable'
  vision = model.leadsV3[0]
  if not (len(vision.x) and len(vision.y) and len(vision.v)):
    return None, False, 'cameraUnavailable'
  best = None
  stage = 'noClosingReturn'
  for p in radar.points:
    x, y, v = p.dRel, p.yRel, p.vRel
    if not (25. < x < min(85., covered - 8.) and -12. <= v <= -2. and speed + v > 5. and
            x < -14. * v and abs(y) <= 4. and p.trackId > 0):
      continue
    stage = 'outsidePath'
    distance = x + RADAR_TO_CAMERA
    if not centered(y + at_distance(model.position, distance),
                    y + at_distance(model.laneLines[1], distance), y + at_distance(model.laneLines[2], distance)):
      continue
    if best is None or x < best.distance:
      best = Return(p.trackId, x, y, v)
  if best is None:
    return None, False, stage
  # A low-confidence camera lead can't establish a range. Use repeated
  # agreement on bearing and speed as supporting evidence only.
  x = vision.x[0] - RADAR_TO_CAMERA
  support = (.25 <= vision.prob <= 1. and best.distance + 8. < x < 2.3 * best.distance and
             abs(best.lateral + vision.y[0]) < 1.25 and abs(speed + best.relative - vision.v[0]) < 3.5)
  return best, support, 'matched'
