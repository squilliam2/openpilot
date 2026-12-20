"""Short recovery after a confirmed adjacent pass on the Sonata Hybrid."""

import math

from openpilot.starpilot.conditional_mode.ui_action import fresh_service
from openpilot.starpilot.longitudinal.adjacent_gate import (MAX_OFFSET, MIN_OFFSET, MIN_REACH, MIN_SLOWER, MIN_TRACK_SPEED,
                                                          REACH_SECONDS, SERVICE, _path_y)


class PassRecovery:
  def __init__(self):
    self.reset()

  def reset(self):
    self.extra = self.clear_time = 0.
    self.drive = self.stamp = self.start = self.last_seen = 0
    self.distance = self.initial = math.inf
    self.track = -1
    self.cleared = False

  def update(self, sm, drive: int, now: int, held: bool) -> tuple[float, float]:
    """Return extra ramp rate and a fraction of the usual ceiling. Never change an active hold."""
    try:
      if not all(fresh_service(sm, name, drive, now, 125_000_000) for name in (SERVICE, 'modelV2', 'radarState', 'carState')):
        self.reset()
        return 0., 1.
      stamp = sm.logMonoTime[SERVICE]
      if self.drive != drive or not 0 < stamp - self.stamp <= 125_000_000:
        self.reset()
      self.drive, self.stamp = drive, stamp
      if not held and self.track < 0:
        return 0., 1.
      car = sm['carState']
      v = float(car.vEgo)
      position = sm['modelV2'].position
      xs, ys = list(position.x), list(position.y)
      if (car.leftBlinker or car.rightBlinker or not math.isfinite(v) or v < 14. or len(xs) != len(ys) or len(xs) < 2 or
          not all(math.isfinite(x) for x in xs + ys) or any(a >= b for a, b in zip(xs, xs[1:], strict=False)) or
          xs[-1] < REACH_SECONDS * v or not sm[SERVICE].points):
        self.reset()
        return 0., 1.
      near = None
      limit = 1.
      for point in sm[SERVICE].points:
        d, y, dv = float(point.dRel), float(point.yRel), float(point.vRel)
        if not all(math.isfinite(x) for x in (d, y, dv)):
          self.reset()
          return 0., 1.
        if not 0. < d <= max(MIN_REACH, REACH_SECONDS * v) or v + dv < MIN_TRACK_SPEED:
          continue
        offset = abs(-y - _path_y(xs, ys, d))
        if held and dv <= -MIN_SLOWER and d <= 6. and MIN_OFFSET < offset < MAX_OFFSET and point.trackId >= 0:
          if near is None or d < near[0]:
            near = d, point.trackId
        if not held and dv < 0. and offset <= MAX_OFFSET:
          self.reset()
          return 0., 1.
        if not held and dv <= -MIN_SLOWER and offset > MAX_OFFSET:
          limit = min(limit, (offset - MAX_OFFSET) / .15)
      if held:
        self.extra = self.clear_time = 0.
        if near is None:
          self.reset()
          return 0., 1.
        d, track = near
        if self.cleared or track != self.track or d > self.distance + 1.:
          self.start, self.initial = stamp, d
        self.track, self.distance, self.last_seen, self.cleared = track, d, stamp, False
        return 0., 1.
      # Loss of a target still ahead, a short-lived point, or a new drive cannot arm recovery.
      elapsed = (stamp - self.last_seen) * 1e-9
      if self.distance > .5 or self.initial - self.distance < 1. or self.last_seen - self.start < 500_000_000 or elapsed > 2.5:
        self.reset()
        return 0., 1.
      self.cleared = True
      return (.18 if elapsed < 1. and limit >= 1. else 0.), limit
    except (ArithmeticError, AttributeError, IndexError, KeyError, TypeError, ValueError):
      self.reset()
      return 0., 1.
