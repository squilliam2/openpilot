"""A signal toward a side with no lane while slowing is a turn, not a lane change."""

import math


MIN_LANE_ROOM_M = 2.0
MAX_SPEED_MPS = 14.0
MAX_ACCEL = -0.3
CONFIRM_FRAMES = 10
MAX_AGE_NS = 150_000_000


def side_room(model, direction: int) -> float | None:
  """Lateral room between our lane line and the road edge on the signaled side (direction -1 left, 1 right)."""
  try:
    line = model.laneLines[1 if direction < 0 else 2].y[0]
    edge = model.roadEdges[0 if direction < 0 else 1].y[0]
    room = (edge - line) * direction
    return room if math.isfinite(room) and line * direction > 0. and room > 0. else None
  except (AttributeError, IndexError, TypeError, ValueError):
    return None


class SideTurn:
  def __init__(self):
    self.frames = self.direction = self.capture_ns = 0

  def current(self, cs, now_boot_ns: int) -> bool:
    # Inference consumes the previous frame, after carState has updated.
    direction = int(cs.rightBlinker) - int(cs.leftBlinker)
    return (self.frames >= CONFIRM_FRAMES and direction == self.direction and
            0 < self.capture_ns <= now_boot_ns <= self.capture_ns + MAX_AGE_NS and
            not cs.standstill and 0. < cs.vEgo < MAX_SPEED_MPS and math.isfinite(cs.aEgo) and cs.aEgo <= MAX_ACCEL)

  def update(self, model, v_ego: float, a_ego: float, left_blinker: bool, right_blinker: bool, standstill: bool,
             *, capture_ns: int | None = None) -> bool:
    direction = -1 if left_blinker and not right_blinker else 1 if right_blinker and not left_blinker else 0
    if direction != self.direction:
      self.direction, self.frames = direction, 0
    if capture_ns is not None:
      if capture_ns <= self.capture_ns:
        self.frames = 0
        return False
      if capture_ns - self.capture_ns > MAX_AGE_NS:
        self.frames = 0
      self.capture_ns = capture_ns
    room = side_room(model, direction) if direction else None
    if (room is None or standstill or not (math.isfinite(v_ego) and math.isfinite(a_ego)) or
        not 0. < v_ego < MAX_SPEED_MPS or a_ego > MAX_ACCEL or room >= MIN_LANE_ROOM_M):
      self.frames = 0
      return False
    self.frames = min(self.frames + 1, CONFIRM_FRAMES)
    return self.frames >= CONFIRM_FRAMES
