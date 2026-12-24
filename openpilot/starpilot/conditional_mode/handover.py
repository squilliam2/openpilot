"""How far the plan reaches, just after the large driving model handed back to the small one.

The small model starts with an empty memory, and for about a second its path is too short: 7.5 to 8.5 s of travel
where 10 is normal. Stop detection reads a short path as a stop ahead. On Dec 23 that braked the car at 1.4 m/s^2 at
70 mph on an empty road, half a second after the laptop was lost. Until the small model has settled, the large
model's last path counts, less the distance driven since.

A real stop still gets through: there the small model's path is not only short, it also ends slow. In the five losses of
that drive its path ended at 73 % of the car's speed or more, at a red light at 26 %.
"""
from __future__ import annotations

import math

SETTLE_S = 1.5
MAX_STEP_S = 0.5
STOPPING = 0.6  # a path that ends below this share of the car's speed is a stop


class SettledHorizon:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.reach: float | None = None  # what is left of the large model's path, m
    self.end_speed = 0.0  # its speed at the end of the path, m/s
    self.answer: float | None = None  # the large model's path as published, to tell a repeated answer from a new one
    self.big_s = self.last_s = 0.0

  def step(self, model, horizon: float | None, speed: float | None, stamp_s: float) -> float | None:
    """`horizon`, or while the small model settles the large model's. An unusable path stays unusable."""
    end_speed = self._end_speed(model)
    if getattr(model, 'big', False) is True:
      if horizon is None or end_speed is None:
        self.reset()
        return horizon
      repeated = horizon == self.answer and self._drive_on(speed, stamp_s)  # a late answer is published again
      if not repeated:
        self.reach, self.answer, self.last_s = horizon, horizon, stamp_s
      self.end_speed, self.big_s = end_speed, stamp_s
      return self.reach
    if self.reach is None:
      return horizon
    if stamp_s - self.big_s > SETTLE_S or not self._drive_on(speed, stamp_s):
      self.reset()
      return horizon
    if horizon is None:
      return None
    stopping = end_speed is not None and end_speed < STOPPING * speed
    return min(horizon, self.reach) if stopping else self.reach

  @staticmethod
  def _end_speed(model) -> float | None:
    try:
      speeds = tuple(model.velocity.x)  # an empty message list has no [-1] and fails in its own way
      end_speed = float(speeds[-1])
    except (AttributeError, IndexError, TypeError, ValueError):
      return None
    return max(end_speed, 0.0) if math.isfinite(end_speed) else None

  def _drive_on(self, speed: float | None, stamp_s: float) -> bool:
    """Take the distance driven off the large model's path. False without a continuous drive."""
    dt = stamp_s - self.last_s
    if self.reach is None or speed is None or not 0.0 <= dt <= MAX_STEP_S:
      return False
    self.last_s = stamp_s
    # a path that ends moving goes on at that speed: only one that ends in a stop gets shorter as the car drives
    self.reach = min(max(self.reach + (self.end_speed - max(speed, 0.0)) * dt, 0.0), 500.0)
    return True
