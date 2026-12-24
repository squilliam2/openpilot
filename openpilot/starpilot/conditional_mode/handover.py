"""How far the plan reaches, just after the large driving model handed back to the small one.

The small model starts with an empty memory, and for about a second its path is too short: 7.5 to 8.5 s of travel
where 10 is normal. Stop detection reads a short path as a stop ahead. On Dec 23 that braked the car at 1.4 m/s^2 at
70 mph on an empty road, half a second after the laptop was lost. Until the small model has settled, the large
model's last path counts, less the distance driven since.
"""
from __future__ import annotations

import math

SETTLE_S = 1.5
MAX_STEP_S = 0.5


class SettledHorizon:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.reach: float | None = None  # what is left of the large model's path, m
    self.end_speed = 0.0  # its speed at the end of the path, m/s
    self.big_s = self.last_s = 0.0

  def step(self, model, horizon: float | None, speed: float | None, stamp_s: float) -> float | None:
    """`horizon`, or while the small model settles the large model's. An unusable path stays unusable."""
    if getattr(model, 'big', False) is True:
      try:
        end_speed = float(model.velocity.x[-1])
      except (AttributeError, IndexError, TypeError, ValueError):
        end_speed = math.nan
      if horizon is None or not math.isfinite(end_speed):
        self.reset()
      else:
        self.reach, self.end_speed, self.big_s, self.last_s = horizon, max(end_speed, 0.0), stamp_s, stamp_s
      return horizon
    if self.reach is None:
      return horizon
    dt = stamp_s - self.last_s
    if speed is None or not 0.0 <= dt <= MAX_STEP_S or stamp_s - self.big_s > SETTLE_S:
      self.reset()
      return horizon
    self.last_s = stamp_s
    # a path that ends moving goes on at that speed: only one that ends in a stop gets shorter as the car drives
    self.reach = min(max(self.reach + (self.end_speed - max(speed, 0.0)) * dt, 0.0), 500.0)
    return None if horizon is None else self.reach
