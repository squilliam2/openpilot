"""Display-only cue for an unexpected slowdown prediction on the Sonata Hybrid."""

import math


class SlowdownNotice:
  def __init__(self):
    self._last_notice = 0
    self._drive = None
    self._clear()

  def _clear(self):
    self._stamp = self._first = self._frame = self._capture = self._votes = self._until = 0
    return False

  def update(self, drive, now_ns, boot_offset, stamps, car, control, selfdrive, model) -> bool:
    if drive != self._drive:
      self._drive = drive
      self._last_notice = 0
      self._clear()
    if not drive or not drive[1] or car is None or control is None or selfdrive is None or model is None:
      return self._clear()
    try:
      stamp = stamps['modelV2']
      if (not all(drive[1] < stamps[key] <= now_ns <= stamps[key] + 150_000_000
                  for key in ('modelV2', 'carState', 'carControl', 'selfdriveState')) or
          not selfdrive.enabled or not selfdrive.active or not selfdrive.experimentalMode or selfdrive.alertType or
          not control.longActive or not car.canValid or car.canTimeout or car.brakePressed or car.gasPressed or
          car.stockAeb or car.stockFcw or car.leftBlinker or car.rightBlinker or
          not math.isfinite(car.vEgo) or car.vEgo < 10. or not math.isfinite(car.aEgo) or car.aEgo <= -0.5 or
          model.big or model.frameAge or not model.frameId or str(model.meta.laneChangeState) != 'off'):
        return self._clear()
      frame, capture = model.frameId, model.timestampEof - boot_offset
      if not drive[1] < capture <= stamp <= now_ns <= capture + 150_000_000:
        return self._clear()
      if stamp == self._stamp:
        return now_ns < self._until if frame == self._frame and abs(capture - self._capture) < 1_000_000 else self._clear()
      # A slower display can miss a camera frame. Count the missing vote as
      # negative. A larger gap, replay seek or impossible cadence starts over.
      step = int(frame - self._frame)
      if not (self._stamp and step in (1, 2) and 0 < stamp - self._stamp <= 125_000_000 and
              abs(capture - self._capture - 50_000_000 * step) <= 25_000_000):
        self._clear()
        step = 1
      speeds = model.velocity.x
      probs = model.meta.disengagePredictions.brakePressProbs
      if len(speeds) != 33 or len(probs) != 6 or not 0. <= probs[0] <= 1. or not math.isfinite(speeds[-1]) or speeds[-1] < 0.:
        return self._clear()
    except (AttributeError, IndexError, KeyError, TypeError, ValueError):
      return self._clear()

    self._stamp, self._frame, self._capture = stamp, frame, capture
    self._first = self._first or capture
    # These correlated forecasts do not identify a light or establish a need to brake.
    # Require two fresh observations in four frames after a second of stable local inference.
    vote = probs[0] >= 0.5 and speeds[-1] < 0.55 * car.vEgo
    self._votes = ((self._votes << step) | int(vote)) & 15
    if (vote and self._votes.bit_count() >= 2 and capture - self._first >= 1_000_000_000 and
        (not self._last_notice or stamp - self._last_notice >= 10_000_000_000)):
      self._last_notice = stamp
      self._until = stamp + 1_000_000_000
    return now_ns < self._until
