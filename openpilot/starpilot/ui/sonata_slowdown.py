"""Display-only cue for an unexpected slowdown prediction on the Sonata Hybrid."""

import math


class SlowdownQueue:
  """Recover one model event between matching live snapshots. Never wait."""

  def __init__(self):
    self.sock = None
    self.attempted = False
    self.pending = None

  def sample(self, previous, stamp, model, read):
    import fastcapnp as capnp
    from openpilot.cereal import messaging

    try:
      if not self.attempted:
        # Native msgq allocates a reader slot on each connect. Keep one socket
        # across pedal overrides, mode changes and history resets.
        self.attempted = True
        self.sock = messaging.sub_sock('modelV2', conflate=False)
        return None
      if self.sock is None:
        return None
      first = None
      pending, self.pending = self.pending, None
      # Two normal messages and at most two older ones after an interruption.
      for index in range(4):
        buffered = index == 0 and pending is not None and pending[0] == previous
        event = pending[1] if buffered else messaging.recv_one_or_none(self.sock)
        if event is None:
          return None
        if event.logMonoTime > stamp:
          # The secondary reader can race ahead of the UI snapshot. Retain
          # one publication for the next adjacent snapshot only. Do not vote
          # until the new snapshot and its preceding capture are verified.
          if not buffered and event.logMonoTime - stamp <= 125_000_000:
            self.pending = stamp, event
          return None
        if event.logMonoTime <= previous:
          continue
        if event.logMonoTime == stamp:
          if (read is not None and first is not None and event.valid and event.which() == first.which() == 'modelV2' and
              event.modelV2.frameId == model.frameId and event.modelV2.timestampEof == model.timestampEof):
            return read(first)
          return None
        if first is not None:
          return None
        first = event
    except (AttributeError, IndexError, TypeError, ValueError, RuntimeError, OSError, messaging.IpcError, capnp.KjException):
      return None
    return None


class SlowdownNotice:
  def __init__(self, queue=None):
    self._queue = queue
    self._last_notice = 0
    self._drive = None
    self._clear()

  def _clear(self):
    self._speed = 0.
    self._stamp = self._first = self._frame = self._capture = self._votes = self._until = 0
    return False

  @staticmethod
  def _vote(model, speed):
    speeds = model.velocity.x
    probs = model.meta.disengagePredictions.brakePressProbs
    if len(speeds) != 33 or len(probs) != 6 or not 0. <= probs[0] <= 1. or not math.isfinite(speeds[-1]) or speeds[-1] < 0.:
      return None
    return probs[0] >= 0.5 and speeds[-1] < 0.55 * speed

  def _record(self, vote, stamp, capture, step):
    # These correlated forecasts do not identify a light or establish a need to brake.
    # Require two fresh observations in four frames after a second of stable local inference.
    self._votes = ((self._votes << step) | int(vote)) & 15
    if (vote and self._votes.bit_count() >= 2 and capture - self._first >= 1_000_000_000 and
        (not self._last_notice or stamp - self._last_notice >= 10_000_000_000)):
      self._last_notice = stamp
      self._until = stamp + 1_000_000_000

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
      # A larger gap, replay seek or impossible cadence starts over.
      step = int(frame - self._frame)
      if not (self._stamp and step in (1, 2) and 0 < stamp - self._stamp <= 125_000_000 and
              abs(capture - self._capture - 50_000_000 * step) <= 25_000_000):
        self._clear()
        step = 1
      vote = self._vote(model, car.vEgo)
      if vote is None:
        return self._clear()

      # Verify both adjacent display samples first. Only the single intervening
      # capture can supply a missing vote, at its own time and at both ego speeds.
      if self._queue is not None:
        def read(middle):
          mid = middle.modelV2
          recorded = mid.timestampEof - boot_offset
          if (not middle.valid or mid.frameId != frame - 1 or mid.big or mid.frameAge or str(mid.meta.laneChangeState) != 'off' or
              not self._capture < recorded <= middle.logMonoTime < stamp or
              abs(recorded - self._capture - 50_000_000) > 25_000_000 or abs(capture - recorded - 50_000_000) > 25_000_000):
            return self._clear()
          if now_ns > recorded + 150_000_000:
            return None
          prior = self._vote(mid, min(car.vEgo, self._speed))
          if prior is None:
            return self._clear()
          self._record(prior, middle.logMonoTime, recorded, 1)
          return True

        if self._queue.sample(self._stamp, stamp, model, read if step == 2 else None) is not None:
          step = 1
    except (AttributeError, IndexError, KeyError, TypeError, ValueError):
      return self._clear()

    self._stamp, self._frame, self._capture, self._speed = stamp, frame, capture, car.vEgo
    self._first = self._first or capture
    self._record(vote, stamp, capture, step)
    return now_ns < self._until
