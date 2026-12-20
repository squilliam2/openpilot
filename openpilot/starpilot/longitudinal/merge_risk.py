"""Sonata Hybrid handling for potential merges and confirmed lead changes."""

from collections import deque
import math
from typing import NamedTuple

from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.conditional_mode.ui_action import fresh_service

SERVICE = 'radarTracks'
HISTORY_NS = 500_000_000
MAX_GAP_NS = 200_000_000


def eligible(cp) -> bool:
  return (getattr(cp, 'carFingerprint', None) == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl and
          not getattr(cp, 'radarUnavailable', True))


def _unit(value):
  return max(0., min(1., value))


def _path_y(xs, ys, distance):
  if distance <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if xs[i] >= distance:
      return ys[i-1] + (ys[i] - ys[i-1]) * (distance - xs[i-1]) / (xs[i] - xs[i-1])
  return ys[-1]


def _path(sm):
  path = sm['modelV2'].position
  xs, ys = list(path.x), list(path.y)
  if (len(xs) < 2 or len(xs) != len(ys) or not all(map(math.isfinite, xs + ys)) or
      any(x >= y for x, y in zip(xs, xs[1:], strict=False))):
    return None
  return xs, ys


class Sample(NamedTuple):
  stamp: int
  distance: float
  closing: float
  lateral: float
  offset: float


class LeadTransition:
  """Detect a rapid change from a clear path to a sustained, fused in-path lead.

  Only radarState and the model can confirm it. A neighboring radarTracks
  return is never enough to change the MPC weight.
  """
  def __init__(self):
    self.reset()

  def reset(self):
    self.drive_id = None
    self.stamp = 0
    self.model_stamp = 0
    self.clear_since = 0
    self.warning_stamp = 0
    self.pending: tuple[int, float, float, int] | None = None

  def confirmed(self, sm, *, enabled, now_ns, drive_id) -> bool:
    if not enabled or not drive_id:
      self.reset()
      return False
    try:
      radar, car = sm['radarState'], sm['carState']
      services = ('radarState', 'modelV2', 'carState', 'controlsState', 'carControl', 'selfdriveState')
      if (not all(fresh_service(sm, name, drive_id, now_ns, 150_000_000) and sm.freq_ok[name] for name in services) or
          any(radar.radarErrors.to_dict().values()) or car.gasPressed or car.brakePressed or car.standstill or
          not car.canValid or car.canTimeout or car.leftBlinker or car.rightBlinker or sm['controlsState'].forceDecel or
          not sm['carControl'].enabled or not sm['selfdriveState'].experimentalMode):
        self.reset()
        return False
      stamp = sm.logMonoTime['radarState']
      model_stamp = radar.mdMonoTime or sm.logMonoTime['modelV2']
      if not (drive_id < model_stamp <= now_ns and now_ns - model_stamp <= 150_000_000):
        self.reset()
        return False
      if self.drive_id != drive_id or not (0 <= stamp - self.stamp <= 150_000_000 and
                                           0 <= model_stamp - self.model_stamp <= 150_000_000):
        self.reset()
      if stamp == self.stamp:
        return False
      if model_stamp == self.model_stamp:
        self.reset()
        return False
      dt = (stamp - self.stamp) * 1.e-9
      self.drive_id, self.stamp, self.model_stamp = drive_id, stamp, model_stamp
      previous, self.pending = self.pending, None
      lead = radar.leadOne
      if not lead.present and not radar.leadTwo.present:
        self.warning_stamp = 0
        self.clear_since = self.clear_since or stamp
        return False
      was_clear = self.clear_since and stamp - self.clear_since >= 250_000_000
      self.clear_since = 0
      if not (was_clear or previous) or not (lead.present and lead.radar and .9 < lead.modelProb <= 1. and lead.radarTrackId >= 0):
        return False
      distance, closing = lead.dRel, -lead.vRel
      if not (8. <= car.vEgo <= 55. and 2.5 < closing < car.vEgo and 0. < distance < min(.8 * car.vEgo, 2.5 * closing)
              and abs(car.vEgo - closing - lead.vLead) < 1. and abs(lead.yRel) < 1.25):
        return False
      path = _path(sm)
      if path is None or not path[0][0] <= distance <= path[0][-1] or abs(lead.yRel + _path_y(*path, distance)) >= 1.25:
        return False
      # Stay with the same track for the entire transition. Losing the
      # track requires a new clear road interval before rearming.
      count = 0
      if previous is not None:
        track, prev_distance, prev_closing, count = previous
        if (track != lead.radarTrackId or abs(closing - prev_closing) >= 1. or
            abs(distance - prev_distance + prev_closing * dt) >= 1.):
          return False
      self.pending = (lead.radarTrackId, distance, closing, count + 1)
      return count >= 3
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      self.reset()
      return False

  def change_weight(self, sm, *, enabled, now_ns, drive_id, previous_fcw) -> float:
    # Never anticipate a warning. The normal MPC must already have
    # raised one for this newly confirmed, rapidly closing lead.
    if not self.confirmed(sm, enabled=enabled, now_ns=now_ns, drive_id=drive_id):
      return 1.
    if not self.warning_stamp and previous_fcw and self.pending is not None and self.pending[3] <= 6:
      self.warning_stamp = self.stamp
    if not self.warning_stamp:
      return 1.
    # Ease only the penalty for deviating from the previous plan for
    # half a second. Both ends ramp over four 20 Hz planning ticks.
    elapsed = (self.stamp - self.warning_stamp) * 1.e-9
    return 1. - .4 * _unit(min(elapsed + .05, .5 - elapsed) / .2)


def _risk(history, approaching, threshold) -> float:
  start, end = history[0], history[-1]
  if len(history) < 3 or end.stamp - start.stamp < 150_000_000:
    return 0.
  # At high closing speeds waiting for lateral motion alone can use up the
  # gap before the lead switches. A parallel vehicle at similar speed has
  # zero weight. These times are longitudinal overlap times, not crash TTC.
  closing = min(end.closing, history[-2].closing)
  fast = 0.
  if approaching and closing > threshold:
    fast = _unit((closing - threshold) / .5) * _unit((10. - end.distance / closing) / 2.)

  # Require movement both in the radar frame and relative to the predicted
  # path. A moving path by itself must not turn a steady neighbor into a merge.
  inward = 0.
  if end.stamp - start.stamp >= 350_000_000 and end.distance >= 7. and closing > .3:
    sign = math.copysign(1., start.offset)
    shift = min((start.offset - x.offset) * sign for x in (end, history[-2]))
    measured = min((start.lateral - x.lateral) * sign for x in (end, history[-2]))
    if shift > .30 and measured > .20 and abs(end.offset) < 3.1:
      inward = _unit((3.1 - abs(end.offset)) / .6) * _unit((shift - .30) / .25)
  return max(fast, inward)


class MergeRisk:
  def __init__(self):
    self.tracks: dict[int, deque[Sample]] = {}
    self.approaching: set[int] = set()
    self.paced: dict[int, float] = {}
    self.drive_id = None
    self.stamp = 0
    self.last_ns = 0
    self.weight = 0.

  def _clear_tracks(self):
    self.tracks.clear()
    self.approaching.clear()
    self.paced.clear()

  def _observe(self, sm, stamp):
    radar = sm['radarState']
    speed = sm['carState'].vEgo
    errors = getattr(sm[SERVICE], 'errors', None)
    if (not math.isfinite(speed) or speed < 5. or any(radar.radarErrors.to_dict().values()) or
        (errors is not None and any(errors.to_dict().values()))):
      self._clear_tracks()
      return 0.
    leads = {int(lead.radarTrackId) for lead in (radar.leadOne, radar.leadTwo) if lead.present and lead.radar}
    path = _path(sm)
    if path is None:
      self._clear_tracks()
      return 0.
    xs, ys = path
    current: dict[int, deque[Sample]] = {}
    approaching = set()
    paced = {}
    risk = 0.
    # A modest speed difference during a highway pass should carry less
    # weight than the same difference in slower traffic.
    threshold = max(2.25, .11 * speed)
    for point in sm[SERVICE].points:
      track = int(point.trackId)
      distance, closing, lateral = point.dRel, -point.vRel, -point.yRel
      if (track < 0 or track in leads or track in current or not all(map(math.isfinite, (distance, closing, lateral))) or
          not 3. < distance < min(xs[-1], max(32., 1.8 * speed)) or speed - closing < 5.):
        continue
      offset = lateral - _path_y(xs, ys, distance)
      if not 1.25 < abs(offset) < 4.65:
        continue
      history = self.tracks.get(track)
      if history:
        prev = history[-1]
        elapsed = (stamp - prev.stamp) * 1.e-9
        if (offset * prev.offset < 0. or abs(lateral - prev.lateral) > 1. or abs(closing - prev.closing) > 2. or
            abs(distance - prev.distance + prev.closing * elapsed) > 1.5):
          history = None
      continuing = bool(history) and track in self.approaching
      matched_speed = self.paced.get(track) if history else None
      if not history:
        history = deque(maxlen=32)
      while history and stamp - history[0].stamp > HISTORY_NS:
        history.popleft()
      history.append(Sample(stamp, distance, closing, lateral, offset))
      current[track] = history
      # Passing a car that was pacing us is different from catching a slow
      # car. Ignore closing speed alone if we created it by accelerating.
      # A slowing target or track discontinuity cancels that exemption.
      age = stamp - history[0].stamp
      other_speed = speed - closing
      if age >= 350_000_000 and all(abs(x.closing) < 1. for x in history):
        matched_speed = other_speed
      if matched_speed is not None and other_speed >= matched_speed - .75:
        paced[track] = max(other_speed, matched_speed)
      # Keep an established rapid approach through a pass. Avoid arming
      # just as we draw level unless the track was already closing quickly
      # when it first appeared. Lateral motion always counts independently.
      rapid_entry = age < 350_000_000 and history[0].closing > 3.25
      gaining = closing > 3.25 or (age >= 350_000_000 and min(closing, history[-2].closing) - history[0].closing > .10)
      arm = gaining and age >= 150_000_000 and distance >= (4. if rapid_entry else 6.) * closing
      if track not in paced and closing > threshold and (continuing or arm):
        approaching.add(track)
      risk = max(risk, _risk(history, track in approaching, threshold))
    self.tracks = current
    self.approaching = approaching
    self.paced = paced
    return risk

  def limit(self, sm, request, model, *, now_ns, drive_id, enabled):
    if not enabled or drive_id != self.drive_id or not 0 <= now_ns - self.last_ns <= MAX_GAP_NS:
      self._clear_tracks()
      self.drive_id = drive_id
      self.stamp = 0
      self.weight = 0.
    elapsed = max(0., min(.1, (now_ns - self.last_ns) * 1.e-9))
    self.last_ns = now_ns
    if not enabled:
      return request
    if all(fresh_service(sm, name, drive_id, now_ns) for name in (SERVICE, 'modelV2', 'radarState', 'carState')):
      stamp = sm.logMonoTime[SERVICE]
      if stamp != self.stamp:
        gap = stamp - self.stamp
        if not 0 < gap <= MAX_GAP_NS:
          self._clear_tracks()
        self.stamp = stamp
        try:
          risk = self._observe(sm, stamp)
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
          self._clear_tracks()
          risk = 0.
        seconds = min(.1, max(0., gap * 1.e-9))
        self.weight = max(self.weight - .45 * seconds, min(risk, self.weight + 1.5 * seconds))
    else:
      self._clear_tracks()
      self.stamp = 0
      # A dropped optional message cannot switch full boost back on in one tick.
      self.weight = max(0., self.weight - .45 * elapsed)
    floor = max(model, 0.)
    return max(floor, request - self.weight * (request - floor)) if self.weight and request > floor else request
