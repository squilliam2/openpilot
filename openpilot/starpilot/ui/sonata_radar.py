"""Display-only marker. The planner never consumes UI state."""
import math
import time

from openpilot.cereal import log, messaging
from openpilot.starpilot.curve_speed.host import clock_pair_ns
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.starpilot.longitudinal.sonata_radar import MAX_AGE, ClosingTrack, Return, at_distance, candidate, centered


MATCH_HISTORY_NS = 4_000_000_000
CAR_STATE_MAX_AGE_NS = 50_000_000


def _path_support(model, point, anchor, points, speed, covered):
  """An advisory only. One uncertain boundary needs a closer, accelerating approach on the anchored track."""
  probs, lines = model.laneLineProbs, model.laneLines
  if not (len(lines) == len(probs) == 4 and model.leadsV3 and
          .5 <= probs[1] <= 1. and .5 <= probs[2] <= 1. and min(probs[1], probs[2]) < .8 <= max(probs[1], probs[2])):
    return False
  d, y, v = point.distance, point.lateral, point.relative
  lead = model.leadsV3[0]
  if not (d < min(anchor.distance, covered - 8., -14. * v) and v < anchor.relative and abs(y) <= 4. and
          lead.x and lead.y and lead.v and .25 <= lead.prob <= 1. and d + 8. < lead.x[0] - RADAR_TO_CAMERA < 2.3 * d and
          abs(y + lead.y[0]) < 1.25 and abs(speed + v - lead.v[0]) < 3.5):
    return False
  # Retain both boundaries at both ranges. Require the tighter path
  # centering used for a lead without strong lane lines.
  distance = d + RADAR_TO_CAMERA
  offset = y + at_distance(model.position, distance)
  left, right = at_distance(lines[1], distance) + y, at_distance(lines[2], distance) + y
  if not (abs(offset) <= .35 and centered(offset, left, right)):
    return False
  # Mando halves lateral offsets for vision matching. Reject a bearing
  # outside the lane even if that compressed offset lands on the path.
  if not left + y < 0. < right + y:
    return False
  left, right = at_distance(lines[1], lead.x[0]), at_distance(lines[2], lead.x[0])
  if not (2.8 <= right - left <= 4.25 and left + .9 < lead.y[0] < right - .9):
    return False
  # Never paint through another plausible nearer return.
  for p in points:
    if not math.isfinite(p.dRel):
      return False
    if 0. < p.dRel < d:
      path = at_distance(model.position, p.dRel + RADAR_TO_CAMERA)
      if not math.isfinite(path + p.yRel) or min(abs(p.yRel + path), abs(2. * p.yRel + path)) <= .8:
        return False
  return True


class RecentMatch:
  """Use continuous motion of a previously fused return only for the amber strip."""

  def __init__(self):
    self.track = ClosingTrack()
    self.clear()

  def clear(self):
    self.track.reset()
    self.anchor = self.image = None
    self.predicted = 0.
    self.packet = self.pending = None
    self.delayed = False

  def _prior_match(self, sm, event, now, offset, paired):
    """A previous model can identify a prior radar sweep, never vote for this one."""
    old, self.pending = self.pending, None
    model, state = sm['modelV2'], sm['radarState']
    stamp = sm.logMonoTime['modelV2']
    first, second = state.leadOne, state.leadTwo
    if old is not None and paired:
      source, frame, captured, probs, packet = old
      if (state.mdMonoTime == source and source <= sm.logMonoTime['radarState'] <= stamp and
          model.frameId == frame + 1 and abs(model.timestampEof - captured - 50_000_000) <= 25_000_000 and
          0 < stamp - source <= MAX_AGE and now + offset - captured <= MAX_AGE and
          0 <= now - packet.logMonoTime <= MAX_AGE and packet.logMonoTime <= source < event.logMonoTime and
          probs == (first.modelProb, second.modelProb)):
        points = [pt for pt in packet.radarTracks.points if pt.trackId == first.radarTrackId]
        if len(points) == 1:
          pt = points[0]
          if all((lead.dRel, lead.yRel, lead.vRel) == (pt.dRel, pt.yRel, pt.vRel) for lead in (first, second)):
            return source
    leads = model.leadsV3
    if len(leads) >= 2 and .5 < leads[0].prob <= 1. and .5 < leads[1].prob <= 1. and event.logMonoTime <= stamp:
      self.pending = stamp, model.frameId, model.timestampEof, (leads[0].prob, leads[1].prob), event
    return None

  def update(self, sm, event, now, covered, point=None, supported=False, repeated=False):
    state = sm['radarState']
    primary, other = state.leadOne, state.leadTwo
    model, car = sm['modelV2'], sm['carState']
    stamp = sm.logMonoTime['modelV2']
    paired = (primary.present and other.present and getattr(primary, 'radar', False) and getattr(other, 'radar', False) and
              primary.radarTrackId == other.radarTrackId > 0 and .5 < primary.modelProb <= 1. and .5 < other.modelProb <= 1. and
              25. < primary.dRel < 85. and -12. <= primary.vRel <= -2.)
    matched = paired and state.mdMonoTime == stamp
    if not matched and self.anchor is None and (event is None or not getattr(model, 'frameId', None)):
      self.pending = None
      return None
    pair = clock_pair_ns()
    if (pair is None or model.big or model.frameAge or not model.frameId or not car.canValid or car.canTimeout or car.gasPressed or
        not 14. <= car.vEgo <= 42. or any(state.radarErrors.to_dict().values()) or
        not 0 < model.timestampEof - (pair[1] - pair[0]) <= stamp or now + pair[1] - pair[0] - model.timestampEof > MAX_AGE):
      self.clear()
      return None

    source = stamp
    if matched and self.delayed:
      self.clear()
    if not matched and self.anchor is None:
      source = self._prior_match(sm, event, now, pair[1] - pair[0], paired)
      if source is None:
        return None
      matched = True

    # A momentary match to a different, farther object must not replace
    # the continuous track. The current nearest-lead gate still applies.
    if matched and (self.anchor is None or self.anchor[1].track == primary.radarTrackId):
      self.clear()
      self.delayed = source != stamp
      self.anchor = (source, Return(primary.radarTrackId, primary.dRel, primary.yRel, primary.vRel))
      self.predicted = primary.dRel

    started, anchor = self.anchor
    tr = self.track
    # Check gaps between measured returns on their own clock. The UI
    # already checks the age of the incoming packet against the monotonic clock.
    when = now if event is None else event.logMonoTime
    if now - started > MATCH_HISTORY_NS or when - (tr.last_change or started) > MAX_AGE:
      self.clear()
      return None

    if event is None:
      # New images can revoke evidence between sweeps, never add votes.
      if tr.votes:
        frame, eof, _ = self.image
        if (model.frameId < frame or model.timestampEof < eof or
            (model.frameId == frame) != (model.timestampEof == eof)):
          self.clear()
          return None
        current, support = candidate(model, self.packet, car.vEgo, covered)
        if not ((current == tr.last and support and tr.check_camera(model)) or
                _path_support(model, tr.last, anchor, self.packet.points, car.vEgo, covered)):
          tr.votes = tr.last_vote = 0
          self.image = None
      return tr.last if tr.votes >= 4 and now - tr.last_vote <= MAX_AGE else None

    hits = [p for p in event.radarTracks.points if p.trackId == anchor.track]
    if len(hits) != 1:
      self.clear()
      return None
    raw = hits[0]
    observed = Return(raw.trackId, raw.dRel, raw.yRel, raw.vRel)
    previous = tr.last or anchor
    # A reused slot or a slowly drifting range can pass pairwise checks.
    # Compare integrated speed with measured progress from the original match.
    dt = (event.logMonoTime - (tr.stamp or started)) * 1e-9
    self.predicted += previous.relative * dt
    if not (25. < observed.distance < 85. and -12. <= observed.relative <= -2. and car.vEgo + observed.relative > 5. and
            abs(observed.lateral - anchor.lateral) <= .65 and abs(observed.relative - previous.relative) <= 1.25 and
            abs(self.predicted - observed.distance) <= .8):
      self.clear()
      return None

    # Require four new local predictions. A prior match never supplies votes.
    vote = ((point == observed and supported) or
            _path_support(model, observed, anchor, event.radarTracks.points, car.vEgo, covered))
    retain = False
    if vote:
      lead = model.leadsV3[0]
      image = model.frameId, model.timestampEof, (lead.x[0], lead.y[0], lead.v[0])
      if self.image is not None:
        frame, eof, old = self.image
        # Two new sweeps can straddle one local prediction. The same
        # publication cannot add a vote or extend the original deadline.
        retain = repeated and self.image == image and now - tr.last_vote <= MAX_AGE
        vote = not repeated and frame < image[0] and image[1] > eof and old != image[2]
        if vote and image[1] - eof > MAX_AGE:
          # A gap retires every previous vote. This fresh, independently
          # supported prediction is the first of four required again.
          tr.votes = tr.last_vote = 0
      elif repeated:
        vote = False
      self.image = image
    if not vote and not retain:
      tr.votes = tr.last_vote = 0
      self.image = None
    frames = tr.frames
    self.packet = event.radarTracks if vote or retain else None
    shown = tr.observe(event.logMonoTime, observed, vote, now=now)
    if tr.frames == frames + 1:
      return shown
    self.clear()
    return None


class SonataRadar:
  def __init__(self):
    self.sock = None
    self.recent = RecentMatch()
    self.check = ClosingTrack()
    self.last_model_ns = 0
    self.early = False
    self.visible = None

  def clear(self):
    self.early = False
    self.visible = None
    self.check.reset()
    self.recent.clear()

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
    services = ('modelV2', 'radarState')
    car, state = sm['carState'], sm['radarState']
    # The compact UI samples the 100 Hz carState once per draw. Its
    # observed rate can be below 40 Hz even with a fresh sample every frame.
    # For this display only, require a valid CAN sample within one radar period.
    if (not sm.valid['carState'] or not sm.alive['carState'] or not car.canValid or car.canTimeout or
        not 0 < sm.logMonoTime['carState'] <= now <= sm.logMonoTime['carState'] + CAR_STATE_MAX_AGE_NS or
        not sm.all_checks(list(services)) or not all(0 <= now - sm.logMonoTime[k] <= MAX_AGE for k in services)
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
      if self.recent.update(sm, event, now, covered) is None and self.early:
        self.visible = None
      selected = self.recent.track if self.early else self.check
      if (not 0 <= now - selected.last_change <= MAX_AGE or
          (self.visible is not None and covered <= self.visible.distance + 8.)):
        self.visible = None
        self.check.reset()
      elif self.check.votes and not self.check.check_camera(sm['modelV2']):
        self.visible = None
      return self.visible
    if (not event.valid or not 0 <= now - event.logMonoTime <= MAX_AGE or
        any(event.radarTracks.errors.to_dict().values())):
      self.clear()
      return None
    point, support = candidate(sm['modelV2'], event.radarTracks, car.vEgo, covered)
    if point is not None and not self.check.check_camera(sm['modelV2']):
      support = False
    # A repeated camera observation cannot confirm a return twice.
    model_ns = sm.logMonoTime['modelV2']
    if model_ns < self.last_model_ns:
      self.clear()
    vote = support and model_ns > self.last_model_ns
    usual = self.check.observe(event.logMonoTime, point, vote, now=now)
    early = self.recent.update(sm, event, now, covered, point, support, repeated=model_ns <= self.last_model_ns)
    self.early = usual is None and early is not None
    self.visible = usual or early
    self.last_model_ns = model_ns
    return self.visible
