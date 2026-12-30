"""Earlier response to confirmed in-path slowing on the Sonata Hybrid.

Keep the two evidence levels separate. A near return without a fused lead
cannot initiate braking, raise acceleration or replace a planner lead.
"""
from collections import deque
import math

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.starpilot.conditional_mode.ui_action import fresh_service
from openpilot.starpilot.curve_speed.host import clock_pair_ns
from openpilot.starpilot.longitudinal.early_lead_braking import BUILD_RATE, FRAME_NS, MAX_BRAKING
from openpilot.starpilot.longitudinal.follow_distance import COMFORT_BRAKE, STOP_DISTANCE
from openpilot.starpilot.longitudinal.sonata_radar import MAX_AGE, ClosingTrack, at_distance, candidate_search, centered

HARD_APPROACH_RATE = 3.5  # m/s^3, only for a rapidly braking, fused primary
COAST_LIMIT = .5  # m/s^2, below the flat highway coast estimate


def in_path(model, lead):
  d, y = lead.dRel + RADAR_TO_CAMERA, lead.yRel
  offset = at_distance(model.position, d) + y
  if not (abs(y) < 4. and abs(offset) <= .65):
    return False
  # A fused primary already has a camera match. Respect lane boundaries
  # whenever the model supplies them. Never substitute a straight path.
  lines, probs = model.laneLines, model.laneLineProbs
  if len(lines) == len(probs) == 0:
    # A path without lines needs a high-confidence primary centered both
    # on the ego axis and on the predicted path. Partial lines fail closed.
    return lead.modelProb >= .95 and abs(y) <= .35 and abs(offset) <= .35
  if not (len(lines) == len(probs) == 4 and .8 <= probs[1] <= 1. and .8 <= probs[2] <= 1.):
    return False
  left, right = at_distance(lines[1], d) + y, at_distance(lines[2], d) + y
  return centered(offset, left, right)


def _local_lead(model):
  # Jetlink can publish a held prediction with an advancing camera ID
  # and capture time. Restrict the one-tick hold to local predictions.
  if model.big or model.frameAge or not model.leadsV3:
    return None
  lead = model.leadsV3[0]
  if not (lead.x and lead.y and lead.v):
    return None
  position = (lead.x[0], lead.y[0], lead.v[0])
  return position if all(math.isfinite(value) for value in position) else None


class SonataApproach:
  def __init__(self):
    self.track = ClosingTrack()
    self.history = deque(maxlen=5)
    self.reset()

  def reset(self):
    self.history.clear()
    self.track.reset()
    self.drive = self.last = self.radar = self.model = 0
    self.aligned_radar = 0
    self.reconcile = False
    self.primary = None
    # Diagnostic stages describe the committed pass only. Preview works on a copy.
    self.fused_stage = self.raw_stage = 'inactive'
    self.raw_search = 'skipped'
    self.fused_confirmed = self.raw_confirmed = False
    self._raw_coast = self._coast_resume = None
    self.eased_start = None
    self.eased_release = False
    self.entered = 0
    self.responding = False

  def _braking_lead(self, sm, speed, stamp, *, preview=False):
    # An existing radar track keeps its acceleration estimate when it becomes
    # primary. Require the filtered evidence and a new observed speed decline.
    lead = sm['radarState'].leadOne
    # Only bridge the first observations of a newly selected primary. Do not
    # reinterpret a speed fluctuation while following an established car
    # as another cut-in. Acquisition at startup is not a witnessed change.
    key = lead.radarTrackId if lead.present and lead.radar else 0
    h = self.history.copy() if preview else self.history
    if key != self.primary:
      if preview:
        return False
      h.clear()
      self.responding = False
      self.entered = stamp if self.primary is not None and key > 0 else 0
      self.primary = key
    if not self.entered or stamp - self.entered > 1_000_000_000:
      if not preview:
        self.fused_stage = 'outsideWindow' if self.entered else 'acquisition'
      h.clear()
      return False
    if not (lead.present and lead.radar and lead.radarTrackId > 0 and .8 <= lead.modelProb <= 1. and
            20. <= speed <= 40. and 20. < lead.dRel < 100. and -15. <= lead.vRel <= -2.5 and
            4. < lead.vLead <= speed - 2. and abs(lead.vLead - speed - lead.vRel) < 1.5 and
            abs(lead.vLeadK - lead.vLead) <= 1.5):
      if not preview:
        self.fused_stage = 'leadRejected'
      h.clear()
      return False
    if not in_path(sm['modelV2'], lead):
      if not preview:
        self.fused_stage = 'outsidePath'
      h.clear()
      return False
    if not preview:
      self.fused_stage = 'accumulating'
    if h:
      t, k, d, v, y, closing = h[-1]
      dt = (stamp - t) * 1e-9
      if (lead.radarTrackId != k or not .015 <= dt <= .105 or abs(lead.yRel - y) > .45 or
          lead.dRel >= d or abs(lead.dRel - d - closing * dt) > .5 or not 1.25 * dt <= v - lead.vLead <= 10. * dt):
        if not preview:
          self.fused_stage = 'discontinuity'
        h.clear()
    h.append((stamp, lead.radarTrackId, lead.dRel, lead.vLead, lead.yRel, lead.vRel))
    span = (stamp - h[0][0]) * 1e-9
    if len(h) < 4 or not .145 <= span <= .32 or not -9. <= lead.aLeadK < -.2:
      return False
    # Small range changes can pass each pairwise check even when their
    # sum contradicts a rapidly closing track. Allow two 50 ms scan
    # intervals of skew and a 0.1 m range bin. Use the slowest closing
    # speed in the history. Faster-than-expected approaches stay eligible.
    closing = min(-entry[5] for entry in h)
    progress = h[0][2] - lead.dRel
    if closing * span - progress > .5 and progress + .1 < closing * (span - .1):
      if not preview:
        self.fused_stage = 'rangeConflict'
      h.clear()
      return False
    fall = (h[0][3] - lead.vLead) / span
    # Project a stop at the observed rate, capped at 5 m/s^2. This only
    # gates the existing comfort limit. It never sets an emergency target.
    room = lead.dRel - STOP_DISTANCE + lead.vLead ** 2 / (2. * min(5., fall))
    required_decel = speed ** 2 / (2. * room)
    # Require both measured slowing and stopping demand above normal comfort.
    if not preview:
      self.fused_stage = 'lowDemand'
    return fall >= COMFORT_BRAKE and required_decel >= COMFORT_BRAKE

  def _new_local_prediction(self, sm, now, model_ns):
    # Never carry a coast through held Jetlink output, a stalled prediction
    # or a gap in local camera capture. Camera uses BOOTTIME, publications
    # use MONOTONIC.
    model = sm['modelV2']
    _, frame, eof, previous_lead = self._raw_coast
    lead = _local_lead(model)
    if lead is None or lead == previous_lead:
      return False
    pair = clock_pair_ns()
    if pair is None or sm['carState'].canTimeout:
      return False
    offset = pair[1] - pair[0]
    return (frame > 0 and model.frameId == frame + 1 and
            0 < eof < model.timestampEof and self.drive < eof - offset and
            0 <= self.model + offset - eof <= MAX_AGE and model.timestampEof <= model_ns + offset and
            now + offset - model.timestampEof <= MAX_AGE)

  def _closer_return(self, sm, now, speed, model_ns):
    self.raw_stage = 'unavailable'
    self.raw_search = 'skipped'
    if not fresh_service(sm, 'radarTracks', self.drive, now, MAX_AGE):
      self.track.reset()
      return False
    stamp = sm.logMonoTime['radarTracks']
    self.raw_stage = 'invalid'
    raw, radar = sm['radarTracks'], sm['radarState']
    if any(raw.errors.to_dict().values()) or abs(stamp - model_ns) > 100_000_000:
      self.track.reset()
      return False
    covered = math.inf
    for lead in (radar.leadOne, radar.leadTwo):
      if lead.present:
        if not 0. < lead.dRel < 500.:
          self.track.reset()
          return False
        covered = min(covered, lead.dRel)
    point, support, self.raw_search = candidate_search(sm['modelV2'], raw, speed, covered)
    self.raw_stage = 'noCandidate' if point is None else ('tracking' if support else 'cameraRejected')
    if point is not None and not self.track.check_camera(sm['modelV2']):
      self.raw_stage = 'cameraRejected'
      support = False
    if stamp == self.track.stamp:
      self.raw_stage = 'repeated'
      # A previously read radar packet cannot increase the evidence count.
      if point is None or point != self.track.last:
        self.track.reset()
      elif support and self._raw_coast is not None:
        # One planner update may fall just before the next radar sweep.
        # Require a new camera match and recent measured range progress.
        # Do not refresh any radar timestamp or add a vote.
        return (self._new_local_prediction(sm, now, model_ns) and
                now - self.track.last_vote <= MAX_AGE and now - self.track.progress <= 1.5 * FRAME_NS)
      return False
    seen = self.track.observe(stamp, point, support and model_ns > self.model, now=now)
    if seen is not None:
      self.raw_stage = 'confirmed'
    return seen is not None and seen.distance < -10. * seen.relative

  def _fresh(self, sm, now, drive):
    if not (type(drive) is int and 0 < drive < now and
            all(fresh_service(sm, name, drive, now, MAX_AGE) for name in
                ('radarState', 'modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState'))):
      return False
    car = sm['carState']
    override = car.gasPressed or car.brakePressed or car.steeringPressed or car.leftBlinker or car.rightBlinker
    return (car.canValid and not override and not car.standstill and sm['modelV2'].meta.laneChangeState == log.LaneChangeState.off and
            14. <= car.vEgo <= 42. and sm['carControl'].longActive and sm['selfdriveState'].enabled and
            not any(sm['radarState'].radarErrors.to_dict().values()) and
            sm.logMonoTime['radarState'] >= self.radar and sm.logMonoTime['modelV2'] > self.model)

  def align_reference(self, sm, now, drive, previous, times, reference):
    """Match the next solve's change cost to a confirmed early braking request.

    Only the previous-acceleration reference changes. Preserve stronger braking
    and the full trajectory beyond two seconds. A fresh, still braking primary
    is required on both sides of the solve. Never count this preview twice.
    """
    try:
      if not (self.responding and self.reconcile and self.drive == drive and 0 < now - self.last <= MAX_AGE and
              -MAX_BRAKING <= previous < 0. and self._fresh(sm, now, drive)):
        return
      stamp = sm.logMonoTime['radarState']
      if stamp <= max(self.radar, self.aligned_radar) or not self._braking_lead(sm, sm['carState'].vEgo, stamp, preview=True):
        return
      if times.shape != reference.shape or not np.isfinite(reference).all() or not np.isfinite(times).all() or (times < 0.).any():
        return
      step = HARD_APPROACH_RATE * min(.05, (now - self.last) * 1e-9)
      correction = np.clip(reference - previous, 0., step)
      # Taper out over the MPC change-cost horizon. Nothing beyond two
      # seconds carries weight in the previous-acceleration penalty.
      reference -= correction * np.maximum(1. - times / 2., 0.)
      # A retry before limit() commits the observation must not apply a
      # second ramp step. Leave self.radar and the lead history to limit().
      self.aligned_radar = stamp
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError):
      return

  def limit(self, sm, target, previous, now, drive, *, active, preview_accel=None):
    self.eased_release = False
    try:
      if self.drive != drive or not 0 < now - self.last <= MAX_AGE:
        self.reset()
      dt = min(.05, (now - self.last) * 1e-9) if self.last else 0.
      self.drive, self.last = drive, now
      if not (active and math.isfinite(target) and math.isfinite(previous) and self._fresh(sm, now, drive)):
        self.reset()
        self.fused_stage = 'ineligible' if active else 'inactive'
        return target
      car, model = sm['carState'], sm['modelV2']
      radar_ns, model_ns = sm.logMonoTime['radarState'], sm.logMonoTime['modelV2']
      self.fused_stage = 'repeated'
      hard = radar_ns > self.radar and self._braking_lead(sm, car.vEgo, radar_ns)
      repeated = self._raw_coast is not None and sm.logMonoTime.get('radarTracks') == self.track.stamp
      near = self._closer_return(sm, now, car.vEgo, model_ns)
      # The native plan can remain negative but briefly cross the -.02
      # onset threshold. Ease out for one tick only when both sensors
      # advance on the same confirmed approach. One such adjustment per
      # uninterrupted closing track. Oscillating demand cannot rearm it.
      release = (near and not hard and not repeated and -.02 <= target < 0. and self.eased_start != self.track.start and
                 self._raw_coast is not None and previous == self._raw_coast[0] and -COAST_LIMIT <= previous < target and
                 sm['selfdriveState'].experimentalMode and -3.5 <= model.action.desiredAcceleration <= -.05 and
                 self.track.last_vote == self.track.progress == self.track.stamp and self._new_local_prediction(sm, now, model_ns))
      prior_coast, self._raw_coast = self._raw_coast, None
      resume, self._coast_resume = self._coast_resume, None
      self.fused_confirmed, self.raw_confirmed = hard, near
      self.radar, self.model = radar_ns, model_ns
      if hard:
        # Leave an already rapid onset entirely to the native plan. A
        # small one-tick difference can be undone by feedback before the
        # next 50 Hz SCC update. Never start late on an established lead.
        if not self.responding and (radar_ns - self.entered > 250_000_000 or previous - target >= 2.5 * dt):
          self.fused_stage = 'onsetBlocked'
          return target
        ceiling = max(-MAX_BRAKING, previous - HARD_APPROACH_RATE * dt)
        # Qualify once at onset. Do not disturb a plan already braking or
        # nearly coasting. Require two full ramp steps of predicted positive
        # acceleration half a second ahead, on this same primary.
        if not self.responding:
          self.reconcile = preview_accel is not None and math.isfinite(preview_accel) and preview_accel >= 2. * HARD_APPROACH_RATE * .05
        self.responding = target > ceiling
        self.fused_stage = 'limited' if self.responding else 'planStronger'
        return min(target, ceiling)
      self.responding = False
      if release:
        self.eased_start = self.track.start
        self.eased_release = True
        # Resolve at least half the step now. Even if the next demand
        # stays weak, this cannot just postpone the entire discontinuity.
        return min(target, max(previous + BUILD_RATE * dt, (previous + target) * .5))
      # Only reinforce a slowdown already requested by the model AND
      # selected by the planner. Never brake on raw radar alone.
      if (near and sm['selfdriveState'].experimentalMode and -COAST_LIMIT < target < -.02 and
          -3.5 <= model.action.desiredAcceleration <= -.05 and previous < 0.):
        if repeated:
          # Only preserve our own immediately preceding coast. A repeat
          # cannot start, deepen or renew it, or delay a stronger request.
          if previous == prior_coast[0] and previous < target:
            held = max(previous, target - BUILD_RATE * dt)
            self._coast_resume = (held, target)
            return held
          return target
        # Resume the ramp from the unmodified target. A held sample
        # must not compound into additional braking on the next sweep.
        if resume is not None and previous == resume[0]:
          previous = resume[1]
        ceiling = max(-COAST_LIMIT, previous - BUILD_RATE * dt)
        if ceiling < target:
          lead = _local_lead(model)
          if lead is not None:
            self._raw_coast = (ceiling, model.frameId, model.timestampEof, lead)
          return ceiling
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError):
      self.reset()
      self.fused_stage = 'invalidInput'
    return target
