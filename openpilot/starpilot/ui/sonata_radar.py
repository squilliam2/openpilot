"""Display-only marker. The planner never consumes UI state."""
import math
import time

from openpilot.cereal import log, messaging
from openpilot.starpilot.longitudinal.sonata_radar import MAX_AGE, ClosingTrack, candidate


class SonataRadar:
  def __init__(self):
    self.sock = None
    self.check = ClosingTrack()
    self.last_model_ns = 0
    self.visible = None

  def clear(self):
    self.visible = None
    self.check.reset()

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
    services = ('modelV2', 'radarState', 'carState')
    car, state = sm['carState'], sm['radarState']
    if (not sm.all_checks(list(services)) or not all(0 <= now - sm.logMonoTime[k] <= MAX_AGE for k in services)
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
      if (not 0 <= now - self.check.last_change <= MAX_AGE or
          (self.visible is not None and covered <= self.visible.distance + 8.)):
        self.clear()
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
    self.visible = self.check.observe(event.logMonoTime, point, support and model_ns > self.last_model_ns, now=now)
    self.last_model_ns = model_ns
    return self.visible
