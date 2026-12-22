"""Sonata Hybrid: brake sooner for half a second after the planner's own collision warning for a confirmed new lead."""

import math

from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.conditional_mode.ui_action import fresh_service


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
