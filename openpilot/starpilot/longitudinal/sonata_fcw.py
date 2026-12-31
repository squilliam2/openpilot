"""Check the measured primary range when the MPC has to move a lead outward to solve."""
import math

from opendbc.car.interfaces import ACCEL_MIN
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import CRASH_DISTANCE, FCW_IDXS, MIN_X_LEAD_FACTOR
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.starpilot.conditional_mode.ui_action import fresh_service
from openpilot.starpilot.longitudinal.sonata_approach import in_path
from openpilot.starpilot.longitudinal.sonata_radar import Return


def measured_conflict(sm, mpc, drive_id, now_ns):
  """Preserve the solver's trajectory and collision counter. Only supplement a clipped, confirmed radar lead."""
  car, radar = sm['carState'], sm['radarState']
  lead = radar.leadOne
  if not (lead.present and lead.radar and .9 < lead.modelProb <= 1. and lead.radarTrackId >= 0 and
          not car.standstill and car.canValid and not car.canTimeout and
          0. <= lead.vLead < car.vEgo and lead.vRel < 0. and mpc.solution_status == 0 and mpc.failed_solve is None):
    return None
  # The solver's minimum lead range can exceed the measurement in an abrupt cut-in.
  v = mpc.x0[1]
  minimum = MIN_X_LEAD_FACTOR * (v + lead.vLead) * (v - lead.vLead) / (-ACCEL_MIN * 2)
  if not (0. < lead.dRel < minimum and math.isfinite(minimum) and
          all(fresh_service(sm, s, drive_id, now_ns, 100_000_000) for s in ('carState', 'radarState', 'radarTracks', 'modelV2'))):
    return None

  model, raw = sm['modelV2'], sm['radarTracks']
  # Jetlink can republish a held inference with advancing camera and message
  # timestamps. Use only local predictions for supplemental confirmation.
  if (model.big or not model.timestampEof or not drive_id < radar.mdMonoTime <= now_ns or now_ns - radar.mdMonoTime > 150_000_000 or
      model.frameAge or not model.leadsV3 or any(radar.radarErrors.to_dict().values()) or
      any(raw.errors.to_dict().values()) or not in_path(model, lead)):
    return None
  vision = model.leadsV3[0]
  if not (.9 < vision.prob <= 1. and len(vision.x) and len(vision.v) and len(vision.y) and
          abs(vision.x[0] - RADAR_TO_CAMERA - lead.dRel) < max(2., .1 * lead.dRel) and
          abs(vision.y[0] + lead.yRel) < .75 and abs(vision.v[0] - lead.vLead) < 3. and
          abs(car.vEgo + lead.vRel - lead.vLead) < 1.5 and
          math.isfinite(lead.aLeadK) and math.isfinite(lead.aLeadTau) and lead.aLeadTau >= 0.):
    return None
  matches = [p for p in raw.points if p.trackId == lead.radarTrackId]
  if len(matches) != 1:
    return None
  p = matches[0]
  if not (0. < p.dRel and abs(p.dRel - lead.dRel) < .5 + .1 * abs(lead.vRel) and
          abs(p.vRel - lead.vRel) < 1.5 and abs(p.yRel - lead.yRel) < .5):
    return None
  # Keep the measured range here. Use the same lead dynamics, time grid and collision
  # threshold as the native check without changing the minimum range in the solve.
  trajectory = mpc.extrapolate_lead(lead.dRel, lead.vLead, max(-10., min(5., lead.aLeadK)), lead.aLeadTau)
  if (trajectory[FCW_IDXS, 0] - mpc.x_sol[FCW_IDXS, 0] < CRASH_DISTANCE).any():
    return Return(p.trackId, p.dRel, p.yRel, p.vRel)
  return None


class MeasuredLeadWarning:
  """Require three distinct, consecutive observations of the same physical conflict."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.point = None
    self.key = None
    self.stamps = None
    self.count = 0

  def update(self, sm, mpc, drive_id, now_ns) -> bool:
    try:
      point = measured_conflict(sm, mpc, drive_id, now_ns)
      if point is None:
        self.reset()
        return False
      times = sm.logMonoTime
      stamps = (times['radarTracks'], times['modelV2'], times['radarState'],
                sm['radarState'].mdMonoTime, sm['modelV2'].timestampEof)
      key = drive_id, point.track
      old = self.point
      if key == self.key and self.stamps is not None and old is not None:
        elapsed = [t - last for t, last in zip(stamps, self.stamps, strict=True)]
        dt = elapsed[0] * 1e-9
        if (min(elapsed) < 0 or max(elapsed) > 125_000_000 or
            (elapsed[0] == 0 and point != old) or
            abs(point.distance - old.distance - dt * old.relative) > .8 or
            abs(point.relative - old.relative) > 1.25 or abs(point.lateral - old.lateral) > .65):
          self.reset()
        elif min(elapsed) == 0 or point.distance > old.distance - .05:
          # A fresh envelope can carry a cached Mando slot. Wait for half a
          # range bin of progress without refreshing any confirmation clock.
          return self.count >= 3
      else:
        self.reset()
      self.key, self.stamps, self.point = key, stamps, point
      self.count = min(self.count + 1, 3)
      return self.count >= 3
    except (AttributeError, IndexError, TypeError, ValueError, KeyError, OverflowError):
      self.reset()
      return False
