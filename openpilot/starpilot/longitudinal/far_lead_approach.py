"""Sonata Hybrid: no more braking for a slower car far ahead than the approach needs.

Route 0000003d (Dec 21) had dozens of approaches to a slower car first seen 60-120 m ahead at 70-80 mph. On the
unhurried ones the plan braked at two to three times the steady deceleration that brings the car to its following gap
at the lead's speed: at 67:56 it asked for -0.93 m/s^2 for a car 109 m ahead and 15 mph slower, at 77:08 -1.15 for a
car 101 m ahead and 15 mph slower, where about -0.4 would have done in both. Both ended with the driver on the gas.
The deceleration profile (Eco by default, 0.6 m/s^2) does not apply while any slower car is ahead
(slc_coast.braking_lead_relevant), so with a car in view only the plan decided.

This keeps the plan's braking no harder than MARGIN times that steady deceleration while the approach is unhurried:
a radar-confirmed, moving car, not braking, at least MIN_TTC seconds and MIN_ROOM meters (beyond the following gap)
away, on fresh data with no radar fault or model stop. Nearer, faster-closing or braking cars,
and anything the plan does to stay back from a car already inside the gap, get the plan's own answer, and the result
is bounded by the current floor and blend weight. Easing builds at APPLY_RATE. It can only grow once the nearest and
limiting leads have a second of reliable radar history and no blinker or lane change is active. A brief ID flicker
can retain existing easing within the new lead's allowance. A confirmed track returning within NEW_TRACK_NS keeps
its age as long as the radar stream remained valid.
The easing uses the active personality's (or profile's or Traffic Mode's) following time, as the plan does.
Only the plan's (MPC) request is eased; the cruise, model and every later limit still apply, so the result is never
above what any of them allow.
"""
import math

from openpilot.starpilot.conditional_mode.ui_action import fresh_service

from opendbc.car.hyundai.values import CAR

MARGIN = 1.3             # ease to this many times the steady deceleration that just reaches the gap
MIN_SPEED = 15.          # m/s (34 mph): highway approaches only
MIN_MOVING_SPEED = 4.5   # m/s: leave stationary and queue-speed traffic entirely to the planner
MIN_CLOSING = .3         # m/s: slower than this is not an approach
MIN_TTC = 6.             # s to reach the lead at the closing speed: no easing below this...
TTC_BLEND = 2.           # ...full easing from MIN_TTC + TTC_BLEND
MIN_ROOM = 10.           # m beyond the following gap: no easing below this...
ROOM_BLEND = 10.         # ...full easing from MIN_ROOM + ROOM_BLEND
MIN_LEAD_ACCEL = -.5     # m/s^2: a lead braking (aLeadK) harder than this starts to end the easing...
LEAD_ACCEL_BLEND = .5    # ...which is gone by MIN_LEAD_ACCEL - LEAD_ACCEL_BLEND
LEAD_ACCEL_SECONDS = 1.5  # s: a lead that is slowing is taken to lose aLeadK times this much more speed (the MPC's own
                          # lead model lets the lead's acceleration fade with this time constant)
MIN_MODEL_PROB = .5
STOP_DISTANCE = 6.       # m, as the MPC's following distance
HARD_BRAKING = -1.      # m/s^2: after any lead brakes this hard (aLeadK)...
HARD_BRAKING_NS = 3_000_000_000  # ...nothing is eased for this long: the plan's answer to a car that slows hard (route
                                 # 0000003d 57:14, a car ahead dropping from 45 to 30 mph) stays as it was
APPLY_RATE = 1.5         # m/s^3: how quickly a qualified approach can gain easing
NEW_TRACK_NS = 1_000_000_000  # the easing may shrink but not grow while the nearest car's track is younger than this
URGENT_TTC = 4.          # s: at or under this, and after hard braking, the easing goes at once
MAX_AGE_NS = 250_000_000


def eligible(cp) -> bool:
  return (getattr(cp, 'carFingerprint', None) == CAR.HYUNDAI_SONATA_HYBRID and bool(cp.openpilotLongitudinalControl) and
          not getattr(cp, 'radarUnavailable', True))


def _unit(value: float) -> float:
  return max(0., min(1., value))


def lead_easing(lead, v_ego: float, follow_seconds: float) -> tuple[float, float, bool] | None:
  """(braking floor for this lead, how much of it may be used 0..1, urgent) or None when the lead does not matter.

  The floor is -MARGIN * closing^2 / (2 * room): a constant deceleration that stops the closing before the following
  gap (follow_seconds * lead speed + STOP_DISTANCE) with MARGIN to spare. A lead that is slowing a little counts at the
  speed it is heading for (LEAD_ACCEL_SECONDS). A lead that is not closing sets no floor (0) but still counts against
  the easing if it is slowing or has little room. Vision-only, uncertain, stopped or queue-speed leads, and any lead already inside the
  following gap, are urgent: the plan decides."""
  if not lead.present:
    return None
  values = (lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK, lead.modelProb)
  if not all(math.isfinite(x) for x in values):
    return -math.inf, 0., True
  lead_speed = max(min(lead.vLead, lead.vLeadK) + min(0., lead.aLeadK) * LEAD_ACCEL_SECONDS, 0.)
  closing = v_ego - lead_speed
  room = lead.dRel - (follow_seconds * lead_speed + STOP_DISTANCE)
  if not lead.radar or not MIN_MODEL_PROB <= lead.modelProb <= 1. or room <= 0. or lead_speed < MIN_MOVING_SPEED:
    return -math.inf, 0., True
  braking_weight = _unit((lead.aLeadK - (MIN_LEAD_ACCEL - LEAD_ACCEL_BLEND)) / LEAD_ACCEL_BLEND)
  weight = min(_unit((room - MIN_ROOM) / ROOM_BLEND), braking_weight)
  if closing < MIN_CLOSING:
    # A close, speed-matched cut-in still limits relief for a second, more distant closing car.
    return 0., weight, False
  floor = -MARGIN * closing ** 2 / (2. * room)
  ttc = lead.dRel / closing
  weight = min(_unit((ttc - MIN_TTC) / TTC_BLEND), weight)
  return floor, weight, ttc <= URGENT_TTC


class FarLeadApproach:
  def __init__(self):
    self.easing = 0.          # m/s^2 added to the plan's request last frame
    self.last_ns = 0
    self.radar_ns = 0
    self.hard_braking_ns: int | None = None  # when a lead last braked at HARD_BRAKING or harder
    self.drive_id = None
    self.tracks: dict[int, tuple[int, int]] = {}  # radar track id -> (first seen, last seen) as a lead

  def reset(self):
    self.easing = 0.
    self.last_ns = 0
    self.radar_ns = 0
    self.hard_braking_ns = None
    self.tracks = {}

  def _observe(self, leads, stamp: int) -> bool:
    """Age tracks on distinct radar samples. Only confirmed tracks can survive a brief slot change."""
    if stamp < self.radar_ns or stamp - self.radar_ns > MAX_AGE_NS:
      self.tracks.clear()
    if stamp <= self.radar_ns:
      return False
    self.radar_ns = stamp
    present = {lead.radarTrackId for lead in leads}
    self.tracks = {track: (first, last) for track, (first, last) in self.tracks.items()
                   if track in present or (last - first >= NEW_TRACK_NS and stamp - last <= NEW_TRACK_NS)}
    for track in present:
      self.tracks[track] = (self.tracks.get(track, (stamp,))[0], stamp)
    return True

  def limit(self, sm, a_mpc: float, *, v_ego: float, follow_seconds: float, now_ns: int, drive_id, blocked: bool) -> float:
    """The plan's request, eased for an unhurried approach to a slower car far ahead."""
    if drive_id != self.drive_id:
      self.drive_id = drive_id
      self.reset()
    dt = (now_ns - self.last_ns) * 1e-9 if 0 < now_ns - self.last_ns <= MAX_AGE_NS else 0.
    self.last_ns = now_ns
    target = 0.
    grow = 0.
    try:
      # Keep the hard-braking cooldown independent of radar confirmation and other planner constraints.
      radar = sm['radarState']
      leads = [lead for lead in (radar.leadOne, radar.leadTwo) if lead.present]
      if any(not math.isfinite(lead.aLeadK) or lead.aLeadK <= HARD_BRAKING for lead in leads):
        self.hard_braking_ns = now_ns
      valid = (fresh_service(sm, 'radarState', drive_id, now_ns, MAX_AGE_NS) and
               not any(radar.radarErrors.to_dict().values()) and
               all(lead.radar and lead.radarTrackId >= 0 and MIN_MODEL_PROB <= lead.modelProb <= 1. and
                   0. < lead.dRel < math.inf and 0. <= lead.vLead < math.inf and 0. <= lead.vLeadK < math.inf and
                   math.isfinite(lead.aLeadK)
                   for lead in leads))
      if not valid:
        self.tracks.clear()
      new_sample = valid and self._observe(leads, sm.logMonoTime['radarState'])
      recent_hard_braking = self.hard_braking_ns is not None and 0 <= now_ns - self.hard_braking_ns < HARD_BRAKING_NS
      if (valid and self.tracks and leads and dt > 0. and not blocked and not recent_hard_braking and
          all(fresh_service(sm, name, drive_id, now_ns, MAX_AGE_NS) for name in ('modelV2', 'carState')) and
          not sm['modelV2'].action.shouldStop and math.isfinite(a_mpc) and
          math.isfinite(v_ego) and v_ego >= MIN_SPEED and math.isfinite(follow_seconds) and follow_seconds > 0.):
        limits = [(lead, lead_easing(lead, v_ego, follow_seconds)) for lead in leads]
        floor = min(limit[0] for _, limit in limits)
        weight = min(limit[1] for _, limit in limits)
        if a_mpc < floor < 0. and weight > 0. and not any(limit[2] for _, limit in limits):
          nearest = min(lead.dRel for lead in leads)
          # Neither radar slot has priority. Include ties and a farther car that sets a tighter limit.
          controlling = {lead.radarTrackId for lead, (bound, blend, _) in limits
                         if lead.dRel == nearest or bound == floor or (blend == weight and weight < 1.)}
          settled = all(self.radar_ns - self.tracks[track][0] >= NEW_TRACK_NS for track in controlling)
          signalling = (sm['carState'].leftBlinker or sm['carState'].rightBlinker or
                        str(sm['modelV2'].meta.laneChangeState) != 'off')
          if new_sample and settled and not signalling:
            grow = APPLY_RATE * dt
          target = weight * (floor - a_mpc)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      self.tracks.clear()
      target = 0.
    # The previous reduction cannot be carried into a zero or smaller allowance, even for a single frame.
    self.easing = min(target, self.easing + grow)
    return a_mpc + self.easing
