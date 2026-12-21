"""Sonata Hybrid: partial braking relief on sustained, confirmed moving leads.

Route 0000003d (Dec 21) had dozens of approaches to a slower car first seen 60-120 m ahead at 70-80 mph. On the
unhurried ones the plan braked at two to three times the steady deceleration that brings the car to its following gap
at the lead's speed: at 67:56 it asked for -0.93 m/s^2 for a car 109 m ahead and 15 mph slower, at 77:08 -1.15 for a
car 101 m ahead and 15 mph slower, where about -0.4 would have done in both. Both ended with the driver on the gas.
The deceleration profile (Eco by default, 0.6 m/s^2) does not apply while any slower car is ahead
(slc_coast.braking_lead_relevant), so with a car in view only the plan decided.

Move halfway toward MARGIN times that steady deceleration while the approach is unhurried:
a radar-confirmed car, not braking, at least MIN_TTC seconds and MIN_ROOM meters (beyond the following gap) away.
Nearer, faster-closing or braking cars, and anything the plan does to stay back from a car already inside the gap,
get the plan's own answer. The easing comes (APPLY_RATE) and goes (RELEASE_RATE) gradually; it goes at once when the
approach is no longer eligible, the track changes or its data becomes unreliable.
Only the plan's (MPC) request is eased; the cruise, model and every later limit still apply, so the result is never
above what any of them allow.
"""
import math

from openpilot.starpilot.conditional_mode.ui_action import fresh_service

from opendbc.car.hyundai.values import CAR

MARGIN = 1.3             # ease to this many times the steady deceleration that just reaches the gap
MIN_SPEED = 15.          # m/s (34 mph): highway approaches only
MIN_MOVING_SPEED = 4.5   # m/s: leave stationary and queue-speed traffic entirely to the planner
RELIEF = .5              # retain at least half the difference from the original plan, including during release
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
RELEASE_RATE = .75       # m/s^3: how fast easing that is no longer allowed goes, when nothing is urgent...
APPLY_RATE = .75         # m/s^3: ...and how fast it may come (half the observed braking ramp, so an
                         # approach is eased as it starts, and easing that may come back after hard braking does not jump)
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
  speed it is heading for (LEAD_ACCEL_SECONDS)."""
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
  if closing < MIN_CLOSING:
    return -math.inf, 0., True
  floor = -MARGIN * closing ** 2 / (2. * room)
  ttc = lead.dRel / closing
  weight = min(_unit((ttc - MIN_TTC) / TTC_BLEND), _unit((room - MIN_ROOM) / ROOM_BLEND),
               _unit((lead.aLeadK - (MIN_LEAD_ACCEL - LEAD_ACCEL_BLEND)) / LEAD_ACCEL_BLEND))
  return floor, weight, ttc <= URGENT_TTC


class FarLeadApproach:
  def __init__(self):
    self.easing = 0.          # m/s^2 added to the plan's request last frame
    self.last_ns = 0
    self.hard_braking_ns: int | None = None  # when a lead last braked at HARD_BRAKING or harder
    self.drive_id = None
    self.tracks = ()

  def reset(self):
    self.easing = 0.
    self.last_ns = 0
    self.hard_braking_ns = None
    self.tracks = ()

  def limit(self, sm, a_mpc: float, *, v_ego: float, follow_seconds: float, now_ns: int, drive_id, blocked: bool) -> float:
    """The plan's request, eased for an unhurried approach to a slower car far ahead."""
    if drive_id != self.drive_id:
      self.drive_id = drive_id
      self.reset()
    dt = (now_ns - self.last_ns) * 1e-9 if 0 < now_ns - self.last_ns <= MAX_AGE_NS else 0.
    self.last_ns = now_ns
    target = 0.
    floor = -math.inf
    urgent = True
    tracks = ()
    try:
      # Observe hard braking even on frames when another constraint disables comfort easing.
      radar = sm['radarState']
      leads = [lead for lead in (radar.leadOne, radar.leadTwo) if lead.present]
      if any(not math.isfinite(lead.aLeadK) or lead.aLeadK <= HARD_BRAKING for lead in leads):
        self.hard_braking_ns = now_ns
      tracks = tuple(lead.radarTrackId for lead in leads)
      if (not blocked and leads and all(track >= 0 for track in tracks) and
          all(fresh_service(sm, name, drive_id, now_ns, MAX_AGE_NS) for name in ('radarState', 'modelV2', 'carState')) and
          not (sm['carState'].leftBlinker or sm['carState'].rightBlinker or sm['modelV2'].action.shouldStop) and
          str(sm['modelV2'].meta.laneChangeState) == 'off' and
          not any(radar.radarErrors.to_dict().values()) and math.isfinite(a_mpc) and math.isfinite(v_ego) and
          v_ego >= MIN_SPEED and math.isfinite(follow_seconds) and follow_seconds > 0.):
        recent_hard_braking = self.hard_braking_ns is not None and 0 <= now_ns - self.hard_braking_ns < HARD_BRAKING_NS
        easings = [e for lead in leads if (e := lead_easing(lead, v_ego, follow_seconds)) is not None]
        urgent = (dt == 0. or tracks != self.tracks or not easings or recent_hard_braking or
                  any(urgent_lead or weight <= 0. for _, weight, urgent_lead in easings))
        if not urgent:
          floor = min(e[0] for e in easings)
          weight = min(e[1] for e in easings)
          if math.isfinite(floor) and a_mpc < floor:
            target = RELIEF * weight * (floor - a_mpc)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      target, urgent = 0., True
    self.tracks = tracks
    if urgent:
      self.easing = target
    else:
      self.easing = min(max(target, self.easing - RELEASE_RATE * dt), self.easing + APPLY_RATE * dt)
    # A new request can require more braking even with a continuous track.
    # Never let a stored offset erase braking or lift the request past the current halfway bound.
    self.easing = min(self.easing, RELIEF * max(0., floor - a_mpc)) if not urgent else 0.
    return a_mpc + self.easing
