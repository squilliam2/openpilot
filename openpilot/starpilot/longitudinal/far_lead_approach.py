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
is never above the current floor. The easing comes (APPLY_RATE) and goes (RELEASE_RATE) gradually; it goes at once
when the approach becomes urgent or the inputs stop being trustworthy. It does not grow while the nearest car's radar
track is younger than NEW_TRACK_NS (a new track's acceleration starts at zero) or while a blinker is on or a lane
change runs, but neither drops it: on route 38 a one-frame track flicker that did so asked for -0.99 m/s^2 instead of
-0.6 for 0.2 s, and dropping it on the blinker would brake harder for the car being passed just as the driver signals
to pass. A track that comes back within NEW_TRACK_NS keeps its age.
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
RELEASE_RATE = 1.5       # m/s^3: how fast easing that is no longer allowed goes, when nothing is urgent...
APPLY_RATE = 1.5         # m/s^3: ...and how fast it may come (the plan's own braking builds about this fast, so an
                         # approach is eased as it starts, and easing that may come back after hard braking does not jump)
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
  the easing if it is slowing. Vision-only, uncertain, stopped or queue-speed leads, and any lead already inside the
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
  if closing < MIN_CLOSING:
    return 0., braking_weight, False  # not an approach: no floor of its own (0 is above any braking), nothing urgent
  floor = -MARGIN * closing ** 2 / (2. * room)
  ttc = lead.dRel / closing
  weight = min(_unit((ttc - MIN_TTC) / TTC_BLEND), _unit((room - MIN_ROOM) / ROOM_BLEND), braking_weight)
  return floor, weight, ttc <= URGENT_TTC


class FarLeadApproach:
  def __init__(self):
    self.easing = 0.          # m/s^2 added to the plan's request last frame
    self.last_ns = 0
    self.hard_braking_ns: int | None = None  # when a lead last braked at HARD_BRAKING or harder
    self.drive_id = None
    self.tracks: dict[int, tuple[int, int]] = {}  # radar track id -> (first seen, last seen) as a lead

  def reset(self):
    self.easing = 0.
    self.last_ns = 0
    self.hard_braking_ns = None
    self.tracks = {}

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
    settled = False
    signalling = False
    try:
      # Observe hard braking and track changes even on frames when another constraint disables the easing.
      radar = sm['radarState']
      leads = [lead for lead in (radar.leadOne, radar.leadTwo) if lead.present]
      if any(not math.isfinite(lead.aLeadK) or lead.aLeadK <= HARD_BRAKING for lead in leads):
        self.hard_braking_ns = now_ns
      tracks = tuple(lead.radarTrackId for lead in leads)
      self.tracks = {track: seen for track, seen in self.tracks.items() if 0 <= now_ns - seen[1] <= NEW_TRACK_NS}
      for track in tracks:
        self.tracks[track] = (self.tracks.get(track, (now_ns,))[0], now_ns)
      settled = bool(tracks) and now_ns - self.tracks[tracks[0]][0] >= NEW_TRACK_NS
      if (not blocked and leads and all(track >= 0 for track in tracks) and
          all(fresh_service(sm, name, drive_id, now_ns, MAX_AGE_NS) for name in ('radarState', 'modelV2', 'carState')) and
          not sm['modelV2'].action.shouldStop and not any(radar.radarErrors.to_dict().values()) and
          math.isfinite(a_mpc) and math.isfinite(v_ego) and v_ego >= MIN_SPEED and
          math.isfinite(follow_seconds) and follow_seconds > 0.):
        recent_hard_braking = self.hard_braking_ns is not None and 0 <= now_ns - self.hard_braking_ns < HARD_BRAKING_NS
        easings = [e for lead in leads if (e := lead_easing(lead, v_ego, follow_seconds)) is not None]
        urgent = dt == 0. or recent_hard_braking or any(urgent_lead for _, _, urgent_lead in easings)
        signalling = (sm['carState'].leftBlinker or sm['carState'].rightBlinker or
                      str(sm['modelV2'].meta.laneChangeState) != 'off')
        floor = min(e[0] for e in easings)
        weight = min(e[1] for e in easings)
        if not urgent and floor < 0. and a_mpc < floor:
          target = weight * (floor - a_mpc)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      target, floor, urgent, settled = 0., -math.inf, True, False
    if urgent:
      self.easing = 0.
    else:
      grow = APPLY_RATE * dt if settled and not signalling else 0.
      self.easing = min(max(target, self.easing - RELEASE_RATE * dt), self.easing + grow)
    # Never less braking than the current floor asks for (a new request can need more braking on the same track), and
    # easing that is still being let go never adds acceleration.
    if math.isfinite(floor):
      self.easing = min(self.easing, max(0., floor - a_mpc))
    self.easing = max(0., min(self.easing, max(a_mpc, 0.) - a_mpc))
    return a_mpc + self.easing
