"""Sonata Hybrid: let off the throttle for a slower car ahead first, and brake only for what letting off leaves.

The plan (MPC) answers every slower or slowing car ahead with braking, often long before any is needed. On route
0000003d (Dec 21) it asked for -0.93 m/s^2 for a car 109 m ahead and 15 mph slower, and of 48 real brakings behind a
car on that drive and on route 00000038, letting off at the same moment would have kept 1.2 s of gap in 35. The owner
drives the other way round: above 40 mph behind a car the foot comes off both pedals about 20 times in 10 minutes and
only one in six of those ends on the brake, about 2 s later.

So while the car ahead is a radar-confirmed, moving car and there is time, the plan may slow the car
- gently from far away: no harder than MARGIN times the steady deceleration that ends at the following gap,
- then by up to what this car does with both pedals released (coast_decel, measured on its own drives; no friction
  brake and no brake lights),
- and by more than that only as far as needed to stay outside a smaller gap (GAP_SHARE of the following time, taken as
  at least MIN_FOLLOW_SECONDS, plus MIN_GAP_OFFSET).
A car that is reached within MIN_TTC seconds, is already inside that smaller gap, nearly stands, or brakes hard gets
the plan's own answer: HARD_BRAKING ends the easing at once and for HARD_BRAKING_NS, and the easing fades out as the
steady braking needed to stop behind a car that keeps braking until it stands nears HARD_STOP. At all times it also needs
the room to stop should the car ahead start braking at MAX_BRAKING, the hardest this car may: a car that holds its speed
gives no warning. So at highway speed the easing ends well before the smaller gap is reached.

The easing builds at APPLY_RATE, only once every car considered has a second of reliable radar history, and is given
back at RELEASE_RATE, or at once when it is urgent or the plan asks for HARD_BRAKING. A radar dropout of up to FLICKER_NS
or a car that leaves the lane lets it run down instead of dropping it in one frame; the same track returning within
NEW_TRACK_NS keeps its age. It uses the active personality's (or profile's or Traffic Mode's) following time, as the plan
does, and only ever eases the plan's request: the cruise, model and every later limit still apply, so the result is never
above what any of them allow.

What it costs: the gap may shrink further before the brakes come on, so a car that first slows gently and then brakes
harder than openpilot may (3.5) is hit faster: at 5 m/s^2 from 55 mph on Relaxed at up to 11 mph instead of 0 to 6.
"""
import math

import numpy as np

from openpilot.starpilot.conditional_mode.ui_action import fresh_service

from opendbc.car.hyundai.values import CAR

MARGIN = 1.2                 # on the steady deceleration: room for reaction time and a car that slows a little more
MIN_SPEED = 4.               # m/s; full effect SPEED_BLEND above it
SPEED_BLEND = 2.
MIN_MOVING_SPEED = 3.        # m/s of the car ahead; full effect MOVING_BLEND above it
MOVING_BLEND = 3.
MIN_TTC = 5.                 # s until the car ahead is reached; full effect TTC_BLEND above it
TTC_BLEND = 2.
GAP_SHARE = .65              # of the following time ...
MIN_GAP_OFFSET = 4.          # m ... plus this: the gap the easing may use up
MIN_FOLLOW_SECONDS = 1.      # s; a shorter following time (Traffic Mode, the lane-change gap) does not shrink that gap further
ROOM_BLEND = 6.              # m outside that gap for full effect
LEAD_ACCEL_SECONDS = 1.5     # a braking car counts at the speed it has after this long
EASY_STOP = 1.5              # m/s^2 needed to stop behind a car that brakes to a stop: full effect up to here
HARD_STOP = 2.2              # ... and none from here on
MIN_LEAD_BRAKING = .3        # m/s^2; below this the car ahead is not taken to be stopping
# The easing always needs the room to stop should the car ahead brake at MAX_BRAKING from now on and this one REACTION_SECONDS later.
MAX_BRAKING = 3.5            # m/s^2, the hardest openpilot may brake
REACTION_SECONDS = 1.
SPARE_BLEND = 8.             # m to spare for full effect
MIN_EASE = .2                # m/s^2 of slowing that is always allowed
COAST_V = [4., 11., 15.6, 20.]       # m/s
COAST_A = [.25, .42, .53, .6]        # m/s^2 with both pedals released on a flat road
MIN_COAST, MAX_COAST = .35, .8
MIN_MODEL_PROB = .5
STOP_DISTANCE = 6.           # m, the plan's
HARD_BRAKING = -2.           # m/s^2 of any car ahead, or asked for by the plan
HARD_BRAKING_NS = 3_000_000_000
APPLY_RATE = 1.5             # m/s^3
RELEASE_RATE = 3.
NEW_TRACK_NS = 1_000_000_000
FLICKER_NS = 300_000_000
URGENT_TTC = 4.
MAX_AGE_NS = 250_000_000


def eligible(cp) -> bool:
  return (getattr(cp, 'carFingerprint', None) == CAR.HYUNDAI_SONATA_HYBRID and bool(cp.openpilotLongitudinalControl) and
          not getattr(cp, 'radarUnavailable', True))


def _unit(value: float) -> float:
  return max(0., min(1., value))


def coast_decel(v_ego: float, pitch: float) -> float:
  """How fast the car slows with both pedals released, on this grade (pitch: rad, uphill positive)."""
  flat = float(np.interp(v_ego, COAST_V, COAST_A))
  return max(MIN_COAST, min(MAX_COAST, flat + 9.81 * math.sin(pitch)))


def lead_easing(lead, v_ego: float, follow_seconds: float, coast: float):
  """(hardest request this car ahead needs now, how far it may be used 0-1, reached within URGENT_TTC)."""
  values = (lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK, lead.modelProb)
  if not all(math.isfinite(x) for x in values):
    return -math.inf, 0., True
  lead_speed = max(min(lead.vLead, lead.vLeadK) + min(0., lead.aLeadK) * LEAD_ACCEL_SECONDS, 0.)
  closing = max(v_ego - lead_speed, 0.)
  room = lead.dRel - (follow_seconds * lead_speed + STOP_DISTANCE)
  room_min = lead.dRel - (GAP_SHARE * max(follow_seconds, MIN_FOLLOW_SECONDS) * lead_speed + MIN_GAP_OFFSET)
  if not lead.radar or not MIN_MODEL_PROB <= lead.modelProb <= 1. or room_min <= 0. or lead_speed <= MIN_MOVING_SPEED:
    return -math.inf, 0., True
  easy = MARGIN * closing ** 2 / (2. * room) if room > 0. else math.inf
  need = MARGIN * closing ** 2 / (2. * room_min)
  floor = -max(min(coast, easy), need, MIN_EASE)
  ttc = lead.dRel / closing if closing > .1 else math.inf
  braking = max(-lead.aLeadK, 0.)
  # The steady deceleration that would stop this car behind the lead if it kept braking like this until it stands.
  stop = v_ego ** 2 / (2. * max(lead.dRel + lead.vLead ** 2 / (2. * braking) - MIN_GAP_OFFSET, .1)) if braking > MIN_LEAD_BRAKING else 0.
  spare = lead.dRel + (lead.vLead ** 2 - v_ego ** 2) / (2. * MAX_BRAKING) - v_ego * REACTION_SECONDS
  weight = min(_unit((ttc - MIN_TTC) / TTC_BLEND), _unit(room_min / ROOM_BLEND), _unit((lead_speed - MIN_MOVING_SPEED) / MOVING_BLEND),
               _unit((v_ego - MIN_SPEED) / SPEED_BLEND), _unit((HARD_STOP - stop) / (HARD_STOP - EASY_STOP)),
               _unit(spare / SPARE_BLEND))
  return floor, weight, ttc <= URGENT_TTC


class FarLeadApproach:
  def __init__(self):
    self.easing = 0.          # m/s^2 added to the plan's request last frame
    self.output = 0.          # the request that gave
    self.last_ns = 0
    self.radar_ns = 0
    self.valid_ns = 0
    self.hard_braking_ns: int | None = None  # when a lead last braked at HARD_BRAKING or harder
    self.drive_id = None
    self.tracks: dict[int, tuple[int, int]] = {}  # radar track id -> (first seen, last seen) as a lead

  def reset(self):
    self.easing = 0.
    self.output = 0.
    self.last_ns = 0
    self.radar_ns = 0
    self.valid_ns = 0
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
    """The plan's request, eased while letting off, or less braking, still keeps the gap."""
    if drive_id != self.drive_id:
      self.drive_id = drive_id
      self.reset()
    dt = (now_ns - self.last_ns) * 1e-9 if 0 < now_ns - self.last_ns <= MAX_AGE_NS else 0.
    self.last_ns = now_ns
    target = 0.
    recent_hard_braking = False
    grow = False
    urgent = True
    try:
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
      if valid:
        self.valid_ns = now_ns
      elif not 0 <= now_ns - self.valid_ns <= FLICKER_NS:
        self.tracks.clear()
      new_sample = valid and self._observe(leads, sm.logMonoTime['radarState'])
      recent_hard_braking = self.hard_braking_ns is not None and 0 <= now_ns - self.hard_braking_ns < HARD_BRAKING_NS
      if (valid and self.tracks and leads and dt > 0. and not blocked and not recent_hard_braking and
          all(fresh_service(sm, name, drive_id, now_ns, MAX_AGE_NS) for name in ('modelV2', 'carState')) and
          not sm['modelV2'].action.shouldStop and math.isfinite(a_mpc) and
          math.isfinite(v_ego) and v_ego >= MIN_SPEED and math.isfinite(follow_seconds) and follow_seconds > 0.):
        orientation = sm['carControl'].orientationNED
        pitch = float(orientation[1]) if len(orientation) == 3 and math.isfinite(orientation[1]) else 0.
        limits = [(lead, lead_easing(lead, v_ego, follow_seconds, coast_decel(v_ego, pitch))) for lead in leads]
        floor = min(limit[0] for _, limit in limits)
        weight = min(limit[1] for _, limit in limits)
        urgent = any(limit[2] for _, limit in limits)
        if weight > 0. and not urgent:
          controlling = {lead.radarTrackId for lead in leads}
          settled = all(self.radar_ns - self.tracks[track][0] >= NEW_TRACK_NS for track in controlling)
          grow = new_sample and settled
          target = max(0., weight * (floor - a_mpc))
      elif not blocked and not recent_hard_braking and (not leads if valid else 0 <= now_ns - self.valid_ns <= FLICKER_NS):
        urgent = False
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      self.tracks.clear()
      target = 0.
    if not math.isfinite(a_mpc):
      self.easing = 0.
      return a_mpc
    if target >= self.easing:
      self.easing = min(target, self.easing + (APPLY_RATE * dt if grow else 0.))
    elif urgent or recent_hard_braking or a_mpc <= HARD_BRAKING:
      self.easing = target
    else:
      # Only the way into harder braking is softened: what is left of the easing never lifts the request.
      self.easing = max(target, min(self.easing - RELEASE_RATE * dt, self.output - a_mpc))
    self.easing = max(0., min(self.easing, -a_mpc))
    self.output = a_mpc + self.easing
    return self.output
