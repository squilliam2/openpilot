"""Sonata Hybrid: begin early and lightly for a car ahead that is stopping, stands or is much slower.

The plan (MPC) keeps speed until its following distance for a stopping car is reached, and that distance is made for about 1.8 to
2 m/s^2. On route 45 at 51:28 (48 mph, the car ahead 110 m away and braking to 3 mph for a red light) a steady 1.2 m/s^2 would have
done; the car held its speed, began at 97 m and was at its hardest, -1.8, at 24 mph and 45 m, after the light had turned green.
The owner wants the light, early brake a human would use.

So the steady deceleration that would do it is worked out in every frame:
- behind a car that brakes: to stop STOP_DISTANCE behind the place where it would stand if it went on like this,
- behind any slower car: to reach its speed at the following distance, but in no less than MIN_MATCH_TIME. Close to that distance the
  room for it goes to nothing and the need to infinity (route 3d 58:58: -1.46 for a car 6 mph slower that was speeding up again).
From START to FULL of that need it fades in, builds at BUILD_RATE from what the car does already, and is never more than MAX_BRAKING:
harder braking stays the plan's. While this car is hardly faster than the one ahead (LET_GO_CLOSING) it only lets go of the gas
(coast_decel): in steady following most cars that slow a little do not stop.

It only ever lowers the request. The camera match of a car ahead can drop out for a moment (51:29.6-51:30.6, the radar saw it all
the time): the braking already there is then held for as long as a car had been seen before, at most HOLD_NS, once it had called for
braking on three separate radar updates. Shorter calls earn at most one model interval per observation.
A confirmed observation may still be in use on the next planner tick. Only a new radar message adds evidence, and only a new radar
message without the car takes any away: a late one says nothing about the car, it only spends the hold.
During a dropout the request can hold or ease. It fades out at highway speed and at walking speed.
"""
import math

import numpy as np

from opendbc.car.hyundai.values import CAR
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.conditional_mode.ui_action import fresh_service

START, FULL = .3, .5                    # m/s^2 of steady need: none below, all of it above
MAX_BRAKING = 1.5                       # m/s^2
LET_GO_CLOSING, BRAKE_CLOSING = 1.5, 3. # m/s faster than the car ahead: only coasting below, everything above
WALKING_SPEED, SLOW_SPEED = 4., 8.      # m/s of this car: none below, everything above
TOWN_SPEED, HIGHWAY_SPEED = 22., 26.    # m/s: everything below, none above
BUILD_RATE = .7                         # m/s^3 at which it builds up from what the car does already ...
RELEASE_RATE = 1.5                      # ... and lets go
HOLD_NS = 700_000_000                   # the gaps of the camera match on route 45 at 51:29.6 and 51:29.9 were .20 and .65 s
FRAME_NS = round(DT_MDL * 1e9)
PROVEN_FRAMES = 3                       # count distinct radar updates, independent of planner timing
STOP_DISTANCE = 6.                      # m, the plan's
MIN_MATCH_TIME = 4.                     # s it takes at least to come down to the speed of a slower car
MIN_LEAD_BRAKING = .3                   # m/s^2; below this the car ahead is not taken to be stopping
MIN_MODEL_PROB = .5
MAX_AGE_NS = 250_000_000
COAST_V = [4., 11., 15.6, 20.]          # m/s
COAST_A = [.25, .42, .53, .6]           # m/s^2 with both pedals released on a flat road, measured on this car
MIN_COAST, MAX_COAST = .35, .8


def eligible(cp) -> bool:
  return (getattr(cp, 'carFingerprint', None) == CAR.HYUNDAI_SONATA_HYBRID and bool(cp.openpilotLongitudinalControl) and
          not getattr(cp, 'radarUnavailable', True))


def _fade(value: float, none: float, full: float) -> float:
  return max(0., min(1., (value - none) / (full - none)))


def coast_decel(v_ego: float, pitch: float) -> float:
  """How fast the car slows with both pedals released, on this grade (pitch: rad, uphill positive)."""
  flat = float(np.interp(v_ego, COAST_V, COAST_A))
  return max(MIN_COAST, min(MAX_COAST, flat + 9.81 * math.sin(pitch)))


def steady_need(lead, v_ego: float, follow_seconds: float) -> float:
  """The constant deceleration (m/s^2) that ends behind this car ahead, at its speed."""
  lead_speed = max(lead.vLead, 0.)  # a standing car is measured a little below zero
  room = lead.dRel - STOP_DISTANCE
  need = 0.
  if -lead.aLeadK > MIN_LEAD_BRAKING:
    need = v_ego ** 2 / (2. * max(room + lead_speed ** 2 / (2. * -lead.aLeadK), .1))
  following = room - follow_seconds * lead_speed
  if v_ego > lead_speed and following > .1:  # closer up the plan brakes by itself
    closing = v_ego - lead_speed
    need = max(need, closing / max(2. * following / closing, MIN_MATCH_TIME))
  return need


def early_braking(lead, v_ego: float, follow_seconds: float, coast: float) -> float:
  if not all(math.isfinite(x) for x in (lead.dRel, lead.vLead, lead.aLeadK)):
    return 0.
  need = steady_need(lead, v_ego, follow_seconds)
  speed = min(_fade(v_ego, WALKING_SPEED, SLOW_SPEED), _fade(v_ego, HIGHWAY_SPEED, TOWN_SPEED))
  allowed = coast + _fade(v_ego - max(lead.vLead, 0.), LET_GO_CLOSING, BRAKE_CLOSING) * (MAX_BRAKING - coast)
  return min(need * _fade(need, START, FULL) * speed, allowed)


class EarlyLeadBraking:
  def __init__(self):
    self.reset()

  def reset(self, now_ns: int = 0, drive_id: int | None = None):
    self.ceiling = math.inf          # m/s^2, the highest request it allows now; inf: it has no part in it
    self.braking = 0.                # m/s^2 asked for by the last cars ahead
    self.seen_ns = 0                 # how long there was a radar-confirmed car ahead, less the gaps, at most HOLD_NS
    self.need_frames = 0             # distinct braking observations, one removed per matched update without a need
    self.hold_ns = 0                 # remaining dropout time, always spent in real nanoseconds
    self.can_reuse = False
    self.last_tracks: tuple[int, ...] = ()
    self.drive_id = drive_id
    self.last_radar_ns = now_ns
    self.last_ns = now_ns

  def limit(self, sm, request: float, *, previous: float, v_ego: float, follow_seconds: float, now_ns: int, drive_id, blocked: bool) -> float:
    """The plan's request, or the early braking if that is lower. previous: what the car was asked for in the last frame."""
    elapsed = now_ns - self.last_ns
    if blocked or not all(math.isfinite(x) for x in (request, previous, v_ego, follow_seconds)):
      self.reset(now_ns, drive_id)
      return request
    if self.drive_id != drive_id or not 0 < elapsed <= MAX_AGE_NS:
      self.reset(drive_id=drive_id)
      elapsed = 0
    dt = elapsed * 1e-9
    self.last_ns = now_ns
    leads = []
    # The planner and radard both wake on modelV2. A recent radar packet may already have been consumed.
    stamp = sm.logMonoTime['radarState'] if fresh_service(sm, 'radarState', drive_id, now_ns, MAX_AGE_NS) else None
    updated = stamp is not None and stamp > self.last_radar_ns
    # A one-cycle scheduling mismatch is common. Only an established observation may continue the ramp
    # for that cycle. Even then a repeated packet never earns another confirmation or renews the hold.
    cached = self.can_reuse and stamp is not None and stamp == self.last_radar_ns and now_ns - stamp <= 1.5 * FRAME_NS
    late = stamp is not None and not updated  # no new reading yet: what is known about the car stays as it is
    self.can_reuse = False
    if updated or cached:
      self.last_radar_ns = stamp
      radar = sm['radarState']
      leads = [lead for lead in (radar.leadOne, radar.leadTwo) if lead.present and lead.radar and lead.modelProb >= MIN_MODEL_PROB]
    if leads:
      self.seen_ns = min(self.seen_ns + elapsed, HOLD_NS)
      if updated or self.braking > 0.:
        self._brake_for_leads(leads, sm['carControl'].orientationNED, v_ego, follow_seconds, updated)
      if cached and self.need_frames < PROVEN_FRAMES:
        self.hold_ns = max(0, self.hold_ns - elapsed)
    elif 0 < elapsed <= self.hold_ns:
      self.hold_ns -= elapsed
      if not late:
        self.seen_ns -= elapsed
        if self.need_frames < PROVEN_FRAMES:
          self.need_frames = self.hold_ns // FRAME_NS
    elif late:
      self.hold_ns = 0
      self.braking = 0.
    else:
      self.seen_ns = self.need_frames = self.hold_ns = 0
      self.braking = 0.
      self.last_tracks = ()
    wanted = -self.braking if self.braking > 0. else math.inf
    if not leads:
      wanted = max(wanted, self.ceiling)  # held, never harder for a car that is not there
    if wanted < self.ceiling:
      # It goes on from what the car does already, on the gas or on the brake. Not from this frame's request: the plan's own braking for
      # an echo of one frame would then only be let go at RELEASE_RATE.
      self.ceiling = max(wanted, min(self.ceiling, previous) - BUILD_RATE * dt)
    else:
      self.ceiling = min(wanted, self.ceiling + RELEASE_RATE * dt)
      if wanted == math.inf and self.ceiling >= request:
        self.ceiling = math.inf
    return min(request, self.ceiling)

  def _brake_for_leads(self, leads, orientation, v_ego, follow_seconds, updated):
    pitch = float(orientation[1]) if len(orientation) == 3 and math.isfinite(orientation[1]) else 0.
    coast = coast_decel(v_ego, pitch)
    needs = [early_braking(lead, v_ego, follow_seconds, coast) for lead in leads]
    self.braking = max(needs)
    if not updated:
      return

    self.need_frames = min(self.need_frames + 1, PROVEN_FRAMES) if self.braking > 0. else max(self.need_frames - 1, 0)
    self.hold_ns = self.seen_ns if self.need_frames == PROVEN_FRAMES else min(self.seen_ns, self.need_frames * FRAME_NS)
    tracks = tuple(getattr(lead, 'radarTrackId', -1) for lead in leads)
    track = tracks[needs.index(self.braking)]
    # An isolated new track cannot keep building brake force. Reusing a coasting packet cannot start braking.
    self.can_reuse = self.braking == 0. or self.need_frames >= 2 or (track >= 0 and track in self.last_tracks)
    self.last_tracks = tracks
