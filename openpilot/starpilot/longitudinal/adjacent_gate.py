"""Hold Converge To Set Speed help low while a slower car is just ahead in a neighboring lane (a likely cut-in).

2022 Sonata Hybrid, routes 00000032 and 00000038: of 36 cut-ins (a new, closer lead; 35 on route 38), 9 needed
braking of 0.5 m/s^2 or more, all on route 38. In at least 8 of those 9 the radar had been tracking the car in the
next lane before it moved over. In 2 (58:03 and 65:20) Converge was adding help toward the set speed meanwhile, up to
0.54 m/s^2, because it only looks at the leads in our own lane. Worst case (route 38, help from 3478 s, cut-in at
3483 s): 0.54 m/s^2 of help (plan 0.60) while the model asked for 0.1 and a car in the right lane was 44-52 m ahead
and about 2 m/s slower; it moved over 26 m ahead, and the car braked at -2.1 m/s^2 (74 -> 61 mph).

Replayed in a closed loop (route 32, and route 38 from 53:00) with the Sonata caps (encouragement.SONATA_HYBRID_TUNE),
capping the help at encouragement.NEIGHBOR_MAX_BOOST in that situation took the worst cut-in from -2.0 to -1.5 m/s^2,
the shortest time to collision over the 35 replayed cut-ins from 5.2 to 7.0 s, and the following gap the car was
closer than 0.1 % of the time from 0.64 to 0.73 s. The radar cannot tell which neighbor will move over (offsets and
drift toward our lane look the same before a cut-in as at any other time), so every slower neighbor within reach
caps the help. Capping it at 0.10 instead of resetting it left the car 2+ mph under the set speed on 15.9 % of route
38's clear-road time instead of 17.1 % with the same cut-ins (10.3 % before the caps; all counted on the same frames).
The cap is before the owner's Boost Strength, so above 100 % the capped help is more than 0.10.

Only the extra Converge help is capped; the model's and the MPC's own acceleration are untouched, and nothing here can
brake. Missing or stale radar tracks leave Converge as it was (no cap).
"""

import math

from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
from openpilot.starpilot.conditional_mode.ui_action import fresh_service

SERVICE = 'radarTracks'
MIN_TRACK_SPEED = 5.0      # m/s: a moving car, not a sign or a parked car
MIN_SLOWER = 1.0           # m/s slower than us
MIN_REACH = 30.0           # m ahead...
REACH_SECONDS = 2.0        # ...or two seconds of travel, whichever is farther
MIN_OFFSET = 1.6           # m from our planned path: not in our lane...
MAX_OFFSET = 4.8           # ...and not two lanes over


def _path_y(xs, ys, distance: float) -> float:
  if distance <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if distance <= xs[i]:
      span = xs[i] - xs[i - 1]
      return ys[i] if span <= 0 else ys[i - 1] + (ys[i] - ys[i - 1]) * (distance - xs[i - 1]) / span
  return ys[-1]


def slower_neighbor(points, path_x, path_y, v_ego: float, lead_track_ids=frozenset()) -> bool:
  """True when a radar track is a slower car ahead in the next lane. Radar yRel is positive to the left, the model
  path's y positive to the right, as in radard."""
  try:
    if not math.isfinite(v_ego) or v_ego <= 0.0:
      return False
    xs, ys = [float(x) for x in path_x], [float(y) for y in path_y]
    if len(xs) < 2 or len(xs) != len(ys) or not all(math.isfinite(v) for v in xs + ys):
      return False
    reach = max(MIN_REACH, REACH_SECONDS * v_ego)
    for point in points:
      distance, lateral, closing = float(point.dRel), float(point.yRel), float(point.vRel)
      if not (math.isfinite(distance) and math.isfinite(lateral) and math.isfinite(closing)):
        continue
      if int(point.trackId) in lead_track_ids or not 0.0 < distance <= reach:
        continue
      if closing > -MIN_SLOWER or v_ego + closing < MIN_TRACK_SPEED:
        continue
      if MIN_OFFSET < abs(-lateral - _path_y(xs, ys, distance)) < MAX_OFFSET:
        return True
  except (AttributeError, TypeError, ValueError, OverflowError):
    return False
  return False


def eligible(CP) -> bool:
  """Cars whose Converge tune was measured with this hold (the plan subscribes to radar tracks only for them)."""
  return getattr(CP, 'carFingerprint', None) == HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID and not getattr(CP, 'radarUnavailable', True)


class AdjacentGate:
  """Per-frame hold flag for the planner (Encouragement's `neighbor`); `active` is False whenever the inputs cannot be
  trusted."""

  def __init__(self):
    self.active = False

  def update(self, sm, *, now_ns: int, drive_id: int) -> bool:
    self.active = False
    if not all(fresh_service(sm, name, drive_id, now_ns) for name in (SERVICE, 'modelV2', 'radarState', 'carState')):
      return False
    try:
      radar = sm['radarState']
      leads = frozenset(int(lead.radarTrackId) for lead in (radar.leadOne, radar.leadTwo)
                        if lead.present and lead.radar and int(lead.radarTrackId) >= 0)
      model = sm['modelV2']
      self.active = slower_neighbor(sm[SERVICE].points, model.position.x, model.position.y, float(sm['carState'].vEgo), leads)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      self.active = False
    return self.active
