"""The large model's last answer, read later than it was made.

When the Jetlink link is lost the small model takes over from an empty history: its first four answers show no lanes, no
car ahead and a straight path. Jetlink's joining publishes the large model's last answer over those frames (its
bridge), and while a late answer is held. The answer's steering request was made for the moment it was made, so this
moves it along the answer's own plan. On 6,400 frames of ramps and curves driven by the large model (Dec 23, above
1 m/s^2) a request 0.2-0.5 s old was off by 0.09-0.18 m/s^2 rms as it was and 0.06-0.13 moved along; the empty answers were
off by the whole curve (1.2-2.2).
"""
from __future__ import annotations

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.drive_helpers import MIN_SPEED, get_curvature_from_plan
from openpilot.selfdrive.modeld.constants import Plan
from openpilot.starpilot.models.jetlink_shadow import T_IDXS, _plan

# an answer is at most 0.2 s old when the link gives up, and four frames of bridge follow
MAX_AGE_S = 0.5
MAX_LATERAL_JERK = 3.0  # m/s^3, what the plan may move the request by; openpilot's own limit is 5
MIN_READ_SPEED = 5.0  # m/s; below, a plan's yaw says little about the curvature a moment later


def answer_ahead(action, outputs, age_s: float, lat_action_t: float, v_ego: float):
  """`action`, with the curvature the plan reaches `age_s` later. The acceleration stays: held, it was the closer one."""
  age = min(age_s, MAX_AGE_S)
  if not v_ego >= MIN_READ_SPEED or not age > 0 or not lat_action_t > 0:
    return action
  plan = _plan(outputs)
  if plan is None:
    return action
  yaws, yaw_rates = plan[:, Plan.T_FROM_CURRENT_EULER][:, 2], plan[:, Plan.ORIENTATION_RATE][:, 2]
  then, now = (get_curvature_from_plan(yaws, yaw_rates, T_IDXS, v_ego, lat_action_t + later) for later in (0., age))
  limit = MAX_LATERAL_JERK * age / max(v_ego, MIN_SPEED) ** 2
  curvature = action.desiredCurvature + float(np.clip(now - then, -limit, limit))
  if not np.isfinite(curvature):
    return action
  return log.ModelDataV2.Action(desiredCurvature=curvature, desiredAcceleration=action.desiredAcceleration,
                                shouldStop=action.shouldStop)
