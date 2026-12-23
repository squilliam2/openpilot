"""Sonata lane damping: less weave without pulling toward the lane lines.

The driving model steers like a spring and a damper on the car's place in its lane, and the steering answers late, so the
car swings slowly around its line. Two small corrections to the model's request take that swing out:

1. Damping: a push against the sideways speed the car will have in its lane once the steering has answered. The direction
   of the lane comes from the two lane lines, filtered in a frame that does not turn with the car, so the picture's noise
   is smoothed while the car's own movement is seen at once (from the steering angle and the curvature already ordered).
   Only speed counts, never the place: the car is not pulled to the middle or to a line.
2. Lead: the model's own plan slightly later than the moment the request is made for.

In a lane change both are off until the old lane is out of sight and both lines of the new lane are clear; from there on the
damping keeps the car from swinging past the middle of the new lane.

Together at most LANE_DAMPING_LIMIT + PLAN_LEAD_LIMIT m/s^2. Off below 18 mph, with a blinker (but see above) or a hand on
the wheel, in strong bends, when a lane line is unclear, when the lanes diverge and when the model's picture is old.
Curvature and heading here are positive to the right, like the model's request.

Everything update() is given is in the log, so a drive can be computed again: modelV2 is the one controlsState.lateralPlanMonoTime
names; v_ego, blinkers, hand and clock come from the carState that controlsState.curvature was computed from; commanded is the
desiredCurvature of the controlsState before.
"""

from collections import deque
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL, DT_MDL

# Both gains 0 = switched off: controlsd leaves the damping out and the request stays the model's, bit for bit.
# Developed with LANE_DAMPING 0.3 and PLAN_LEAD_S 0.1.
LANE_DAMPING = 0.0  # 1/s: m/s^2 of correction per m/s of sideways speed
LANE_DAMPING_LIMIT = 0.2  # m/s^2; 9.5 h of recorded driving asked for more in 0.02 % of the time
STEERING_ANSWER_S = 0.25  # the sideways speed is predicted this far ahead
LANE_DIRECTION_HZ = 0.15  # filter on the lane's direction and on how fast it turns (the bend)
ORDERED_HZ = 0.2  # slower than this the measured heading counts, faster the ordered one (keeps wheel shake out)
LANE_FIT_HALF_LENGTH = 15.0  # m of lane line on each side of the point the car reaches when the steering answers
PLAN_LEAD_S = 0.0  # the model's plan is read this much later
PLAN_LEAD_LIMIT = 0.1  # m/s^2

PICTURE_AGE_S = 0.06  # end of exposure to published model output
ACTION_EXTRA_S = 0.075  # what modeld adds to the lateral delay for the time its request is made for
MAX_MODEL_AGE_S = 0.25
CLOCK_SLACK_S = 0.03  # a picture may be published this much after the carState it is used with
FADE_IN_S = 1.0
FADE_OUT_S = 0.5
SPEED_RANGE = (8.0, 12.0)  # m/s, 0 to 1
LINE_PROB_RANGE = (0.4, 0.7)  # 0 to 1
LOST_LINE_PROB = 0.2
NEW_LANE_CLEAR_S = 0.3  # both lines of the new lane have to be clear this long
REQUEST_RANGE = (1.2, 2.0)  # m/s^2, 1 to 0
WIDENING_RANGE = (0.01, 0.03)  # difference in direction between the two lines, 1 to 0


def switched_on():
  return LANE_DAMPING != 0.0 or PLAN_LEAD_S != 0.0


def _clip(value, limit):
  return min(max(value, -limit), limit)


def _share(value, start_end):
  """0 at or below the start of the range, 1 at or above its end."""
  start, end = start_end
  return min(max((value - start) / (end - start), 0.0), 1.0)


class SonataLaneDamping:
  def __init__(self, dt=DT_CTRL):
    self.dt = dt
    self.length = round(1.0 / dt) + 1
    self.reset()

  def reset(self):
    self.heading = 0.0  # integral of the measured curvature
    self.ordered = 0.0  # integral of the commanded curvature
    self.headings = deque([0.0] * self.length, maxlen=self.length)
    self.ordereds = deque([0.0] * self.length, maxlen=self.length)
    self.offset = None  # measured minus ordered heading, filtered
    self.model_ns = 0
    self.lane_direction = 0.0  # in the frame of heading
    self.lane_turning = 0.0  # rad/s
    self.lane_updates = 0  # 0 = start again with the next good picture
    self.confidence = 0.0
    self.lead = 0.0
    self.in_sight = 0  # pictures in a row with both lines of a lane, clear or not
    self.moving = False
    self.stage = 0  # of a lane change: 1 under way, 2 old lane out of sight, 3 both lines of the new lane clear
    self.weight = 0.0
    self.correction = 0.0  # m/s^2, for tests

  def _past(self, values, seconds):
    return values[-1 - min(max(round(seconds / self.dt), 0), self.length - 1)]

  def _new_picture(self, model, v_ego, delay, age, elapsed):
    """Lane direction, confidence and plan lead from one model output. Raises on missing or broken data."""
    in_sight, self.in_sight = self.in_sight + 1, 0
    x = np.asarray(model.laneLines[1].x, dtype=float)
    left, right = (np.asarray(model.laneLines[i].y, dtype=float) for i in (1, 2))
    plan_t, plan_rate = np.asarray(model.orientationRate.t, dtype=float), np.asarray(model.orientationRate.z, dtype=float)
    ahead = max(v_ego * (STEERING_ANSWER_S + age), 6.0)
    start = max(ahead - LANE_FIT_HALF_LENGTH, 0.0)
    near = (x >= start) & (x <= max(ahead + LANE_FIT_HALF_LENGTH, start + 20.0))
    if near.sum() < 3:
      raise ValueError("lane lines too short")
    offsets = x[near] - x[near].mean()
    square = float(offsets @ offsets)
    distance = float(offsets @ x[near] ** 2) / (2.0 * square)  # where a bend has the direction of the fitted line
    slope = float(offsets @ (left + right)[near]) / (2.0 * square)
    widening = float(offsets @ (right - left)[near]) / square
    prob = float(min(model.laneLineProbs[1], model.laneLineProbs[2]))
    action_t = delay + ACTION_EXTRA_S
    lead = v_ego * float(np.interp(action_t + PLAN_LEAD_S, plan_t, plan_rate) - np.interp(action_t, plan_t, plan_rate))
    if not math.isfinite(slope + widening + prob + lead):
      raise ValueError("model output is not finite")
    if prob < LOST_LINE_PROB:
      raise ValueError("no lane")
    self.in_sight = in_sight
    self.confidence = _share(prob, LINE_PROB_RANGE) * (1.0 - _share(abs(widening), WIDENING_RANGE))
    if self.confidence <= 0.0:
      raise ValueError("lines not clear")  # an exit or a merge must not turn the lane's direction
    self.lead = _clip(lead, PLAN_LEAD_LIMIT)
    # The lines' direction at the car, in the frame that does not turn with the car.
    seen = slope + self._past(self.headings, age) - (self.lane_turning * distance / v_ego if self.lane_updates else 0.0)
    if self.lane_updates == 0:
      self.lane_direction, self.lane_turning = seen, 0.0
    self.lane_updates += 1
    w = 2.0 * math.pi * LANE_DIRECTION_HZ * DT_MDL
    self.lane_direction += self.lane_turning * elapsed
    error = seen - self.lane_direction
    self.lane_direction += max((1.0 - math.exp(-2.0 * w)) * self.confidence, 1.0 / self.lane_updates) * error
    self.lane_turning += (1.0 - math.exp(-w)) ** 2 * self.confidence * error / DT_MDL

  def update(self, model, model_ns, now_ns, *, v_ego, curvature, commanded, requested, delay, active, steady, changing=False, moving=False):
    """Correction to the requested curvature (1/m).

    curvature: from the steering angle. commanded: what the controller was told last frame. active: steering is on; without it
    the answer is 0 at once. steady: no hand on the wheel; without it the correction fades out. changing: lane change or
    blinker; the correction fades out until the new lane is clear. moving: the car is being steered into the next lane.
    """
    if not all(math.isfinite(x) for x in (v_ego, curvature, commanded, requested, delay)) or v_ego < 3.0:
      self.reset()
      return 0.0
    self.heading += curvature * v_ego * self.dt
    self.ordered += commanded * v_ego * self.dt
    self.headings.append(self.heading)
    self.ordereds.append(self.ordered)
    since = (now_ns - model_ns) * 1e-9
    fresh = -CLOCK_SLACK_S <= since <= MAX_MODEL_AGE_S
    age = PICTURE_AGE_S + min(max(since, -CLOCK_SLACK_S), MAX_MODEL_AGE_S)
    if fresh and model_ns != self.model_ns:
      elapsed = (model_ns - self.model_ns) * 1e-9
      if not 0.0 < elapsed <= MAX_MODEL_AGE_S or (self.weight <= 0.0 and self.confidence <= 0.0):
        self.lane_updates = 0
      if elapsed > MAX_MODEL_AGE_S:
        self.in_sight = 0
      elapsed = min(max(elapsed, 0.0), MAX_MODEL_AGE_S)
      self.model_ns = model_ns
      try:
        self._new_picture(model, v_ego, delay, age, elapsed)
      except (AttributeError, IndexError, TypeError, ValueError, ZeroDivisionError):
        self.confidence = 0.0  # fades out along the last known lane, which goes on turning with the bend
        self.lane_direction += self.lane_turning * elapsed

    # Heading once the steering has answered = everything ordered + the slow difference between measured and ordered.
    offset = self.heading - self._past(self.ordereds, STEERING_ANSWER_S)
    alpha = 1.0 - math.exp(-2.0 * math.pi * ORDERED_HZ * self.dt)
    self.offset = offset if self.offset is None else self.offset + alpha * (offset - self.offset)

    if not changing:
      self.stage = 0
    elif moving and not self.moving:  # also a second change with the same signal
      self.stage = 1
    elif self.stage and self.in_sight == 0:
      self.stage = 2
    elif self.stage == 2 and self.in_sight * DT_MDL >= NEW_LANE_CLEAR_S and self.confidence > 0.5:
      self.stage = 3
    self.moving = moving

    target = 0.0
    if steady and fresh and (not changing or self.stage == 3):
      target = self.confidence * _share(v_ego, SPEED_RANGE) * (1.0 - _share(abs(requested) * v_ego ** 2, REQUEST_RANGE))
    self.weight += min(max(target - self.weight, -self.dt / FADE_OUT_S), self.dt / FADE_IN_S)
    if not active:
      self.weight = 0.0
    if self.weight <= 0.0:
      self.correction = 0.0
      return 0.0
    lane_then = self.lane_direction + self.lane_turning * (age + STEERING_ANSWER_S)
    side_speed = v_ego * (self.ordered + self.offset - lane_then)
    damping = _clip(-LANE_DAMPING * side_speed, LANE_DAMPING_LIMIT)
    self.correction = self.weight * (damping + self.lead)
    return self.correction / v_ego ** 2
