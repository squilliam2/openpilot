"""Sonata lane damping: less weave without pulling toward the lane lines.

The driving model steers like a spring and a damper on the car's place in its lane, and the steering answers late, so the
car swings slowly around its line. Two small corrections to the model's request take that swing out:

1. Damping: a push against the sideways speed the car will have in its lane once the steering has answered. The direction
   of the lane comes from the two lane lines, filtered in a frame that does not turn with the car, so the picture's noise
   is smoothed while the car's own movement is seen at once (from the steering angle and the curvature already ordered).
   Speed drives the damping. The car is never pulled to the middle or to a line. Part of the speed the model
   plans itself is left alone. When drifting toward a close, well-observed line, do not add as much
   optional assistance in the direction of that drift. This never adds a correction for position alone.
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
LANE_DAMPING = 0.7  # 1/s: m/s^2 of correction per m/s of sideways speed
LANE_DAMPING_LIMIT = 0.2  # m/s^2; 9.5 h of recorded driving asked for more in 0.02 % of the time
STEERING_ANSWER_S = 0.35  # the sideways speed is predicted this far ahead
STEERING_ANSWER_MID_S = 0.1  # this much further from 50 to 65 mph, where the wheel turned back and forth most
STEERING_ANSWER_MID_SPEEDS = (20.0, 22.0, 29.0, 31.0)
LANE_DIRECTION_HZ = 0.2  # filter on the lane's direction and on how fast it turns (the bend); slower pushes outwards on the way into bends
ORDERED_HZ = 0.2  # slower than this the measured heading counts, faster the ordered one (keeps wheel shake out)
LANE_FIT_HALF_LENGTH = 15.0  # m of lane line on each side of the point the car reaches when the steering answers
PLAN_LEAD_S = 0.15  # the model's plan is read this much later
# Below 13 m/s (29 mph) damping, look-ahead and lead are these, from 17 m/s (38 mph) on the ones above: more damping at low speed
# pushed twice as hard on the way into slow bends and calmed nothing.
SLOW_RANGE = (13.0, 17.0)
SLOW_LANE_DAMPING = 0.4
SLOW_STEERING_ANSWER_S = 0.2
SLOW_PLAN_LEAD_S = 0.1
# From here on the lane's direction comes from the place, the direction and the bend of the lines together: the direction alone,
# smoothed enough to be quiet, follows a motorway's gentle bends too late. Below, the simple filter above is as good and quieter.
TRACKING_RANGE = (22.0, 25.0)  # m/s, 0 to 1
PLACE_NOISE = 0.0058  # m, one picture
DIRECTION_NOISE = 0.0042  # rad
TURNING_NOISE = 0.011  # rad/s
PLACE_DRIFT = 0.0057  # m per square root of a second
DIRECTION_DRIFT = 0.036  # rad
TURNING_DRIFT = 0.0062  # rad/s
BEND_LENGTH = 80.0  # m of lane line for the bend
LINE_JUMP = 0.15  # m between two pictures: another line, not a movement
PLAN_LEAD_LIMIT = 0.1  # m/s^2
# Fade only optional *outward* assistance near the closer line. Distances are
# camera-relative observations, not a tire-clearance estimate or a desired position.
NEAR_LINE_RANGE = (1.0, 1.35)  # m
OUTWARD_SPEED_RANGE = (0.04, 0.16)  # m/s
NEAR_LINE_LIMIT = 0.03  # m/s^2, at most 15% of the existing damping limit
NEAR_LINE_PROB_RANGE = (0.85, 0.95)
# This share of the sideways speed the model itself plans to have a moment later is not damped: a movement the model wants
# normally needs less damping. The close-line guard only changes the separate plan lead.
PLANNED_SHARE = 0.4
PLANNED_AHEAD_S = 0.8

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


def at_speed(v_ego, slow, road):
  """The low-speed value below SLOW_RANGE, the road value above it."""
  return road - (road - slow) * (1.0 - _share(v_ego, SLOW_RANGE))


def steering_answer(v_ego):
  """How far ahead the sideways speed is predicted, by speed."""
  road = STEERING_ANSWER_S + STEERING_ANSWER_MID_S * float(np.interp(v_ego, STEERING_ANSWER_MID_SPEEDS, (0.0, 1.0, 1.0, 0.0)))
  return at_speed(v_ego, SLOW_STEERING_ANSWER_S, road)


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
    self.tracked = np.zeros(3)  # place (m, right), lane direction and lane turning from place, direction and bend together
    self.tracked_cov = np.zeros((3, 3))
    self.tracked_direction = 0.0  # goes on along the bend while a picture is missing
    self.planned_speed = 0.0  # m/s to the right in the lane, from the model's plan
    self.left_guard = self.right_guard = 0.0
    self.tracked_heading = 0.0  # heading at the last picture
    self.near_lines = None
    self.place_seen = 0.0  # m, sum of the changes
    self.confidence = 0.0
    self.lead = 0.0
    self.clear_pictures = 0  # consecutive valid, confident observations after a lane change
    self.moving = False
    self.stage = 0  # of a lane change: 1 under way, 2 old lane out of sight, 3 both lines of the new lane clear
    self.weight = 0.0
    self.correction = 0.0  # m/s^2, for tests
    self.outward_speed = self.weighted_damping = 0.0

  def _past(self, values, seconds):
    # The lane projection uses the fractional picture age and response delay.
    # Read both integrated headings on that same time axis. Rounding to a
    # control tick would make a steady turn look like a change in side speed.
    steps = min(max(seconds / self.dt, 0.0), self.length - 1)
    index = int(steps)
    recent = values[-1 - index]
    if steps == index:
      return recent
    return recent + (steps - index) * (values[-2 - index] - recent)

  def _new_picture(self, model, v_ego, delay, age, elapsed):
    """Lane direction, confidence and plan lead from one model output. Raises on missing or broken data."""
    # The fit, widening and per-line movement all compare samples by index.
    # modeld emits the same longitudinal stations for all four lines.
    lanes = list(model.laneLines)
    stations = np.array([line.x for line in lanes], dtype=float)
    if stations.ndim != 2 or stations.shape[0] != 4 or stations.shape[1] < 3 or not (stations == stations[1]).all():
      raise ValueError("mismatched lane distances")
    x = stations[1]
    lines = np.array([line.y for line in lanes], dtype=float)
    plan_t, plan_rate = np.asarray(model.orientationRate.t, dtype=float), np.asarray(model.orientationRate.z, dtype=float)
    probs = np.asarray(model.laneLineProbs, dtype=float)
    yaw_t, yaw = np.asarray(model.orientation.t, dtype=float), np.asarray(model.orientation.z, dtype=float)
    # Reject the entire observation before it can change the plan lead or the lane-change state.
    # min(a, NaN) can otherwise accept a missing right line.
    if (probs.shape != (4,) or not np.all((probs >= 0.) & (probs <= 1.)) or
        lines.shape != stations.shape or
        not np.isfinite(x).all() or not np.all(np.diff(x) > 0.) or
        not np.isfinite(lines).all()):
      raise ValueError("invalid lane observation")
    left, right = lines[1:3]
    for times, values in ((plan_t, plan_rate), (yaw_t, yaw)):
      if (times.ndim != 1 or times.size < 2 or values.shape != times.shape or
          not np.isfinite(times).all() or not np.all(np.diff(times) > 0.) or not np.isfinite(values).all()):
        raise ValueError("invalid model plan")
    # np.interp would silently reuse an endpoint outside a truncated plan.
    action_t = delay + ACTION_EXTRA_S
    lead_t = action_t + at_speed(v_ego, SLOW_PLAN_LEAD_S, PLAN_LEAD_S)
    if not (plan_t[0] <= action_t <= lead_t <= plan_t[-1] and yaw_t[0] <= PLANNED_AHEAD_S <= yaw_t[-1]):
      raise ValueError("insufficient model horizon")
    ahead = max(v_ego * (steering_answer(v_ego) + age), 6.0)
    start = max(ahead - LANE_FIT_HALF_LENGTH, 0.0)
    near = (x >= start) & (x <= max(ahead + LANE_FIT_HALF_LENGTH, start + 20.0))
    if near.sum() < 3:
      raise ValueError("lane lines too short")
    offsets = x[near] - x[near].mean()
    square = float(offsets @ offsets)
    distance = float(offsets @ x[near] ** 2) / (2.0 * square)  # where a bend has the direction of the fitted line
    slope = float(offsets @ (left + right)[near]) / (2.0 * square)
    widening = float(offsets @ (right - left)[near]) / square
    prob = float(min(probs[1], probs[2]))
    lead = v_ego * float(np.interp(lead_t, plan_t, plan_rate) - np.interp(action_t, plan_t, plan_rate))
    if not math.isfinite(slope + widening + prob + lead):
      raise ValueError("model output is not finite")
    if prob < LOST_LINE_PROB:
      return False  # a valid observation of the old lane disappearing
    self.confidence = _share(prob, LINE_PROB_RANGE) * (1.0 - _share(abs(widening), WIDENING_RANGE))
    if self.confidence <= 0.0:
      raise ValueError("lines not clear")  # an exit or a merge must not turn the lane's direction
    self._track(x, lines, probs, yaw_t, yaw, v_ego, age, elapsed, self.lane_updates == 0)
    self.lead = _clip(lead, PLAN_LEAD_LIMIT)
    self.left_guard = self.right_guard = 0.0
    if left[0] < 0.0 < right[0] and 2.9 <= right[0] - left[0] <= 4.0:
      confidence = _share(prob, NEAR_LINE_PROB_RANGE) * self.confidence
      self.left_guard = confidence * (1.0 - _share(float(-left[0]), NEAR_LINE_RANGE))
      self.right_guard = confidence * (1.0 - _share(float(right[0]), NEAR_LINE_RANGE))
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
    return True

  def _track(self, x, lines, probs, yaw_t, yaw, v_ego, age, elapsed, start_again):
    """Kalman filter on the lane at the car. Place only shows how the car moves: it is summed from its changes and has no zero."""
    seen = probs > 0.5
    middle = (lines[1] + lines[2]) / 2.0
    near, far = (x >= 3.0) & (x <= 30.0), x <= BEND_LENGTH
    if near.sum() < 3 or far.sum() < 3:
      raise ValueError("insufficient lane data")
    offsets = x[near] - x[near].mean()
    square = float(offsets @ offsets)
    distance = float(offsets @ x[near] ** 2) / (2.0 * square)
    heading = self._past(self.headings, age)
    direction = float(offsets @ middle[near]) / square + heading
    turning = 2.0 * float(np.polyfit(x[far], middle[far], 2)[0]) * v_ego
    planned = float(np.interp(PLANNED_AHEAD_S, yaw_t, yaw))
    if not math.isfinite(direction + turning + planned + float(lines[:, 0].sum())):
      raise ValueError("model output is not finite")
    moved, before = None, self.near_lines
    self.near_lines = (lines[:, 0], seen)
    if start_again or not self.tracked_cov.any():
      self.tracked = np.array([0.0, direction, 0.0])
      self.tracked_cov = np.diag([1e-2, 1e-4, 1e-4])
      self.tracked_heading, self.place_seen = heading, 0.0
      start_again = True
    dt = max(elapsed, 0.01)
    if not start_again:
      if before is not None:
        steps = before[0] - lines[:, 0]
        good = seen & before[1] & (np.abs(steps) < LINE_JUMP)
        if good.any():
          moved = float(np.average(steps[good], weights=np.array([1.0, 3.0, 3.0, 1.0])[good]))
      f = np.array([[1.0, -v_ego * dt, -v_ego * dt ** 2 / 2.0], [0.0, 1.0, dt], [0.0, 0.0, 1.0]])
      g = np.array([-v_ego * dt ** 2 / 6.0, dt / 2.0, 1.0]) * dt
      self.tracked = f @ self.tracked
      self.tracked[0] += v_ego * dt * (heading + self.tracked_heading) / 2.0
      self.tracked_cov = f @ self.tracked_cov @ f.T + np.outer(g, g) / dt * TURNING_DRIFT ** 2 + np.diag([PLACE_DRIFT ** 2, DIRECTION_DRIFT ** 2, 0.0]) * dt
      if moved is not None:
        self.place_seen += moved
        self._correct(np.array([1.0, 0.0, 0.0]), self.place_seen, PLACE_NOISE)
    self.tracked_heading = heading
    self._correct(np.array([0.0, 1.0, distance / v_ego]), direction, DIRECTION_NOISE)
    self._correct(np.array([0.0, 0.0, 1.0]), turning, TURNING_NOISE)
    self.tracked_direction = float(self.tracked[1])
    self.planned_speed = v_ego * (planned + heading - float(self.tracked[1]) - float(self.tracked[2]) * PLANNED_AHEAD_S)

  def _correct(self, seen_as, value, noise):
    spread = self.tracked_cov @ seen_as
    gain = spread / (float(seen_as @ spread) + noise ** 2)
    self.tracked = self.tracked + gain * (value - float(seen_as @ self.tracked))
    self.tracked_cov = self.tracked_cov - np.outer(gain, spread)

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
    fresh = model is not None and model_ns >= self.model_ns and -CLOCK_SLACK_S <= since <= MAX_MODEL_AGE_S
    age = PICTURE_AGE_S + min(max(since, -CLOCK_SLACK_S), MAX_MODEL_AGE_S)
    lost_lane = False
    if not fresh:
      self.clear_pictures = 0
    if fresh and model_ns > self.model_ns:
      elapsed = (model_ns - self.model_ns) * 1e-9
      if not 0.0 < elapsed <= MAX_MODEL_AGE_S or (self.weight <= 0.0 and self.confidence <= 0.0):
        self.lane_updates = 0
      if elapsed > 1.5 * DT_MDL:
        self.clear_pictures = 0
      elapsed = min(max(elapsed, 0.0), MAX_MODEL_AGE_S)
      self.model_ns = model_ns
      try:
        observed = self._new_picture(model, v_ego, delay, age, elapsed)
        lost_lane = not observed
      except (AttributeError, IndexError, TypeError, ValueError, ZeroDivisionError, OverflowError, FloatingPointError, np.linalg.LinAlgError):
        observed = False
      self.clear_pictures = self.clear_pictures + 1 if observed and self.confidence > 0.5 else 0
      if not observed:
        self.confidence = 0.0  # fades out along the last known lane, which goes on turning with the bend
        self.lane_direction += self.lane_turning * elapsed
        self.tracked_direction += self.tracked[2] * elapsed
        self.near_lines = None

    # Heading once the steering has answered = everything ordered + the slow difference between measured and ordered.
    answer = steering_answer(v_ego)
    offset = self.heading - self._past(self.ordereds, answer)
    alpha = 1.0 - math.exp(-2.0 * math.pi * ORDERED_HZ * self.dt)
    self.offset = offset if self.offset is None else self.offset + alpha * (offset - self.offset)

    if not changing:
      self.stage = 0
    elif moving and not self.moving:  # also a second change with the same signal
      self.stage = 1
    elif self.stage and lost_lane:
      self.stage = 2
    elif self.stage == 2 and self.clear_pictures * DT_MDL >= NEW_LANE_CLEAR_S:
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
    share = _share(v_ego, TRACKING_RANGE)
    lane_then = ((1.0 - share) * (self.lane_direction + self.lane_turning * (age + answer)) +
                 share * (self.tracked_direction + float(self.tracked[2]) * (age + answer)))
    outward = v_ego * (self.ordered + self.offset - lane_then)
    side_speed = outward - share * PLANNED_SHARE * self.planned_speed
    damping = _clip(-at_speed(v_ego, SLOW_LANE_DAMPING, LANE_DAMPING) * side_speed, LANE_DAMPING_LIMIT)
    self.correction = self.weight * (damping + self.lead)
    self.outward_speed = outward
    self.weighted_damping = self.weight * damping
    # Withdraw only the extra plan lead reinforcing an observed outward drift.
    # Keep the model request, ordinary side-speed damping and inward lead intact.
    if steady and fresh and not changing and self.confidence > 0.0 and abs(outward) > OUTWARD_SPEED_RANGE[0]:
      guard = self.right_guard if outward > 0.0 else self.left_guard
      if guard > 0.0 and self.lead * outward > 0.0:
        fade = guard * share * _share(abs(outward), OUTWARD_SPEED_RANGE)
        self.correction -= self.weight * fade * _clip(self.lead, NEAR_LINE_LIMIT)
    return self.correction / v_ego ** 2
