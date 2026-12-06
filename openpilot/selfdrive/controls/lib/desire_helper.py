from ctypes import c_float

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy, MINIMUM_SPEED_MPS

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
# Below Turn Signal Guidance's speed a signal alone means "turn here" (Automatic Turn Initiation). Where the car
# allows it (nudge_below_guidance), lane changes still work down to the owner's minimum lane-change speed:
# - Automatic Turn Initiation on: no prompt (the signal is a turn); a nudge toward it with a nearly straight wheel
#   changes lanes.
# - Automatic Turn Initiation off: the signal shows the usual "Steer ... to Start Lane Change" prompt, as above
#   20 mph, and a nudge with a nearly straight wheel changes lanes.
# The angle check rejects nudges once the wheel is already turned. With Automatic Turn Initiation off, the initial
# signal also has to arrive at or above the configured minimum before it can arm a lane-change prompt.
NUDGE_LANE_CHANGE_MAX_ANGLE_DEG = 10.0

class DesireHelper:
  def __init__(self, policy: LaneChangePolicy | None = None, *, nudge_below_guidance: bool = False):
    self.policy = policy if policy is not None else LaneChangePolicy()
    self.nudge_below_guidance = nudge_below_guidance
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.lane_change_performed = False
    self.desire = log.Desire.none
    self.pre_lane_change_timer = 0.0
    self.auto_signal_blocked = False
    self.last_signal_direction = LaneChangeDirection.none
    self.auto_status = "manualRequired"

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def guidance_speed(self):
    return 20 * CV.MPH_TO_MS if self.policy.turn_signal_guidance else 0.0

  def signal_lane_change_speed(self):
    """Lowest speed at which a turn signal alone readies a lane change."""
    return max(MINIMUM_SPEED_MPS, self.policy.minimum_speed_mps, self.guidance_speed())

  def lane_change_speed(self):
    if self.nudge_below_guidance:
      return max(MINIMUM_SPEED_MPS, self.policy.minimum_speed_mps)
    return self.signal_lane_change_speed()

  def waiting_for_lane(self, carstate):
    return (self.policy.enabled and carstate.vEgo >= self.signal_lane_change_speed() and
            carstate.leftBlinker != carstate.rightBlinker and
            (self.lane_change_state == LaneChangeState.preLaneChange or
             (self.lane_change_state == LaneChangeState.off and not self.prev_one_blinker)))

  def straight_enough(self, carstate, v_ego):
    """Below Turn Signal Guidance's speed (nudge_below_guidance), a nudge counts only with a nearly straight wheel."""
    return (not self.nudge_below_guidance or v_ego >= self.guidance_speed() or
            abs(float(getattr(carstate, 'steeringAngleDeg', 0.0))) < NUDGE_LANE_CHANGE_MAX_ANGLE_DEG)

  def update(self, carstate, lateral_active, lane_change_prob, *, auto_evidence=False, engaged=False, navigation_turn=False, route_turn=False,
             automatic_turns=True):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    if not carstate.leftBlinker and not carstate.rightBlinker:
      self.lane_change_performed = False
      self.auto_signal_blocked = False
    signal_direction = self.get_lane_change_direction(carstate) if one_blinker else LaneChangeDirection.none
    if self.policy.auto_lane_change and (carstate.leftBlinker or carstate.rightBlinker) and (
      not one_blinker or not lateral_active or not engaged or
      (self.last_signal_direction not in (LaneChangeDirection.none, signal_direction))):
      self.auto_signal_blocked = True
    self.last_signal_direction = signal_direction
    self.auto_status = "manualRequired"
    minimum_speed = self.lane_change_speed()
    # carState.vEgo arrives as a Float32. Compare in that precision at the Sonata's configured threshold.
    if self.nudge_below_guidance:
      below_lane_change_speed = c_float(v_ego).value < c_float(minimum_speed).value
    else:
      below_lane_change_speed = v_ego < minimum_speed

    if not self.policy.enabled or not lateral_active or below_lane_change_speed or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
      self.pre_lane_change_timer = 0.0
    else:
      if navigation_turn and not route_turn and self.lane_change_state == LaneChangeState.preLaneChange:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
        self.pre_lane_change_timer = 0.0
      nudge_only = self.nudge_below_guidance and automatic_turns and v_ego < self.guidance_speed()
      if nudge_only and self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        # Automatic Turn Initiation on: a signal alone stays a turn here, with no lane-change prompt; a nudge toward it
        # with a straight wheel changes lanes.
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
        self.lane_change_timer = 0.0
        self.pre_lane_change_timer = 0.0
        direction = self.get_lane_change_direction(carstate)
        left = direction == LaneChangeDirection.left
        nudge = carstate.steeringPressed and (carstate.steeringTorque > 0 if left else carstate.steeringTorque < 0)
        blindspot = carstate.leftBlindspot if left else carstate.rightBlindspot
        if (one_blinker and nudge and self.straight_enough(carstate, v_ego) and not blindspot and (route_turn or not navigation_turn) and
            not (self.policy.one_per_signal and self.lane_change_performed)):
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_direction = direction
          if self.policy.one_per_signal:
            self.lane_change_performed = True
      elif (self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and
          not below_lane_change_speed and (route_turn or not navigation_turn) and not (self.policy.one_per_signal and self.lane_change_performed)):
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self.pre_lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))
        torque_applied = torque_applied and self.straight_enough(carstate, v_ego)

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))
        if not (self.policy.auto_lane_change and engaged and auto_evidence and not blindspot_detected and
                not self.auto_signal_blocked):
          self.pre_lane_change_timer = 0.0
        else:
          self.pre_lane_change_timer += DT_MDL
        auto_ready = (self.policy.auto_lane_change and engaged and auto_evidence and not self.auto_signal_blocked and
                      self.pre_lane_change_timer >= self.policy.auto_delay_s)
        if blindspot_detected:
          self.auto_status = "blindspotBlocked"
        elif self.policy.auto_lane_change and engaged:
          self.auto_status = "waitingForDelay" if auto_evidence and not self.auto_signal_blocked else "laneUnavailable"

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
          self.pre_lane_change_timer = 0.0
        elif (torque_applied or auto_ready) and not blindspot_detected and not (self.policy.one_per_signal and self.lane_change_performed):
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self.pre_lane_change_timer = 0.0
          if self.policy.one_per_signal:
            self.lane_change_performed = True

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        # Once started, a lane change is not cancelled by a car entering the blind spot, the driver steering against it
        # or the signal moving sides, as on StarPilot (owner, Dec 6). StarPilot already refuses to start one toward a
        # detected blind spot.
        if self.nudge_below_guidance and v_ego < self.guidance_speed() and not one_blinker:
          # Below 20 mph the first push of a driver starting an intersection turn can still look like a nudge. The
          # signal switching off (the stalk cancels as the wheel comes back after the turn) ends the lane change, so
          # it is never carried into the road after the turn.
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker and not route_turn and not (self.policy.one_per_signal and self.lane_change_performed):
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    # A signal held from a stop can be for an intersection turn. Below 20 mph the Sonata remembers it even before
    # steering is available, so it never becomes a lane-change prompt; from 20 mph this is StarPilot's own rule.
    self.prev_one_blinker = one_blinker and (lateral_active or (self.nudge_below_guidance and v_ego < self.guidance_speed()))

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
