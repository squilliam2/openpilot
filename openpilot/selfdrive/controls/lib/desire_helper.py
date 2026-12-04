import math

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy, MINIMUM_SPEED_MPS

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
ADJACENT_LANE_CONFIRM_TIME = .15
SIGNAL_RELEASE_TIME = .25

class DesireHelper:
  def __init__(self, policy: LaneChangePolicy | None = None, *, require_verified_adjacent_lane: bool = False):
    self.policy = policy if policy is not None else LaneChangePolicy()
    self.require_verified_adjacent_lane = require_verified_adjacent_lane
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
    self.signal_cycle_direction = LaneChangeDirection.none
    self.signal_release_timer = 0.
    self.adjacent_lane_timer = 0.
    self.lane_change_pulse_sent = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def lane_change_speed(self):
    if self.require_verified_adjacent_lane:
      return max(MINIMUM_SPEED_MPS, self.policy.minimum_speed_mps)
    return max(MINIMUM_SPEED_MPS, self.policy.minimum_speed_mps,
               20 * CV.MPH_TO_MS if self.policy.turn_signal_guidance else 0.0)

  @property
  def blocks_turn(self):
    return self.require_verified_adjacent_lane and self.lane_change_performed

  def model_desire(self, carstate, lateral_active):
    """Publish at most one pulse for a verified maneuver, including across model reloads."""
    if not self.require_verified_adjacent_lane:
      return self.desire
    if self.desire == log.Desire.none or self.lane_change_pulse_sent or not self._verified_request_valid(carstate, lateral_active):
      return log.Desire.none
    self.lane_change_pulse_sent = True
    return self.desire

  def _verified_request_valid(self, carstate, lateral_active):
    left = self.lane_change_direction == LaneChangeDirection.left
    same_signal = carstate.leftBlinker != carstate.rightBlinker and carstate.leftBlinker == left
    blind = carstate.leftBlindspot if left else carstate.rightBlindspot
    opposite = carstate.steeringPressed and (carstate.steeringTorque < 0 if left else carstate.steeringTorque > 0)
    return (self.policy.enabled and lateral_active and same_signal and not blind and not opposite
            and carstate.canValid and not (carstate.canTimeout or carstate.steerFaultTemporary or carstate.steerFaultPermanent)
            and math.isfinite(carstate.vEgo) and carstate.vEgo >= self.lane_change_speed())

  def waiting_for_lane(self, carstate):
    return (self.policy.enabled and carstate.vEgo >= self.lane_change_speed() and
            carstate.leftBlinker != carstate.rightBlinker and
            (not self.require_verified_adjacent_lane or self.adjacent_lane_timer >= ADJACENT_LANE_CONFIRM_TIME) and
            (self.lane_change_state == LaneChangeState.preLaneChange or
             (self.lane_change_state == LaneChangeState.off and not self.prev_one_blinker)))

  def update(self, carstate, lateral_active, lane_change_prob, *, auto_evidence=False, engaged=False, navigation_turn=False, route_turn=False):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    if not carstate.leftBlinker and not carstate.rightBlinker:
      self.signal_release_timer = min(SIGNAL_RELEASE_TIME, self.signal_release_timer + DT_MDL)
      if not self.require_verified_adjacent_lane or (self.signal_release_timer >= SIGNAL_RELEASE_TIME
                                                     and self.lane_change_state == LaneChangeState.off):
        self.lane_change_performed = False
        self.auto_signal_blocked = False
        self.signal_cycle_direction = LaneChangeDirection.none
    else:
      self.signal_release_timer = 0.
    signal_direction = self.get_lane_change_direction(carstate) if one_blinker else LaneChangeDirection.none
    same_cycle = self.signal_cycle_direction in (LaneChangeDirection.none, signal_direction)
    below_lane_change_speed = v_ego < self.lane_change_speed() or (self.require_verified_adjacent_lane and not math.isfinite(v_ego))
    if self.require_verified_adjacent_lane:
      if auto_evidence and one_blinker and same_cycle and not below_lane_change_speed:
        self.adjacent_lane_timer = min(ADJACENT_LANE_CONFIRM_TIME, self.adjacent_lane_timer + DT_MDL)
      else:
        self.adjacent_lane_timer = 0.
    lane_verified = not self.require_verified_adjacent_lane or self.adjacent_lane_timer >= ADJACENT_LANE_CONFIRM_TIME
    signal_consumed = self.lane_change_performed and (self.policy.one_per_signal or self.require_verified_adjacent_lane)
    if self.policy.auto_lane_change and (carstate.leftBlinker or carstate.rightBlinker) and (
      not one_blinker or not lateral_active or not engaged or
      (self.last_signal_direction not in (LaneChangeDirection.none, signal_direction))):
      self.auto_signal_blocked = True
    self.last_signal_direction = signal_direction
    self.auto_status = "manualRequired"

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
      new_signal = not self.prev_one_blinker or (self.require_verified_adjacent_lane and self.signal_cycle_direction == LaneChangeDirection.none)
      if (self.lane_change_state == LaneChangeState.off and one_blinker and new_signal and same_cycle and
          not below_lane_change_speed and (route_turn or not navigation_turn) and not signal_consumed):
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self.pre_lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)
        if self.require_verified_adjacent_lane:
          self.signal_cycle_direction = self.lane_change_direction

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        if not self.require_verified_adjacent_lane:
          self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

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
        elif not lane_verified:
          self.auto_status = "laneUnavailable"
        elif self.policy.auto_lane_change and engaged:
          self.auto_status = "waitingForDelay" if auto_evidence and not self.auto_signal_blocked else "laneUnavailable"

        if not one_blinker or not same_cycle or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
          self.pre_lane_change_timer = 0.0
        elif (lane_verified and (torque_applied or auto_ready) and not blindspot_detected and
              not signal_consumed
              and (not self.require_verified_adjacent_lane or self._verified_request_valid(carstate, lateral_active))):
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self.pre_lane_change_timer = 0.0
          self.lane_change_pulse_sent = False
          if self.policy.one_per_signal or self.require_verified_adjacent_lane:
            self.lane_change_performed = True

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if self.require_verified_adjacent_lane and not self._verified_request_valid(carstate, lateral_active):
          # Withdraw the old pulse while retaining the controls-side smooth handoff.
          self.lane_change_state = LaneChangeState.laneChangeFinishing
        elif lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker and not route_turn and not signal_consumed:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

      elif self.lane_change_state == LaneChangeState.laneChangeFinishing and self.require_verified_adjacent_lane:
        self.lane_change_timer += DT_MDL
        if lane_change_prob < .02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.

    self.prev_one_blinker = one_blinker and lateral_active

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
