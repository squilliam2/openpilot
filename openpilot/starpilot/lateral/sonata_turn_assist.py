"""Sonata Hybrid: the shared model turn assist, without letting go of a turn in one control cycle."""
import math

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.starpilot.lateral.model_turn_assist import (
  CURVATURE_HOLD_CONFIRM_MIN, CURVATURE_HOLD_OPPOSITE_RELEASE, CURVATURE_HOLD_PLAN_SOURCE_SPEED, ModelTurnAssist,
  get_plan_spatial_curvature,
)

TURN_KEEP_TRAVEL = 3.0     # m, how far a braked turn keeps the wheel where it is
TURN_SETTLED_TRAVEL = 1.5  # m, the same for a wheel that a standstill or the driver left turned
TURN_PATH_MIN = 0.01       # 1/m, a planned path straighter than this no longer turns: nothing to wait for
TURN_UNWIND_TORQUE = 50.0  # hand force away from the turn, below a press, that lets go of a wheel left turned
TURN_RESUME_RATE = 0.1     # 1/m per s, how fast an interrupted turn comes back
TURN_FADE_TAU = 0.5        # s, how fast a turn that ends goes back to the model's own request
TURN_FADE_DONE = 0.002     # 1/m
TURN_DROP_STEP = 0.004     # 1/m in one cycle, at least this much to fade
TURN_FORECAST = 0.6        # the model's own turn forecast, as for the turn command (signal_turn.py)
TURN_FORECAST_FRAMES = 3   # model frames in a row
TURN_FRAME_GAP_NS = 150_000_000


class SonataTurnAssist(ModelTurnAssist):
  """While the brake or a stop interrupts a turn, leave the wheel where it is; when the turn help ends, fade it out.

  Pressing the wheel, a blind-spot warning, the opposite signal and a model that asks for the other way still end it at once.
  A planned path that is straight again ends it too, and so do hands that turn back a wheel left turned.
  """

  def __init__(self):
    super().__init__()
    self.signal_side = 0        # kept through reset(): this car drops lateral control at every stop, also in a turn
    self.forecast_frame = None
    self.forecast_eof = 0
    self.forecast_frames = 0

  def model_turns(self, CS, model_v2, direction, curvature, *, model_valid):
    """Has the model itself forecast the signaled turn? Asked again for every signal and after a stop on a straight wheel."""
    if direction != self.signal_side or (CS.standstill and curvature * direction < CURVATURE_HOLD_CONFIRM_MIN):
      self.signal_side, self.forecast_frames = direction, 0
    frame, eof = model_v2.frameId, model_v2.timestampEof
    # controlsd usually reads one camera frame five times. A new frame number
    # alone does not establish a new observation of a turn.
    same = (frame, eof) == (self.forecast_frame, self.forecast_eof)
    if not model_valid or eof <= 0 or (not same and eof <= self.forecast_eof):
      # A failed model check breaks the evidence, even when the subscriber later reuses this picture.
      self.forecast_eof = max(eof, self.forecast_eof)
      self.forecast_frame, self.forecast_frames = frame, 0
      return not direction
    if direction and not same:
      if self.forecast_frame is not None and frame <= self.forecast_frame:
        self.forecast_frame, self.forecast_eof, self.forecast_frames = frame, eof, 0
        return False
      if eof - self.forecast_eof > TURN_FRAME_GAP_NS:
        self.forecast_frames = 0
      self.forecast_frame, self.forecast_eof = frame, eof
      forecast = tuple(model_v2.meta.desirePrediction)
      # A confirmed signal can outlast braking. Validate new pictures even while the decision is held.
      if (len(forecast) != 32 or not all(0. <= p <= 1. for p in forecast) or
          any(abs(sum(forecast[i:i + 8]) - 1.) > .01 for i in range(0, 32, 8))):
        self.forecast_frames = 0
      elif self.forecast_frames < TURN_FORECAST_FRAMES:
        desire = log.Desire.turnRight if direction > 0 else log.Desire.turnLeft
        turning = min(forecast[int(desire):24:8]) >= TURN_FORECAST
        self.forecast_frames = self.forecast_frames + 1 if turning else 0
    return not direction or self.forecast_frames >= TURN_FORECAST_FRAMES

  def reset(self):
    super().reset()
    self.turn_paused = False    # set by controlsd: only the brake or a stop refuses the turn
    self.kept = math.inf        # the least curvature the wheel had while paused, and the ramp back up afterwards
    self.keep_travel = None     # m left to keep the wheel (None: decided on the first cycle)
    self.assisted = 0.0         # last output while it asked for more than the model did
    self.fading = False

  def update(self, CS, model_v2, CC, new_desired_curvature, *, turn_admitted=True, anticipate=True):
    requested = new_desired_curvature
    previous, was_fading = self.assisted, self.fading
    self.assisted, self.fading = 0.0, False
    signal = float(CS.rightBlinker) - float(CS.leftBlinker)
    if previous != 0.0 and signal == 0.0:
      self.output_curvature = None    # a stop that begins now holds the model's request, not a half-faded turn
    if self.keep_travel is None:
      self.keep_travel = TURN_SETTLED_TRAVEL if CS.vEgo <= CURVATURE_HOLD_PLAN_SOURCE_SPEED else 0.0
    holding = self.turn_hold_curvature != 0.0
    paused = (self.turn_paused and not turn_admitted and self.keep_travel > 0.0 and
              requested * signal >= -CURVATURE_HOLD_OPPOSITE_RELEASE and get_plan_spatial_curvature(model_v2) * signal > TURN_PATH_MIN and
              (holding or CS.steeringTorque * signal < TURN_UNWIND_TORQUE))
    output = super().update(CS, model_v2, CC, requested, turn_admitted=turn_admitted or (paused and holding),
                            anticipate=anticipate and not paused)
    if not CC.latActive or CS.steeringPressed:
      self.keep_travel = min(self.keep_travel, TURN_SETTLED_TRAVEL)
      self.kept = math.inf
      return output

    held = abs(self.turn_hold_curvature)
    if paused:
      # Ask for the least the wheel has had since: following it further in would keep it winding.
      self.kept = min(self.kept, max(self.curvature * signal, 0.0), held if held > 0.0 else math.inf)
      self.keep_travel = 0.0 if holding and held == 0.0 else self.keep_travel - CS.vEgo * DT_CTRL
      output = signal * self.kept if self.kept > max(requested * signal, 0.0) else requested
    else:
      self.keep_travel = TURN_KEEP_TRAVEL if held > 0.0 else 0.0
      if signal != 0.0 and self.kept < held:
        self.kept += TURN_RESUME_RATE * DT_CTRL
        output = signal * min(output * signal, max(requested * signal, self.kept))
      else:
        self.kept = math.inf

    if previous != 0.0 and not paused:
      direction = math.copysign(1.0, previous)
      blindspot = CS.rightBlindspot if direction > 0.0 else CS.leftBlindspot
      drop = (previous - output) * direction
      let_go = drop > TURN_DROP_STEP and output * direction <= max(requested * direction, 0.0)
      if ((let_go or (was_fading and drop > 0.0)) and signal * direction >= 0.0 and not blindspot and
          requested * direction >= -CURVATURE_HOLD_OPPOSITE_RELEASE):
        eased = previous + (output - previous) * DT_CTRL / TURN_FADE_TAU
        if abs(eased - output) > TURN_FADE_DONE:
          output, self.fading = eased, True
    if (signal != 0.0 or self.fading) and output * (output - requested) > 0.0:
      self.assisted = output
    self.output_curvature = output
    return output
