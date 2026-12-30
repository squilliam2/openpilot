"""When Jetlink's large model may take over while openpilot is in control (jetlink's joining, StarPilot's shadow).

A link that comes back mid-drive (a lost link, a laptop that slept) used to wait for a full disengagement. With this
test the large model warms up beside the small one, which keeps driving and publishing, and takes over only after
its history is warm and their plans agreed for a run of frames. A model that commands from a head the plan does not
show (an action head, v9's desired curvature, planplus) must also agree on the command itself, each model's own action
function reading its own units; without those functions it waits for a disengagement. Both models' outputs are
modeld's parsed dictionaries.

JETLINK_ENGAGED_SWAP=0 in modeld's environment keeps the upstream rule: switch only at a disengagement.

The warm-up sends frames to the laptop while the small model drives, which Jetlink's author measured at ~9 ms of every
frame and enough to starve the driver monitoring model under selfdrived's frequency floor (commIssue, a disengagement).
So jetlink ends it at the first dropped camera frame, and DriverMonitoringRate ends it, and keeps it from starting,
while the driver monitoring model runs below MIN_DM_HZ: selfdrived's floor is 16 Hz, over both its last second and its
last ten, so a warm-up stopped within WINDOW_S of a dip is gone long before the ten-second average reaches it.
"""
from __future__ import annotations

import os
import time
from collections import deque

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants, Plan

T_IDXS = np.asarray(ModelConstants.T_IDXS)
# the plan the controls act on: lateral over the first 1.5 s past the actuator delay, longitudinal over the first second
LATERAL = (T_IDXS >= 0.2) & (T_IDXS <= 1.5)
LONGITUDINAL = T_IDXS <= 1.0
ONE_SECOND = int(np.argmin(np.abs(T_IDXS - 1.0)))
# what agreeing means. 0.3 m is a tenth of a lane; 0.25 m/s^2 of lateral acceleration is a light correction the driver
# barely notices, about a third of what a gust asks of the wheel; 0.35 m/s^2 of acceleration is under the comfort band
MAX_OFFSET_M = 0.3
MAX_LATERAL_ACCEL = 0.25
MAX_ACCEL = 0.35
# below this the yaw rate says little about the path, and the plan's speed sets the scale
MIN_SPEED = 1.0
# outputs whose command the plan does not show: modeld's action function reads them before (or besides) the plan
COMMAND_HEADS = ("action", "desired_curvature", "planplus")


def enabled() -> bool:
  return os.environ.get("JETLINK_ENGAGED_SWAP", "1") != "0"


def _plan(outputs) -> np.ndarray | None:
  plan = outputs.get("plan") if isinstance(outputs, dict) else None
  if plan is None:
    return None
  plan = np.asarray(plan)
  if plan.dtype.kind not in 'iuf':
    return None
  if plan.ndim == 3 and plan.shape[0] == 1:
    plan = plan[0]
  return plan if plan.shape == (len(T_IDXS), ModelConstants.PLAN_WIDTH) else None


def difference(small, big) -> dict[str, float] | None:
  """How far apart the two plans are, or None when they cannot be compared."""
  a, b = _plan(small), _plan(big)
  if a is None or b is None or not (np.isfinite(a).all() and np.isfinite(b).all()):
    return None
  speed = max(float(a[0, Plan.VELOCITY][0]), MIN_SPEED)
  yaw_rate = Plan.ORIENTATION_RATE.start + 2
  accel = Plan.ACCELERATION.start
  return {
    "offset_m": abs(float(a[ONE_SECOND, 1] - b[ONE_SECOND, 1])),
    "lateral_accel": float(np.abs(a[LATERAL, yaw_rate] - b[LATERAL, yaw_rate]).mean()) * speed,
    "accel": float(np.abs(a[LONGITUDINAL, accel] - b[LONGITUDINAL, accel]).mean()),
  }


def _valid_action_inputs(inputs) -> bool:
  """Also required on the frame after the last successful comparison."""
  try:
    vectors = [np.asarray(inputs[key]) for key in ("action_t", "lateral_control_params", "prev_action")]
    if any(v.shape != (2,) or v.dtype.kind not in 'iuf' or not np.isfinite(v).all() for v in vectors):
      return False
    lat_t, long_t = vectors[0].tolist()
    speed, delay = vectors[1].tolist()
    return speed >= 0 and 0 <= delay < lat_t <= T_IDXS[-1] and 0 < long_t <= T_IDXS[-1]
  except (KeyError, TypeError, ValueError, OverflowError):
    return False


def _command(action, outputs, lat_t, long_t, v_ego):
  """One model's raw command through its own action function: (curvature or None, acceleration or None, stop). From a
  zero previous action and again from a unit one, the difference undoes modeld's smoothing (out = a * raw + (1 - a) *
  previous). Below MIN_LAT_CONTROL_SPEED the curvature is the previous one: None, nothing to compare. Raises on a
  malformed output or contract."""
  zero = action(outputs, _Previous(0., 0.), lat_t, long_t, v_ego)
  unit = action(outputs, _Previous(1., 1.), lat_t, long_t, v_ego)
  command = []
  for field in ("desiredCurvature", "desiredAcceleration"):
    a0, a1 = float(getattr(zero, field)), float(getattr(unit, field))
    share = 1. - (a1 - a0)
    command.append(a0 / share if np.isfinite((a0, a1)).all() and share > 1e-3 else None)
  # the stop request is read from the raw acceleration, before smoothing
  return command[0], command[1], getattr(zero, "shouldStop", None)


def _commands_agree(small_action, big_action, small, big, lat_t, long_t, v_ego) -> bool:
  """Do the two action functions command the same curvature, acceleration and stop from these outputs? Raw commands:
  modeld smooths both from the same previous action, so a switch steps by the smoothed share of this difference (0.15
  of the acceleration) and the rest follows within a second."""
  if not np.isfinite((lat_t, long_t, v_ego)).all() or min(lat_t, long_t) <= 0:
    return False
  curvature_s, accel_s, stop_s = _command(small_action, small, lat_t, long_t, v_ego)
  curvature_b, accel_b, stop_b = _command(big_action, big, lat_t, long_t, v_ego)
  if stop_s != stop_b or accel_s is None or accel_b is None or (curvature_s is None) != (curvature_b is None):
    return False
  lateral = 0. if curvature_s is None else abs(curvature_s - curvature_b) * max(v_ego, MIN_SPEED) ** 2
  return lateral < MAX_LATERAL_ACCEL and abs(accel_s - accel_b) < MAX_ACCEL


def _actions_agree(adapter, small, big, inputs) -> bool:
  """Compare both modeld action converters' raw commands at this frame's speed and delays (_commands_agree), not their
  smoothed actions: those differ by only 0.15 of the acceleration the switch then moves to.
  Mean yaw rate misses initial rate and interpolated heading. Mean acceleration
  misses initial acceleration and predicted velocity."""
  try:
    lat_t, long_t = map(float, inputs["action_t"])
    speed = float(inputs["lateral_control_params"][0])
    return _commands_agree(adapter._small_action, adapter.action_function(), small, big, lat_t, long_t, speed)
  except Exception:
    # Unsupported, malformed or unavailable action contract. The small
    # model keeps control, just as for a failed plan comparison.
    return False


def _handover_pose(answer, inputs) -> bool:
  """Reject an empty or inconsistent incoming pose before changing models.

  A reset model can report a stationary camera with unusually low
  uncertainty at road speed. Never turn that into a new observation. At
  walking speed the camera can legitimately report almost no motion.
  """
  if not isinstance(answer, dict) or not _valid_action_inputs(inputs):
    return False
  pose, std = (np.asarray(answer.get(key)) for key in ("pose", "pose_stds"))
  if any(v.shape != (1, ModelConstants.POSE_WIDTH) or v.dtype.kind != "f" or not np.isfinite(v).all() for v in (pose, std)):
    return False
  # Match locationd's rejection limits before admitting a new source.
  if (np.min(std) <= 1e-5 or np.linalg.norm(pose[0, :3]) > 200. or np.linalg.norm(pose[0, 3:]) > 10. or
      np.linalg.norm(std[0, :3]) > 2000. or np.linalg.norm(std[0, 3:]) > 100.):
    return False
  speed = float(inputs["lateral_control_params"][0])
  return abs(float(pose[0, 0]) - speed) <= max(2.5, .5 * speed)


class PlanAgreement:
  """Require valid control evidence and a quiet maneuver input even on the frame that takes over."""

  def __init__(self, adapter=None, *, check_actions=False):
    self.adapter = adapter
    self.check_actions = check_actions
    self.handover_ready = self._handover_ready if check_actions else None
    # the two models' own action functions (modeld's get_action_from_model, each in its own units), given by jetlink's
    # joining as a warm-up starts (bind); the command check of a direct-action model needs them
    self._actions = None

  def bind(self, small, big) -> None:
    """The small and the warming large model, as a warm-up starts. Never raises: it runs on modeld's frame thread."""
    self._actions = tuple(getattr(model, "get_action_from_model", None) for model in (small, big))

  def ready(self, inputs):
    if not isinstance(inputs, dict) or "desire_pulse" not in inputs:
      return False
    if any(isinstance(key, str) and key.startswith("desire") and key != "desire_pulse" for key in inputs):
      return False
    desire = np.asarray(inputs["desire_pulse"])
    if (desire.shape != (ModelConstants.DESIRE_LEN,) or desire.dtype.kind not in 'biuf' or
        not np.isfinite(desire).all() or desire[0] not in (0, 1) or np.any(desire[1:] != 0)):
      return False
    if self.check_actions and not _valid_action_inputs(inputs):
      return False
    if self.adapter is not None:
      # Stock.in_control returns True on read failure, the same value it
      # returns when engaged. Only fresh observations support a handover.
      op = self.adapter
      if op._in_control_error is not None or op._sm is None or op._aol is None:
        return False
      if not op._sm.all_alive() or not op._sm.all_valid():
        return False
      # AOL's services count once heard: a car without AOL (AlwaysOnLateral off, or no AOL runtime) never publishes
      # its intent, and selfdrived publishes the axis state on some cars without it. engaged() reads an intent not
      # heard after AOL_GRACE_S as AOL not in control; inside that grace nothing is known yet
      from openpilot.starpilot.models.jetlink_adapter import AOL_GRACE_S, AOL_SERVICES
      aol = op._aol
      heard = [service for service in AOL_SERVICES if aol.seen[service]]
      if len(heard) < len(AOL_SERVICES) and time.monotonic() - op._aol_since < AOL_GRACE_S:
        return False
      if heard and (not aol.all_alive(heard) or not aol.all_valid(heard)):
        return False
      if "aolIntentWire" in heard:
        from openpilot.starpilot.aol.wire import decode_intent
        if decode_intent(aol["aolIntentWire"]) is None:
          return False
    return True

  def _handover_ready(self, answer, inputs, local=None) -> bool:
    if not _handover_pose(answer, inputs):
      return False
    if local is None:
      return True
    # On the actual switch, even a small difference within the ordinary
    # agreement tolerance must not ease a local braking request. Compare
    # what modeld would publish from the same previous action and delays.
    if any(key in outputs for outputs in (local, answer) for key in COMMAND_HEADS):
      small_action, big_action = self._actions
    else:
      small_action, big_action = self.adapter._small_action, self.adapter.action_function()
    speed = float(inputs["lateral_control_params"][0])
    lateral, accel = map(float, inputs["prev_action"])
    prev = _Previous(lateral / max(1., speed) ** 2, accel)
    lat_t, long_t = map(float, inputs["action_t"])
    a = small_action(local, prev, lat_t, long_t, speed)
    b = big_action(answer, prev, lat_t, long_t, speed)
    return (np.isfinite((a.desiredAcceleration, b.desiredAcceleration)).all() and a.shouldStop == b.shouldStop and
            (a.desiredAcceleration >= 0. or b.desiredAcceleration <= a.desiredAcceleration))

  def commands_agree(self, small, big, inputs) -> bool:
    """Do the two models command the same curvature and acceleration this frame, each read by its own action function
    (the units of its generation, planplus and v9's curvature included)? Raw commands: modeld smooths both from the
    same previous action, so the step at a switch is the smoothed share of this difference, and the rest follows
    within a second."""
    if self._actions is None or None in self._actions:
      return False
    try:
      lat_t, long_t = (float(t) for t in np.asarray(inputs["action_t"], dtype=np.float64).reshape(-1)[:2])
      v_ego = float(np.asarray(inputs["lateral_control_params"], dtype=np.float64).reshape(-1)[0])
      return _commands_agree(*self._actions, small, big, lat_t, long_t, v_ego)
    except Exception:
      return False

  def __call__(self, small, big, inputs=None) -> bool:
    if not self.ready(inputs):
      return False
    if not isinstance(small, dict) or not isinstance(big, dict):
      return False
    gap = difference(small, big)
    if gap is None or not (gap["offset_m"] < MAX_OFFSET_M and gap["lateral_accel"] < MAX_LATERAL_ACCEL and
                           gap["accel"] < MAX_ACCEL):
      return False
    # Catalog generations can use different action units or replace the plan. Plan agreement alone cannot establish
    # command agreement there: each model's own action function reads its command (commands_agree). Plan-only models
    # on a vehicle that checks actions compare the same raw commands through the adapter's converters (_actions_agree).
    if any(key in outputs for outputs in (small, big) for key in COMMAND_HEADS):
      return self.commands_agree(small, big, inputs)
    return not self.check_actions or _actions_agree(self.adapter, small, big, inputs)


class _Previous:
  """modeld's previous action, as the action functions read it."""
  __slots__ = ("desiredCurvature", "desiredAcceleration")

  def __init__(self, curvature, acceleration):
    self.desiredCurvature = curvature
    self.desiredAcceleration = acceleration


plans_agree = PlanAgreement()


# the driver monitoring model: its service, its rate (driverStateV2, 20 Hz), and the rate below which a warm-up stops
DM_SERVICE = "driverStateV2"
MIN_DM_HZ = 18.0
# the window it is counted over, and the longest gap between two looks before the count starts again. A look is a
# modeld frame and takes every message that arrived since the last one (a socket of its own that keeps them all), each
# counted at the look: through a longer gap they would be counted together, as if they had just arrived
WINDOW_S = 2.0
MAX_LOOK_GAP_S = 0.25


def _dm_messages():
  """A reader of the driver monitoring model's messages: how many arrived since the last call. Its own socket, not a
  SubMaster: a SubMaster keeps only the newest message, so a model at 20 Hz whose messages land on both sides of
  modeld's frame (two in some frames, none in others) would be counted at 13-17 Hz."""
  from openpilot.cereal import messaging
  sock = messaging.sub_sock(DM_SERVICE, conflate=False)
  return lambda: len(messaging.drain_sock_raw(sock))


class DriverMonitoringRate:
  """Counts the driver monitoring model's messages, read out once per modeld frame, and says why a warm-up should not
  run: None while the model keeps its rate over the last WINDOW_S. Not yet counted for WINDOW_S, not heard, or
  counted below MIN_DM_HZ are all reasons, so a check that cannot see the model never lets a warm-up run."""

  def __init__(self, read=None, clock=time.monotonic):
    # read() -> how many messages arrived since the last call
    self._read = read
    self._clock = clock
    self._arrivals: deque[float] = deque()
    self._since = 0.  # set on the first look
    self._last_look = None

  def __call__(self) -> str | None:
    now = self._clock()
    if self._read is None:
      self._read = _dm_messages()
    arrived = self._read()
    if self._last_look is None or now - self._last_look > MAX_LOOK_GAP_S:
      self._arrivals.clear()
      self._since = now
      arrived = 0
    self._last_look = now
    self._arrivals.extend([now] * arrived)
    # the window is the last WINDOW_S, its older end left out (counting both ends adds a frame's worth)
    while self._arrivals and now - self._arrivals[0] >= WINDOW_S - 1e-6:
      self._arrivals.popleft()
    if now - self._since < WINDOW_S:
      return "measuring the driver monitoring rate"
    rate = len(self._arrivals) / WINDOW_S
    if rate < MIN_DM_HZ:
      return f"driver monitoring at {rate:.1f} Hz"
    return None


def strain_check():
  """The check jetlink asks before and during a warm-up, or None when warm-ups are off."""
  return DriverMonitoringRate() if enabled() else None
