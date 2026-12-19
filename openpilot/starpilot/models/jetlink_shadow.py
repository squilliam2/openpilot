"""When Jetlink's large model may take over while openpilot is in control (jetlink's joining, StarPilot's shadow).

A link that comes back mid-drive (a lost link, a laptop that slept) used to wait for a full disengagement. With this
test the large model warms up beside the small one, which keeps driving and publishing, and takes over only after
its history is warm and the two plans have agreed for a run of frames: the car is already on the plan it switches
to, so the switch is not felt. Both models' outputs are modeld's parsed dicts.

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
# desires a switch must not land in: turns, lane changes and the keep-left/right that close one
ACTIVE_DESIRES = slice(1, 7)


def enabled() -> bool:
  return os.environ.get("JETLINK_ENGAGED_SWAP", "1") != "0"


def _plan(outputs) -> np.ndarray | None:
  plan = outputs.get("plan") if isinstance(outputs, dict) else None
  if plan is None:
    return None
  plan = np.asarray(plan)
  if plan.ndim == 3:
    plan = plan[0]
  return plan if plan.shape == (len(T_IDXS), ModelConstants.PLAN_WIDTH) else None


def _desire_active(inputs) -> bool:
  for name, value in (inputs or {}).items():
    if name.startswith("desire"):
      desire = np.asarray(value).reshape(-1)
      return desire.size >= ACTIVE_DESIRES.stop and bool((desire[ACTIVE_DESIRES] > 0.5).any())
  return False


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


def plans_agree(small, big, inputs=None) -> bool:
  """Do the small and the large model plan the same path and speed closely enough to switch between them now?"""
  if _desire_active(inputs):
    return False
  gap = difference(small, big)
  return gap is not None and (gap["offset_m"] < MAX_OFFSET_M and gap["lateral_accel"] < MAX_LATERAL_ACCEL and
                              gap["accel"] < MAX_ACCEL)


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
