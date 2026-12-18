"""Feeds the remembered-hump memory from plannerd's messages and hands back its speed ceiling.

The memory itself (bump_memory.py) is plain numbers in and out. This file is the only place that knows which message
carries what. Nothing here can raise into plannerd, and nothing here can raise a speed: the planner treats the result as
one more upper bound on the cruise speed, exactly like a navigation turn approach.
"""
import json
import math
import os
import stat
import time

from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
from openpilot.common.constants import CV
from openpilot.common.time_helpers import MAX_DATE, min_date
from openpilot.starpilot.longitudinal.bump_memory import BumpMemory, target_speed, valid_ceiling

POSE_SERVICE = 'deviceMotion'
GPS_SERVICES = ('gpsLocationExternal', 'gpsLocation')
GPS_SOURCES = {'gpsLocationExternal': 'ublox', 'gpsLocation': 'qcomdiag'}
SETTINGS_BYTES = 4096


def capable(cp) -> bool:
  """The detector's thresholds and comfort speeds were measured on this one car; no other car runs it."""
  try:
    return bool(cp.openpilotLongitudinalControl and not (cp.passive or cp.dashcamOnly or cp.notCar) and
                cp.carFingerprint == HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID)
  except AttributeError:
    return False


def storage_dir():
  from openpilot.starpilot.storage import starpilot_storage_root
  return starpilot_storage_root() / 'bumps'


def switched_on(directory) -> bool:
  """On when there is no settings.json next to the memory, or it says {"enabled": true}. A file that is there and says
  anything else (false, a typo, half a file) means off: someone put it there to turn this off. Read once when plannerd starts."""
  try:
    # Non-blocking and regular files only: open() on a FIFO would wait for a writer before plannerd's loop starts.
    fd = os.open(directory / 'settings.json', os.O_RDONLY | getattr(os, 'O_NONBLOCK', 0))
    try:
      if not stat.S_ISREG(os.fstat(fd).st_mode):
        return False
      raw = os.read(fd, SETTINGS_BYTES + 1)
    finally:
      os.close(fd)
  except FileNotFoundError:
    return True
  except OSError:
    return False
  if len(raw) > SETTINGS_BYTES:
    return False
  try:
    value = json.loads(raw)
  except (ValueError, RecursionError):
    return False
  return type(value) is dict and value.get('enabled') is True


def start(cp, environ, log=None):
  """The runtime for this car, or None: another car, a replay, switched off, or anything at all going wrong."""
  try:
    if 'REPLAY' in environ or not capable(cp):
      return None
    directory = storage_dir()
    on = switched_on(directory)
    if log is not None:
      try:
        log('bump_memory_start', enabled=on)
      except Exception:
        log = None    # a log that raises is not worth losing the slowdown over
    return BumpRuntime(directory / 'bumps.json', log=log) if on else None
  except Exception:
    return None


DATE_BOUNDS: tuple[float, float] | None = None   # the dates the rest of the system believes (common/time_helpers), read once


def plausible_date(seconds) -> bool:
  global DATE_BOUNDS
  try:
    if DATE_BOUNDS is None:
      DATE_BOUNDS = (min_date().timestamp(), MAX_DATE.timestamp())
    return DATE_BOUNDS[0] < seconds < DATE_BOUNDS[1]
  except (TypeError, ValueError, OverflowError, OSError):
    return False


class BumpRuntime:
  def __init__(self, path=None, *, wall_clock=time.time, log=None):  # noqa: TID251 the date only decides whether to learn; timing uses monotonic
    self.memory = BumpMemory(storage_dir() / 'bumps.json' if path is None else path)
    self.wall_clock = wall_clock
    self.log = log
    self.ceiling: float | None = None
    self.approaching = False
    self._gps_date: tuple[float, int] | None = None    # the last plausible satellite date and the fix time it belongs to

  def services(self, subscribed) -> list[str]:
    """The GPS services plannerd must add (the pose is already there for every car that can reach this)."""
    return [name for name in GPS_SERVICES if name not in subscribed]

  def sample(self, sm) -> float | None:
    """One call per model frame. The ceiling in m/s or None."""
    try:
      self.ceiling = self._sample(sm)
    except Exception:
      self.ceiling = None
    return self.ceiling

  def flush(self) -> None:
    self.memory.flush()

  def _sample(self, sm) -> float | None:
    stamps = sm.logMonoTime
    cs, cc = sm['carState'], sm['carControl']
    model_ns = mono_ns = int(stamps['modelV2'])
    # SubMaster liveness measures reception. Queued messages can arrive together after a delay.
    # Keep the same 100 ms source alignment used by navigation's optional cruise ceiling.
    car_ok = bool(sm.alive['carState'] and sm.valid['carState'] and cs.canValid and not cs.canTimeout and
                  stamps['carState'] > 0 and abs(stamps['carState'] - mono_ns) <= 100_000_000)
    control_ok = (car_ok and sm.alive['carControl'] and sm.valid['carControl'] and sm.alive['modelV2'] and
                  sm.valid['modelV2'] and mono_ns > 0 and stamps['carControl'] > 0 and
                  abs(stamps['carControl'] - mono_ns) <= 100_000_000)
    v_ego = float(cs.vEgo) if car_ok else math.nan

    pose_t = pitch_rate = roll_rate = vertical = None
    if POSE_SERVICE in stamps and int(stamps[POSE_SERVICE]) > 0:
      pose, pose_ns = sm[POSE_SERVICE], int(stamps[POSE_SERVICE])
      aligned = abs(pose_ns - model_ns) <= 100_000_000
      if aligned:
        mono_ns = max(mono_ns, pose_ns)
        pose_t = pose_ns * 1e-9
      rates = pose.angularVelocityDevice
      if aligned and sm.valid[POSE_SERVICE] and rates.valid:
        pitch_rate, roll_rate, vertical = float(rates.y), float(rates.x), -float(pose.accelerationDevice.z)
      else:
        pitch_rate = roll_rate = vertical = math.nan   # the detector drops its history on a bad sample

    fix, fix_ns = None, 0
    for name in GPS_SERVICES:
      # A location message far ahead of the model must not advance the age or place of a crossing.
      if name not in stamps or not fix_ns < int(stamps[name]) <= model_ns + 100_000_000 or not sm.valid[name]:
        continue
      gps = sm[name]
      if gps.hasFix and str(gps.source) == GPS_SOURCES[name]:
        fix_ns = int(stamps[name])
        fix = (float(gps.latitude), float(gps.longitude), float(gps.bearingDeg), float(gps.speed), float(gps.horizontalAccuracy),
               fix_ns * 1e-9)
        # The date the hump is filed under comes from the satellites when they give one: the device clock can be unset after boot.
        stamp = getattr(gps, 'unixTimestampMillis', 0)
        if type(stamp) is int and plausible_date(stamp * 1e-3):
          self._gps_date = (stamp * 1e-3, fix_ns)
    mono_ns = max(mono_ns, fix_ns)
    if self._gps_date is not None:
      wall = self._gps_date[0] + (mono_ns - self._gps_date[1]) * 1e-9
    else:
      wall = self.wall_clock()
    if not plausible_date(wall):
      wall = math.nan     # no believable date: the memory still slows for what it knows, and learns nothing new

    cruise = float(cs.vCruise) * CV.KPH_TO_MS
    memory = self.memory
    ceiling = memory.update(
      now=wall, mono=mono_ns * 1e-9, fix=fix, v_ego=v_ego, steering_deg=float(cs.steeringAngleDeg),
      pitch_rate=pitch_rate, roll_rate=roll_rate, vertical_accel=vertical, long_active=bool(cc.longActive) if control_ok else None,
      gas_pressed=bool(cs.gasPressed), brake_pressed=bool(cs.brakePressed), standstill=bool(cs.standstill),
      cruise_mps=cruise if math.isfinite(cruise) and cruise > 0 else math.nan, pose_t=pose_t)
    if ceiling is not None and not (valid_ceiling(ceiling) and ceiling <= cruise):
      ceiling = None
    self._report(memory, ceiling)
    return ceiling

  def _report(self, memory, ceiling) -> None:
    """A line in the drive log per hump felt and per approach slowed for. No coordinates: the place stays on the device."""
    try:
      self._lines(memory, ceiling)
    except Exception:
      self.log = None     # a log that raises is not worth losing the slowdown over

  def _lines(self, memory, ceiling) -> None:
    if self.log is None:
      return
    if memory.crossing is not None:
      crossing, entry = memory.crossing, memory.learned
      self.log('bump_memory_crossing', speed=round(crossing.speed, 2), pitch=round(crossing.pitch_pp, 2),
               confidence=round(crossing.confidence, 2), placed=entry is not None,
               count=entry['count'] if entry is not None else 0)
    approaching = ceiling is not None
    if approaching and not self.approaching:
      target = memory.target
      self.log('bump_memory_approach', ceiling=round(ceiling, 2), distance=round(memory.distance or 0., 1),
               target=round(target_speed(target), 2) if target is not None else None)
    self.approaching = approaching
