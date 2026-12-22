"""Tesla dash speed match: hold the true speed at which the car's own speedometer shows the set speed.

The Tesla port controls DI_speed.DI_vehicleSpeed (true speed) to the set speed, but the dash shows DI_speed.DI_uiSpeed,
which over-reads by about 1.2 % (a Model 3: +0.3 mph at 30, +0.9 mph at 77). From about 70 mph that
rounds up, so the dash sat one above the set speed. The comma shows the dash's own number (carstate vEgoCluster), and
this learns each car's over-read while driving instead of using a table measured on one car, so other tires, wheels
and models get their own figure.

How: at steady speed the dash number minus the true speed is averaged in 4 m/s bands. A band is used once it has
MIN_SAMPLES; with none learned nothing changes. The held speed is set - over(held), only ever lower than the set
speed and by at most MAX_RATIO of it plus one mph. Only the driver's or the speed-limit controller's selected speed is
corrected, never curve, navigation or other ceilings. Saved per car model (its fingerprint) so a drive starts with what earlier ones
learned. Pure Python apart from the file, so it tests on the PC.

The 2022 Sonata Hybrid (openpilot longitudinal) has the same gap: on route 0000003d the plan held the true speed at the
set speed exactly (78.3 mph for a set 78) while the cluster, which the comma also shows, read 80 at 78 and 59 at 57
(about 2.2 % over). It learns and corrects the same way, from a starting table instead of from nothing (SEEDS), and SET
takes the number on the dash (cruise.py): with the true speed stored, the car slowed 1 to 2 mph after every SET.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

MPH_TO_MS = 0.44704
BAND_MPS = 4.0
BAND_MIN_MPS = 4.0                # bands start at 4 m/s (9 mph); lower speeds are not learned
BANDS = 10                        # up to 44 m/s (98 mph)
MIN_SAMPLES = 600                 # 30 s of steady driving at the planner's 20 Hz before a band is used
MAX_SAMPLES = 20_000              # then a running average over about the last 17 minutes in that band
STEADY_ACCEL = 0.15               # m/s^2: samples only while the speed is steady
MIN_APPLY_MPS = 10.0 * MPH_TO_MS  # below this the correction is under a tenth of a mph: leave stop-and-go alone
MAX_RATIO = 0.03                  # never more than 3 % of the speed + 1 mph (Tesla's over-read is about 1.2 %)
MAX_EXTRA_MPS = 1.0 * MPH_TO_MS
SAVE_EVERY_S = 120.0
TESLA_PLATFORMS = ('TESLA_MODEL_3', 'TESLA_MODEL_Y', 'TESLA_MODEL_X')
OTHER_PLATFORMS = ('HYUNDAI_SONATA_HYBRID',)  # the dash over-reads (vEgoCluster) and the plan holds the true speed
VERSION = 1
# What a car holds before it has measured its own: dash = slope x true + offset (mph), here the 2022 Sonata Hybrid over eight
# drives. It counts as MIN_SAMPLES samples in each band that has fewer, so the car's own figures soon outweigh it.
SEEDS = {'HYUNDAI_SONATA_HYBRID': (1.0263, -0.407)}


def default_path() -> Path | None:
  if os.environ.get('STARPILOT_DASH_SPEED_PATH'):  # tests and tools never touch the car's own file
    return Path(os.environ['STARPILOT_DASH_SPEED_PATH'])
  if os.environ.get('PYTEST_CURRENT_TEST'):  # nor does a test that names no file: it learns for itself only
    return None
  if os.path.isdir('/data'):
    return Path('/data/starpilot/tesla_dash_speed.json')
  return Path(os.path.expanduser('~/.comma/starpilot/tesla_dash_speed.json'))


def enabled(CP) -> bool:
  """The modern Tesla port (it reads DI_uiSpeed) and the Sonata Hybrid (its cluster speed), with openpilot
  longitudinal holding a target."""
  try:
    return str(CP.carFingerprint) in TESLA_PLATFORMS + OTHER_PLATFORMS and bool(CP.openpilotLongitudinalControl)
  except AttributeError:
    return False


def set_from_dash(CP) -> bool:
  """Whether SET stores the dash's number: a car on the comma's own set speed that is held as a dash speed. Not a Tesla,
  whose own cruise picks its set speed."""
  return enabled(CP) and str(CP.carFingerprint) in OTHER_PLATFORMS and not CP.pcmCruise


def readable(v_ego: float, v_cluster: float) -> bool:
  """A dash number SET may take: moving, and no further from the true speed than observe() believes."""
  return (math.isfinite(v_ego) and math.isfinite(v_cluster) and v_cluster > 0 and
          abs(v_cluster - v_ego) <= MAX_RATIO * v_ego + 2 * MAX_EXTRA_MPS)


def car_key(CP) -> str:
  """What the saved file is kept under: the car's fingerprint (Model 3, Model Y or Model X). Not the VIN: a Tesla
  may not answer the VIN query (openpilot then reports 17 zeros)."""
  return str(getattr(CP, 'carFingerprint', '') or '')


def _band(true_mps: float) -> int | None:
  i = int((true_mps - BAND_MIN_MPS) // BAND_MPS)
  return i if 0 <= i < BANDS else None


def _valid_band(i: int, b: list[float]) -> bool:
  """A saved band as observe() leaves it: its mean speed inside the band and a believable over-read."""
  if len(b) != 3 or not all(math.isfinite(x) for x in b) or not 0 <= b[0] <= MAX_SAMPLES:
    return False
  if b[0] == 0:
    return True
  low = BAND_MIN_MPS + i * BAND_MPS
  return low <= b[1] < low + BAND_MPS and abs(b[2]) <= MAX_RATIO * b[1] + 2 * MAX_EXTRA_MPS


class DashSpeed:
  def __init__(self, car: str = '', path: Path | None = None, now_s: float = 0.0):
    self.car = str(car or '')
    self.path: Path | None = path if path is not None else default_path()
    # per band: [samples, mean true speed, mean dash - true], m/s
    self.bands = [[0.0, 0.0, 0.0] for _ in range(BANDS)]
    self.dirty = False
    self.last_save_s = now_s
    self._load()
    self._seed()

  def _seed(self) -> None:
    """Fill the bands this car has not measured yet, so the first drive neither misses the dash nor steps when a band is
    learned. Without a file (a test that names none) the table starts empty."""
    if self.car not in SEEDS or self.path is None:
      return
    slope, offset = SEEDS[self.car]
    for i, band in enumerate(self.bands):
      if band[0] < MIN_SAMPLES:
        true_mps = BAND_MIN_MPS + (i + .5) * BAND_MPS
        self.bands[i] = [float(MIN_SAMPLES), true_mps, max(0., (slope - 1.) * true_mps + offset * MPH_TO_MS)]

  # ---- learning
  def observe(self, v_ego: float, v_cluster: float, a_ego: float, *, standstill: bool = False) -> None:
    """One carState sample. v_cluster is the dash's own number (vEgoCluster) in m/s."""
    if standstill or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in (v_ego, v_cluster, a_ego)):
      return
    if abs(a_ego) > STEADY_ACCEL or v_cluster <= 0 or v_cluster == v_ego:  # equal = the port's fallback, not the dash
      return
    band = _band(v_ego)
    if band is None:
      return
    over = v_cluster - v_ego
    if abs(over) > MAX_RATIO * v_ego + 2 * MAX_EXTRA_MPS:  # a stale or glitched dash number
      return
    b = self.bands[band]
    n = min(b[0] + 1.0, MAX_SAMPLES)
    b[1] += (v_ego - b[1]) / n
    b[2] += (over - b[2]) / n
    b[0] = n
    self.dirty = True

  def learned(self) -> list[tuple[float, float]]:
    """(mean true speed, mean over-read) of the bands that have enough samples, slowest first."""
    return [(b[1], b[2]) for b in self.bands if b[0] >= MIN_SAMPLES]

  def overread_mps(self, true_mps: float) -> float:
    """How far this car's dash reads above a true speed (m/s), from what it has learned; 0 before that."""
    points = self.learned()
    if not points or not math.isfinite(true_mps) or true_mps <= 0:
      return 0.0
    if true_mps <= points[0][0]:
      over = points[0][1] * true_mps / points[0][0]
    elif true_mps >= points[-1][0]:
      over = points[-1][1] * true_mps / points[-1][0]
    else:
      over = points[-1][1]
      for (x0, y0), (x1, y1) in zip(points, points[1:], strict=False):
        if true_mps <= x1 and x1 > x0:
          over = y0 + (y1 - y0) * (true_mps - x0) / (x1 - x0)
          break
    return min(max(over, 0.0), MAX_RATIO * true_mps + MAX_EXTRA_MPS)

  def planner_target(self, selected_mps: float) -> float:
    """True speed to hold so the dash shows selected_mps: the fixed point of target + over(target) == selected."""
    if not math.isfinite(selected_mps) or selected_mps < MIN_APPLY_MPS:
      return selected_mps
    target = selected_mps
    for _ in range(4):  # the over-read is nearly proportional; two passes are within 1e-4 m/s
      target = selected_mps - self.overread_mps(target)
    return min(target, selected_mps)

  # ---- saving
  def _load(self) -> None:
    if not self.car or self.path is None:  # no car key or file: learn for this drive only
      return
    try:
      data = json.loads(self.path.read_text())
      if data.get('version') != VERSION or data.get('car') != self.car or len(data.get('bands', ())) != BANDS:
        return
      bands = [[float(x) for x in b] for b in data['bands']]
      if all(_valid_band(i, b) for i, b in enumerate(bands)):
        self.bands = bands
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
      pass

  def maybe_save(self, now_s: float, *, force: bool = False) -> bool:
    if not self.car or self.path is None:
      return False
    if not self.dirty or (not force and now_s - self.last_save_s < SAVE_EVERY_S):
      return False
    self.last_save_s = now_s
    try:
      self.path.parent.mkdir(parents=True, exist_ok=True)
      tmp = self.path.with_suffix('.tmp')
      tmp.write_text(json.dumps({'version': VERSION, 'car': self.car, 'bands': self.bands}))
      os.replace(tmp, self.path)
      self.dirty = False
      return True
    except OSError:
      return False
