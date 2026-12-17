"""Remembered speed humps: feel a hump from the pose rates, remember where it was, approach it at a comfortable speed next time.

Local to the device and never part of the route logs. Nothing here has planner authority by itself: BumpMemory.update returns
an optional speed ceiling and the caller decides what to do with it. Pure standard library, plain numbers in and out.

Measured on a 2022 Sonata Hybrid (wheelbase 2.84 m), nine drives, 43 crossings of seven humps, 20 Hz pose (deviceMotion):
a hump is a nose-up lobe followed 4.3-6.2 m later by a nose-down lobe, 3.5-6.1 deg peak to peak, at every speed from 7 to 25 mph.
"""
import json
import math
import os
import stat
from bisect import bisect_left
from pathlib import Path
from typing import NamedTuple

MPH = 0.44704
WHEELBASE = 2.84
DEG = 180.0 / math.pi

# --- detector -------------------------------------------------------------------------------------------------------------
MIN_SPEED, MAX_SPEED = 3 * MPH, 35 * MPH   # crossing speed accepted
MIN_EVENT_SPEED = 1.0    # m/s anywhere inside the event; a stop in the middle is a parking manoeuvre, not a crossing
MAX_STEP = 0.3           # s between pose samples before the history is void (20 Hz stream, a dropped sample is 0.1 s)
LEAK_S = 4.0             # integrated pitch forgets with this time constant; the baseline is measured explicitly, so it only bounds drift
REVERSAL = 0.5           # deg the pitch must turn back before an extreme counts (ordinary road wiggle is under 0.3 deg)
GAP_MIN, GAP_MAX = 2.4, 8.0   # m between the nose-up and nose-down peaks: max(hump length, wheelbase). Measured 4.3-6.2 m
ONSET = 4.0              # m before the nose-up peak where the hump cannot have started yet (measured rise 2.3-3.8 m wide)
BASE_M = 2.0             # m of road just before the onset that define level
QUIET_M, QUIET_S = 12.0, 1.5  # the road before the onset must be quiet over the longer of these
QUIET_MIN_M = 6.0        # history needed before the onset after a reset
SETTLE_M, SETTLE_S = 3.0, 2.5  # report this far past the nose-down peak (3 m takes 2.2 s at 3 mph): rear axle clear, pitch coming back
BLOCK_M = 6.0            # a new nose-up peak this close behind a reported hump is its rebound (measured rebound 2.4-4.5 deg)
PITCH_MIN = 3.0          # deg peak to peak. Humps 3.53-6.09; the largest ordinary-road pair with both lobes was 2.5
LOBE_MIN = 1.2           # deg each lobe from level. Humps: up 1.69-3.51, down 1.50-4.23. Dips and aprons have one lobe
BALANCE_MIN = 0.5        # nose-down lobe over nose-up lobe. Humps 0.58-2.4; a step up (apron, kerb ramp) only rings back, under 0.48
RECOVER_MIN = 0.45       # of the peak to peak regained within SETTLE_M of the nose-down peak. Humps 0.54-1.0; a ringing step under 0.36
QUIET_RATIO = 0.35       # background peak to peak over hump peak to peak. Humps 0.03-0.26
ROLL_RATIO = 0.40        # roll over pitch peak to peak. Humps 0.06-0.32; one-wheel events and tight turns 0.5-1.9
RATE_MIN = 6.0           # deg/s both ways. Humps: up 8.0-15.0, down 9.7-18.3 even at 7 mph; car-park turns stay under 5.2
STEER_MAX = 120.0        # deg of wheel between the two peaks. Humps 0-55, also right after a corner; car-park turns 230-480
POSE_LATENCY = 0.13      # s from the front axle on the hump to the pose sample that shows it (measured 0.11-0.15)

# --- comfort --------------------------------------------------------------------------------------------------------------
# Vertical hit (m/s2) against speed (mph), measured at 100 Hz: standard humps -0.21 + 0.19 mph, tall humps 1.03 + 0.235 mph.
# The 20 Hz pitch excursion tells the two apart without help from speed: standard 3.53-4.54 deg, tall 5.01-6.09 deg.
STANDARD_PITCH, TALL_PITCH = 4.5, 5.0
STANDARD_HIT, TALL_HIT = (-0.21, 0.19), (1.03, 0.235)
# The driver's own crossings sit at 3.5 m/s2 (standard, 19.4 mph) and 3.8 m/s2 (tall, 11.8 mph), and he gives the tall ones
# more: nobody crawls. A little gentler than that puts the standard humps at 17.9 mph and the tall ones at 10.9 mph.
STANDARD_COMFORT, TALL_COMFORT = 3.2, 3.6
MIN_TARGET, MAX_TARGET = 10 * MPH, 20 * MPH

# --- place memory ---------------------------------------------------------------------------------------------------------
DEFAULT_PATH = Path('/data/starpilot/bumps/bumps.json')
MAX_ENTRIES, MAX_BYTES = 300, 256 * 1024
MERGE_M, MERGE_HEADING = 15.0, 35.0
REPEAT_S = 60.0
CORRIDOR_M = 6.0         # to the side of the hump's own line of travel: a lane plus GPS repeatability, not the next road over
EXIT_M = 2 * CORRIDOR_M  # an approach under way is kept this far to the side, so GPS wander does not switch it on and off
OUT_FIXES, OUT_S = 3, 1.0  # fixes in a row beyond that (or heading elsewhere), and for how long, before the car has left the line
AWAY_FIXES = 2           # where another road is known to part from the hump's, the ceiling survives one stray fix, not two
ESTABLISHED_M = 20.0     # a fork is only learned from an approach that ran this far inside the corridor first,
ESTABLISHED_SHARE = 0.8  # and nearly all of that distance, not from GPS error brushing the corridor of a road alongside
PENDING_S = 10.0         # leaving the line is remembered only this long after, with no hump felt and no return to the line,
PENDING_EXPIRE_S = 60.0  # and only once the car is seen to be elsewhere:
UNDO_S = 30.0            # and it is taken back if the hump is felt this soon after all (the car had not left for good)
LEFT_M, BACK_M = 15.0, 20.0   # this far to the side of the line, or this far back along it
BESIDE_FIXES, BESIDE_SHARE = 2, 0.8   # going by beside the hump: at least this many fixes near it, this share of them to one side
BESIDE_FELT = 0.75       # a hump felt this share of the way out to such a road means the road has the hump too
FORK_CLEAR = 4           # crossings in a row, with no turning off in between, before a remembered fork is forgotten
FORK_USES_MAX = 4        # ... times the number of times it was learned, up to this many (a road used now and then stays known),
FORK_KEEP_M = 50.0       # for a fork at least this far before the hump: the hump's street is still slowed in full after it from 25 mph
FORK_MOVED_M = 15.0      # a leaving this much nearer the hump than the remembered fork is another place, learned once
JUDGED_M = 15.0          # a candidate the detector weighed and turned down this close to a stored hump: that pass is no clean miss
VISIT_MIN_SPEED = 3.0
REACH_SAMPLES = 5        # straight runs remembered per hump; the lower middle one is how far out a ceiling may start
REACH_MIN = 15.0         # a hump with less straight run than this is never slowed for
ABANDON_MARGIN = 10.0    # an approach the car turned off from starts this much later next time
FIX_HISTORY = 1024       # fixes kept for placing a crossing and measuring its straight run (100 s at 10 Hz)
VISIT_TRACK_M, VISIT_LEAVE_M, VISIT_LEAVE_S = 30.0, 40.0, 8.0
ACTIVE_COUNT = 2
MISS_STREAK = 4          # this many passes in a row without a hump drop the entry however often it was felt before
SAMPLES = 5
NEAR_M, NEAR_REFRESH_M = 400.0, 100.0
MIN_WALL_CLOCK = 1.6e9   # before this the clock was never set; learning waits
REQUIRED_KEYS = {'lat', 'lon', 'heading', 'count', 'misses', 'streak', 'first', 'last', 'speeds'}
ENTRY_KEYS = REQUIRED_KEYS | {'reach', 'fork', 'clear', 'beside', 'uses'}

# --- ceiling --------------------------------------------------------------------------------------------------------------
APPROACH_DECEL = 0.8     # m/s2
ARRIVE_M = 10.0          # be at the target this far before the stored point: GPS repeatability
RESPONSE_S = 1.15        # the planner's cruise law follows a falling ceiling 1 s behind and the car answers 0.15 s after that,
                         # so the ceiling is read this far ahead of the car; without it the car arrives 2.5-3 mph fast
RANGE_M = 200.0          # farthest a ceiling starts: room for 38 mph down to a tall hump. Faster than that it starts late
CEILING_STEP = 1.0       # m/s the ceiling may sit below the car, so one that appears late asks for 1 m/s2 and not the brake floor
DECLINE_S = 60.0         # the gas pedal while a hump is holding the car back ends that approach
PAST_M = 12.0
FIX_MAX_AGE, FIX_MAX_ACCURACY, HEADING_MIN_SPEED = 2.5, 5.0, 2.0   # reported accuracy on the nine drives: median 1.0 m, 99.9 % under 3.9 m
CRUISE_MARGIN = 0.25
SAVE_INTERVAL = 5.0
PASSED_S = 20.0          # a hump just felt is not approached again for this long


class Crossing(NamedTuple):
  t: float            # monotonic time the front axle was on the hump
  speed: float        # m/s at that time
  pitch_pp: float     # deg, nose-up peak to nose-down peak
  severity: float     # estimated vertical hit of this crossing, m/s2
  confidence: float   # 0.5 (just inside every gate) to 1.0


class Fix(NamedTuple):
  lat: float
  lon: float
  bearing: float      # deg, direction of travel
  speed: float        # m/s
  accuracy: float     # horizontal, m
  t: float            # monotonic time of the fix


def finite(*values) -> bool:
  try:
    return all(type(v) in (int, float) and math.isfinite(v) for v in values)
  except (TypeError, OverflowError):
    return False


def number(value, low, high) -> bool:
  try:
    return type(value) in (int, float) and math.isfinite(value) and low <= value <= high
  except OverflowError:    # an integer too long for a float
    return False


def heading_gap(a: float, b: float) -> float:
  return abs((a - b + 180) % 360 - 180)


def offset_m(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple[float, float]:
  """East and north metres from point 1 to point 2. Flat earth, good to a centimetre at these ranges."""
  return (math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2)) * 6371000, math.radians(lat2 - lat1) * 6371000)


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  return math.hypot(*offset_m(lat1, lon1, lat2, lon2))


def tallness(pitch_pp: float) -> float:
  """0 for a standard hump, 1 for a tall one. No crossing has landed between the two pitch bands yet."""
  return min(1.0, max(0.0, (pitch_pp - STANDARD_PITCH) / (TALL_PITCH - STANDARD_PITCH)))


def hit_line(pitch_pp: float) -> tuple[float, float]:
  """Intercept and slope of vertical hit (m/s2) against speed (mph) for a hump with this pitch excursion."""
  tall = tallness(pitch_pp)
  return (STANDARD_HIT[0] + tall * (TALL_HIT[0] - STANDARD_HIT[0]), STANDARD_HIT[1] + tall * (TALL_HIT[1] - STANDARD_HIT[1]))


def estimated_hit(speed_mps: float, pitch_pp: float) -> float:
  intercept, slope = hit_line(pitch_pp)
  return intercept + slope * speed_mps / MPH


def comfort_speed(crossing: Crossing) -> float:
  """Speed at which this hump would have hit comfortably: the crossing moved along its measured hit-against-speed line."""
  tall = tallness(crossing.pitch_pp)
  comfort = STANDARD_COMFORT + tall * (TALL_COMFORT - STANDARD_COMFORT)
  speed = crossing.speed + (comfort - crossing.severity) / hit_line(crossing.pitch_pp)[1] * MPH
  return min(MAX_TARGET, max(MIN_TARGET, speed))


def approach_ceiling(distance_m_: float, target_mps: float) -> float:
  return math.sqrt(target_mps * target_mps + 2 * APPROACH_DECEL * max(0.0, distance_m_ - ARRIVE_M))


def valid_ceiling(value) -> bool:
  """What the planner accepts: a real number no lower than the slowest comfort speed this file can ask for."""
  return type(value) is float and math.isfinite(value) and value >= MIN_TARGET - 1e-6


class BumpDetector:
  """Causal hump detector for the 20 Hz pose stream. One Crossing per hump, a few metres after the rear axle is clear.

  Pitch is integrated against distance travelled, so the same hump looks the same at 7 and at 25 mph. A hump is the first
  disturbance on a quiet road, nose up then nose down, both lobes real, symmetric left to right, and sharp. Potholes and
  dips start nose down; a driveway apron or a kerb ramp has no nose-down lobe of its own, only the body ringing back;
  braking and launching are too slow; a single wheel rolls the car as much as it pitches it; rough road is not quiet beforehand.
  """

  def __init__(self):
    self.debug = None   # optional callable(dict) that receives every evaluated candidate, for offline analysis only
    self.resets = 0     # times the history was dropped
    self.judged: list[float] = []   # times of candidates weighed and turned down; the owner reads and clears it
    self.reset()

  def reset(self) -> None:
    self.resets += 1
    self._t: list[float] = []
    self._s: list[float] = []
    self._pitch: list[float] = []
    self._roll: list[float] = []
    self._speed: list[float] = []
    self._rate: list[float] = []
    self._steer: list[float] = []
    self._theta = self._phi = self._dist = 0.0
    self._last_t: float | None = None
    self._rising = True
    self._extreme, self._extreme_i = 0.0, 0
    self._pending: tuple[int, int] | None = None
    self._block_s = -math.inf

  def update(self, t: float, speed_mps: float, pitch_rate: float, roll_rate: float, vertical_accel: float,
             steering_deg: float) -> Crossing | None:
    """Rates in rad/s (nose up and right side down positive), acceleration in m/s2 (unused by the gates, kept for callers)."""
    try:
      if not finite(t, speed_mps, pitch_rate, roll_rate, vertical_accel, steering_deg):
        self.reset()
        return None
      return self._step(float(t), max(0.0, float(speed_mps)), float(pitch_rate) * DEG, float(roll_rate) * DEG, float(steering_deg))
    except (ArithmeticError, IndexError, TypeError, ValueError):
      self.reset()
      return None

  def _step(self, t: float, speed: float, pitch_rate: float, roll_rate: float, steer: float) -> Crossing | None:
    if self._last_t is None or not 0 < t - self._last_t <= MAX_STEP:
      self.reset()
      dt = 0.0
    else:
      dt = t - self._last_t
    self._last_t = t
    leak = 1.0 - dt / LEAK_S
    self._theta = self._theta * leak + pitch_rate * dt
    self._phi = self._phi * leak + roll_rate * dt
    self._dist += speed * dt
    if len(self._t) >= 800:   # 40 s of history is far more than any gate looks at; trim in blocks
      drop = len(self._t) - 400
      for values in (self._t, self._s, self._pitch, self._roll, self._speed, self._rate, self._steer):
        del values[:drop]
      self._extreme_i = max(0, self._extreme_i - drop)
      if self._pending is not None:
        self._pending = (self._pending[0] - drop, self._pending[1] - drop) if self._pending[1] >= drop else None
    self._t.append(t)
    self._s.append(self._dist)
    self._pitch.append(self._theta)
    self._roll.append(self._phi)
    self._speed.append(speed)
    self._rate.append(pitch_rate)
    self._steer.append(abs(steer))
    i, theta = len(self._t) - 1, self._theta
    if self._rising:
      if theta >= self._extreme or i == 0:
        self._extreme, self._extreme_i = theta, i
      elif self._extreme - theta >= REVERSAL:
        self._rising, self._extreme, self._extreme_i = False, theta, i
    elif theta <= self._extreme:
      self._extreme, self._extreme_i = theta, i
    elif theta - self._extreme >= REVERSAL:
      self._trough(self._extreme_i)
      self._rising, self._extreme, self._extreme_i = True, theta, i
    if self._pending is not None:
      trough = self._pending[0]
      if self._dist >= self._s[trough] + SETTLE_M or t >= self._t[trough] + SETTLE_S:
        pending, self._pending = self._pending, None
        return self._evaluate(*pending)
    return None

  def _trough(self, trough: int) -> None:
    s, pitch = self._s, self._pitch
    first, last = bisect_left(s, s[trough] - GAP_MAX), bisect_left(s, s[trough] - GAP_MIN)
    if last <= first:
      return
    window = pitch[first:last]
    peak = first + window.index(max(window))
    if s[peak] < self._block_s or pitch[peak] - pitch[trough] < LOBE_MIN:
      return
    # A shallower trough while one is waiting is the same event still ringing.
    if self._pending is None or pitch[trough] < pitch[self._pending[0]]:
      self._pending = (trough, peak)

  def _evaluate(self, trough: int, peak: int) -> Crossing | None:
    t, s, pitch = self._t, self._s, self._pitch
    end = len(t)
    features: dict = {'t_peak': t[peak], 't_trough': t[trough], 't_report': t[-1], 'gap': s[trough] - s[peak]}
    reason = None
    if min(pitch[trough:end]) < pitch[trough] - 1e-9:
      reason = 'sinking'   # still going down, or a deeper trough already passed: not the nose-down peak of this pair
    onset = bisect_left(s, s[peak] - ONSET)
    quiet_m = max(QUIET_M, self._speed[peak] * QUIET_S)
    quiet = max(bisect_left(s, s[peak] - ONSET - quiet_m), bisect_left(s, self._block_s))
    if reason is None and (s[peak] - s[0] < ONSET + QUIET_MIN_M or s[onset] - s[quiet] < BASE_M or onset >= peak):
      reason = 'history'
    if reason is not None:
      return self._reject(features, reason)
    base_from = max(quiet, bisect_left(s, s[peak] - ONSET - BASE_M))
    level = sum(pitch[base_from:onset + 1]) / (onset + 1 - base_from)
    background = pitch[quiet:onset + 1]
    up, down = pitch[peak] - level, level - pitch[trough]
    pitch_pp = up + down
    roll = self._roll[onset:end]
    rates = self._rate[onset:trough + 1]
    # Front axle on the middle of the hump: halfway between the two peaks less half a wheelbase, for tables and short humps alike.
    middle = min(end - 1, bisect_left(s, 0.5 * (s[peak] + s[trough]) - WHEELBASE / 2))
    speed = self._speed[middle]
    features.update(t=t[middle] - POSE_LATENCY, speed=speed, pitch_pp=pitch_pp, up=up, down=down,
                    recover=(max(pitch[trough:end]) - pitch[trough]) / max(pitch_pp, 1e-6),
                    quiet=(max(background) - min(background)) / max(pitch_pp, 1e-6), roll=(max(roll) - min(roll)) / max(pitch_pp, 1e-6),
                    rate_up=max(rates), rate_down=-min(rates), steer=max(self._steer[peak:trough + 1]),
                    steer_wide=max(self._steer[onset:end]), slowest=min(self._speed[onset:end]))
    if not MIN_SPEED <= speed <= MAX_SPEED or features['slowest'] < MIN_EVENT_SPEED:
      reason = 'speed'
    elif not GAP_MIN <= features['gap'] <= GAP_MAX:
      reason = 'gap'
    elif pitch_pp < PITCH_MIN:
      reason = 'small'
    elif min(up, down) < LOBE_MIN or down < BALANCE_MIN * up or features['recover'] < RECOVER_MIN:
      reason = 'one_lobe'
    elif features['quiet'] > QUIET_RATIO:
      reason = 'rough'
    elif features['roll'] > ROLL_RATIO:
      reason = 'roll'
    elif min(features['rate_up'], features['rate_down']) < RATE_MIN:
      reason = 'slow'
    elif features['steer'] > STEER_MAX:
      reason = 'steering'
    if reason is not None:
      return self._reject(features, reason)
    margin = min((pitch_pp - PITCH_MIN) / 1.0, (min(up, down) - LOBE_MIN) / 0.6, (down / up - BALANCE_MIN) / 0.3,
                 (features['recover'] - RECOVER_MIN) / 0.2, (QUIET_RATIO - features['quiet']) / 0.15,
                 (ROLL_RATIO - features['roll']) / 0.15, (min(features['rate_up'], features['rate_down']) - RATE_MIN) / 3.0)
    crossing = Crossing(features['t'], speed, pitch_pp, estimated_hit(speed, pitch_pp), 0.5 + 0.5 * min(1.0, max(0.0, margin)))
    self._block_s = s[trough] + BLOCK_M
    if self.debug is not None:
      self.debug({**features, 'reason': 'hump', 'crossing': crossing})
    return crossing

  def _reject(self, features: dict, reason: str) -> None:
    self.judged.append(features.get('t', features['t_trough']))
    if len(self.judged) > 32:
      del self.judged[:16]
    if self.debug is not None:
      self.debug({**features, 'reason': reason})
    return None


def fork_clear_needed(entry) -> int:
  # A fork far enough out that the hump's street is still slowed in full after it (FORK_KEEP_M) costs that street nothing,
  # so one that keeps being used is kept longer. A nearer one leaves that street taken faster (from 25 mph: 14 mph on the
  # hump for a fork 40 m out, 17 for 30, 20 for 20; unslowed under REACH_MIN), so it is forgotten after FORK_CLEAR as before.
  fork = entry.get('fork')
  if fork is not None and fork < FORK_KEEP_M:
    return FORK_CLEAR
  return FORK_CLEAR * max(1, min(FORK_USES_MAX, entry.get('uses', 1)))


def normalize_entry(entry) -> dict:
  if type(entry) is not dict or not REQUIRED_KEYS <= set(entry) <= ENTRY_KEYS:
    raise ValueError('Invalid bump')
  speeds, runs, fork, clear = entry['speeds'], entry.get('reach', [RANGE_M]), entry.get('fork'), entry.get('clear', 0)
  beside = entry.get('beside', [None, None])
  uses = entry.get('uses', 0 if fork is None else 1)
  if not (number(entry['lat'], -90, 90) and number(entry['lon'], -180, 180) and number(entry['heading'], 0, 360) and
          type(entry['count']) is int and 1 <= entry['count'] <= 1_000_000 and
          type(entry['misses']) is int and 0 <= entry['misses'] <= entry['count'] and
          type(entry['streak']) is int and 0 <= entry['streak'] <= entry['misses'] and
          number(entry['first'], 0, 1e11) and number(entry['last'], entry['first'], 1e11) and
          type(speeds) is list and 1 <= len(speeds) <= SAMPLES and all(number(v, MIN_TARGET - 1e-6, MAX_TARGET + 1e-6) for v in speeds) and
          type(runs) is list and 1 <= len(runs) <= REACH_SAMPLES and all(number(v, 0, RANGE_M) for v in runs) and
          (fork is None or number(fork, 0, RANGE_M)) and type(clear) is int and 0 <= clear <= FORK_CLEAR * FORK_USES_MAX and
          type(uses) is int and 0 <= uses <= FORK_USES_MAX and
          type(beside) is list and len(beside) == 2 and all(v is None or number(v, CORRIDOR_M, EXIT_M) for v in beside)):
    raise ValueError('Invalid bump')
  return {**entry, 'speeds': list(speeds), 'reach': list(runs), 'fork': fork, 'clear': clear, 'beside': list(beside), 'uses': uses}


def _integer(text: str):
  return int(text) if len(text) <= 32 else math.inf   # digits without end are one invalid entry, not an unreadable file


def read_entries(path) -> list[dict]:
  """Every valid entry of the file. A missing, corrupt, oversized or odd file is an empty memory, never an error."""
  try:
    fd = os.open(path, os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_NONBLOCK', 0))
    try:
      if not stat.S_ISREG(os.fstat(fd).st_mode):
        return []
      raw = os.read(fd, MAX_BYTES + 1)
    finally:
      os.close(fd)
    if len(raw) > MAX_BYTES:
      return []
    data = json.loads(raw, parse_int=_integer)
    items = data.get('bumps') if type(data) is dict else None
  except (OSError, ValueError, RecursionError):
    return []
  entries = []
  for item in items if type(items) is list else []:
    try:
      entries.append(normalize_entry(item))
    except (TypeError, ValueError, ArithmeticError):
      continue
  return entries[:MAX_ENTRIES]


class Visit:
  """One drive past a stored point."""
  __slots__ = ('before', 'done', 'passed', 'felt', 'since', 'blind')

  def __init__(self):
    self.before = self.done = self.passed = self.felt = self.blind = False
    self.since: float | None = None


def target_speed(entry: dict) -> float:
  speeds = sorted(entry['speeds'])
  middle = len(speeds) // 2
  return speeds[middle] if len(speeds) % 2 else 0.5 * (speeds[middle - 1] + speeds[middle])


def is_active(entry: dict) -> bool:
  return entry['count'] >= ACTIVE_COUNT


def straight_run(entry: dict) -> float:
  """Metres before the hump over which the car is known to run straight at it: the lower middle of the last crossings' runs."""
  runs = sorted(entry['reach'])
  return runs[(len(runs) - 1) // 2]


def reach(entry: dict) -> float:
  """Metres before the hump from which a ceiling may start: the straight run, and no farther than the place where the car
  has been seen to leave that line before the hump."""
  far = straight_run(entry)
  return far if entry['fork'] is None else min(far, entry['fork'])


def lateral_limits(entry: dict) -> tuple[float, float]:
  """How far to each side of the hump's line the car still counts as on it: CORRIDOR_M, or half way to a road the car has
  gone by on without meeting the hump (never under CORRIDOR_M / 2)."""
  left, right = entry['beside']
  return (-CORRIDOR_M if left is None else -left / 2, CORRIDOR_M if right is None else right / 2)


def other_road_known(entry: dict) -> bool:
  return entry['fork'] is not None or entry['beside'][0] is not None or entry['beside'][1] is not None


class Approach:
  """One run at a stored hump, from the first fix inside its corridor."""
  __slots__ = ('entry', 'first', 'inside', 'inside_m', 'along', 'within', 'fix_t', 'out', 'out_since', 'out_turned', 'away', 'near', 'side', 'side_sum')

  def __init__(self, entry: dict, along: float):
    self.entry = entry
    self.first = self.inside = self.along = along   # metres to go: at the start, when last inside the corridor, at the last fix
    self.inside_m = 0.0                             # metres covered inside the corridor
    self.within = True
    self.fix_t: float | None = None
    self.out_turned = 0
    self.out, self.out_since = 0, 0.0               # fixes in a row off the line (beyond EXIT_M or heading elsewhere), since when
    self.away = 0                                   # fixes in a row outside the corridor
    self.near = 0                                   # fixes from the stored point on,
    self.side, self.side_sum = [0, 0], [0.0, 0.0]   # and those of them beyond CORRIDOR_M to the left / right, with their offsets

  def established(self) -> bool:
    span = self.first - self.inside
    need = 8.0 if self.out >= OUT_FIXES and self.out_turned == self.out else ESTABLISHED_M
    return span >= need and self.inside_m >= ESTABLISHED_SHARE * span


class BumpStore:
  """Humps by place and direction of travel. The caller supplies every clock; nothing here reads one."""

  def __init__(self, path=DEFAULT_PATH):
    self.path = Path(path)
    self.entries: list[dict] = read_entries(self.path)
    self.visits: dict[int, Visit] = {}   # by id(entry)
    self._near: list[dict] = []
    self._near_at: tuple[float, float] | None = None

  def save(self) -> bool:
    """Atomic. False when the device refuses; the memory keeps working from RAM."""
    try:
      entries = sorted(self.entries, key=lambda e: (is_active(e), e['last']), reverse=True)[:MAX_ENTRIES]
      raw = json.dumps({'version': 1, 'bumps': entries}, separators=(',', ':'))
      while len(raw) > MAX_BYTES and entries:
        entries = entries[:len(entries) * 3 // 4]
        raw = json.dumps({'version': 1, 'bumps': entries}, separators=(',', ':'))
      self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
      if self.path.parent.stat().st_mode & 0o077:
        os.chmod(self.path.parent, 0o700)       # the folder holds nothing else; also private when it was already there
      temporary = self.path.with_suffix('.tmp')
      flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | getattr(os, 'O_NOFOLLOW', 0)
      try:
        fd = os.open(temporary, flags, 0o600)   # places: owner only
      except OSError:
        if not os.path.islink(temporary):
          raise
        os.unlink(temporary)                    # a link left at the temporary name is removed (the link, not its target)
        fd = os.open(temporary, flags, 0o600)
      with os.fdopen(fd, 'w') as out:
        if hasattr(os, 'fchmod'):
          os.fchmod(fd, 0o600)   # also when a file by that name was already there
        out.write(raw)
      os.replace(temporary, self.path)
      return True
    except (OSError, TypeError, ValueError):
      return False

  def _replace(self, entries: list[dict]) -> None:
    self.entries = entries
    alive = {id(e) for e in entries}
    self.visits = {key: visit for key, visit in self.visits.items() if key in alive}
    self._near_at = None

  def nearby(self, lat: float, lon: float) -> list[dict]:
    """Entries within NEAR_M, recomputed every NEAR_REFRESH_M of travel so the 20 Hz path never walks the whole store."""
    if self._near_at is None or distance_m(lat, lon, *self._near_at) > NEAR_REFRESH_M:
      span = (NEAR_M + NEAR_REFRESH_M) / 111000
      near = [e for e in self.entries if abs(e['lat'] - lat) <= span]
      self._near = [e for e in near if distance_m(lat, lon, e['lat'], e['lon']) <= NEAR_M + NEAR_REFRESH_M]
      self._near_at = (lat, lon)
    return self._near

  def match(self, lat: float, lon: float, heading: float) -> dict | None:
    best, best_d = None, MERGE_M
    for entry in self.nearby(lat, lon):
      d = distance_m(lat, lon, entry['lat'], entry['lon'])
      if d <= best_d and heading_gap(heading, entry['heading']) <= MERGE_HEADING:
        best, best_d = entry, d
    return best

  def observe(self, fix, crossing: Crossing, now: float, run: float = RANGE_M) -> dict | None:
    """A felt hump at fix (lat, lon, direction of travel), reached by a straight run of run metres.
    Returns its entry, or None when the input is unusable."""
    try:
      lat, lon, heading = float(fix[0]), float(fix[1]), float(fix[2]) % 360
      if not (number(lat, -90, 90) and number(lon, -180, 180) and finite(heading, crossing.speed, crossing.pitch_pp, crossing.severity) and
              number(now, MIN_WALL_CLOCK, 1e11)):
        return None
      speed = min(MAX_TARGET, max(MIN_TARGET, round(comfort_speed(crossing), 2)))   # rounding must not leave the valid range
      run = round(min(RANGE_M, max(0.0, float(run))), 1)
      if not finite(run):
        return None
    except (AttributeError, IndexError, TypeError, ValueError, ArithmeticError):
      return None
    entry = self.match(lat, lon, heading)
    if entry is None:
      if len(self.entries) >= MAX_ENTRIES:
        # Make room: the stalest hump that never repeated, else the stalest of all.
        victim = min(self.entries, key=lambda e: (is_active(e), e['last']))
        self._replace([e for e in self.entries if e is not victim])
      entry = {'lat': round(lat, 7), 'lon': round(lon, 7), 'heading': round(heading, 1) % 360, 'count': 1, 'misses': 0, 'streak': 0,
               'first': int(now), 'last': int(now), 'speeds': [speed], 'reach': [run], 'fork': None, 'clear': 0, 'beside': [None, None], 'uses': 0}
      self.entries.append(entry)
      self._near_at = None
    elif abs(now - entry['last']) >= REPEAT_S:
      # Felt out where a road without the hump was thought to be (nearer to it than GPS error on the hump's own line
      # explains): that side is the hump's after all.
      course = math.radians(entry['heading'])
      east, north = offset_m(lat, lon, entry['lat'], entry['lon'])
      across = east * math.cos(course) - north * math.sin(course)
      side = int(across > 0)
      if entry['beside'][side] is not None and abs(across) >= BESIDE_FELT * entry['beside'][side]:
        entry['beside'][side] = None
      weight = min(entry['count'], 9)   # the stored point keeps following the last ten crossings
      entry['lat'] = round((entry['lat'] * weight + lat) / (weight + 1), 7)
      entry['lon'] = round((entry['lon'] * weight + lon) / (weight + 1), 7)
      entry['heading'] = round((entry['heading'] + ((heading - entry['heading'] + 180) % 360 - 180) / (weight + 1)) % 360, 1) % 360
      entry['count'] += 1
      entry['streak'] = 0
      entry['last'] = max(entry['last'], int(now))
      entry['speeds'] = (entry['speeds'] + [speed])[-SAMPLES:]
      entry['reach'] = (entry['reach'] + [run])[-REACH_SAMPLES:]
      needed = fork_clear_needed(entry)
      entry['clear'] = min(needed, entry['clear'] + 1)
      if entry['clear'] >= needed:
        entry['fork'] = None
    self.visits.setdefault(id(entry), Visit()).felt = True
    return entry

  def felt_unplaced(self) -> None:
    """A hump was felt that could not be placed or dated (GPS gap, clock not set), or the detector could not have felt one
    just now (pose missing or its history broken): no pass in progress may count as a miss."""
    for visit in self.visits.values():
      visit.felt = visit.blind = True

  def judged(self, lat: float, lon: float) -> None:
    """The detector weighed something here and turned it down (braking over the hump, a shape it does not know, rough road).
    Whatever it was, a pass over a stored point this close is not a clean pass without a hump."""
    for entry in self.nearby(lat, lon):
      visit = self.visits.get(id(entry))
      if visit is not None and distance_m(lat, lon, entry['lat'], entry['lon']) <= JUDGED_M:
        visit.felt = True

  def abandon(self, entry: dict, along: float) -> None:
    """The car was running at this hump and left its line with along metres to go: until FORK_CLEAR crossings in a row
    say otherwise, nothing is asked before that point."""
    fork = round(min(RANGE_M, max(0.0, along - ABANDON_MARGIN)), 1)
    moved = entry['fork'] is not None and fork < entry['fork'] - FORK_MOVED_M
    entry['fork'] = fork if entry['fork'] is None else min(entry['fork'], fork)
    entry['clear'] = 0
    entry['uses'] = 1 if moved else min(FORK_USES_MAX, entry['uses'] + 1)

  def went_beside(self, entry: dict, across: float) -> None:
    """The car went by this many metres to the side of the hump (signed as in _relative) and met nothing: there is a road there
    without the hump, and the hump's own lane ends half way to it."""
    side = int(across > 0)
    offset = round(min(EXIT_M, max(CORRIDOR_M, abs(across))), 1)
    known = entry['beside'][side]
    entry['beside'][side] = offset if known is None else min(known, offset)

  def visit(self, lat: float, lon: float, heading: float, speed: float, t: float) -> bool:
    """Call on every usable fix. A pass is the car going from before a stored point to after it, heading the stored way,
    within CORRIDOR_M to the side and at a speed the detector works at (VISIT_MIN_SPEED to MAX_SPEED). A pass with no hump
    felt is a miss. True when the store changed."""
    if not finite(lat, lon, heading, speed, t):
      return False
    missed = []
    for entry in self.nearby(lat, lon):
      east, north = offset_m(entry['lat'], entry['lon'], lat, lon)
      away = math.hypot(east, north)
      visit = self.visits.get(id(entry))
      if visit is None:
        if away > VISIT_TRACK_M:
          continue
        visit = self.visits[id(entry)] = Visit()
      if visit.since is None:
        visit.since = t
      if away <= VISIT_TRACK_M and not visit.done and heading_gap(heading, entry['heading']) <= MERGE_HEADING:
        course = math.radians(entry['heading'])
        if east * math.sin(course) + north * math.cos(course) < 0:
          visit.before = True
        elif visit.before:
          visit.done, visit.since = True, t
          low, high = lateral_limits(entry)
          visit.passed = VISIT_MIN_SPEED <= speed <= MAX_SPEED and low <= -(east * math.cos(course) - north * math.sin(course)) <= high
      # A hump is reported at most 2.5 s after the pass, so the verdict waits for distance or time.
      if away > VISIT_LEAVE_M or (t - visit.since > VISIT_LEAVE_S and (visit.done or away > VISIT_TRACK_M)):
        del self.visits[id(entry)]
        if visit.passed and not visit.felt:
          missed.append(entry)
    for entry in missed:
      entry['misses'] += 1
      entry['streak'] += 1
    if missed:
      kept = [e for e in self.entries if e['misses'] <= e['count'] and e['streak'] < MISS_STREAK]
      if len(kept) != len(self.entries):
        self._replace(kept)
    return bool(missed)


class BumpMemory:
  """What plannerd owns. One update per model cycle; learning runs whether or not openpilot is driving."""

  def __init__(self, path=DEFAULT_PATH):
    self.store = BumpStore(path)
    self.detector = BumpDetector()
    self.crossing: Crossing | None = None    # set for the one cycle a hump is reported
    self.learned: dict | None = None         # the entry that crossing went into
    self.target: dict | None = None          # the entry behind the last raw ceiling
    self.distance: float | None = None       # metres to it along the road
    self.raw_ceiling: float | None = None    # the ceiling before the engagement, pedal and cruise gates
    self._fixes: list[tuple] = []
    self._heading: float | None = None
    self._heading_t = -math.inf
    self._last_fix_t: float | None = None
    self._last_pose_t: float | None = None
    self._dirty = False
    self._last_save = -math.inf
    self._passed: dict[int, float] = {}
    self._declined: dict[int, float] = {}                # approaches the driver ended with the gas pedal
    self._approach: dict[int, Approach] = {}             # humps the car is running at
    # Approaches that ended without the hump: [approach, when, offset if it went by beside the hump, seen elsewhere since].
    self._pending: dict[int, list] = {}
    self._written: dict[int, tuple] = {}                 # what the last such entries were before: (when, entry, fork, clear, beside)
    self._held: dict | None = None                       # the hump whose ceiling was holding the car back last cycle
    self._resets = self.detector.resets
    self._pose_seen = -math.inf

  def update(self, *, now, mono, fix, v_ego, steering_deg, pitch_rate, roll_rate, vertical_accel, long_active, gas_pressed,
             brake_pressed, standstill, cruise_mps, pose_t=None) -> float | None:
    """The speed ceiling in m/s for this cycle, or None. Never raises.

    fix is (lat, lon, bearing deg, speed m/s, horizontal accuracy m, monotonic time of the fix) or None; pose_t is the
    monotonic time of the pose sample when the caller knows it, so a pose seen twice is integrated once.
    """
    try:
      self.crossing = self.learned = self.target = self.distance = self.raw_ceiling = None
      if not finite(mono):
        self._held = None
        return None
      self._learn(now, mono, fix, v_ego, steering_deg, pitch_rate, roll_rate, vertical_accel, mono if pose_t is None else pose_t)
      if self._dirty and mono - self._last_save >= SAVE_INTERVAL:
        self._last_save = mono
        self._dirty = not self.store.save()    # a refused write is tried again after the interval
      held, self._held = self._held, None
      if held is not None and gas_pressed is True:
        # The driver went for the gas while a hump was holding the car back: it, and any other the car is already
        # running at, is left alone for the rest of this pass.
        self._declined = {key: at for key, at in self._declined.items() if mono - at < DECLINE_S}
        for key in (id(held), *self._approach):
          self._declined[key] = mono
      ceiling = self._ceiling(mono, v_ego, cruise_mps)
      if (ceiling is None or long_active is not True or gas_pressed is not False or brake_pressed is not False or
          standstill is not False or not finite(cruise_mps) or ceiling + CRUISE_MARGIN > cruise_mps + 1e-9):
        return None
      if ceiling < v_ego + CEILING_STEP:
        self._held = self.target
      return ceiling
    except Exception:
      return None

  def flush(self) -> None:
    """Write what the save interval is still holding back; for shutdown."""
    try:
      if self._dirty:
        self._dirty = not self.store.save()
    except Exception:
      pass

  def _learn(self, now, mono, fix, v_ego, steering_deg, pitch_rate, roll_rate, vertical_accel, pose_t) -> None:
    usable = self._take_fix(fix, mono)
    if usable and self._heading is not None and finite(v_ego):
      self._dirty |= self.store.visit(usable[0], usable[1], self._heading, v_ego, usable[5])
    crossing = None
    if finite(pose_t) and pose_t != self._last_pose_t:
      self._last_pose_t = pose_t
      crossing = self.detector.update(pose_t, v_ego, pitch_rate, roll_rate, vertical_accel, steering_deg)
      if self.detector.resets == self._resets:
        self._pose_seen = mono
    # A pass counts against a hump only when the detector could have felt it and saw nothing at all there: pose arriving,
    # history unbroken, and no candidate weighed and turned down near the stored point. (The speed over the stored point
    # is checked where the pass is recognised.)
    if self.detector.resets != self._resets or mono - self._pose_seen > MAX_STEP:
      self.store.felt_unplaced()
    self._resets = self.detector.resets
    if self.detector.judged:
      for at in self.detector.judged:
        where = self._place(at) if finite(at) else None
        if where is None:
          self.store.felt_unplaced()
        else:
          self.store.judged(where[0], where[1])
      self.detector.judged.clear()
    if crossing is None:
      return
    self.crossing = crossing
    place = self._place(crossing.t)
    if place is not None:
      known = self.store.match(*place)
      before = self._written.pop(id(known), None)
      if before is not None and before[1] is known and 0 <= mono - before[0] < UNDO_S:
        known['fork'], known['clear'], known['beside'], known['uses'] = before[2], before[3], list(before[4]), before[5]
      # A known hump's line is the average of its crossings, not this one fix's bearing.
      run, complete = self._run(crossing.t, place if known is None else (place[0], place[1], known['heading']))
      if not complete:
        # The fix history ends before the run does (start of a drive, a GPS gap): that says nothing against a longer run.
        run = RANGE_M if known is None else max(run, straight_run(known))
      self.learned = self.store.observe(place, crossing, now, run)
    if self.learned is None:
      self.store.felt_unplaced()
      self._pending.clear()
      return
    self._passed = {key: at for key, at in self._passed.items() if mono - at < PASSED_S}
    self._passed[id(self.learned)] = mono
    self._approach.pop(id(self.learned), None)
    self._pending.pop(id(self.learned), None)
    self._dirty = True

  def _run(self, t: float, place) -> tuple[float, bool]:
    """How far back from a crossing the car had been running straight at it, and whether the fix history showed where that
    run began (False when the history simply ends first). OUT_FIXES fixes in a row off the line over OUT_S end it; less is noise."""
    lat, lon, heading = place
    course = math.radians(heading)
    sin, cos = math.sin(course), math.cos(course)
    run, later, out, out_from = 0.0, t, 0, t
    for at, fix_lat, fix_lon, fix_heading, _ in reversed(self._fixes):
      if at > t:
        continue
      if later - at > FIX_MAX_AGE:
        return run, False
      later = at
      east, north = offset_m(fix_lat, fix_lon, lat, lon)
      along, across = east * sin + north * cos, east * cos - north * sin
      if abs(across) > EXIT_M or along < run - EXIT_M or (fix_heading is not None and heading_gap(fix_heading, heading) > MERGE_HEADING):
        if out == 0:
          out_from = at
        out += 1
        if out >= OUT_FIXES and out_from - at >= OUT_S:
          return run, True
        continue
      out = 0
      run = max(run, along)
      if run >= RANGE_M:
        return RANGE_M, True
    return run, False

  def _take_fix(self, fix, mono):
    """Keeps a short history of good fixes for placing a crossing after the fact. Returns the fix when it is new and usable."""
    if fix is None:
      return None
    try:
      lat, lon, bearing, speed, accuracy, t = (float(v) for v in fix)
    except (TypeError, ValueError, OverflowError):
      return None
    if (not finite(lat, lon, speed, accuracy, t) or speed < 0 or not (-90 <= lat <= 90 and -180 <= lon <= 180) or
        not 0 < accuracy <= FIX_MAX_ACCURACY or t == self._last_fix_t or not 0 <= mono - t <= FIX_MAX_AGE):
      return None
    if self._last_fix_t is not None and not 0 < t - self._last_fix_t <= FIX_MAX_AGE:
      self._fixes.clear()
      self._heading = None
    self._last_fix_t = t
    if speed >= HEADING_MIN_SPEED and finite(bearing):
      self._heading = bearing % 360
      self._heading_t = t
    elif not 0 <= t - self._heading_t <= FIX_MAX_AGE:
      # A fresh position alone cannot keep a course from a previous road alive.
      self._heading = None
    self._fixes.append((t, lat, lon, self._heading, speed))
    if len(self._fixes) > FIX_HISTORY:
      del self._fixes[:FIX_HISTORY // 4]
    return lat, lon, bearing, speed, accuracy, t

  def _place(self, t: float):
    """Where the car was at monotonic time t: (lat, lon, heading), from the fix history."""
    fixes = self._fixes
    i = bisect_left(fixes, (t,))
    before, after = fixes[i - 1] if i > 0 else None, fixes[i] if i < len(fixes) else None
    if before is not None and after is not None and after[0] - before[0] <= 1.0:
      k = (t - before[0]) / (after[0] - before[0])
      heading = after[3] if after[3] is not None else before[3]
      return (before[1] + k * (after[1] - before[1]), before[2] + k * (after[2] - before[2]), heading) if heading is not None else None
    near = min((f for f in (before, after) if f is not None), key=lambda f: abs(f[0] - t), default=None)
    if near is None or abs(near[0] - t) > 1.0 or near[3] is None:
      return None
    # Carry the nearest fix along its own course.
    step, course = near[4] * (t - near[0]), math.radians(near[3])
    return (near[1] + math.degrees(step * math.cos(course) / 6371000),
            near[2] + math.degrees(step * math.sin(course) / (6371000 * math.cos(math.radians(near[1])))), near[3])

  @staticmethod
  def _relative(entry: dict, lat: float, lon: float, travelled: float) -> tuple[float, float]:
    """Where a point is against the hump's own line of travel: metres still to go, and metres to the side (the sign tells
    the two sides apart; lateral_limits, went_beside and the pass check all use this one)."""
    course = math.radians(entry['heading'])
    east, north = offset_m(lat, lon, entry['lat'], entry['lon'])
    return east * math.sin(course) + north * math.cos(course) - travelled, east * math.cos(course) - north * math.sin(course)

  def _ceiling(self, mono: float, v_ego, cruise_mps) -> float | None:
    if not self._fixes or not finite(v_ego) or v_ego < 0:
      self._approach.clear()
      return None
    t, lat, lon, _, _ = self._fixes[-1]
    age = mono - t
    if not 0 <= age <= FIX_MAX_AGE:
      self._approach.clear()
      return None
    # A course from before a stop or a crawl neither slows the car nor starts an approach. Position alone still follows the
    # approaches under way (a turn-off taken at a crawl or after a stop is seen) and settles the leavings.
    course = self._heading if self._heading is not None and 0 <= mono - self._heading_t <= FIX_MAX_AGE else None
    travelled = v_ego * age
    if self._pending:
      self._settle(mono, lat, lon, travelled)
    # Never more than CEILING_STEP under the car, so a ceiling that shows up late (a bend, a turn onto the street, GPS back,
    # engaging close by) eases in instead of braking for the envelope; and with the car above the set speed, the set speed.
    floor = v_ego - CEILING_STEP
    if finite(cruise_mps):
      floor = min(floor, cruise_mps - CRUISE_MARGIN)
    best = None
    seen = set()
    for entry in self.store.nearby(lat, lon):
      if not is_active(entry):
        continue
      key = id(entry)
      seen.add(key)
      if mono - self._passed.get(key, -math.inf) < PASSED_S:
        self._approach.pop(key, None)
        continue
      along, across = self._relative(entry, lat, lon, travelled)
      turned = course is not None and heading_gap(entry['heading'], course) > MERGE_HEADING
      low, high = lateral_limits(entry)
      within = not turned and low <= across <= high
      state = self._approach.get(key)
      if state is None:
        # An approach starts inside the corridor, heading the hump's way, no farther out than the car is known to run
        # straight at it. It is followed from there even where a remembered fork keeps the ceiling back, so that turning
        # off at the fork again is seen.
        if course is None or not within or not 0 < along <= straight_run(entry):
          continue
        state = self._approach[key] = Approach(entry, along)
        self._pending.pop(key, None)     # back on the line: whatever looked like leaving it was not
      fresh = t != state.fix_t
      if fresh:
        if within and state.within:
          state.inside_m += max(0.0, state.along - along)
        state.fix_t, state.along, state.within = t, along, within
        state.away = 0 if within else state.away + 1
        if along <= 0 and abs(across) > CORRIDOR_M:
          state.side[across > 0] += 1
          state.side_sum[across > 0] += across
        state.near += along <= 0
      gone = False
      if along > 0 and within:
        state.inside = along
      if not turned and abs(across) <= EXIT_M:
        state.out = state.out_turned = 0
      elif fresh:
        if state.out == 0:
          state.out_since = t
        state.out += 1
        state.out_turned += turned
        gone = state.out >= OUT_FIXES and t - state.out_since >= OUT_S
      if gone or along < -PAST_M:
        del self._approach[key]
        side = int(state.side[1] > state.side[0])
        visit = self.store.visits.get(key)
        if (state.near >= BESIDE_FIXES and state.side[side] >= BESIDE_SHARE * state.near and visit is not None and not visit.blind and
            not visit.passed):
          self._pending[key] = [state, mono, state.side_sum[side] / state.side[side], True]
        elif gone and state.side[0] + state.side[1] >= BESIDE_SHARE * state.near:
          self._pending[key] = [state, mono, None, False]
        continue
      # Where no other road is known the ceiling rides out GPS wander for as long as the approach lasts; where one is,
      # only inside the hump's own lane, give or take a stray fix. Past the stored point, only there in either case.
      if course is None or not (within or state.away < AWAY_FIXES or (along > 0 and not other_road_known(entry))):
        continue
      limit = reach(entry)
      if along > limit or limit < REACH_MIN or mono - self._declined.get(key, -math.inf) < DECLINE_S:
        continue
      target = target_speed(entry)
      ceiling = max(target, approach_ceiling(along - v_ego * RESPONSE_S, target), floor)   # read ahead by the response time
      if best is None or ceiling < best:
        best, self.target, self.distance = ceiling, entry, along
    if not seen.issuperset(self._approach):
      self._approach = {key: value for key, value in self._approach.items() if key in seen}
    self.raw_ceiling = best
    return best

  def _settle(self, mono: float, lat: float, lon: float, travelled: float) -> None:
    """Approaches that ended without the hump. One is written into the memory PENDING_S later, if no hump was felt and
    the car did not come back to the line meanwhile (either drops it from here). A leaving also waits until the car was
    seen to be elsewhere; a pass beside the hump was, by how it ended."""
    for key, record in list(self._pending.items()):
      state, since, beside, elsewhere = record
      waited = mono - since
      if not elsewhere:
        along, across = self._relative(state.entry, lat, lon, travelled)
        elsewhere = record[3] = abs(across) > LEFT_M or along > state.inside + BACK_M or (along < -PAST_M and abs(across) > CORRIDOR_M)
      if not 0 <= waited < PENDING_EXPIRE_S:
        del self._pending[key]
      elif elsewhere and waited >= PENDING_S:
        del self._pending[key]
        if any(entry is state.entry for entry in self.store.entries) and (beside is not None or state.established()):
          self._written = {k: v for k, v in self._written.items() if 0 <= mono - v[0] < UNDO_S}
          self._written[key] = (mono, state.entry, state.entry['fork'], state.entry['clear'], tuple(state.entry['beside']),
                               state.entry['uses'])
          self._dirty = True
          if beside is not None:
            self.store.went_beside(state.entry, beside)
          if state.established():
            self.store.abandon(state.entry, state.inside)
