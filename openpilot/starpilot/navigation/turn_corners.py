"""Sonata Hybrid: start a signalled left turn where it begins, learned from the car's own turns.

With Automatic Turn Initiation, the turn signal below 20 mph sends the driving model one turn pulse the moment the
blinker goes on, and the model then starts the turn by itself wherever it chooses. On the owner's drives (SONATA.md,
Dec 17) the model began 90-degree left turns 16-26 m before the corner, sharper ones up to 44 m, and the earlier the
pulse the earlier the turn; the owner's own left turns began 11-15 m before it. A pulse that reaches the model close
to the corner is acted on 1.4-2.4 s later. Nothing the model reports marks the corner and the map service is not
running on the car, so the corner is learned: every signalled turn below 20 mph (either way, engaged or not) shows
where two roads cross. Its corner is where the straight line the car drove in on meets the straight line it drove out
on; repeat visits put it within about 2 m of the same point.

On a later left signal, when a road known to go off to the left crosses the car's path ahead, the pulse waits until
the car is TURN_RADIUS * tan(angle / 2) + PULSE_LEAD_S of travel from that corner (CROSS_MARGIN_M sooner when the
corner was learned from a different turn there), then goes out as usual without requiring driver torque.
Anywhere nothing is known, or without a good device GPS fix, nothing changes: the pulse goes out at once, exactly as
StarPilot sends it. A pulse never waits longer than the travel it was held for plus HOLD_SLACK_M, or HOLD_MAX_S of
driving, and may end sooner when the driver turns the wheel to the left. A model request does not guarantee a turn.
Right turns, lane changes and navigation turns are not touched.

Corners stay on the device (owner-only file, at most MAX_ENTRIES of them); nothing about them is logged.
"""
from __future__ import annotations

import bisect
import json
import math
import os
from pathlib import Path

EARTH_M = 6_371_000.0
HALF_LANE = 1.75              # lane centre to road centre, m
TURN_RADIUS = 14.0            # m; the owner's own 90-degree left turns began 11-15 m before the corner
PULSE_LEAD_S = 2.0            # a pulse close to the corner is acted on 1.4-2.4 s later
CROSS_MARGIN_M = 4.0          # corner learned from a different turn at the crossing: lane geometry is less certain
MIN_TURN, MAX_TURN = 60.0, 150.0      # degrees, for learning
MIN_LEFT, MAX_LEFT = 45.0, 150.0      # degrees, for a road ahead to count as a left turn
APPROACH_M = 30.0             # straight run in, for the approach line
EXIT_M = 20.0                 # straight run out, for the exit line
STRAIGHT_R = 0.992            # mean resultant length of the bearings on a straight run (about 7 degrees rms)
MAX_GAP_M = 70.0              # travel from the end of the run in to the start of the run out
TRIM_M = 5.0                  # the ends of the straight runs next to the turn, left out of the lines' fit
SIGNAL_LOOKBACK_S = 10.0
LEARN_MAX_SPEED = 9.0         # m/s: a turn taken faster than 20 mph throughout is not one the signal starts
LOOKAHEAD_M = 150.0
NEAR_CORNER_M = 25.0
MERGE_M, MERGE_DEG = 8.0, 20.0
MAX_COUNT = 20
MAX_ENTRIES = 300
MAX_BYTES = 256 * 1024
FIX_MAX_AGE_NS = 1_000_000_000
FIX_MAX_ACCURACY = 5.0        # m
MIN_BEARING_SPEED = 2.0       # m/s
BEARING_HOLD_NS = 5_000_000_000
BEARING_HOLD_M = 60.0         # or, below MIN_BEARING_SPEED, for this much travel by GPS speed (time stopped adds nothing)
MAX_STEP_M = 60.0             # a jump between fixes larger than this starts the track over
MAX_FIX_GAP_NS = 3_000_000_000
HISTORY_S = 90.0
HOLD_MAX_S = 20.0             # of driving, not counting time stopped
HOLD_SLACK_M = 15.0
FRAME_CAP_S = 0.2
DEPART_MAX_NS = 2_000_000_000  # lateral authority must return this soon after the stop for it to count (route 23: 50 ms)
QUEUE_LEAD_M = 10.0           # a lead this close (route 23 queues: 1.0-7.2 m) ...
QUEUE_LEAD_MIN_V = -1.0       # ... and not coming the other way (m/s) ...
QUEUE_FRAMES = 20             # ... for 1 s of the stop, or for at least half of it, means the car is in a queue
QUEUE_SHARE = 0.5
RADAR_MAX_AGE_NS = 200_000_000
SWUNG_DEG = 90.0              # steering wheel angle to the left: the car is already in the turn
VERSION = 1
GPS_SERVICES = {'gpsLocationExternal': 'ublox', 'gpsLocation': 'qcomdiag'}


def gps_source():
  """The device GPS and the lead ahead, read here alone: modeld does not subscribe to them (its source is pinned by the
  FLM producer contract)."""
  from openpilot.cereal import messaging
  return messaging.SubMaster([*GPS_SERVICES, 'radarState'])


def storage_dir() -> Path:
  from openpilot.starpilot.storage import starpilot_storage_root
  return starpilot_storage_root() / 'turns'


def _unit(bearing_deg: float) -> tuple[float, float]:
  b = math.radians(bearing_deg)
  return math.sin(b), math.cos(b)  # east, north


def _left(u):
  return -u[1], u[0]


def _right(u):
  return u[1], -u[0]


def _cross(u, w):
  return u[0] * w[1] - u[1] * w[0]


def _dot(u, w):
  return u[0] * w[0] + u[1] * w[1]


def _wrap(deg: float) -> float:
  return (deg + 180.0) % 360.0 - 180.0


def _local(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
  x = math.radians(lon - lon0) * EARTH_M * math.cos(math.radians(lat0))
  y = math.radians(lat - lat0) * EARTH_M
  return x, y


def _geo(lat0: float, lon0: float, x: float, y: float) -> tuple[float, float]:
  return lat0 + math.degrees(y / EARTH_M), lon0 + math.degrees(x / (EARTH_M * math.cos(math.radians(lat0))))


def _finite(*values) -> bool:
  return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)


def valid_entry(entry) -> bool:
  if not isinstance(entry, dict):
    return False
  lat, lon, a, e, n = (entry.get(k) for k in ('lat', 'lon', 'a', 'e', 'n'))
  if not _finite(lat, lon, a, e) or not isinstance(n, int) or isinstance(n, bool):
    return False
  return -89.0 <= lat <= 89.0 and -180.0 <= lon <= 180.0 and 0.0 <= a < 360.0 and 0.0 <= e < 360.0 and 1 <= n <= MAX_COUNT


def read_entries(path: Path) -> list[dict]:
  """Every valid entry of a readable file; a missing, oversized, linked, foreign or corrupt file gives none."""
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | getattr(os, 'O_NOFOLLOW', 0))
  except OSError:
    return []
  try:
    with os.fdopen(fd, 'rb') as f:
      raw = f.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES:
      return []
    data = json.loads(raw)
    if not isinstance(data, dict) or data.get('version') != VERSION or not isinstance(data.get('corners'), list):
      return []
    return [{'lat': float(c['lat']), 'lon': float(c['lon']), 'a': float(c['a']), 'e': float(c['e']), 'n': int(c['n'])}
            for c in data['corners'][-MAX_ENTRIES:] if valid_entry(c)]
  except (OSError, ValueError, TypeError, KeyError, RecursionError, OverflowError):
    return []


class TurnCorners:
  """The corners of past signalled turns: learned from the device GPS track, kept in one private file."""
  def __init__(self, path: Path | None = None):
    self.path = Path(path) if path is not None else storage_dir() / 'corners.json'
    self.entries: list[dict] | None = None   # read on first use
    self.gps = None                           # opened on first use
    self._clear()
    self.last_bearing = None                  # (mono_ns, bearing)
    self.no_bearing_m = 0.0                   # travel by GPS speed since the last fix with a bearing
    self.learned_until = 0                    # fixes up to this mono_ns have been decided on
    self.failed = False

  def _clear(self):
    # one row per fix: time, lat, lon, bearing (nan without one), speed, travel, signalled; with running sums
    self.t, self.lat, self.lon, self.b, self.sp, self.trav, self.sig = [], [], [], [], [], [], []
    self.ss, self.cs, self.nb, self.nsig = [0.0], [0.0], [0], [0]
    self.travel = 0.0
    self.last_fix_ns = 0

  def _append(self, t, lat, lon, b, sp, trav, sig):
    for column, value in zip((self.t, self.lat, self.lon, self.b, self.sp, self.trav, self.sig), (t, lat, lon, b, sp, trav, sig), strict=True):
      column.append(value)
    ok = not math.isnan(b)
    self.ss.append(self.ss[-1] + (math.sin(math.radians(b)) if ok else 0.0))
    self.cs.append(self.cs[-1] + (math.cos(math.radians(b)) if ok else 0.0))
    self.nb.append(self.nb[-1] + ok)
    self.nsig.append(self.nsig[-1] + bool(sig))

  def _trim(self, now_ns):
    if now_ns - self.t[0] <= 2 * HISTORY_S * 1e9:
      return
    keep = bisect.bisect_left(self.t, now_ns - HISTORY_S * 1e9)
    rows = list(zip(self.t, self.lat, self.lon, self.b, self.sp, self.trav, self.sig, strict=True))[keep:]
    travel, last = self.travel, self.last_fix_ns
    self._clear()
    self.travel, self.last_fix_ns = travel, last
    for row in rows:
      self._append(*row)

  def _window(self, i, j):
    """Fixes i..j: (mean bearing, straight) or (None, False) when one has no bearing."""
    n = j - i + 1
    if self.nb[j + 1] - self.nb[i] != n:
      return None, False
    s, c = self.ss[j + 1] - self.ss[i], self.cs[j + 1] - self.cs[i]
    return math.degrees(math.atan2(s, c)) % 360.0, math.hypot(s, c) / n >= STRAIGHT_R

  # -- storage ---------------------------------------------------------------------------------------------------
  def _load(self) -> list[dict]:
    if self.entries is None:
      self.entries = read_entries(self.path)
    return self.entries

  def _save(self):
    directory = self.path.parent
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    os.chmod(directory, 0o700)
    temporary = self.path.with_name(self.path.name + '.tmp')
    if temporary.is_symlink():
      temporary.unlink()
    payload = json.dumps({'version': VERSION, 'corners': self._load()[-MAX_ENTRIES:]}, separators=(',', ':')).encode()
    fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | getattr(os, 'O_NOFOLLOW', 0), 0o600)
    with os.fdopen(fd, 'wb') as f:
      os.fchmod(f.fileno(), 0o600)
      f.write(payload)
    os.replace(temporary, self.path)

  # -- input -----------------------------------------------------------------------------------------------------
  def fix(self, sm, now_ns: int):
    """The newest usable device GPS fix as (lat, lon, bearing or None, speed, stamp), or None."""
    best = None
    for name, source in GPS_SERVICES.items():
      try:
        stamp = int(sm.logMonoTime[name])
        if best is not None and stamp <= best[4]:
          continue
        g = sm[name]
        if (not sm.valid[name] or not g.hasFix or str(g.source) != source or not 0 < stamp <= now_ns <= stamp + FIX_MAX_AGE_NS or
            not _finite(g.latitude, g.longitude, g.speed, g.horizontalAccuracy) or g.speed < 0 or
            not 0.0 < g.horizontalAccuracy <= FIX_MAX_ACCURACY or
            not (-89.0 <= g.latitude <= 89.0 and -180.0 <= g.longitude <= 180.0) or (g.latitude == 0.0 and g.longitude == 0.0)):
          continue
        bearing = float(g.bearingDeg) % 360.0 if _finite(g.bearingDeg) and g.speed >= MIN_BEARING_SPEED else None
        best = (float(g.latitude), float(g.longitude), bearing, float(g.speed), stamp)
      except (KeyError, AttributeError, TypeError, ValueError):
        continue
    return best

  def observe(self, now_ns: int, signalled: bool):
    """Every model frame: reads the GPS, and learns a corner once a signalled turn has straightened out."""
    if self.failed:
      return
    try:
      if self.gps is None:
        self.gps = gps_source()
      self.gps.update(0)
      f = self.fix(self.gps, now_ns)
      if f is None:
        return
      lat, lon, bearing, speed, stamp = f
      if stamp == self.last_fix_ns:
        if signalled and self.sig and not self.sig[-1]:
          self.sig[-1] = True
          self.nsig[-1] += 1
        return
      if self.t:
        step = math.hypot(*_local(self.lat[-1], self.lon[-1], lat, lon))
        if step > MAX_STEP_M or not 0 < stamp - self.t[-1] <= MAX_FIX_GAP_NS:
          self._clear()
          self.last_bearing = None
        else:
          self.travel += step
          if bearing is None:
            # GPS gives no course below MIN_BEARING_SPEED. Count the slow travel by its speed, not by
            # position steps, so a wait in a queue keeps the course the car stopped on.
            self.no_bearing_m += speed * (stamp - self.t[-1]) * 1e-9
      self.last_fix_ns = stamp
      if bearing is not None:
        self.last_bearing = (stamp, bearing)
        self.no_bearing_m = 0.0
      self._append(stamp, lat, lon, math.nan if bearing is None else bearing, speed, self.travel, bool(signalled))
      self._trim(stamp)
      self._learn()
    except Exception:
      self.failed = True

  def _learn(self):
    n = len(self.t)
    if n < 20 or math.isnan(self.b[-1]):
      return
    o = bisect.bisect_left(self.trav, self.trav[-1] - EXIT_M)
    if self.trav[-1] - self.trav[o] < EXIT_M - 3.0 or self.t[o] <= self.learned_until:
      return
    earliest = bisect.bisect_left(self.trav, self.trav[o] - MAX_GAP_M)
    since = bisect.bisect_left(self.t, self.t[earliest] - SIGNAL_LOOKBACK_S * 1e9)
    if self.nsig[o + 1] == self.nsig[since]:
      return                                   # no signal anywhere near: not a turn to learn from
    exit_mean, straight = self._window(o, n - 1)
    if not straight:
      return
    # walk back over the turn, a metre at a time, to the latest straight run in MIN_TURN..MAX_TURN off the run out
    for back in range(1, int(MAX_GAP_M) + 1):
      k = bisect.bisect_right(self.trav, self.trav[o] - back) - 1
      if k < 0:
        return
      if self.t[k] <= self.learned_until:
        return
      i = bisect.bisect_left(self.trav, self.trav[k] - APPROACH_M)
      if self.trav[k] - self.trav[i] < APPROACH_M - 3.0:
        continue
      approach, straight = self._window(i, k)
      if not straight or not MIN_TURN <= abs(_wrap(exit_mean - approach)) <= MAX_TURN:
        continue
      self.learned_until = self.t[-1]
      signal_from = bisect.bisect_left(self.t, self.t[k] - SIGNAL_LOOKBACK_S * 1e9)
      if self.nsig[o + 1] > self.nsig[signal_from] and min(self.sp[k:o + 1]) <= LEARN_MAX_SPEED:
        # fit the lines away from the turn: the first straight runs found still hold its start and end
        k2 = bisect.bisect_right(self.trav, self.trav[k] - TRIM_M) - 1
        i2 = bisect.bisect_left(self.trav, self.trav[k2] - APPROACH_M + TRIM_M) if k2 >= 0 else 0
        if k2 > i2 and self._window(i2, k2)[1]:
          i, k, approach = i2, k2, self._window(i2, k2)[0]
        o2 = bisect.bisect_left(self.trav, self.trav[o] + TRIM_M)
        if o2 < n - 1:
          o, exit_mean = o2, self._window(o2, n - 1)[0]
        if MIN_TURN <= abs(_wrap(exit_mean - approach)) <= MAX_TURN:
          self._record(i, k, approach, o, n - 1, exit_mean)
      return

  def _record(self, i, k, approach, o, j, exit_bearing):
    lat0, lon0 = self.lat[k], self.lon[k]
    pa = [_local(lat0, lon0, self.lat[m], self.lon[m]) for m in range(i, k + 1)]
    pe = [_local(lat0, lon0, self.lat[m], self.lon[m]) for m in range(o, j + 1)]
    ca = (sum(p[0] for p in pa) / len(pa), sum(p[1] for p in pa) / len(pa))
    ce = (sum(p[0] for p in pe) / len(pe), sum(p[1] for p in pe) / len(pe))
    ua, ue = _unit(approach), _unit(exit_bearing)
    det = _cross(ua, (-ue[0], -ue[1]))
    if abs(det) < 0.2:
      return
    d = (ce[0] - ca[0], ce[1] - ca[1])          # ca + s*ua = ce + r*ue
    s = _cross(d, (-ue[0], -ue[1])) / det
    corner = (ca[0] + s * ua[0], ca[1] + s * ua[1])
    turned = [_local(lat0, lon0, self.lat[m], self.lon[m]) for m in range(k, o + 1)]
    if min(math.hypot(corner[0] - p[0], corner[1] - p[1]) for p in turned) > NEAR_CORNER_M:
      return                                     # a long bend, not a crossing
    lat, lon = _geo(lat0, lon0, *corner)
    entries = self._load()
    for entry in entries:
      if (math.hypot(*_local(lat, lon, entry['lat'], entry['lon'])) <= MERGE_M and
          abs(_wrap(entry['a'] - approach)) <= MERGE_DEG and abs(_wrap(entry['e'] - exit_bearing)) <= MERGE_DEG):
        n = entry['n']
        entry['lat'] = (entry['lat'] * n + lat) / (n + 1)
        entry['lon'] = (entry['lon'] * n + lon) / (n + 1)
        entry['n'] = min(n + 1, MAX_COUNT)
        entries.remove(entry)
        entries.append(entry)               # most recently used last
        break
    else:
      entries.append({'lat': lat, 'lon': lon, 'a': approach, 'e': exit_bearing, 'n': 1})
      del entries[:-MAX_ENTRIES]
    try:
      self._save()
    except OSError:
      pass

  # -- use -------------------------------------------------------------------------------------------------------
  def left_corner(self, now_ns: int):
    """(distance along the car's heading to the nearest known corner of a road going off to the left, turn angle,
    same turn as learned) or None. Same turn: learned from a left turn from this road, this way, onto that road."""
    if self.failed or self.gps is None:
      return None
    try:
      f = self.fix(self.gps, now_ns)
      if f is None:
        return None
      lat, lon, bearing, _, _ = f
      if (bearing is None and self.last_bearing is not None and
          (0 <= now_ns - self.last_bearing[0] <= BEARING_HOLD_NS or self.no_bearing_m <= BEARING_HOLD_M)):
        bearing = self.last_bearing[1]
      if bearing is None:
        return None
      entries = self._load()
      u = _unit(bearing)
      best = None
      for entry in entries:
        c = _local(lat, lon, entry['lat'], entry['lon'])
        if math.hypot(*c) > LOOKAHEAD_M + NEAR_CORNER_M:
          continue
        ua, ue = _unit(entry['a']), _unit(entry['e'])
        # the road the car came in on runs back from the corner; the road it left on runs on from it
        for lane, away in ((ua, (-ua[0], -ua[1])), (ue, ue)):
          angle = math.degrees(math.atan2(_cross(u, away), _dot(u, away)))
          if not MIN_LEFT <= angle <= MAX_LEFT:
            continue
          centre = (c[0] + HALF_LANE * _left(lane)[0], c[1] + HALF_LANE * _left(lane)[1])
          q = (centre[0] + HALF_LANE * _right(away)[0], centre[1] + HALF_LANE * _right(away)[1])   # our lane out
          det = _cross(u, (-away[0], -away[1]))
          s = _cross(q, (-away[0], -away[1])) / det    # 0 + s*u = q + r*away; |det| >= sin(45 deg)
          r = _cross(u, q) / det
          if not 0.0 <= s <= LOOKAHEAD_M or abs(r) > NEAR_CORNER_M:
            continue
          same = lane is ue and abs(_wrap(entry['a'] - bearing)) <= MERGE_DEG
          if best is None or s < best[0]:
            best = (s, angle, same)
      return best
    except Exception:
      self.failed = True
      return None


  def queue_lead(self, now_ns: int) -> bool:
    """A car close ahead that is not coming the other way, or no fresh radar to say there is none."""
    try:
      sm = self.gps
      if sm is None:
        return True
      stamp = int(sm.logMonoTime['radarState'])
      if not sm.valid['radarState'] or not 0 < stamp <= now_ns <= stamp + RADAR_MAX_AGE_NS:
        return True
      lead = sm['radarState'].leadOne
      if not lead.present:
        return False
      d, v = float(lead.dRel), float(lead.vLead)
      return not _finite(d, v) or (d <= QUEUE_LEAD_M and v >= QUEUE_LEAD_MIN_V)
    except Exception:
      return True


def release_distance(angle_deg: float, speed: float, same: bool) -> float:
  angle = min(max(angle_deg, MIN_LEFT), MAX_LEFT)
  return TURN_RADIUS * math.tan(math.radians(angle) / 2.0) + max(speed, 0.0) * PULSE_LEAD_S + (0.0 if same else CROSS_MARGIN_M)


class LeftTurnTiming:
  """When a signalled left turn's pulse may go to the model (Sonata Hybrid only)."""
  def __init__(self, corners: TurnCorners):
    self.corners = corners
    self.episode = False      # the left signal is on
    self.released = False     # this signal's pulse may go (or has gone)
    self.holding = False
    self.requesting = self.interrupted = False
    self.held_s = self.held_m = self.budget_m = 0.0
    self.last_ns = 0
    self.swung = False        # the wheel went past SWUNG_DEG to the left on this signal: the turn is under way
    self.slow_seen = False    # a lateral-off stop or crawl with the left signal since lateral authority was last seen
    self.slow_ns = 0          # the last frame of it
    self.slow_frames = self.queue_frames = 0   # its frames, and those with a car close ahead (TurnCorners.queue_lead)

  def observe(self, sm, now_ns: int) -> bool:
    """Return true only on a trusted observation of both signals off."""
    # modeld consumes rising edges. A one-frame loss of eligibility must not reissue a pulse
    # on the unwind. Only a fresh neutral signal or a completed stop starts a new opportunity.
    if self.released and not self.requesting:
      self.interrupted = True
    self.requesting = False
    try:
      cs = sm['carState']
      signalled = bool(cs.leftBlinker or cs.rightBlinker)
      left = bool(cs.leftBlinker and not cs.rightBlinker)
    except Exception:
      return False
    try:
      stamp = sm.logMonoTime['carState']
      fresh = (sm.valid['carState'] and sm.alive['carState'] and cs.canValid and not cs.canTimeout and
               0 < stamp <= now_ns <= stamp + 100_000_000)
    except (AttributeError, KeyError, TypeError):
      fresh = False
    # Keep the GPS track for the approach and exit. A stale blinker, reversing or hazards
    # do not provide evidence of an intentional turn.
    self.corners.observe(now_ns, fresh and cs.leftBlinker != cs.rightBlinker and str(getattr(cs, 'gearShifter', '')) == 'drive')
    if fresh and not signalled:
      self.reset_signal()
      self.swung = False
      return True
    if fresh and cs.rightBlinker and not cs.leftBlinker:
      # The left signal has ended without a neutral reading (Hyundai's lamp-based blinker shows both
      # on while the stalk changes side). A later left signal is a new turn.
      self.reset_signal()
      self.swung = False
    if fresh and left:
      angle = getattr(cs, 'steeringAngleDeg', 0.)
      if _finite(angle) and angle > SWUNG_DEG:
        self.swung = True
    if fresh and left and not self.episode:
      self.episode, self.released, self.holding = True, False, False
    return False

  def reset_signal(self):
    self.episode = self.released = self.holding = self.interrupted = self.requesting = self.slow_seen = False

  def slow(self, now_ns: int):
    """TurnIntent: a stop or crawl with the left signal on and lateral authority off."""
    if not self.slow_seen:
      self.slow_frames = self.queue_frames = 0
    self.slow_seen, self.slow_ns = True, now_ns
    self.slow_frames += 1
    if self.corners.queue_lead(now_ns):
      self.queue_frames += 1

  def depart(self, sm, now_ns: int):
    """TurnIntent: lateral authority is back. The model forgets a cue within seconds (route 23: desireState fell from
    1 to 0 in under 7 s), so a cue sent before a lateral-off stop or crawl may go once more: when the car was first in
    line, or where a learned corner times it through hold(). In a queue (a car within QUEUE_LEAD_M ahead for
    QUEUE_FRAMES or half the stop; route 23: 1.0-7.2 m at every queued stop) with no learned corner the single cue
    stands, so creeping cannot turn the car early. A car yielded to (oncoming, or crossing past) is not a queue.
    Never once the car has swung into the turn, and only as lateral authority returns (route 23: the next frame,
    at 0.32-0.4 m/s). A cue still held for a learned corner restarts its limits from here instead: HOLD_MAX_S of
    creeping in a stop-and-go queue would otherwise run out tens of metres before the corner."""
    if not self.slow_seen:
      return
    self.slow_seen = False
    try:
      cs = sm['carState']
      if self.swung or not cs.leftBlinker or cs.rightBlinker or not 0 <= now_ns - self.slow_ns <= DEPART_MAX_NS:
        return
      if not self.released:
        if self.holding and self.corners.left_corner(now_ns) is not None:
          self.holding = False
        return
      queued = self.queue_frames >= QUEUE_FRAMES or self.queue_frames >= QUEUE_SHARE * self.slow_frames
      if not queued or self.corners.left_corner(now_ns) is not None:
        self.episode, self.released, self.holding, self.interrupted, self.requesting = True, False, False, False, False
    except Exception:
      return

  def request(self, sm, now_ns: int) -> bool:
    cs = sm['carState']
    # This is the signal cue to the model. TurnUnlock.permits separately vetoes assist during
    # braking. Deferring the cue until brake release can send it midway through a turn.
    if (self.interrupted or getattr(cs, 'steerFaultTemporary', False) or getattr(cs, 'steerFaultPermanent', False)
        or self.hold(sm, now_ns)):
      return False
    self.requesting = True
    return True

  def hold(self, sm, now_ns: int) -> bool:
    """Called only when the signal would send turnLeft now. True: wait."""
    if self.released or not self.episode:
      return False
    try:
      cs = sm['carState']
      speed = float(cs.vEgo)
      if cs.steeringPressed and cs.steeringTorque > 0:   # the driver is turning left already
        self.released = True
        return False
      found = self.corners.left_corner(now_ns)
      if found is None:
        self.released = True
        return False
      distance, angle, same = found
      release = release_distance(angle, speed, same)
      if distance <= release:
        self.released = True
        return False
      if not self.holding:
        self.holding, self.held_s, self.held_m, self.budget_m = True, 0.0, 0.0, distance - release + HOLD_SLACK_M
      else:
        dt = min(max(now_ns - self.last_ns, 0) * 1e-9, FRAME_CAP_S)
        self.held_s += dt
        self.held_m += max(speed, 0.0) * dt
      self.last_ns = now_ns
      if self.held_s > HOLD_MAX_S or self.held_m > self.budget_m:
        self.released = True
        return False
      return True
    except Exception:
      self.released = True
      return False
