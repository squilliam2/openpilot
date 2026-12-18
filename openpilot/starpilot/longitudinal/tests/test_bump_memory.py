import json
import math
import os
import random

import pytest

from openpilot.starpilot.longitudinal import bump_memory
from openpilot.starpilot.longitudinal.bump_memory import (
  straight_run,
  ACTIVE_COUNT, ARRIVE_M, CEILING_STEP, CORRIDOR_M, CRUISE_MARGIN, DECLINE_S, EXIT_M, FORK_CLEAR, FORK_KEEP_M, FORK_USES_MAX, MAX_BYTES, REACH_MIN, MAX_ENTRIES,
  MAX_TARGET, MIN_TARGET, MISS_STREAK, MPH, PAST_M, POSE_LATENCY, RANGE_M, REPEAT_S, RESPONSE_S,
  SAVE_INTERVAL, WHEELBASE, BumpDetector, BumpMemory, BumpStore, Crossing, approach_ceiling, comfort_speed, distance_m, estimated_hit,
  fork_clear_needed, is_active, lateral_limits, normalize_entry, reach, read_entries, target_speed,
)

NOW = 1_765_000_000.0
DAY = 86400.0
ORIGIN = (39.0, -76.0)
HUMP_AT = 200.0           # metres into a simulated drive
STANDARD, TALL = 0.07, 0.10   # synthetic table heights that land in the measured pitch bands (3.5-4.5 and 5.0-6.1 deg)
LENGTH, RAMP = 5.6, 0.6
SPEEDS_MPH = (5, 10, 15, 20, 25, 30)
TRACK = 1.6
STEP = 0.005


# --- synthetic road: a profile under a two-axle car with one pitch mode (1.4 Hz, 0.35 damping), sampled at 20 Hz ---------

def table(x0, height, length=LENGTH, ramp=RAMP):
  return lambda x: height * max(0.0, min(1.0, (x - x0) / ramp, (x0 + length - x) / ramp))


def apron(x0, height, ramp=RAMP):
  return lambda x: height * max(0.0, min(1.0, (x - x0) / ramp))


def pose_stream(speed, distance, profile=(), one_side=(), pitch_command=None, rough=0.0, steer=0.0):
  """(t, s, speed, pitch_rate, roll_rate, vertical_accel, steering) at 20 Hz. speed and steer may be functions of time."""
  w = 2 * math.pi * 1.4
  th = thd = ph = phd = prev_p = prev_r = 0.0
  n, s = 0, 0.0
  while s < distance:
    t = n * STEP
    v = speed(t) if callable(speed) else speed
    both = sum(h(s) - h(s - WHEELBASE) for h in profile)
    side = sum(h(s) - h(s - WHEELBASE) for h in one_side)
    pitch = math.degrees(math.atan((both + 0.5 * side) / WHEELBASE))
    roll = math.degrees(math.atan(sum(h(s) for h in one_side) / TRACK))
    if pitch_command is not None:
      pitch += pitch_command(t)
    if rough:
      pitch += rough * (math.sin(2.1 * s) + 0.7 * math.sin(3.7 * s + 1.0) + 0.5 * math.sin(0.9 * s + 2.0))
    dp, dr = ((pitch - prev_p) / STEP, (roll - prev_r) / STEP) if n else (0.0, 0.0)
    prev_p, prev_r = pitch, roll
    thd += (w * w * (pitch - th) + 0.7 * w * (dp - thd)) * STEP
    th += thd * STEP
    phd += (w * w * (roll - ph) + 0.7 * w * (dr - phd)) * STEP
    ph += phd * STEP
    if n % 10 == 0:
      yield t, s, v, math.radians(thd), math.radians(phd), 0.0, steer(t) if callable(steer) else steer
    n += 1
    s += v * STEP


def detect(speed, distance=120.0, **road):
  """Every Crossing the detector reports, with the time and odometer of the report, plus the reasons of what it rejected."""
  detector, reasons, found = BumpDetector(), [], []
  detector.debug = lambda features: reasons.append(features['reason'])
  for t, s, v, q, p, az, steer in pose_stream(speed, distance, **road):
    crossing = detector.update(t, v, q, p, az, steer)
    if crossing is not None:
      found.append((crossing, t, s))
  return found, reasons


# --- detector -------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('mph', SPEEDS_MPH)
@pytest.mark.parametrize('height', (STANDARD, TALL))
def test_hump_is_reported_once_at_every_speed(mph, height):
  speed = mph * MPH
  found, _ = detect(speed, profile=[table(60, height)])
  assert len(found) == 1
  crossing, reported, _ = found[0]
  # The synthetic stream has no pose latency, so the detector's allowance comes back out before comparing.
  centre = (60 + LENGTH / 2) / speed
  assert abs((crossing.t + POSE_LATENCY - centre) * speed) < 2.0
  assert crossing.speed == pytest.approx(speed)
  assert 0.5 <= crossing.confidence <= 1.0
  rear_clear = (60 + LENGTH + WHEELBASE) / speed
  assert -0.5 < reported - rear_clear < 1.5
  if height == STANDARD:
    assert 3.5 < crossing.pitch_pp < 4.5
  else:
    assert 5.0 < crossing.pitch_pp < 6.2


@pytest.mark.parametrize('mph', SPEEDS_MPH)
def test_dip_is_not_a_hump(mph):
  found, reasons = detect(mph * MPH, profile=[table(60, -TALL)])
  assert not found
  assert 'hump' not in reasons


@pytest.mark.parametrize('mph', SPEEDS_MPH)
def test_one_wheel_event_is_not_a_hump(mph):
  # Tall enough that only the roll gate can stop it: the left wheels alone climb 22 cm.
  found, reasons = detect(mph * MPH, one_side=[table(60, 0.22)])
  assert not found
  assert 'roll' in reasons


@pytest.mark.parametrize('mph', SPEEDS_MPH)
def test_braking_pitch_is_not_a_hump(mph):
  # Launch then brake: nose up 1.5 deg, then down to -2 deg, each over a second. Up-then-down, but slow.
  def pitch(t):
    return 1.5 * min(1.0, max(0.0, t - 6.0)) - 3.5 * min(1.0, max(0.0, t - 7.0)) + 2.0 * min(1.0, max(0.0, t - 9.0))
  found, reasons = detect(mph * MPH, distance=mph * MPH * 14, pitch_command=pitch)
  assert not found
  assert 'hump' not in reasons


@pytest.mark.parametrize('mph', SPEEDS_MPH)
@pytest.mark.parametrize('rough', (0.5, 1.0, 2.0))
def test_rough_road_is_not_a_hump(mph, rough):
  # Up to 9 deg of pitch peak to peak at the worst, every metre of it.
  found, reasons = detect(mph * MPH, distance=200.0, rough=rough)
  assert not found
  assert 'hump' not in reasons


@pytest.mark.parametrize('mph', SPEEDS_MPH)
def test_hump_on_rough_road_is_left_alone(mph):
  # Missing a hump is preferred over learning a false one: without a quiet road before it there is no telling.
  found, _ = detect(mph * MPH, profile=[table(60, STANDARD)], rough=2.0)
  assert not found


@pytest.mark.parametrize('mph', SPEEDS_MPH)
def test_hump_on_ordinary_road_texture_is_found(mph):
  found, _ = detect(mph * MPH, profile=[table(60, STANDARD)], rough=0.1)
  assert len(found) == 1


@pytest.mark.parametrize('mph', SPEEDS_MPH)
@pytest.mark.parametrize('height', (TALL, 0.15, -TALL))
def test_driveway_apron_is_not_a_hump(mph, height):
  # A step up rings the body back down, but under half as far as it went up; a step down starts nose down.
  found, reasons = detect(mph * MPH, profile=[apron(60, height)])
  assert not found
  assert 'hump' not in reasons


@pytest.mark.parametrize('mph', (10, 15, 20, 25))
def test_short_round_hump_is_found(mph):
  # A 3.7 m hump is shorter than the tables the thresholds were measured on: the peaks sit a wheelbase apart instead.
  found, _ = detect(mph * MPH, profile=[table(60, 0.08, 3.7, 1.6)])
  assert len(found) == 1


@pytest.mark.parametrize('mph, seen', [(2, False), (3.5, True), (34, True), (37, False), (45, False)])
def test_speed_window(mph, seen):
  found, _ = detect(mph * MPH, profile=[table(60, TALL)])
  assert bool(found) is seen


def test_hump_while_steering_hard_is_rejected():
  found, reasons = detect(10 * MPH, profile=[table(60, TALL)], steer=200.0)
  assert not found
  assert 'steering' in reasons


def test_hump_just_after_a_corner_is_kept():
  # The wheel is back near straight by the nose-up peak; what it did four metres earlier does not count.
  speed = 10 * MPH
  found, _ = detect(speed, profile=[table(60, TALL)], steer=lambda t: 170.0 if t * speed < 59 else 20.0)
  assert len(found) == 1


def test_two_humps_thirty_metres_apart_are_two_crossings():
  found, _ = detect(15 * MPH, distance=160.0, profile=[table(60, STANDARD), table(90, TALL)])
  assert len(found) == 2
  assert found[0][0].pitch_pp < 4.6 < 5.0 < found[1][0].pitch_pp


def test_hump_needs_quiet_history_first():
  # Four metres after the stream starts there is no road to compare against.
  found, reasons = detect(15 * MPH, profile=[table(4, TALL)])
  assert not found
  assert 'history' in reasons


def test_stopping_on_the_hump_is_rejected():
  def speed(t):
    return max(0.3, 4.0 - max(0.0, t - 14.0) * 4.0) if t < 18 else 4.0
  found, _ = detect(speed, distance=110.0, profile=[table(60, TALL)])
  assert not found


def test_gap_or_garbage_in_the_stream_voids_the_event_and_recovers():
  detector, found = BumpDetector(), []
  speed = 15 * MPH
  for t, s, v, q, p, az, steer in pose_stream(speed, 200.0, profile=[table(60, TALL), table(140, TALL)]):
    if 61 < s < 63:
      continue   # 0.3 s of pose lost on the first hump
    if 100 < s < 101:
      q = float('nan')
    crossing = detector.update(t, v, q, p, az, steer)
    if crossing is not None:
      found.append(s)
  assert len(found) == 1 and found[0] > 140


@pytest.mark.parametrize('bad', [None, 'x', float('inf'), float('nan'), [1.0], True])
def test_detector_never_raises(bad):
  detector = BumpDetector()
  for field in range(6):
    values = [1.0, 5.0, 0.0, 0.0, 0.0, 0.0]
    values[field] = bad
    assert detector.update(*values) is None
  assert detector.update(2.0, 5.0, 0.0, 0.0, 0.0, 0.0) is None


def test_long_quiet_drive_keeps_bounded_history():
  detector = BumpDetector()
  for i in range(5000):
    assert detector.update(i * 0.05, 10.0, 0.0, 0.0, 0.0, 0.0) is None
  assert len(detector._t) <= 800
  found = [c for t, s, v, q, p, az, steer in pose_stream(10.0, 120.0, profile=[table(60, TALL)])
           if (c := detector.update(250.0 + t, v, q, p, az, steer)) is not None]
  assert len(found) == 1


# --- comfort speed and the approach envelope --------------------------------------------------------------------------------

@pytest.mark.parametrize('pitch_pp, mph', [(3.5, 17.9), (4.2, 17.9), (4.5, 17.9), (5.0, 10.9), (5.5, 10.9), (6.1, 10.9)])
@pytest.mark.parametrize('crossed_mph', (7, 12, 19, 25))
def test_comfort_speed_by_hump_class(pitch_pp, mph, crossed_mph):
  speed = crossed_mph * MPH
  crossing = Crossing(0.0, speed, pitch_pp, estimated_hit(speed, pitch_pp), 1.0)
  assert comfort_speed(crossing) / MPH == pytest.approx(mph, abs=0.1)


def test_comfort_speed_is_monotonic_and_clamped():
  speeds = [comfort_speed(Crossing(0.0, 8.0, pp / 10, estimated_hit(8.0, pp / 10), 1.0)) for pp in range(30, 80)]
  assert all(a >= b for a, b in zip(speeds, speeds[1:], strict=False))
  assert all(MIN_TARGET <= v <= MAX_TARGET for v in speeds)
  # A crossing that hit far harder or softer than its class predicts still lands inside the clamp.
  assert comfort_speed(Crossing(0.0, 8.0, 5.5, 9.0, 1.0)) == MIN_TARGET
  assert comfort_speed(Crossing(0.0, 8.0, 4.0, 0.5, 1.0)) == MAX_TARGET


def test_estimated_hit_follows_the_measured_lines():
  assert estimated_hit(19.4 * MPH, 4.2) == pytest.approx(-0.21 + 0.19 * 19.4)
  assert estimated_hit(11.8 * MPH, 5.5) == pytest.approx(1.03 + 0.235 * 11.8)


def test_approach_ceiling():
  target = 5.0
  assert approach_ceiling(0.0, target) == target
  assert approach_ceiling(ARRIVE_M, target) == target
  assert approach_ceiling(-5.0, target) == target
  assert approach_ceiling(60.0, target) == pytest.approx(math.sqrt(25 + 2 * 0.8 * 50))
  values = [approach_ceiling(d, target) for d in range(200)]
  assert all(a <= b for a, b in zip(values, values[1:], strict=False)) and min(values) == target


# --- store ------------------------------------------------------------------------------------------------------------------

def move(lat, lon, heading, metres, left=0.0):
  course = math.radians(heading)
  north = metres * math.cos(course) + left * math.sin(course)
  east = metres * math.sin(course) - left * math.cos(course)
  return lat + math.degrees(north / 6371000), lon + math.degrees(east / (6371000 * math.cos(math.radians(lat))))


def crossing(mph=15.0, pitch_pp=4.2):
  return Crossing(0.0, mph * MPH, pitch_pp, estimated_hit(mph * MPH, pitch_pp), 1.0)


def place(metres=0.0, heading=90.0, left=0.0):
  return (*move(*ORIGIN, 90.0, metres, left), heading)


@pytest.fixture
def store(tmp_path):
  return BumpStore(tmp_path / 'bumps' / 'bumps.json')


def test_single_crossing_is_remembered_but_not_active(store):
  entry = store.observe(place(), crossing(), NOW)
  assert entry['count'] == 1 and not is_active(entry)
  assert entry['first'] == entry['last'] == int(NOW)
  assert target_speed(entry) / MPH == pytest.approx(17.9, abs=0.1)


def test_second_crossing_a_minute_later_activates(store):
  store.observe(place(), crossing(), NOW)
  assert store.observe(place(), crossing(), NOW + REPEAT_S - 1)['count'] == 1
  entry = store.observe(place(), crossing(), NOW + REPEAT_S)
  assert entry['count'] == ACTIVE_COUNT and is_active(entry) and len(store.entries) == 1
  assert entry['first'] == int(NOW) and entry['last'] == int(NOW + REPEAT_S)


@pytest.mark.parametrize('metres, heading, merged', [(14, 90, True), (16, 90, False), (0, 120, True), (0, 130, False), (0, 270, False),
                                                      (0, 60, True), (0, 50, False)])
def test_merge_radius_and_heading(store, metres, heading, merged):
  store.observe(place(), crossing(), NOW)
  store.observe(place(metres, heading), crossing(), NOW + DAY)
  assert (len(store.entries) == 1) is merged


def test_heading_merges_across_north(store):
  store.observe(place(heading=350.0), crossing(), NOW)
  entry = store.observe(place(heading=10.0), crossing(), NOW + DAY)
  assert len(store.entries) == 1 and (entry['heading'] <= 1.0 or entry['heading'] >= 359.0)


def test_position_is_averaged(store):
  store.observe(place(0), crossing(), NOW)
  entry = store.observe(place(6), crossing(), NOW + DAY)
  assert distance_m(entry['lat'], entry['lon'], *place(3)[:2]) < 0.1
  entry = store.observe(place(6), crossing(), NOW + 2 * DAY)
  assert distance_m(entry['lat'], entry['lon'], *place(4)[:2]) < 0.1


def test_target_is_the_median_of_the_last_five_samples(store):
  for day, pitch_pp in enumerate((5.5, 5.5, 4.2, 4.2, 4.2, 4.2, 5.5)):
    entry = store.observe(place(), crossing(pitch_pp=pitch_pp), NOW + day * DAY)
  assert len(entry['speeds']) == 5 and entry['count'] == 7
  assert [round(v / MPH) for v in entry['speeds']] == [18, 18, 18, 18, 11]
  assert target_speed(entry) / MPH == pytest.approx(17.9, abs=0.1)
  assert target_speed({'speeds': [5.0, 9.0]}) == 7.0


def test_save_is_atomic_and_round_trips(store):
  store.observe(place(), crossing(), NOW)
  store.observe(place(), crossing(pitch_pp=5.5), NOW + DAY)
  store.observe(place(500), crossing(), NOW)
  assert store.save()
  assert not store.path.with_suffix('.tmp').exists()
  again = BumpStore(store.path)
  assert again.entries == sorted(store.entries, key=lambda e: -e['count'])
  assert json.loads(store.path.read_text())['version'] == 1


def test_save_failure_is_reported_not_raised(tmp_path):
  blocker = tmp_path / 'file'
  blocker.write_text('x')
  store = BumpStore(blocker / 'bumps.json')
  assert store.observe(place(), crossing(), NOW) is not None
  assert store.save() is False


@pytest.mark.parametrize('content', [b'', b'{', b'[]', b'null', b'{"bumps": 3}', b'\xff\xfe\x00', b'{"bumps": [1, "x", null, {}]}', b'[' * 100000,
                                     b'{"bumps": [{"lat": NaN}]}'])
def test_corrupt_file_is_an_empty_store(tmp_path, content):
  path = tmp_path / 'bumps.json'
  path.write_bytes(content)
  store = BumpStore(path)
  assert store.entries == []
  observed = store.observe(place(), crossing(), NOW)
  assert observed is not None and observed['count'] == 1


def test_oversized_file_is_an_empty_store(tmp_path, store):
  store.observe(place(), crossing(), NOW)
  store.save()
  good = store.path.read_text()
  assert len(read_entries(store.path)) == 1
  store.path.write_text(good + ' ' * MAX_BYTES)
  assert read_entries(store.path) == []


def test_directory_or_missing_path_is_an_empty_store(tmp_path):
  assert BumpStore(tmp_path).entries == []
  assert BumpStore(tmp_path / 'nothing' / 'bumps.json').entries == []


VALID = {'lat': 39.0, 'lon': -76.0, 'heading': 90.0, 'count': 2, 'misses': 1, 'streak': 1, 'first': 1_765_000_000, 'last': 1_765_086_400,
         'speeds': [8.0, 4.9], 'reach': [150.0, 80.0], 'fork': None, 'clear': 0, 'beside': [None, None], 'uses': 0}


@pytest.mark.parametrize('patch', [{'lat': 91.0}, {'lon': '1'}, {'heading': 361.0}, {'count': 0}, {'count': True}, {'count': 2.0}, {'misses': 3},
                                   {'misses': -1}, {'streak': 2}, {'first': -1}, {'last': 1_764_000_000}, {'speeds': []}, {'speeds': [8.0] * 6},
                                   {'speeds': [3.0]}, {'speeds': [9.5]}, {'speeds': 8.0}, {'extra': 1}, {'lat': float('nan')},
                                   {'reach': []}, {'reach': [RANGE_M + 0.1]}, {'reach': [-1.0]}, {'reach': [9.0] * 6}, {'reach': 150.0},
                                   {'fork': -1.0}, {'fork': RANGE_M + 1}, {'fork': '3'}, {'clear': -1}, {'clear': FORK_CLEAR * FORK_USES_MAX + 1},
                                   {'uses': -1}, {'uses': FORK_USES_MAX + 1}, {'uses': True},
                                   {'clear': 1.0}, {'lat': 10 ** 400}, {'first': 10 ** 400}, {'speeds': [10 ** 400]},
                                   {'reach': [10 ** 400]}, {'fork': 10 ** 400}, {'count': 10 ** 400},
                                   {'beside': None}, {'beside': [None]}, {'beside': [None, None, None]}, {'beside': [5.9, None]},
                                   {'beside': [None, 12.1]}, {'beside': [None, '8']}, {'beside': [None, 10 ** 400]}])
def test_invalid_entries_are_dropped_on_load(tmp_path, patch):
  assert normalize_entry(dict(VALID)) == VALID
  with pytest.raises(ValueError):
    normalize_entry({**VALID, **patch})
  path = tmp_path / 'bumps.json'
  path.write_text(json.dumps({'version': 1, 'bumps': [{**VALID, **patch}, VALID]}))
  assert BumpStore(path).entries == [VALID]


def test_missing_key_is_invalid():
  with pytest.raises(ValueError):
    normalize_entry({k: v for k, v in VALID.items() if k != 'streak'})


def test_entry_without_the_newer_fields_loads_with_their_defaults(tmp_path):
  old = {k: v for k, v in VALID.items() if k not in ('reach', 'fork', 'clear', 'beside')}
  assert normalize_entry(old) == {**old, 'reach': [RANGE_M], 'fork': None, 'clear': 0, 'beside': [None, None], 'uses': 0}
  path = tmp_path / 'bumps.json'
  path.write_text(json.dumps({'version': 1, 'bumps': [old]}))
  assert reach(BumpStore(path).entries[0]) == RANGE_M


def test_digits_without_end_are_an_invalid_entry_not_an_error(tmp_path):
  path = tmp_path / 'bumps.json'
  path.write_text('{{"version":1,"bumps":[{},{}]}}'.format(json.dumps(VALID).replace('39.0', '9' * 400), json.dumps(VALID)))
  assert BumpStore(path).entries == [VALID]
  # Past the length at which the parser itself gives up on an integer: still one bad entry, not an unreadable file.
  path.write_text('{{"version":1,"bumps":[{},{}]}}'.format(json.dumps(VALID).replace('39.0', '9' * 5000), json.dumps(VALID)))
  assert BumpStore(path).entries == [VALID]


def test_entry_cap_evicts_the_stalest_unconfirmed(store):
  keeper = store.observe(place(-1000), crossing(), NOW)
  store.observe(place(-1000), crossing(), NOW + DAY)
  for i in range(MAX_ENTRIES - 1):
    store.observe(place(i * 100), crossing(), NOW + 2 * DAY + i)
  assert len(store.entries) == MAX_ENTRIES
  newest = store.observe(place(-5000), crossing(), NOW + 3 * DAY)
  assert len(store.entries) == MAX_ENTRIES
  assert keeper in store.entries and newest in store.entries
  # The first single crossing, the oldest of them, made room.
  assert store.match(*place(0)) is None and store.match(*place(100)) is not None
  assert store.save() and os.path.getsize(store.path) < MAX_BYTES // 4
  assert len(BumpStore(store.path).entries) == MAX_ENTRIES


def test_file_with_too_many_entries_loads_the_cap(tmp_path):
  path = tmp_path / 'bumps.json'
  path.write_text(json.dumps({'bumps': [{**VALID, 'lat': 39.0 + i * 0.001} for i in range(MAX_ENTRIES + 50)]}))
  assert len(BumpStore(path).entries) == MAX_ENTRIES


def test_nothing_is_forgotten_because_of_the_date(store):
  # A clock that is wrong for a day must not be able to empty the memory: only passes without a hump remove one.
  store.observe(place(0), crossing(), NOW)
  store.observe(place(500), crossing(), NOW + 10 * DAY)
  store.observe(place(1000), crossing(), NOW + 4000 * DAY)
  store.observe(place(1500), crossing(), NOW - 1000 * DAY)
  assert len(store.entries) == 4


@pytest.mark.parametrize('now', [0, 1_000_000, float('nan'), None, 'now'])
def test_unset_clock_neither_learns_nor_expires(store, now):
  store.observe(place(), crossing(), NOW)
  assert store.observe(place(500), crossing(), now) is None
  assert len(store.entries) == 1


@pytest.mark.parametrize('fix', [None, (), (91.0, 0.0, 0.0), (0.0, 181.0, 0.0), ('a', 'b', 'c'), (39.0, -76.0, float('nan'))])
def test_observe_rejects_unusable_fixes(store, fix):
  assert store.observe(fix, crossing(), NOW) is None
  assert store.entries == []


def drive_by(store, t, *, heading=90.0, left=0.0, speed=8.0, start=-60.0, end=60.0, felt_at=None, now=NOW):
  """One fix every 0.8 m past the stored point; returns the next free monotonic time and whether the store changed."""
  changed = False
  metres = start
  while metres <= end:
    lat, lon = move(*ORIGIN, heading, metres, left)
    changed |= store.visit(lat, lon, heading, speed, t)
    if felt_at is not None and metres >= felt_at:
      store.observe(place(), crossing(), now)
      felt_at = None
    metres += 0.8
    t += 0.1
  return t + 100.0, changed


def test_pass_without_a_hump_is_a_miss_and_misses_drop_the_entry(store):
  store.observe(place(), crossing(), NOW)
  entry = store.observe(place(), crossing(), NOW + DAY)
  t, changed = drive_by(store, 0.0)
  assert changed and entry['misses'] == 1 and entry['streak'] == 1
  t, _ = drive_by(store, t)
  assert entry['misses'] == 2 and entry in store.entries   # two misses against two crossings: kept
  t, changed = drive_by(store, t)
  assert changed and store.entries == []                   # the third exceeds the count


def test_false_learn_goes_after_two_clean_passes(store):
  store.observe(place(), crossing(), NOW)
  t, _ = drive_by(store, 0.0)
  assert len(store.entries) == 1
  drive_by(store, t)
  assert store.entries == []


def test_pass_with_the_hump_felt_is_not_a_miss(store):
  entry = store.observe(place(), crossing(), NOW)
  _, changed = drive_by(store, 0.0, felt_at=6.0, now=NOW + DAY)
  assert not changed and entry['count'] == 2 and entry['misses'] == 0


def test_removed_hump_goes_after_a_streak_of_misses_whatever_its_count(store):
  for day in range(10):
    entry = store.observe(place(), crossing(), NOW + day * DAY)
  t = 0.0
  for _ in range(MISS_STREAK - 1):
    t, _ = drive_by(store, t)
  assert entry in store.entries and entry['misses'] == entry['streak'] == MISS_STREAK - 1
  # Feeling it again clears the streak, not the lifetime misses.
  t, _ = drive_by(store, t, felt_at=6.0, now=NOW + 20 * DAY)
  assert entry['streak'] == 0 and entry['misses'] == MISS_STREAK - 1 and entry['count'] == 11
  for _ in range(MISS_STREAK - 1):
    t, _ = drive_by(store, t)
  assert entry in store.entries
  drive_by(store, t)
  assert store.entries == []


@pytest.mark.parametrize('how', [{'heading': 270.0, 'start': 60.0, 'end': -60.0}, {'left': 30.0}, {'left': -12.0}, {'speed': 2.5}, {'end': -3.0},
                                 {'heading': 130.0}, {'start': 5.0}])
def test_not_a_pass(store, how):
  # Opposite direction, a parallel street, too far to the side, walking pace, stopping short, crossing at an angle, joining after the point.
  entry = store.observe(place(), crossing(), NOW)
  if 'heading' in how and how['heading'] == 270.0:
    t = 0.0
    for metres in range(60, -61, -1):
      store.visit(*move(*ORIGIN, 90.0, metres), 270.0, 8.0, t)
      t += 0.1
  else:
    drive_by(store, 0.0, **how)
  store.visit(*move(*ORIGIN, 90.0, 500.0), 90.0, 8.0, 1000.0)
  assert entry['misses'] == 0 and entry in store.entries and not store.visits


def test_turning_off_before_the_point_is_not_a_miss(store):
  entry = store.observe(place(), crossing(), NOW)
  t = 0.0
  for metres in range(-60, -4):
    store.visit(*move(*ORIGIN, 90.0, metres), 90.0, 8.0, t)
    t += 0.1
  corner = move(*ORIGIN, 90.0, -4.0)
  for metres in range(80):
    store.visit(*move(*corner, 180.0, metres), 180.0, 8.0, t)
    t += 0.1
  assert entry['misses'] == 0 and not store.visits


def test_visit_ignores_garbage(store):
  store.observe(place(), crossing(), NOW)
  assert store.visit(float('nan'), 0.0, 0.0, 8.0, 0.0) is False
  assert store.visit(None, 0.0, 0.0, 8.0, 0.0) is False


# --- the host object ----------------------------------------------------------------------------------------------------------

class Car:
  """Drives straight lines through a BumpMemory: 20 Hz cycles, a fix every other cycle, the hump HUMP_AT metres in."""

  def __init__(self, path):
    self.path = path
    self.memory = BumpMemory(path)
    self.mono = 1000.0
    self.now = NOW

  def drive(self, *, speed=8.0, distance=320.0, heading=90.0, left=0.0, start=0.0, humps=(TALL,), hump_at=HUMP_AT, gps=None, accuracy=1.5,
            cruise=30.0, new_day=True, path=None, pose=None, gas=None, profile=None, road=None, gps_every=2, **flags):
    """Returns one (metres to the hump, ceiling, memory) row per cycle. gps(s, fix) may replace or drop each fix; path(s) gives
    (lat, lon, heading) for a road that is not straight; pose(s) may answer 'bad' (invalid sample) or 'dead' (no new sample);
    gas(s) says when the driver is on the pedal."""
    flags = {'long_active': True, 'gas_pressed': False, 'brake_pressed': False, 'standstill': False, **flags}
    rows, fix, pose_t = [], None, None
    if profile is None:
      profile = [table(hump_at + i * 30.0, height) for i, height in enumerate(humps)]
    for i, (t, s, v, q, p, az, steer) in enumerate(pose_stream(speed, distance, profile=profile, **(road or {}))):
      mono = self.mono + t
      if i % gps_every == 0:
        lat, lon, course = (*move(*ORIGIN, heading, start + s, left), heading) if path is None else path(s)
        fix = (lat, lon, course, v, accuracy, mono - 0.02)
        if gps is not None:
          fix = gps(s, fix)
      state = None if pose is None else pose(s)
      if state == 'bad':
        q = p = az = float('nan')
      if state != 'dead' or pose_t is None:
        pose_t = mono - 0.03
      if gas is not None:
        flags['gas_pressed'] = bool(gas(s))
      ceiling = self.memory.update(now=self.now + t, mono=mono, fix=fix, v_ego=v, steering_deg=steer, pitch_rate=q, roll_rate=p,
                                   vertical_accel=az, cruise_mps=cruise, pose_t=pose_t, **flags)
      rows.append((hump_at - s, ceiling, self.memory.crossing))
    self.mono += t + 300.0
    if new_day:
      self.now += DAY
    return rows

  def learn(self, passes=2, **how):
    for _ in range(passes):
      self.drive(long_active=False, **how)
    return self.memory.store.entries


@pytest.fixture
def car(tmp_path):
  return Car(tmp_path / 'bumps.json')


def issued(rows):
  return [(d, c) for d, c, _ in rows if c is not None]


def test_single_crossing_never_slows_the_car(car):
  assert issued(car.drive()) == []
  entries = car.memory.store.entries
  assert len(entries) == 1 and entries[0]['count'] == 1
  # The second pass teaches, and still is not slowed: the hump was not active when the car approached.
  assert issued(car.drive()) == []
  assert entries[0]['count'] == 2
  assert issued(car.drive())


def test_learning_runs_without_engagement_and_under_the_pedals(car):
  car.drive(long_active=False, gas_pressed=True)
  car.drive(long_active=False, brake_pressed=True)
  entry, = car.memory.store.entries
  assert is_active(entry) and target_speed(entry) / MPH == pytest.approx(10.9, abs=0.1)
  assert abs(distance_m(entry['lat'], entry['lon'], *move(*ORIGIN, 90.0, HUMP_AT + LENGTH / 2)) - POSE_LATENCY * 8.0) < 1.5


def envelope(d, target, v=8.0):
  """What the memory should say d metres before the start of the hump to a car doing v: the approach curve read ahead by the
  response time, never under the comfort speed, and never more than CEILING_STEP under the car."""
  return max(target, approach_ceiling(d + LENGTH / 2 - v * RESPONSE_S, target), v - CEILING_STEP)


def test_ceiling_envelope_on_approach(car):
  entry, = car.learn(hump_at=260.0, distance=380.0)
  assert reach(entry) == RANGE_M                    # both learning passes ran straight at it for longer than the range
  target = target_speed(entry)
  rows = car.drive(hump_at=260.0, distance=380.0)
  got = issued(rows)
  reported = next(d for d, _, crossing in rows if crossing is not None)
  assert got[0][0] == pytest.approx(RANGE_M, abs=3.0)
  assert all(c >= target for _, c in got)
  assert all(a >= b for (_, a), (_, b) in zip(got, got[1:], strict=False))    # monotonic in distance
  for d, c in got:
    assert c == pytest.approx(envelope(d, target), abs=0.35)
  # This car never slows (the test drives it at a fixed 8 m/s), so near the hump the ceiling waits one step under it.
  assert all(c == 8.0 - CEILING_STEP for d, c in got if d < ARRIVE_M - LENGTH / 2 - 2)
  # Held over the hump, released the cycle it is felt, and not picked up again while driving away.
  assert got[-1][0] > reported
  assert all(c is None for d, c, _ in rows if d <= reported)
  assert -PAST_M < reported < 0


def test_slow_car_is_held_at_the_comfort_speed(car):
  entry, = car.learn()
  target = target_speed(entry)
  got = issued(car.drive(speed=5.2, cruise=5.4))     # already about there: 11.6 mph against 10.9
  assert got and all(c == target for d, c in got if d < 0)


@pytest.mark.parametrize('speed', [8.0, 12.0, 16.0])
def test_ceiling_is_never_more_than_a_step_under_the_car(car, speed):
  # However late it shows up: here the GPS comes back 30 m before the hump with the car well above the envelope.
  entry, = car.learn()
  rows = car.drive(speed=speed, gps=lambda s, fix: fix if s > HUMP_AT - 30 else None)
  got = issued(rows)
  assert got and got[0][0] < 30
  assert all(c >= speed - CEILING_STEP - 1e-9 for _, c in got)
  assert approach_ceiling(got[0][0] + LENGTH / 2 - speed * RESPONSE_S, target_speed(entry)) < speed - CEILING_STEP


def test_removed_hump_releases_twelve_metres_past_and_is_forgotten(car):
  entry, = car.learn()
  target = target_speed(entry)
  rows = car.drive(humps=())
  got = issued(rows)
  assert got[-1][1] == max(target, 8.0 - CEILING_STEP)
  assert got[-1][0] + LENGTH / 2 == pytest.approx(-PAST_M, abs=1.5)
  assert entry['misses'] == 1
  car.drive(humps=())
  assert issued(car.drive(humps=()))
  assert car.memory.store.entries == []
  assert issued(car.drive(humps=())) == []


def test_opposite_direction_is_not_matched(car):
  car.learn()
  assert issued(car.drive(heading=270.0, start=-2 * HUMP_AT, humps=())) == []
  assert issued(car.drive(humps=()))


@pytest.mark.parametrize('left', (30.0, -30.0, 19.0, 15.0, 12.0, -12.0, 8.0, -8.0))
def test_parallel_road_is_not_matched_and_does_not_count_against_the_hump(car, left):
  # A service road, a frontage lane, the next aisle: same direction, a few metres over, at any speed.
  entry, = car.learn()
  for speed in (8.0, 20.0):
    assert issued(car.drive(left=left, humps=(), speed=speed, cruise=40.0)) == []
  assert entry['misses'] == 0 and reach(entry) == RANGE_M


@pytest.mark.parametrize('left', (4.0, -4.0))
def test_next_lane_of_the_same_road_is_matched(car, left):
  car.learn()
  assert issued(car.drive(left=left))
  assert abs(left) < CORRIDOR_M


def corner(before, towards=0.0):
  """A road that comes in heading `towards` and turns onto the hump's street `before` metres ahead of the start of the hump."""
  turn = HUMP_AT - before
  def path(s):
    if s >= turn:
      return (*move(*ORIGIN, 90.0, s), 90.0)
    return (*move(*move(*ORIGIN, 90.0, turn), towards, s - turn), towards)
  return path


def turn_off(before, towards=0.0):
  """The hump's street as far as `before` metres ahead of the hump, then a turn away from it."""
  turn = HUMP_AT - before
  def path(s):
    if s < turn:
      return (*move(*ORIGIN, 90.0, s), 90.0)
    return (*move(*move(*ORIGIN, 90.0, turn), towards, s - turn), towards)
  return path


def test_hump_after_a_corner_is_only_slowed_for_after_the_corner(car):
  # Learned coming round a corner 60 m before it: nothing is known about the line of the street beyond that corner.
  entry, = car.learn(path=corner(60.0))
  assert reach(entry) == pytest.approx(60 + LENGTH / 2, abs=4.0)
  got = issued(car.drive(path=corner(60.0)))
  assert got and got[0][0] == pytest.approx(60.0, abs=4.0)
  # Someone coming straight down the street from farther back gets the same: the memory has never seen that run end at the hump.
  assert issued(car.drive())[0][0] == pytest.approx(60.0, abs=4.0)


def fork(before, degrees):
  """The hump's street as far as `before` metres ahead of the hump, then a road leaving it at an angle to the left."""
  return turn_off(before, towards=90.0 - degrees)


def noisy(sigma, seed, correlation_m=30.0, jump_at=(), jump_m=0.0, heading_sigma=0.0):
  """GPS error to the side: a slow wander of sigma metres, and a one-fix jump at each of the given distances."""
  rng = random.Random(seed)
  wander = 0.0
  previous = None
  jumps = sorted(jump_at)

  def gps(s, fix):
    nonlocal wander, previous
    step = 0.0 if previous is None else abs(s - previous)
    previous = s
    keep = math.exp(-step / correlation_m)
    wander = keep * wander + math.sqrt(max(0.0, 1 - keep * keep)) * rng.gauss(0, sigma)
    x = wander
    if jumps and s >= jumps[0]:
      jumps.pop(0)
      x += jump_m
    return (*move(fix[0], fix[1], fix[2], 0.0, x), (fix[2] + rng.gauss(0, heading_sigma)) % 360, *fix[3:])
  return gps


def flips(rows):
  return sum((a[1] is None) != (b[1] is None) for a, b in zip(rows, rows[1:], strict=False))


def test_turning_off_before_the_hump_is_remembered(car):
  # A hump on a side street straight ahead of a bend: learned going straight on, then the car takes the bend.
  entry, = car.learn()
  assert reach(entry) == RANGE_M
  first = issued(car.drive(path=turn_off(80.0), humps=()))
  assert first[0][0] > 150 and first[-1][0] == pytest.approx(76.0, abs=6.0)      # slowed until just after the turn, this once
  assert entry['fork'] == pytest.approx(70.0, abs=4.0) and reach(entry) == entry['fork'] and entry['misses'] == 0
  for _ in range(3):
    assert issued(car.drive(path=turn_off(80.0), humps=())) == []                # and not again
  assert entry['misses'] == 0 and entry['count'] == 2
  # Turned off four times: the fork is kept for FORK_CLEAR crossings for each of them.
  assert entry['uses'] == FORK_USES_MAX and fork_clear_needed(entry) == FORK_CLEAR * FORK_USES_MAX
  # Going straight on still slows, from where the two roads part,
  for done in range(1, fork_clear_needed(entry)):
    got = issued(car.drive())
    assert got[0][0] == pytest.approx(70.0 - LENGTH / 2, abs=5.0) and entry['clear'] == done
  # and once straight on has been the way that many times in a row, from the full distance again.
  car.drive()
  assert entry['fork'] is None and reach(entry) == RANGE_M
  assert issued(car.drive())[0][0] > 150


def test_mixed_use_of_a_bend_never_slows_the_through_road_again(car):
  # The same bend 30 m before the hump, taken on every other trip.
  entry, = car.learn()
  assert issued(car.drive(path=turn_off(30.0), humps=()))          # the first time is the only time
  for _ in range(8):
    assert issued(car.drive(path=turn_off(30.0), humps=())) == []
    got = issued(car.drive())                                       # straight on: a late, gentle ceiling and no more
    assert got and got[0][0] < 20.0
  assert entry['fork'] == pytest.approx(20.0, abs=4.0) and entry['misses'] == 0 and entry in car.memory.store.entries
  # Straight on FORK_CLEAR times in a row, with no turning off in between, brings the full approach back: a fork this close
  # costs the hump's own street its slowdown, so it is not kept longer for being used often.
  assert fork_clear_needed(entry) == FORK_CLEAR
  for _ in range(fork_clear_needed(entry) - 1):                 # the last straight pass above was the first of them
    assert entry['fork'] is not None
    car.drive()
  assert entry['fork'] is None and issued(car.drive())[0][0] > 150


def test_turn_off_used_every_few_days_is_not_forgotten_in_between(car):
  # The bend 80 m before the hump, taken on every sixth trip. Learned once, it is forgotten after FORK_CLEAR straight passes
  # and the bend is slowed for a second time; learned twice it is kept twice as long, and the bend is left alone from then on.
  entry, = car.learn()
  slowed = []
  for _ in range(4):
    slowed.append(bool(issued(car.drive(path=turn_off(80.0), humps=()))))
    for _ in range(5):
      assert issued(car.drive())[-1][0] < 0                      # the hump's own street is slowed for on every one of them
  assert slowed == [True, True, False, False]
  assert entry['fork'] == pytest.approx(70.0, abs=4.0) and entry['uses'] == FORK_USES_MAX and entry['misses'] == 0


@pytest.mark.parametrize('turn_at,kept', [(55.0, FORK_CLEAR), (75.0, FORK_CLEAR * FORK_USES_MAX)])
def test_turn_off_used_often_is_kept_longer_only_where_the_hump_street_is_still_slowed_in_full(car, turn_at, kept):
  # A turn 55 m before the hump is remembered 45 m out: the hump's own street would be taken faster for as long as it is
  # kept, so FORK_CLEAR straight passes forget it however often it was used. One 75 m before (65 m out) costs that street
  # nothing and is kept FORK_CLEAR times longer for each use.
  entry, = car.learn()
  for _ in range(FORK_USES_MAX):
    car.drive(path=turn_off(turn_at), humps=())
  assert entry['fork'] == pytest.approx(turn_at - 10.0, abs=4.0) and entry['uses'] == FORK_USES_MAX
  assert fork_clear_needed(entry) == kept
  for _ in range(kept):
    assert entry['fork'] is not None
    car.drive()
  assert entry['fork'] is None and issued(car.drive())[0][0] > 150


def test_one_turn_much_nearer_the_hump_does_not_inherit_the_uses_of_a_turn_off_farther_out(car):
  # The bend 150 m before the hump was taken FORK_USES_MAX times. One turn 80 m before it is another place, seen once: it is
  # forgotten after FORK_CLEAR straight passes like any other fork seen once, not after FORK_CLEAR * FORK_USES_MAX.
  entry, = car.learn()
  for _ in range(FORK_USES_MAX):
    car.drive(path=turn_off(150.0), humps=())
  assert entry['fork'] == pytest.approx(140.0, abs=4.0) and fork_clear_needed(entry) == FORK_CLEAR * FORK_USES_MAX
  car.drive(path=turn_off(80.0), humps=())
  assert entry['fork'] == pytest.approx(70.0, abs=4.0) and entry['uses'] == 1 and fork_clear_needed(entry) == FORK_CLEAR
  for _ in range(FORK_CLEAR):
    assert entry['fork'] is not None
    car.drive()
  assert entry['fork'] is None and issued(car.drive())[0][0] > 150


def test_turn_off_too_close_to_slow_after_is_forgotten_as_fast_however_often_it_was_used(car):
  # A turn 20 m before the hump leaves no room to slow for the hump after it, so remembering it costs the hump's own street
  # its ceiling: FORK_CLEAR straight passes in a row bring that back, whatever the number of times the turn was taken.
  entry, = car.learn()
  for _ in range(FORK_USES_MAX + 2):
    car.drive(path=turn_off(20.0), humps=())
  assert entry['fork'] < REACH_MIN and entry['uses'] == FORK_USES_MAX
  for _ in range(FORK_CLEAR):
    assert entry['fork'] is not None and issued(car.drive()) == []
  assert entry['fork'] is None and issued(car.drive())[0][0] > 150


FORKS = [(150.0, 4.0), (120.0, 5.0), (120.0, 8.0), (80.0, 12.0), (60.0, 20.0), (200.0, 3.0), (200.0, 5.0), (60.0, 8.0), (30.0, 15.0)]
# Roads that part in the last 30 m and go by 6-10 m beside the stored point (not 12 m or 35 degrees off before it, and not
# over it), and turns in the last 15 m.
FORKS += [(28.0, 12.0), (20.0, 16.0), (14.0, 25.0), (8.0, 34.0), (15.0, 90.0), (10.0, 60.0)]


@pytest.mark.parametrize('before,degrees', FORKS)
def test_fork_is_learned_in_one_pass_and_the_through_road_left_alone(car, before, degrees):
  # The through road leaves the hump's street at a small angle. It may go by 8-12 m beside the hump (never 12 m off, never 35
  # degrees off) or end up well clear of it; either way the first pass cannot tell the two roads apart, and every later one can.
  entry, = car.learn()
  through = {'path': fork(before, degrees), 'humps': (), 'speed': 11.0, 'distance': 420.0}
  assert len(issued(car.drive(**through))) > 100
  left_corridor_at = before - CORRIDOR_M / math.tan(math.radians(degrees))
  assert entry['fork'] == pytest.approx(max(0.0, left_corridor_at - 10.0), abs=4.0) and entry['misses'] == 0
  beside = before * math.tan(math.radians(degrees))
  assert (entry['beside'] != [None, None]) is (beside <= EXIT_M)
  for _ in range(5):
    assert len(issued(car.drive(**through))) <= 2
  assert entry['misses'] == 0 and entry in car.memory.store.entries and car.memory._pending == {}
  # The hump's own street: slowed from where the roads part, when that leaves room to slow at all,
  got = issued(car.drive())
  if entry['fork'] >= REACH_MIN:
    assert got[0][0] == pytest.approx(entry['fork'] - LENGTH / 2, abs=4.0) and got[-1][0] < 0
  else:
    assert got == []
  # and from the full distance again once it has been the way enough times in a row (FORK_CLEAR for a fork too close to slow
  # after, more for one that keeps being used).
  assert fork_clear_needed(entry) == (FORK_CLEAR if entry['fork'] < FORK_KEEP_M else FORK_CLEAR * FORK_USES_MAX)
  for _ in range(fork_clear_needed(entry) - 1):
    car.drive()
  assert entry['fork'] is None and issued(car.drive())[0][0] > 150


@pytest.mark.parametrize('crawl', [1.5, 2.0, 2.5, 2.9, 5.0])
def test_turn_off_taken_slowly_is_remembered_too(car, crawl):
  # Into a driveway, or round a tight corner: down to a crawl 60 m before the hump, the turn 40 m before it. Under 2 m/s the
  # GPS gives no course: the approach is still followed by position.
  entry, = car.learn()
  slow_from = (HUMP_AT - 60.0) / 8.0
  how = {'path': turn_off(40.0), 'humps': (), 'speed': lambda t: 8.0 if t < slow_from else crawl, 'distance': 300.0}
  assert issued(car.drive(**how))
  assert entry['fork'] == pytest.approx(30.0, abs=4.0)
  for _ in range(4):
    assert [d for d, _ in issued(car.drive(**how)) if d > 32.0] == []
  assert entry['misses'] == 0


def test_turning_round_before_the_hump_is_remembered(car):
  # A U-turn 60 m before the hump, and back along the same road: never 15 m to the side of the line, only farther and
  # farther back along it.
  entry, = car.learn()
  back = {'path': turn_off(60.0, towards=270.0), 'humps': (), 'distance': 280.0}
  assert issued(car.drive(**back))
  assert entry['fork'] == pytest.approx(50.0, abs=4.0)
  assert issued(car.drive(**back)) == []


def test_pulling_over_beside_the_road_before_the_hump_is_not_a_fork(car):
  # Off the line 40 m before the hump and to a crawl in a bay 10 m to the side: pointing elsewhere, but never seen anywhere
  # else. Minutes later the car is back on the road and goes over the hump.
  entry, = car.learn()
  turn = (HUMP_AT - 40.0) / 8.0
  car.drive(path=turn_off(40.0), humps=(), distance=HUMP_AT - 40.0 + 10.6,
            speed=lambda t: 8.0 if t < turn else 2.5 if t < turn + 2.0 else 0.4)
  assert entry['fork'] is None and len(car.memory._pending) == 1          # noted, and not believed
  assert issued(car.drive())[0][0] > 150
  assert entry['fork'] is None and car.memory._pending == {}                # nor a minute and more later


def _aisle(before=40.0, side=10.0):
  """Off the line `before` m ahead of the hump, `side` m across, then on along a parking aisle parallel to the road."""
  turn = HUMP_AT - before
  corner = move(*ORIGIN, 90.0, turn)
  def path(s):
    if s < turn:
      return (*move(*ORIGIN, 90.0, s), 90.0)
    if s < turn + side:
      return (*move(*corner, 0.0, s - turn), 0.0)
    return (*move(*move(*corner, 0.0, side), 90.0, s - turn - side), 90.0)
  return path


def test_rolling_along_an_aisle_beside_the_road_before_the_hump_is_not_a_fork(car):
  # As above with the GPS course alive (2.5 m/s): the leaving is waited on and settled, and not believed, because the car was
  # never seen elsewhere: never 15 m off the line, never 20 m back, never past the hump.
  entry, = car.learn()
  turn = (HUMP_AT - 40.0) / 8.0
  car.drive(path=_aisle(), humps=(), distance=HUMP_AT - 40.0 + 10.0 + 28.0, speed=lambda t: 8.0 if t < turn else 2.5)
  assert entry['fork'] is None and len(car.memory._pending) == 1
  assert issued(car.drive())[0][0] > 150
  assert entry['fork'] is None and car.memory._pending == {}


def _ramp(points):
  """speed(t) through (t, v) points, linear in between, the last value after."""
  def speed(t):
    for (t0, v0), (t1, v1) in zip(points, points[1:], strict=False):
      if t0 <= t < t1:
        return v0 + (v1 - v0) * (t - t0) / (t1 - t0)
    return points[-1][1]
  return speed


AT_TURN = (HUMP_AT - 40.0) / 8.0     # the car reaches a turn 40 m before the hump at 8 m/s


def test_turn_off_after_a_stop_sign_is_remembered(car):
  # A stop sign where the roads part, 40 m before the hump: 5 s stopped (no GPS course), then the turn.
  entry, = car.learn()
  how = {'path': turn_off(40.0), 'humps': (), 'distance': 260.0,
         'speed': _ramp([(0, 8.0), (AT_TURN - 1.0, 8.0), (AT_TURN + 1.0, 0.0), (AT_TURN + 6.0, 0.0), (AT_TURN + 9.0, 6.0)])}
  car.drive(**how)
  assert entry['fork'] == pytest.approx(30.0, abs=4.0)
  assert [d for d, _ in issued(car.drive(**how)) if d > 32.0] == []


def test_turn_off_then_a_long_red_light_is_remembered(car):
  # Off the line 40 m before the hump, 30 m along the other road, then 70 s at a red light: the leaving is settled while the
  # car stands, before it would expire.
  entry, = car.learn()
  how = {'path': turn_off(40.0), 'humps': (), 'distance': 260.0,
         'speed': _ramp([(0, 8.0), (AT_TURN + 3.0, 8.0), (AT_TURN + 4.5, 0.0), (AT_TURN + 74.5, 0.0), (AT_TURN + 76.5, 8.0)])}
  car.drive(**how)
  assert entry['fork'] == pytest.approx(32.0, abs=4.0)
  assert issued(car.drive(**how)) == []


def roundabout(radius, before):
  """Half way round a roundabout to its exit onto the hump's street, `before` metres ahead of the hump, on past that exit
  for another quarter and out by the next one."""
  centre = move(*ORIGIN, 90.0, HUMP_AT - before, radius)
  half, quarter = math.pi * radius, math.pi * radius / 2
  def path(s):
    if s - half <= quarter:
      heading = 90.0 - math.degrees((s - half) / radius)
      return (*move(*centre, heading + 90.0, radius), heading % 360)
    return (*move(*move(*centre, 90.0, radius), 0.0, s - half - quarter), 0.0)
  return path


@pytest.mark.parametrize('radius,before', [(12.0, 20.0), (15.0, 30.0), (10.0, 14.0)])
def test_staying_on_a_roundabout_past_the_exit_with_the_hump_is_learned_in_one_pass(car, radius, before):
  # Going round, the car is on the hump's line and heading its way for 1.2 radii of the circle: under 20 m of approach, and
  # then away by its heading, which no GPS error on a road alongside can look like.
  entry, = car.learn()
  around = {'path': roundabout(radius, before), 'humps': (), 'speed': 7.0, 'distance': 1.5 * math.pi * radius + 120.0}
  assert issued(car.drive(**around))
  assert entry['fork'] is not None and entry['fork'] < before and entry['misses'] == 0
  for _ in range(3):
    assert issued(car.drive(**around)) == []
  assert entry['misses'] == 0 and entry['beside'] == [None, None]


@pytest.mark.parametrize('metres,fork', [(12.0, None), (26.0, 64.0)])
def test_gps_onto_the_line_for_a_moment_from_a_road_alongside_is_not_a_fork(car, metres, fork):
  # On a road 13 m to the side, with the fixes 8 m out toward the hump's road for 12 m: a short stretch on the line that ends
  # sideways and not by a turn is what GPS error looks like. (26 m of it is a road that joins the hump's and leaves it again.)
  entry, = car.learn()
  car.drive(left=13.0, humps=(), gps=lambda s, fix: (*move(*fix[:2], 90.0, 0.0, -8.0), *fix[2:]) if 100.0 <= s < 100.0 + metres else fix)
  assert entry['fork'] == (fork if fork is None else pytest.approx(fork, abs=4.0)) and entry['beside'] == [None, None] and entry['misses'] == 0


def test_road_that_parts_and_stays_close_alongside_is_a_fork_once_the_car_is_past_the_hump_on_it(car):
  # From 60 m before the hump on, the car is on a road 13 m to the left that stays there: off the hump's line, but never
  # 15 m off it and never farther back along it. It is seen to be elsewhere only by being past the hump, outside its corridor.
  entry, = car.learn()
  car.drive(humps=(), gps=lambda s, fix: (*move(*fix[:2], 90.0, 0.0, 13.0), *fix[2:]) if s >= HUMP_AT - 60.0 else fix)
  assert entry['fork'] == pytest.approx(52.0, abs=4.0) and entry['beside'] == [None, None] and entry['misses'] == 0


@pytest.mark.parametrize('off', [13.0, 50.0])
def test_burst_of_bad_fixes_on_a_pass_that_reaches_the_hump_teaches_nothing(car, off):
  # Three fixes in a row (0.3 s) well off the road 40 m before the hump, on every pass over it.
  entry, = car.learn()
  def bad(s, fix):
    return (*move(*fix[:2], 90.0, 0.0, off), *fix[2:]) if 160.0 <= s < 162.4 else fix
  for _ in range(3):
    assert flips(car.drive(gps=bad)) == 2
  assert entry['fork'] is None and entry['beside'] == [None, None] and entry['reach'] == [RANGE_M] * 5 and entry['count'] == 5
  assert car.memory._pending == {} and car.memory._approach == {}
  assert issued(car.drive())[0][0] > 150


@pytest.mark.parametrize('off,seconds', [(16.0, 2.0), (30.0, 3.0), (30.0, 12.0)])
def test_gps_gone_astray_for_seconds_on_a_pass_that_reaches_the_hump_is_no_fork(car, off, seconds):
  # Seconds of fixes far off the road before the hump, which is then crossed: the car never left, and no fork is remembered.
  # That one pass does measure a short run; the runs of the other passes outvote it.
  entry, = car.learn()
  car.drive()
  car.drive(speed=5.0, gps=lambda s, fix: (*move(*fix[:2], 90.0, 0.0, off), *fix[2:]) if 130.0 <= s < 130.0 + 5.0 * seconds else fix)
  assert entry['fork'] is None and entry['beside'] == [None, None] and entry['count'] == 4 and reach(entry) == RANGE_M
  car.drive(humps=(), long_active=False, distance=10.0)     # time for anything pending to be written
  assert entry['fork'] is None and car.memory._pending == {}
  assert issued(car.drive())[0][0] > 150


def test_leaving_taken_back_at_the_hump_is_not_a_use_of_the_fork(car):
  # GPS astray for twelve seconds with a fork already remembered: the leaving is written after ten (one more use, the count
  # of straight passes back to nothing), and all of it is taken back when the hump is felt.
  entry, = car.learn()
  entry['fork'], entry['clear'], entry['uses'] = 70.0, 1, 2
  seen = []
  def gps(s, fix):
    seen.append((entry['clear'], entry['uses']))
    return (*move(*fix[:2], 90.0, 0.0, 30.0), *fix[2:]) if 130.0 <= s < 190.0 else fix
  car.drive(speed=5.0, gps=gps)
  assert (0, 3) in seen and (entry['fork'], entry['clear'], entry['uses']) == (70.0, 2, 2)


def test_gps_astray_and_back_on_a_pass_that_cannot_feel_the_hump_is_no_fork(car):
  # Fixes 30 m off the road for three seconds, then back on it and on over the hump with the pose invalid there. Nothing is
  # felt that could take a remembered fork back, so none may be written: back on the line within ten seconds, it never left.
  entry, = car.learn()
  car.drive(speed=5.0, gps=lambda s, fix: (*move(*fix[:2], 90.0, 0.0, 30.0), *fix[2:]) if 130.0 <= s < 145.0 else fix,
            pose=lambda s: 'bad' if HUMP_AT - 20 < s < HUMP_AT + 20 else None)
  assert entry['fork'] is None and entry['misses'] == 0 and car.memory._pending == {}
  assert issued(car.drive())[0][0] > 150


def test_hump_felt_takes_back_a_leaving_noted_just_before_it(car):
  # Fixes 30 m off the road for four seconds, then 7 m off it (outside the hump's lane, so no new approach begins) through
  # the hump, which is felt seven seconds after the car seemed to leave: it did not leave.
  entry, = car.learn()
  def gps(s, fix):
    return (*move(*fix[:2], 90.0, 0.0, 30.0 if 175.0 <= s < 195.0 else 7.0 if 195.0 <= s < 215.0 else 0.0), *fix[2:])
  car.drive(speed=5.0, gps=gps)
  assert entry['count'] == 3 and entry['fork'] is None and car.memory._pending == {} and car.memory._written == {}
  assert issued(car.drive())[0][0] > 150


def test_hump_felt_without_gps_takes_back_a_leaving_noted_before_it(car):
  # Fixes 30 m off the road for two seconds, then none at all until 30 m past the hump, which is felt and cannot be placed;
  # the road bends 40 m past it, so the car is then seen elsewhere.
  entry, = car.learn()
  def gps(s, fix):
    return (*move(*fix[:2], 90.0, 0.0, 30.0), *fix[2:]) if 120.0 <= s < 136.0 else None if 136.0 <= s < HUMP_AT + 30.0 else fix
  car.drive(path=turn_off(-40.0), gps=gps, distance=360.0)
  assert entry['count'] == 2 and entry['misses'] == 0 and entry['fork'] is None and car.memory._pending == {}


@pytest.mark.parametrize('glitch', [lambda fix: (*move(*fix[:2], 90.0, 0.0, 7.0), *fix[2:]),
                                    lambda fix: (*fix[:2], fix[2] + 50.0, *fix[3:])])
def test_one_stray_fix_at_the_hump_on_a_pass_that_cannot_feel_it_teaches_nothing(car, glitch):
  # The pose is missing over the hump, and one fix there is 7 m to the side or points 50 degrees off.
  entry, = car.learn()
  for _ in range(3):
    car.drive(pose=lambda s: 'bad' if HUMP_AT - 20 < s < HUMP_AT + 20 else None,
              gps=lambda s, fix: glitch(fix) if HUMP_AT <= s < HUMP_AT + 0.7 else fix)
  assert entry['fork'] is None and entry['beside'] == [None, None] and entry['misses'] == 0
  assert issued(car.drive())[0][0] > 150


def test_turn_just_past_a_hump_that_was_not_felt_then_back_round_the_block_teaches_nothing(car):
  # The pose is invalid over the hump. The car turns left 6 m past the stored point, goes 80 m up that street and back west
  # along the next one: 80 m to the side of the hump's street, heading the other way, with the hump ahead of it again.
  entry, = car.learn()
  corner_at = HUMP_AT + LENGTH / 2 + 6.0
  def path(s):
    if s < corner_at:
      return (*move(*ORIGIN, 90.0, s), 90.0)
    if s < corner_at + 80.0:
      return (*move(*ORIGIN, 90.0, corner_at, s - corner_at), 0.0)
    return (*move(*ORIGIN, 90.0, 2 * corner_at + 80.0 - s, 80.0), 270.0)
  rows = car.drive(path=path, speed=6.0, distance=corner_at + 340.0, pose=lambda s: 'bad' if HUMP_AT - 20 < s < HUMP_AT + 20 else None)
  assert [c for d, c, _ in rows if d < -20.0 and c is not None] == []        # no ceiling once round the corner
  assert entry['fork'] is None and entry['misses'] == 0 and car.memory._pending == {} and car.memory._approach == {}
  assert issued(car.drive())[0][0] > 150


def test_a_few_fixes_to_the_side_at_the_stored_point_are_not_a_road_alongside(car):
  # The hump is gone. The car goes over where it was and round a corner 40 m on, with its fixes 7 m to the left for 9 m
  # from the stored point on (not the four fifths of the 12 m past it that it takes), or all the way (a road alongside).
  entry, = car.learn()
  def beside(metres):
    return lambda s, fix: (*move(*fix[:2], 90.0, 0.0, 7.0), *fix[2:]) if HUMP_AT + 1.0 <= s < HUMP_AT + 1.0 + metres else fix
  on = {'path': turn_off(-40.0), 'humps': (), 'distance': 340.0}
  car.drive(gps=beside(10.0), **on)
  assert entry['beside'] == [None, None] and entry['misses'] == 0
  car.drive(gps=beside(20.0), **on)
  assert lateral_limits(entry) == (-CORRIDOR_M, pytest.approx(3.5, abs=0.25)) and entry['misses'] == 0


def test_pass_over_the_stored_point_in_its_lane_is_a_miss_and_not_a_road_alongside_too(car):
  # The hump is gone. The car goes over where it was, in its lane, and its fixes are 7 m to the side from the next one on:
  # that pass is a miss already, and it is not a pass on some other road as well.
  entry, = car.learn()
  car.drive(humps=(), gps=lambda s, fix: (*move(*fix[:2], 90.0, 0.0, 7.0), *fix[2:]) if HUMP_AT + 3.0 <= s < HUMP_AT + 25.0 else fix)
  assert entry['misses'] == 1 and entry['beside'] == [None, None] and car.memory._pending == {}


def drift(s):
  return (*move(*ORIGIN, 90.0, s, 8.0 * min(1.0, max(0.0, (s - 120.0) / 40.0))), 90.0)


def test_pass_beside_the_hump_with_the_detector_blind_teaches_nothing(car):
  # 8 m to the side after starting on the hump's line, and the detector could not have felt anything there (pose invalid).
  entry, = car.learn()
  car.drive(path=drift, humps=(), speed=15 * MPH, distance=420.0, pose=lambda s: 'bad' if HUMP_AT - 30 < s < HUMP_AT + 20 else None)
  car.drive(humps=(), long_active=False, distance=10.0)     # time for anything pending to be written
  assert entry['beside'] == [None, None] and entry['fork'] is None


@pytest.mark.parametrize('road', [{'rough': 0.5}, {'rough': 0.3}])
def test_pass_beside_the_hump_on_rough_road_is_still_learned(car, road):
  # Rough road there: the detector weighs bumps and turns them down. 8 m to the side is beyond anything this GPS gets wrong
  # (p99.9 3.9 m), so the road alongside is learned all the same, on the side the car went by, and only that side.
  entry, = car.learn()
  car.drive(path=drift, humps=(), road=road, speed=15 * MPH, distance=420.0)
  car.drive(humps=(), long_active=False, distance=10.0)
  side = 0 if entry['beside'][0] is not None else 1
  assert entry['beside'][side] == pytest.approx(8.0, abs=1.0) and entry['beside'][1 - side] is None
  # It drifted out of the lane 6 m across, 50 m before the hump: that is where the two roads part.
  left_lane_at = HUMP_AT - (120.0 + 40.0 * CORRIDOR_M / 8.0)
  assert entry['fork'] == pytest.approx(left_lane_at - 10.0, abs=4.0)
  assert len(issued(car.drive(path=drift, humps=(), road=road, speed=15 * MPH, distance=420.0))) <= 2
  got = issued(car.drive())                                   # the hump's own street: still slowed, from where they part
  assert got and got[0][0] == pytest.approx(entry['fork'] - LENGTH / 2, abs=4.0) and got[-1][0] < 0


def test_hump_felt_out_on_the_other_road_gives_that_side_back(car):
  entry, = car.learn()
  entry['beside'] = [8.0, 8.0]
  car.drive(left=3.0)                                        # GPS error on the hump's own line: nothing changes
  assert entry['beside'] == [8.0, 8.0]
  car.drive(left=8.0)                                        # on the other road itself
  assert sorted(entry['beside'], key=str) == [8.0, None]
  car.drive(left=-7.0)
  assert entry['beside'] == [None, None]


@pytest.mark.parametrize('left,lane', [(7.0, (-4.5, CORRIDOR_M)), (-7.0, (-CORRIDOR_M, 4.5))])
def test_hump_felt_out_toward_one_road_gives_back_that_side_and_not_the_other(car, left, lane):
  # A road without the hump known 9 m away on either side. The hump felt 7 m out to the left (+) or to the right (-): that
  # side is the hump's after all and its lane is whole there again; on the other side it still ends half way.
  entry, = car.learn()
  car.memory.store.went_beside(entry, 9.0)
  car.memory.store.went_beside(entry, -9.0)
  assert lateral_limits(entry) == (-4.5, 4.5)
  car.drive(left=left)
  assert lateral_limits(entry) == lane


def test_lane_ends_half_way_to_a_known_road_alongside(car):
  entry, = car.learn()
  car.memory.store.went_beside(entry, 8.0)
  car.memory.store.went_beside(entry, 10.0)                  # the nearer one counts
  car.memory.store.went_beside(entry, 2.0)                   # and never nearer than the corridor: the lane keeps half of it
  side = entry['beside'].index(CORRIDOR_M)
  inside, outside = (3.5, 2.5) if side else (-3.5, -2.5)
  assert issued(car.drive(left=-2.5 if side else 2.5))[0][0] > 150 or issued(car.drive(left=2.5 if side else -2.5))[0][0] > 150
  far = [issued(car.drive(left=x, humps=())) for x in (-3.5, 3.5)]
  assert sorted(map(bool, far)) == [False, True]             # 3.5 m out is off the lane on the side of the other road only


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_lane_ends_half_way_on_the_side_of_the_road_alongside_and_not_on_the_other(car, side):
  # A road without the hump 8 m to the left (+) or to the right (-) of the hump's line.
  entry, = car.learn()
  car.memory.store.went_beside(entry, side * 10.0)
  car.memory.store.went_beside(entry, side * 8.0)               # the nearer one counts
  assert lateral_limits(entry) == ((-CORRIDOR_M, 4.0) if side > 0 else (-4.0, CORRIDOR_M))
  assert issued(car.drive(left=side * 4.6, humps=())) == []     # 4.6 m out toward that road is off the hump's lane: no pass,
  assert entry['misses'] == 0
  assert issued(car.drive(left=-side * 4.6, humps=()))          # 4.6 m out the other way is on it: slowed, and a miss
  assert entry['misses'] == 1


def test_one_fix_off_the_narrowed_lane_does_not_break_the_ceiling(car):
  # A road known 8 m to the left, so the hump's lane ends 4 m out on that side. One fix 5 m out is GPS and is ridden out;
  # two in a row are not the hump's lane.
  entry, = car.learn()
  car.memory.store.went_beside(entry, 8.0)
  def stray(metres):
    return lambda s, fix: (*move(*fix[:2], 90.0, 0.0, 5.0), *fix[2:]) if 100.2 <= s < 100.2 + metres else fix
  assert flips(car.drive(gps=stray(0.8))) == 2
  assert flips(car.drive(gps=stray(1.6))) == 4


def test_past_the_stored_point_the_ceiling_is_for_the_lane_of_the_hump_only(car):
  # The hump is gone, and no other road is known: wander is ridden out all the way to the stored point, as far as 12 m to
  # the side. From there on only a car in the hump's own lane is still held back, for the 12 m it takes to be past.
  car.learn()
  assert issued(car.drive(humps=()))[-1][0] < -12.0
  got = issued(car.drive(humps=(), gps=lambda s, fix: (*move(*fix[:2], 90.0, 0.0, 8.0), *fix[2:]) if s >= HUMP_AT - 40.0 else fix))
  assert got[0][0] > 150 and -8.0 < got[-1][0] < 0.0


def test_incomplete_fix_history_does_not_shorten_the_run_under_a_fork(car):
  # GPS back only 30 m before the hump, four crossings running, with a fork remembered at 25 m.
  entry, = car.learn()
  entry['fork'], entry['clear'] = 25.0, 0
  for _ in range(FORK_CLEAR):
    car.drive(gps=lambda s, fix: fix if s > HUMP_AT - 30.0 else None)
  assert entry['fork'] is None and entry['reach'] == [RANGE_M] * 5


@pytest.mark.parametrize('seed', range(6))
def test_noisy_bearing_at_the_crossing_does_not_shorten_the_run(car, seed):
  entry, = car.learn()
  for trip in range(5):
    car.drive(gps=noisy(0.5, 10 * seed + trip, heading_sigma=10.0))
  assert straight_run(entry) >= 150.0 and entry['fork'] is None


def test_one_fix_a_second(car):
  # 1 Hz GPS: learns, slows, and learns a turn-off.
  entry, = car.learn(gps_every=20)
  got = issued(car.drive(gps_every=20))
  assert got[0][0] > 150 and got[-1][0] < 0 and reach(entry) == RANGE_M
  assert issued(car.drive(path=turn_off(60.0), humps=(), gps_every=20))
  assert entry['fork'] == pytest.approx(50.0, abs=10.0)
  assert [d for d, _ in issued(car.drive(path=turn_off(60.0), humps=(), gps_every=20)) if d > entry['fork'] + 10.0] == []


def test_fix_with_digits_without_end_is_dropped_and_nothing_else(car):
  entry, = car.learn()
  car.drive(gps=lambda s, fix: (10 ** 400, *fix[1:]) if 100.0 <= s < 101.0 else fix)
  assert entry['count'] == 3 and entry['misses'] == 0


def test_link_left_at_the_temporary_name_is_replaced(car, tmp_path):
  elsewhere = tmp_path / 'elsewhere'
  elsewhere.write_text('untouched')
  car.path.parent.mkdir(parents=True, exist_ok=True)
  car.path.with_suffix('.tmp').symlink_to(elsewhere)
  car.drive()
  car.memory.flush()
  assert elsewhere.read_text() == 'untouched' and len(BumpStore(car.path).entries) == 1
  assert not car.path.with_suffix('.tmp').is_symlink()


@pytest.mark.parametrize('sigma', [1.5, 2.0, 3.0])
@pytest.mark.parametrize('seed', range(4))
def test_gps_wander_does_not_chop_the_ceiling_or_shorten_the_approach(car, sigma, seed):
  entry, = car.learn()
  for trip in range(4):
    rows = car.drive(gps=noisy(sigma, 10 * seed + trip))
    assert flips(rows) <= 2 + 2 * (sigma > 2.0)                   # on once and off once; 3 m of wander may break it once
    assert issued(rows)
  assert entry['fork'] is None and reach(entry) == RANGE_M and entry['misses'] == 0 and entry['count'] == 6


@pytest.mark.parametrize('jumps', [(170.0,), (188.0,), (120.0, 170.0, 180.0, 188.0)])
def test_single_fix_jumps_are_not_a_turn(car, jumps):
  # One fix 13 m to the side, or four of them on one approach: the car has not left the road.
  entry, = car.learn()
  for trip in range(3):
    rows = car.drive(gps=noisy(0.5, trip, jump_at=jumps, jump_m=13.0))
    assert flips(rows) == 2
  assert entry['fork'] is None and reach(entry) == RANGE_M and entry['count'] == 5


def test_one_wild_bearing_is_not_a_turn(car):
  entry, = car.learn()
  rows = car.drive(gps=lambda s, fix: (*fix[:2], fix[2] + 50.0, *fix[3:]) if 150.0 <= s < 150.7 else fix)
  assert flips(rows) == 2 and entry['fork'] is None and reach(entry) == RANGE_M


def test_drift_to_the_side_during_an_approach_keeps_it(car):
  # Around a parked van: 9 m off the line for a moment, inside EXIT_M. The approach was begun inside the corridor.
  entry, = car.learn()
  rows = car.drive(path=lambda s: (*move(*ORIGIN, 90.0, s, 9.0 * math.exp(-((s - 120.0) / 15.0) ** 2)), 90.0))
  assert flips(rows) == 2 and entry['fork'] is None and reach(entry) == RANGE_M


@pytest.mark.parametrize('left', [7.0, 8.0, 9.0, 10.0, 12.0])
@pytest.mark.parametrize('sigma', [1.0, 1.5])
@pytest.mark.parametrize('seed', range(3))
def test_road_alongside_with_gps_wander(car, left, sigma, seed):
  # A road 7-12 m to the side, its fixes sometimes inside the hump's corridor. It may be slowed for like the hump's own street
  # once or twice (at 7 m, a third time) until it is known to be another road; the hump's own street is slowed for throughout.
  entry, = car.learn()
  alongside = {'left': left, 'humps': (), 'speed': 12.0, 'cruise': 40.0, 'distance': 400.0}
  long_slowdowns = 0
  for trip in range(18):
    if trip % 3 == 0 or trip < 6:
      long_slowdowns += len(issued(car.drive(gps=noisy(sigma, 100 * seed + trip), **alongside))) > 60
    else:
      got = issued(car.drive(gps=noisy(sigma, 100 * seed + trip)))
      assert got[0][0] > 150 and got[-1][0] < 0
  assert long_slowdowns <= (3 if left < 8.0 else 2)
  assert entry in car.memory.store.entries and entry['misses'] <= 1 and entry['fork'] is None


@pytest.mark.parametrize('over', [0.5, 0.8, 1.0, 2.2])
def test_car_above_the_set_speed_still_gets_a_ceiling(car, over):
  # Downhill, or right after the set speed was lowered: more than CEILING_STEP - CRUISE_MARGIN over it.
  entry, = car.learn()
  cruise = 9.0
  got = issued(car.drive(speed=cruise + over, cruise=cruise))
  assert got and got[0][0] > 45.0          # from where the approach curve comes under the set speed
  assert all(target_speed(entry) <= c <= cruise - CRUISE_MARGIN + 1e-9 for _, c in got)
  assert all(c >= min(cruise + over - CEILING_STEP, cruise - CRUISE_MARGIN) - 1e-9 for _, c in got)


def brake_dive(v0, decel, slowest, dive):
  """Braking that starts 6 m before the hump: the speed, and the nose-down pitch that goes with it."""
  start, lasts = (HUMP_AT - 6.0) / v0, (v0 - slowest) / decel
  def pitch(t):
    return -dive * (min(1.0, max(0.0, (t - start) / 0.4)) - min(1.0, max(0.0, (t - start - lasts) / 0.4)))
  return {'speed': lambda t: max(slowest, v0 - max(0.0, t - start) * decel), 'road': {'pitch_command': pitch}, 'distance': 260.0}


@pytest.mark.parametrize('how', [brake_dive(8.0, 2.5, 3.2, 1.2), brake_dive(10.0, 3.0, 4.0, 1.5), brake_dive(8.0, 1.5, 3.5, 0.7),
                                 {'road': {'rough': 0.5}, 'speed': 15 * MPH}, {'road': {'steer': 125.0}, 'speed': 10 * MPH}])
def test_real_hump_the_detector_turned_down_is_not_a_miss(car, how):
  # Braking hard over it, rough road around it, the wheel turned: something was there, the detector just would not call it.
  entry, = car.learn()
  for _ in range(6):
    car.drive(**how)
  assert car.memory.store.entries == [entry] and entry['misses'] == 0


def test_candidate_far_from_the_hump_does_not_excuse_a_missing_one(car):
  # Something the detector turns down 25 m before a hump that is gone: the pass over the stored point is still a clean miss.
  entry, = car.learn()
  for _ in range(3):
    car.drive(profile=[apron(HUMP_AT - 25.0, 0.06)])
  assert car.memory.store.entries == []


def test_slow_pass_over_a_missing_hump_is_no_verdict(car):
  # 5.6 mph: fast enough for a GPS course, slower than a pass has to be to count.
  entry, = car.learn()
  for _ in range(5):
    car.drive(speed=2.5, humps=(), distance=260.0)
  assert entry['misses'] == 0
  car.drive(speed=4.0, humps=(), distance=260.0)
  assert entry['misses'] == 1


def test_gas_veto_covers_every_hump_already_being_approached(car):
  car.learn(humps=(STANDARD, TALL))
  rows = car.drive(humps=(STANDARD, TALL), gas=lambda s: HUMP_AT - 20 < s < HUMP_AT - 18)
  assert min(d for d, _ in issued(rows)) > 19.0


def test_file_left_by_someone_else_is_made_private(car):
  car.path.parent.mkdir(parents=True, exist_ok=True)
  temporary = car.path.with_suffix('.tmp')
  temporary.write_text('x')
  temporary.chmod(0o644)
  car.drive()
  car.memory.flush()
  assert car.path.stat().st_mode & 0o077 == 0


def test_lane_change_or_drift_on_the_approach_changes_nothing(car):
  entry, = car.learn()
  got = issued(car.drive(path=lambda s: (*move(*ORIGIN, 90.0, s, 4.0 * math.sin(s / 25.0)), 90.0 + 9.0 * math.cos(s / 25.0))))
  assert got and got[0][0] > 150 and reach(entry) == RANGE_M


@pytest.mark.parametrize('blind', [{'pose': lambda s: 'bad' if HUMP_AT - 20 < s < HUMP_AT + 20 else None},
                                   {'pose': lambda s: 'dead' if HUMP_AT - 5 < s < HUMP_AT + 10 else None},
                                   {'pose': lambda s: 'dead' if s > HUMP_AT - 20 else None},
                                   {'speed': 36 * MPH, 'cruise': 40.0}])
def test_pass_the_detector_could_not_feel_is_not_a_miss(car, blind):
  # Pose invalid or missing near the hump, or a speed the detector does not work at: no verdict either way.
  entry, = car.learn()
  for _ in range(6):
    car.drive(**blind)
  assert car.memory.store.entries == [entry] and entry['misses'] == 0 and entry['count'] == 2
  # A clean pass over the place with no hump there is still a miss.
  car.drive(humps=())
  assert entry['misses'] == 1


def stop_and_go(t):
  """8 m/s for 176 m, a 3 s stop 16 m further on (8 m before the hump starts), then away at 1.5 m/s2 up to 6 m/s."""
  if t < 22.0:
    return 8.0
  return max(0.0, 8.0 - 2.0 * (t - 22.0)) if t < 29.0 else min(6.0, 1.5 * (t - 29.0))


def test_removed_hump_by_a_stop_line_is_still_forgotten(car):
  # The car stops 8 m before the place on every pass, then pulls away over it. The stop itself is no reason to keep the entry.
  entry, = car.learn()
  for _ in range(3):
    rows = car.drive(speed=stop_and_go, humps=(), distance=300.0)
    assert min(abs(d) for d, _, _ in rows) < 1.0
  assert car.memory.store.entries == []


def test_real_hump_by_a_stop_line_is_kept(car):
  entry, = car.learn()
  for _ in range(4):
    car.drive(speed=stop_and_go, distance=300.0)
  assert car.memory.store.entries == [entry] and entry['misses'] == 0 and entry['count'] == 6


def test_gas_while_held_back_ends_that_approach_only(car):
  entry, = car.learn()
  target = target_speed(entry)
  # A tap on the pedal far out, where the ceiling is still above the car, means nothing.
  rows = car.drive(gas=lambda s: 60 < s < 64)
  assert [c for d, c, _ in rows if 0 < d < 100 and c is None] == []
  # A tap while the car is being held back for the hump ends it for this pass: no second slowdown when the pedal comes up.
  rows = car.drive(gas=lambda s: HUMP_AT - 30 < s < HUMP_AT - 28)
  got = issued(rows)
  assert got and min(d for d, _ in got) > 29.0
  assert envelope(31.0, target) < 8.0 + CEILING_STEP
  # It is the driver's call for that pass, not a verdict on the hump.
  assert entry['count'] == 4 and entry['misses'] == 0 and is_active(entry)
  assert min(d for d, _ in issued(car.drive())) < 0


def test_gas_veto_lapses(car):
  entry, = car.learn()
  car.memory._declined[id(entry)] = car.mono - DECLINE_S - 1
  assert issued(car.drive())
  car.memory._declined[id(entry)] = car.mono
  assert issued(car.drive(distance=150.0)) == []


def test_pulling_away_under_the_pedal_near_a_hump_is_not_a_veto(car):
  # From rest 40 m before the hump with the pedal down for the first few metres: the hump was not holding anything back yet.
  entry, = car.learn()
  start = HUMP_AT - 40
  rows = car.drive(speed=lambda t: min(6.0, 0.5 + 1.2 * t), start=start, hump_at=40.0, distance=120.0, gas=lambda s: s < 12)
  got = issued(rows)
  assert got and got[0][0] == pytest.approx(28.0, abs=1.5) and got[-1][0] < 0
  assert all(c >= target_speed(entry) for _, c in got)


def test_no_date_still_slows_and_learns_nothing(car):
  entry, = car.learn()
  car.now = float('nan')
  assert issued(car.drive())
  assert entry['count'] == 2 and entry['misses'] == 0
  assert issued(car.drive(humps=()))
  assert entry['misses'] == 1                          # a pass without the hump needs no date to count


def test_refused_write_is_tried_again(car, monkeypatch):
  calls = []
  real = car.memory.store.save
  monkeypatch.setattr(car.memory.store, 'save', lambda: calls.append(1) or False)
  car.drive()
  assert calls and car.memory._dirty
  car.memory.flush()
  assert car.memory._dirty and read_entries(car.path) == []
  monkeypatch.setattr(car.memory.store, 'save', real)
  car.memory.flush()
  assert not car.memory._dirty and len(read_entries(car.path)) == 1


def test_file_is_private(car):
  car.drive()
  car.memory.flush()
  assert car.path.stat().st_mode & 0o077 == 0


def test_crossing_road_is_not_matched(car):
  car.learn()
  across = move(*ORIGIN, 90.0, HUMP_AT)
  rows, t = [], 0.0
  for metres in range(-150, 150):
    fix = (*move(*across, 0.0, metres), 0.0, 8.0, 1.5, car.mono + t)
    rows.append(car.memory.update(now=car.now, mono=car.mono + t + 0.02, fix=fix, v_ego=8.0, steering_deg=0.0, pitch_rate=0.0, roll_rate=0.0,
                                  vertical_accel=0.0, long_active=True, gas_pressed=False, brake_pressed=False, standstill=False, cruise_mps=30.0))
    t += 0.125
  assert rows == [None] * len(rows)


@pytest.mark.parametrize('flags', [{'long_active': False}, {'gas_pressed': True}, {'brake_pressed': True}, {'standstill': True},
                                   {'long_active': None}, {'gas_pressed': None}, {'brake_pressed': None}, {'standstill': None},
                                   {'cruise': float('nan')}, {'cruise': None}, {'cruise': 0.0}])
def test_overrides_and_missing_inputs_return_nothing(car, flags):
  car.learn()
  assert issued(car.drive(**flags)) == []
  # The hump was still felt and counted.
  assert car.memory.store.entries[0]['count'] == 3


def test_ceiling_must_be_below_cruise(car):
  entry, = car.learn()
  target = target_speed(entry)
  got = issued(car.drive(cruise=target + 1.0, speed=5.5))
  assert got and all(c + 0.25 <= target + 1.0 for _, c in got)
  assert got[0][0] < 20.0 + 5.5 * RESPONSE_S
  assert issued(car.drive(cruise=target + 0.2, speed=5.0)) == []


@pytest.mark.parametrize('gps', [lambda s, fix: None,
                                 lambda s, fix: (*fix[:4], 20.0, fix[5]),
                                 lambda s, fix: (*fix[:4], float('nan'), fix[5]),
                                 lambda s, fix: (float('nan'), *fix[1:]),
                                 lambda s, fix: (*fix[:5], fix[5] - 3.0),
                                 lambda s, fix: (*fix[:5], fix[5] + 1.0),
                                 lambda s, fix: fix[:4],
                                 lambda s, fix: 'fix'])
def test_missing_stale_or_inaccurate_gps_gives_no_ceiling_and_no_learning(car, gps):
  entry, = car.learn()
  assert issued(car.drive(gps=gps)) == []
  assert entry['count'] == 2 and entry['misses'] == 0


def test_gps_dropout_on_approach_lifts_the_ceiling_after_the_fix_ages(car):
  car.learn()
  frozen = {}
  rows = car.drive(gps=lambda s, fix: fix if s < 120 else frozen.setdefault('fix', fix))
  got = issued(rows)
  # 2.5 s at 8 m/s is 20 m of dead reckoning; after that nothing, and the crossing cannot be placed.
  assert got[-1][0] == pytest.approx(HUMP_AT - 120 - 20, abs=2.0)
  assert all(a >= b for (_, a), (_, b) in zip(got, got[1:], strict=False))
  assert car.memory.store.entries[0]['count'] == 2


def test_gps_dropout_then_recovery_resumes(car):
  car.learn()
  got = issued(car.drive(gps=lambda s, fix: fix if not 100 < s < 150 else None))
  distances = [d for d, _ in got]
  assert min(distances) < 0 < 45 < max(d for d in distances if d < 50)
  assert not any(60 < d < 75 for d in distances)
  assert car.memory.store.entries[0]['count'] == 3


def test_hump_felt_inside_a_gps_gap_is_not_a_miss(car):
  # Three seconds without GPS around the hump: the crossing cannot be placed, but the pass around it was not clean either.
  entry, = car.learn()
  rows = car.drive(gps=lambda s, fix: None if 185 < s < 215 else fix)
  assert sum(crossing is not None for _, _, crossing in rows) == 1
  assert entry['count'] == 2 and entry['misses'] == 0
  # The same gap with the hump gone is a miss: the detector ran all the way through.
  car.drive(gps=lambda s, fix: None if 185 < s < 215 else fix, humps=())
  assert entry['count'] == 2 and entry['misses'] == 1


def test_heading_needs_gps_speed(car):
  car.learn()
  # A receiver reporting under 2 m/s gives no usable course, so there is nothing to match the stored direction against.
  assert issued(car.drive(gps=lambda s, fix: (*fix[:3], 1.5, *fix[4:]))) == []


def test_two_humps_take_the_lower_envelope(car):
  car.learn(humps=(STANDARD, TALL))
  first, second = sorted(car.memory.store.entries, key=lambda e: e['lon'])
  assert target_speed(first) / MPH == pytest.approx(17.9, abs=0.1) and target_speed(second) / MPH == pytest.approx(10.9, abs=0.1)
  rows = car.drive(humps=(STANDARD, TALL))
  assert sum(crossing is not None for _, _, crossing in rows) == 2
  for d, c in issued(rows):
    assert c >= target_speed(second)
    if 12 < d < 100:
      # Never faster than either hump allows; thirty metres on, the tall one already binds.
      assert c == pytest.approx(min(envelope(d, target_speed(first)), envelope(d + 30, target_speed(second))), abs=0.35)


def test_save_is_throttled(car, monkeypatch):
  saves = []
  real = car.memory.store.save
  monkeypatch.setattr(car.memory.store, 'save', lambda: saves.append(car.memory._last_save) or real())
  car.drive(humps=(TALL, TALL), speed=12.0)      # two crossings 2.5 s apart
  assert len(saves) == 2 and saves[1] - saves[0] >= SAVE_INTERVAL
  assert len(read_entries(car.path)) == 2
  car.drive(humps=(), left=500.0)
  assert len(saves) == 2                           # nothing learned, nothing written
  car.drive(humps=(TALL, TALL), speed=12.0)
  assert len(saves) == 4 and saves[3] - saves[2] >= SAVE_INTERVAL
  car.drive(humps=())                              # both humps gone: two misses, written once each at most
  assert 5 <= len(saves) <= 6 and all(b - a >= SAVE_INTERVAL for a, b in zip(saves, saves[1:], strict=False))
  car.memory.flush()
  assert [e['misses'] for e in read_entries(car.path)] == [1, 1]


def test_flush_writes_what_the_interval_holds_back(car):
  # The drive ends 0.6 s after the second hump is felt, inside the save interval of the first.
  car.drive(humps=(TALL, TALL), speed=12.0, distance=HUMP_AT + 30 + LENGTH + 10)
  assert len(car.memory.store.entries) == 2 and len(read_entries(car.path)) == 1
  car.memory.flush()
  assert len(read_entries(car.path)) == 2


def test_memory_survives_a_restart(car):
  car.learn()
  again = Car(car.path)
  again.mono, again.now = car.mono, car.now
  assert issued(again.drive())
  assert again.memory.store.entries[0]['count'] == 3


def test_same_pose_twice_is_integrated_once(car):
  car.learn()
  memory, saved = car.memory, []
  for t, s, v, q, p, az, steer in pose_stream(8.0, 320.0, profile=[table(HUMP_AT, TALL)]):
    fix = (*move(*ORIGIN, 90.0, s), 90.0, v, 1.5, car.mono + t)
    for repeat in (0.0, 0.02):
      memory.update(now=car.now, mono=car.mono + t + repeat, fix=fix, v_ego=v, steering_deg=steer, pitch_rate=q, roll_rate=p, vertical_accel=az,
                    long_active=False, gas_pressed=False, brake_pressed=False, standstill=False, cruise_mps=30.0, pose_t=car.mono + t)
      saved.append(memory.crossing)
  assert sum(c is not None for c in saved) == 1
  assert memory.store.entries[0]['count'] == 3


def test_unset_clock_does_not_learn_but_still_slows(car):
  car.learn()
  car.now = 1000.0
  assert issued(car.drive())
  entry, = car.memory.store.entries
  assert entry['count'] == 2 and entry['misses'] == 0    # felt, so not a miss either


@pytest.mark.parametrize('field', ['now', 'mono', 'fix', 'v_ego', 'steering_deg', 'pitch_rate', 'roll_rate', 'vertical_accel', 'long_active',
                                   'gas_pressed', 'brake_pressed', 'standstill', 'cruise_mps', 'pose_t'])
@pytest.mark.parametrize('bad', [None, float('nan'), float('inf'), 'x', object(), [], -1e30])
def test_update_never_raises(car, field, bad):
  car.learn()
  memory = car.memory
  good = {'now': car.now, 'mono': car.mono, 'fix': (*move(*ORIGIN, 90.0, HUMP_AT - 30), 90.0, 8.0, 1.5, car.mono - 0.05),
          'v_ego': 8.0, 'steering_deg': 0.0, 'pitch_rate': 0.0, 'roll_rate': 0.0, 'vertical_accel': 0.0, 'long_active': True,
          'gas_pressed': False, 'brake_pressed': False, 'standstill': False, 'cruise_mps': 30.0, 'pose_t': car.mono}
  assert memory.update(**good) == pytest.approx(envelope(30, target_speed(memory.store.entries[0])), abs=0.3)
  result = memory.update(**{**good, 'mono': car.mono + 0.05, field: bad})
  assert result is None or result >= target_speed(memory.store.entries[0])
  assert memory.update(**{**good, 'mono': car.mono + 0.1, 'pose_t': car.mono + 0.1}) is not None


def test_broken_store_never_reaches_the_planner(car, monkeypatch):
  car.learn()
  monkeypatch.setattr(car.memory.store, 'nearby', lambda *a: 1 / 0)
  assert issued(car.drive()) == []


def test_module_needs_nothing_heavy():
  assert set(vars(bump_memory)) & {'np', 'numpy', 'cereal', 'messaging', 'Params'} == set()
