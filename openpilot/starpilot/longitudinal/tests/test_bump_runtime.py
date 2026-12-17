import json
import math
import os
import threading
from collections import deque
from types import SimpleNamespace as NS

import pytest

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from openpilot.common.constants import CV
from openpilot.starpilot.longitudinal import bump_runtime
from openpilot.starpilot.longitudinal.bump_memory import (
  CEILING_STEP, CRUISE_MARGIN, MIN_TARGET, MPH, RESPONSE_S, approach_ceiling, target_speed, valid_ceiling,
)
from openpilot.starpilot.longitudinal.bump_runtime import BumpRuntime, capable, plausible_date, start, switched_on
from openpilot.starpilot.longitudinal.tests.test_bump_memory import HUMP_AT, LENGTH, NOW, ORIGIN, TALL, STANDARD, move, pose_stream, table

SET_SPEED = 25 * MPH


@pytest.fixture(autouse=True)
def dates(monkeypatch):
  # The real bounds come from common/time_helpers and depend on the machine; the tests use dates from late 2025 on.
  monkeypatch.setattr(bump_runtime, 'DATE_BOUNDS', (1.74e9, 2.05e9))


def sonata():
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  cp.openpilotLongitudinalControl = True
  return cp


class Bus(dict):
  """The part of SubMaster the runtime reads."""

  def __init__(self):
    super().__init__()
    self.logMonoTime, self.valid, self.alive = {}, {}, {}

  def put(self, name, message, ns, valid=True):
    self[name] = message
    self.logMonoTime[name], self.valid[name], self.alive[name] = int(ns), valid, True


class Road:
  """Drives a straight road with one hump through a BumpRuntime, message by message, the way plannerd sees it."""

  def __init__(self, path, **runtime):
    self.wall = NOW
    self.events = []
    self.runtime = BumpRuntime(path, wall_clock=lambda: self.wall, log=lambda name, **fields: self.events.append((name, fields)), **runtime)
    self.mono = 1000.0

  def drive(self, *, speed=8.0, distance=320.0, height=TALL, hump_at=HUMP_AT, engaged=True, set_speed=SET_SPEED, edit=None, control=None):
    """One (metres to the hump, ceiling, speed) row per model frame. control(ceiling, v) -> next speed closes the loop."""
    rows, state = [], {'v': speed}
    stream = pose_stream(lambda t: state['v'], distance, profile=[table(hump_at, height)])
    for i, (t, s, v, pitch_rate, roll_rate, _, steer) in enumerate(stream):
      ns = int((self.mono + t) * 1e9)
      sm = Bus()
      sm.put('modelV2', NS(), ns)
      sm.put('carState', NS(vEgo=v, steeringAngleDeg=steer, gasPressed=False, brakePressed=False, standstill=False,
                            canValid=True, canTimeout=False,
                            vCruise=set_speed * CV.MS_TO_KPH), ns)
      sm.put('carControl', NS(longActive=engaged), ns)
      sm.put('deviceMotion', NS(angularVelocityDevice=NS(x=roll_rate, y=pitch_rate, z=0.0, valid=True),
                                accelerationDevice=NS(x=0.0, y=0.0, z=0.0, valid=True)), ns - 30_000_000)
      lat, lon = move(*ORIGIN, 90.0, s)
      sm.put('gpsLocationExternal', NS(latitude=lat, longitude=lon, bearingDeg=90.0, speed=v, horizontalAccuracy=1.5, hasFix=True,
                                       source='ublox'), ns - 20_000_000 - (i % 2) * 50_000_000)
      if edit is not None:
        edit(sm, hump_at - s)
      self.wall = NOW + (self.mono - 1000.0) + t
      ceiling = self.runtime.sample(sm)
      rows.append((hump_at - s, ceiling, v))
      if control is not None:
        state['v'] = max(0.5, control(ceiling, v))
    self.mono += 86400.0
    return rows

  def learn(self, **how):
    for _ in range(2):
      self.drive(engaged=False, **how)
    entry, = self.runtime.memory.store.entries
    return entry


@pytest.fixture
def road(tmp_path):
  return Road(tmp_path / 'bumps.json')


def issued(rows):
  return [(d, c) for d, c, _ in rows if c is not None]


# --- who gets it ----------------------------------------------------------------------------------------------------------

def test_only_the_sonata_hybrid_with_openpilot_longitudinal():
  cp = sonata()
  assert capable(cp)
  cp.openpilotLongitudinalControl = False
  assert not capable(cp)
  for field in ('passive', 'dashcamOnly', 'notCar'):
    cp = sonata()
    setattr(cp, field, True)
    assert not capable(cp)
  for other in (CAR.HYUNDAI_SONATA, CAR.HYUNDAI_IONIQ_6, CAR.KIA_NIRO_EV):
    cp = CarInterface.get_non_essential_params(other)
    cp.openpilotLongitudinalControl = True
    assert not capable(cp)
  assert not capable(object())


@pytest.mark.parametrize('content,on', [(None, True), ('{"enabled": true}', True), ('{"enabled": false}', False), ('{"enabled": 0}', False),
                                        ('{"enabled": 1}', False), ('{"enabled": "false"}', False), ('{"enabled": "true"}', False),
                                        ('{"enabled":false', False), ('{"Enabled": false}', False), ('[false]', False), ('false', False),
                                        ('{', False), ('', False), ('{}', False), ('off', False)])
def test_a_settings_file_that_does_not_plainly_say_on_means_off(tmp_path, content, on):
  if content is not None:
    (tmp_path / 'settings.json').write_text(content)
  assert switched_on(tmp_path) is on
  assert switched_on(tmp_path / 'missing') is True


def test_unreadable_settings_file_means_off(tmp_path):
  (tmp_path / 'settings.json').mkdir()
  assert switched_on(tmp_path) is False


def test_settings_must_be_read_in_full(tmp_path):
  path = tmp_path / 'settings.json'
  prefix = '{"enabled": true}'.ljust(bump_runtime.SETTINGS_BYTES)
  path.write_text(prefix)
  assert switched_on(tmp_path)
  path.write_text(prefix + 'invalid')
  assert not switched_on(tmp_path)


def test_a_settings_fifo_or_folder_cannot_hang_plannerd_start_and_means_off(tmp_path):
  # start() runs before plannerd's loop: open() on a FIFO would wait for a writer, and openpilot could not engage.
  (tmp_path / 'folder').mkdir()
  (tmp_path / 'folder' / 'settings.json').mkdir()
  assert not switched_on(tmp_path / 'folder')
  fifo = tmp_path / 'settings.json'
  os.mkfifo(fifo)
  result = []
  reader = threading.Thread(target=lambda: result.append(switched_on(tmp_path)), daemon=True)
  reader.start()
  reader.join(2.0)
  blocked = reader.is_alive()
  if blocked:     # let a stuck reader go so the test process can end
    os.close(os.open(fifo, os.O_WRONLY | os.O_NONBLOCK))
    reader.join(2.0)
  assert not blocked
  assert result == [False]


def test_start_gives_a_runtime_only_to_this_car_outside_a_replay_and_says_so(tmp_path, monkeypatch):
  monkeypatch.setattr(bump_runtime, 'storage_dir', lambda: tmp_path)
  events = []
  def log(name, **fields):
    return events.append((name, fields))
  runtime = start(sonata(), {}, log)
  assert isinstance(runtime, BumpRuntime) and runtime.memory.store.path == tmp_path / 'bumps.json'
  assert events == [('bump_memory_start', {'enabled': True})]
  assert start(sonata(), {'REPLAY': '1'}, log) is None and len(events) == 1
  other = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)
  other.openpilotLongitudinalControl = True
  assert start(other, {}, log) is None and len(events) == 1
  (tmp_path / 'settings.json').write_text('{"enabled": false}')
  assert start(sonata(), {}, log) is None
  assert events[-1] == ('bump_memory_start', {'enabled': False})


def test_start_never_raises(tmp_path, monkeypatch):
  def broken():
    raise OSError('no storage')
  monkeypatch.setattr(bump_runtime, 'storage_dir', broken)
  assert start(sonata(), {}, None) is None
  monkeypatch.setattr(bump_runtime, 'storage_dir', lambda: tmp_path)
  def loud(name, **fields):
    raise RuntimeError('log is down')
  quiet = start(sonata(), {}, loud)                 # a log that raises costs the log, not the slowdown
  assert isinstance(quiet, BumpRuntime) and quiet.log is None
  assert start(None, {}, None) is None and start(sonata(), None, None) is None


@pytest.mark.parametrize('value,ok', [(MIN_TARGET, True), (8.0, True), (MIN_TARGET - 0.1, False), (0.0, False), (-3.0, False),
                                      (math.nan, False), (math.inf, False), (None, False), (True, False), (8, False), ('8', False)])
def test_what_the_planner_accepts(value, ok):
  assert valid_ceiling(value) is ok


# --- the messages ---------------------------------------------------------------------------------------------------------

def test_learns_from_the_messages_and_slows_on_the_third_pass(road):
  assert issued(road.drive(engaged=False)) == []
  assert issued(road.drive()) == []          # second pass: not active while approaching
  entry, = road.runtime.memory.store.entries
  assert entry['count'] == 2 and target_speed(entry) / MPH == pytest.approx(10.9, abs=0.1)
  got = issued(road.drive())
  target = target_speed(entry)
  assert all(target <= c <= SET_SPEED - CRUISE_MARGIN for _, c in got)
  for d, c in got:    # this car holds 8 m/s whatever it is told, so the ceiling ends up waiting one step under it
    assert c == pytest.approx(max(approach_ceiling(d + LENGTH / 2 - 8.0 * RESPONSE_S, target), 8.0 - CEILING_STEP), abs=0.4)
  # nothing is said until the envelope is below the set speed: 25 mph down to 10.9 mph starts about 76 m out
  assert got[0][0] == pytest.approx(76.0, abs=4.0) and got[0][1] == pytest.approx(SET_SPEED - CRUISE_MARGIN, abs=0.1)
  # the place itself is right: the stored point is the middle of the hump
  east = (entry['lon'] - ORIGIN[1]) * math.cos(math.radians(ORIGIN[0])) * math.pi / 180 * 6371000
  assert east == pytest.approx(HUMP_AT + LENGTH / 2, abs=2.0)


def test_dates_come_from_gps_time_when_it_is_there(tmp_path):
  road = Road(tmp_path / 'bumps.json')
  gps_now = 1_780_000_000
  def edit(sm, d):
    sm['gpsLocationExternal'].unixTimestampMillis = (gps_now + int(road.mono)) * 1000
  road.runtime.wall_clock = lambda: 0.0           # a device clock that was never set would otherwise stop all learning
  road.drive(engaged=False, edit=edit)
  road.drive(engaged=False, edit=edit)
  entry, = road.runtime.memory.store.entries
  assert entry['count'] == 2 and gps_now < entry['first'] < entry['last'] < gps_now + 200_000
  # and without a GPS date the device clock is used; unset, nothing is learned
  other = Road(tmp_path / 'other.json')
  other.runtime.wall_clock = lambda: 0.0
  other.drive(engaged=False)
  assert other.runtime.memory.store.entries == []


@pytest.mark.parametrize('seconds,ok', [(NOW, True), (1.74e9 + 1, True), (1.74e9, False), (2.05e9, False), (4e9, False), (0, False),
                                        (-1, False), (math.nan, False), (math.inf, False), (None, False), ('now', False)])
def test_only_dates_the_rest_of_the_system_would_believe(seconds, ok):
  assert plausible_date(seconds) is ok


def test_real_bounds_come_from_the_system_time_rules(monkeypatch):
  from openpilot.common.time_helpers import MAX_DATE, min_date
  monkeypatch.setattr(bump_runtime, 'DATE_BOUNDS', None)
  assert not plausible_date(MAX_DATE.timestamp() + 1) and not plausible_date(min_date().timestamp() - 1)
  assert plausible_date(MAX_DATE.timestamp() - 86400)
  assert bump_runtime.DATE_BOUNDS == (min_date().timestamp(), MAX_DATE.timestamp())


@pytest.mark.parametrize('bad_ms', [4_000_000_000_000, 2_060_000_000_000, 1_000_000_000_000, -5, 0])
def test_an_impossible_gps_date_is_ignored_and_costs_nothing(road, bad_ms):
  entry = road.learn()
  before = dict(entry)
  def edit(sm, d):
    if 40 < d < 60:
      sm['gpsLocationExternal'].unixTimestampMillis = bad_ms
  road.drive(edit=edit)
  # The hump is still there, was slowed for and felt, and is dated by the clock that was right.
  assert road.runtime.memory.store.entries == [entry] and entry['count'] == 3
  assert before['last'] < entry['last'] < NOW + 400_000


def test_gps_date_is_carried_forward_by_the_monotonic_clock(road):
  gps_now = 1_780_000_000
  def edit(sm, d):
    if d > 250:           # the receiver gives the date a few times at the start and then stops giving it
      sm['gpsLocationExternal'].unixTimestampMillis = gps_now * 1000
  road.runtime.wall_clock = lambda: 0.0
  road.drive(engaged=False, edit=edit, distance=320.0, hump_at=260.0)
  entry, = road.runtime.memory.store.entries
  assert gps_now + 30 < entry['first'] < gps_now + 45       # 260 m at 8 m/s after the date was last given


def test_no_believable_date_still_slows_for_what_is_known(road):
  entry = road.learn()
  road.runtime.wall_clock = lambda: 4e9
  assert issued(road.drive())
  assert entry['count'] == 2 and entry['misses'] == 0
  road.runtime.wall_clock = lambda: 0.0
  assert issued(road.drive())
  assert entry['count'] == 2 and entry['misses'] == 0


def test_a_log_that_raises_changes_nothing(tmp_path):
  def loud(name, **fields):
    raise RuntimeError('log is down')
  road = Road(tmp_path / 'bumps.json')
  road.runtime.log = loud
  road.learn()
  assert issued(road.drive())
  assert road.runtime.log is None


def test_standard_hump_gets_the_standard_speed(road):
  entry = road.learn(height=STANDARD)
  assert target_speed(entry) / MPH == pytest.approx(17.9, abs=0.3)


def test_drive_log_lines_carry_no_place(road):
  road.learn()
  road.drive()
  names = [name for name, _ in road.events]
  assert names.count('bump_memory_crossing') == 3 and names.count('bump_memory_approach') == 1
  entry, = road.runtime.memory.store.entries
  for _, fields in road.events:
    assert not {'lat', 'lon', 'latitude', 'longitude', 'heading'} & set(fields)
    for value in fields.values():     # nor a number that is one
      assert type(value) in (int, float, bool, type(None))
      assert value is None or all(abs(value - secret) > 0.5 for secret in (entry['lat'], entry['lon'], entry['heading']))
  approach = next(fields for name, fields in road.events if name == 'bump_memory_approach')
  assert approach['target'] == pytest.approx(10.9 * MPH, abs=0.1) and approach['distance'] == pytest.approx(79.0, abs=4.0)


def test_disengaged_or_pedals_never_get_a_ceiling_but_still_learn(road):
  road.learn()
  assert issued(road.drive(engaged=False)) == []
  for pedal in ('gasPressed', 'brakePressed', 'standstill'):
    assert issued(road.drive(edit=lambda sm, d, pedal=pedal: setattr(sm['carState'], pedal, True))) == []
  assert road.runtime.memory.store.entries[0]['count'] == 6


def test_set_speed_below_the_ceiling_gets_nothing(road):
  entry = road.learn()
  assert issued(road.drive(set_speed=target_speed(entry) + 0.1, speed=4.0)) == []
  assert issued(road.drive(set_speed=0.0)) == []
  assert issued(road.drive(set_speed=math.nan)) == []


@pytest.mark.parametrize('how', ['no_fix', 'wrong_source', 'invalid', 'inaccurate', 'absent'])
def test_no_usable_gps_no_ceiling_and_no_learning(road, how):
  def edit(sm, d):
    gps = sm['gpsLocationExternal']
    if how == 'no_fix':
      gps.hasFix = False
    elif how == 'wrong_source':
      gps.source = 'qcomdiag'
    elif how == 'invalid':
      sm.valid['gpsLocationExternal'] = False
    elif how == 'inaccurate':
      gps.horizontalAccuracy = 40.0
    else:
      del sm['gpsLocationExternal'], sm.logMonoTime['gpsLocationExternal']
  for _ in range(3):
    assert issued(road.drive(edit=edit)) == []
  assert road.runtime.memory.store.entries == []


def test_qcom_gps_is_used_when_it_is_the_one_with_a_fix(road):
  def edit(sm, d):
    gps = sm.pop('gpsLocationExternal')
    gps.source = 'qcomdiag'
    sm.put('gpsLocation', gps, sm.logMonoTime.pop('gpsLocationExternal'))
  road.drive(engaged=False, edit=edit)
  road.drive(engaged=False, edit=edit)
  assert issued(road.drive(edit=edit))


@pytest.mark.parametrize('how', ['rates_invalid', 'message_invalid', 'absent', 'frozen'])
def test_bad_pose_learns_nothing(road, how):
  frozen = {}

  def edit(sm, d):
    if how == 'rates_invalid':
      sm['deviceMotion'].angularVelocityDevice.valid = False
    elif how == 'message_invalid':
      sm.valid['deviceMotion'] = False
    elif how == 'absent':
      del sm['deviceMotion'], sm.logMonoTime['deviceMotion']
    else:
      frozen.setdefault('ns', sm.logMonoTime['deviceMotion'])
      sm.logMonoTime['deviceMotion'] = frozen['ns']
  for _ in range(3):
    frozen.clear()
    assert issued(road.drive(edit=edit)) == []
  assert road.runtime.memory.store.entries == []


def test_pose_dropout_only_around_the_hump_is_not_counted_against_a_known_hump(road):
  entry = road.learn()
  def edit(sm, d):
    if -20 < d < 20:
      sm['deviceMotion'].angularVelocityDevice.valid = False
  for _ in range(6):
    road.drive(edit=edit)
  # Six passes the detector could not feel anything on: no verdict, the hump is kept and still slowed for.
  assert road.runtime.memory.store.entries == [entry] and entry['misses'] == 0 and entry['count'] == 2
  assert issued(road.drive(edit=edit))
  # With the pose back and the hump really gone, it is forgotten.
  for _ in range(3):
    road.drive(height=0.0)
  assert road.runtime.memory.store.entries == []


def test_stale_car_state_is_not_driven_on(road):
  road.learn()
  def edit(sm, d):
    sm.alive['carState'] = False
  assert issued(road.drive(edit=edit)) == []


@pytest.mark.parametrize('health', ['valid', 'alive'])
def test_unhealthy_longitudinal_command_cannot_activate_a_ceiling(road, health):
  entry = road.learn()
  def edit(sm, d):
    getattr(sm, health)['carControl'] = False
  assert issued(road.drive(edit=edit)) == []
  assert entry['count'] == 3  # the detector can still learn while the car is driven manually


@pytest.mark.parametrize('source', ['carState', 'carControl', 'modelV2'])
@pytest.mark.parametrize('shift', [-1, 1])
def test_newly_received_messages_with_mismatched_source_times_cannot_activate_a_ceiling(road, source, shift):
  road.learn()
  def edit(sm, d):
    sm.logMonoTime[source] += shift * 1_000_000_000
  assert issued(road.drive(edit=edit)) == []


def test_future_gps_cannot_advance_the_planner_clock_or_request_braking(road):
  road.learn()
  def edit(sm, d):
    sm.logMonoTime['gpsLocationExternal'] += 1_000_000_000
  assert issued(road.drive(edit=edit)) == []


@pytest.mark.parametrize('shift', [-1, 1])
def test_misaligned_pose_cannot_place_a_hump_on_another_part_of_the_road(road, shift):
  def edit(sm, d):
    sm.logMonoTime['deviceMotion'] += shift * 1_000_000_000
  road.drive(edit=edit)
  assert not road.runtime.memory.store.entries


@pytest.mark.parametrize('field,value', [('canValid', False), ('canTimeout', True)])
def test_invalid_bus_state_does_not_request_a_speed_ceiling(road, field, value):
  road.learn()
  assert issued(road.drive(edit=lambda sm, d: setattr(sm['carState'], field, value))) == []


@pytest.mark.parametrize('field,value', [('bearingDeg', math.nan), ('speed', -1.0), ('speed', 1.0)])
def test_bad_course_cannot_refresh_an_old_heading(road, field, value):
  entry = road.learn()
  def edit(sm, d):
    if d < 145:
      setattr(sm['gpsLocationExternal'], field, value)
  assert issued(road.drive(edit=edit)) == []
  assert entry['count'] == 2
  assert issued(road.drive())


def test_losing_position_after_course_does_not_restart_the_grace_period(road):
  road.learn()
  def edit(sm, d):
    if d < 65.:
      sm['gpsLocationExternal'].bearingDeg = math.nan
    if d < 47.:
      sm['gpsLocationExternal'].hasFix = False
  # At 8 m/s the last usable course expires 20 m after it disappeared, even if positions kept arriving.
  got = issued(road.drive(edit=edit))
  assert got[-1][0] == pytest.approx(45., abs=1.)


@pytest.mark.parametrize('breakage', ['no_model', 'no_car', 'garbage'])
def test_sample_never_raises(tmp_path, breakage):
  runtime = BumpRuntime(tmp_path / 'bumps.json', wall_clock=lambda: NOW)
  sm = Bus()
  if breakage != 'no_model':
    sm.put('modelV2', NS(), 5)
  if breakage == 'garbage':
    sm.put('carState', NS(vEgo='fast'), 5)
    sm.put('carControl', None, 5)
  assert runtime.sample(sm) is None
  assert runtime.sample(None) is None
  runtime.flush()


def test_services_to_add():
  runtime = BumpRuntime('/nonexistent/bumps.json')
  assert runtime.services(['carState', 'deviceMotion']) == ['gpsLocationExternal', 'gpsLocation']
  assert runtime.services(['gpsLocationExternal']) == ['gpsLocation']


def test_memory_file_is_written_where_asked_and_survives_a_restart(tmp_path):
  path = tmp_path / 'bumps' / 'bumps.json'
  road = Road(path)
  road.learn()
  road.runtime.flush()
  assert len(json.loads(path.read_text())['bumps']) == 1
  again = Road(path)
  assert issued(again.drive())


# --- the planner ----------------------------------------------------------------------------------------------------------

def planner_frames(ticks=30, speed=12.0):
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import Frame, NOW as FRAME_NOW, DRIVE
  for tick in range(ticks):
    frame = Frame()
    now = FRAME_NOW + tick * 50_000_000
    frame['carState'].vEgo = speed
    frame['carState'].gearShifter = 'drive'
    frame.logMonoTime = dict.fromkeys(frame, now)
    yield frame, now, DRIVE


@pytest.mark.parametrize('experimental', [False, True])
def test_planner_brakes_for_the_ceiling_like_a_navigation_approach(experimental):
  from unittest.mock import patch
  from openpilot.selfdrive.controls.lib import longitudinal_planner as module
  free, humped = (module.LongitudinalPlanner(sonata(), init_v=12.) for _ in range(2))
  lower = False
  for frame, now, drive in planner_frames():
    frame['selfdriveState'].experimentalMode = experimental
    free.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    humped.bump_ceiling_mps = 8.0
    with patch.object(module, 'get_cruise_accel', wraps=module.get_cruise_accel) as cruise:
      humped.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    assert not free.bump_ceiling_applied and humped.bump_ceiling_applied
    assert cruise.call_args.args[1] == 8.0                           # the cruise speed handed on is the ceiling
    assert cruise.call_args.kwargs['base_brake_floor'] <= -1.0       # with a navigation approach's braking capacity
    assert humped.output_a_target <= free.output_a_target
    assert humped.a_cruise >= -1.2 - 1e-6
    lower |= humped.output_a_target < free.output_a_target - 0.1
  assert lower and humped.output_a_target < -0.5


@pytest.mark.parametrize('experimental', [False, True])
@pytest.mark.parametrize('speed', [9.0, 12.0, 14.0])
@pytest.mark.parametrize('ceiling', [5.0, 8.0, 10.0, 11.0, 11.7, 13.0])
def test_planner_with_a_ceiling_never_asks_for_more_than_without(experimental, speed, ceiling):
  # Whatever the ceiling and wherever the car is against it, and also for the two seconds after it is gone.
  from openpilot.selfdrive.controls.lib import longitudinal_planner as module
  free, humped = (module.LongitudinalPlanner(sonata(), init_v=speed) for _ in range(2))
  for tick, (frame, now, drive) in enumerate(planner_frames(ticks=70, speed=speed)):
    frame['selfdriveState'].experimentalMode = experimental
    free.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    humped.bump_ceiling_mps = ceiling if tick < 30 else None
    humped.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    assert humped.a_cruise <= free.a_cruise + 1e-9
    assert humped.output_a_target <= free.output_a_target + 1e-9
    assert tick < 30 or not humped.bump_ceiling_applied


def test_planner_applies_the_lower_of_two_requests_and_leaves_the_set_speed_alone():
  from unittest.mock import patch
  from openpilot.selfdrive.controls.lib import longitudinal_planner as module
  planner = module.LongitudinalPlanner(sonata(), init_v=12.)
  real, calls = module.get_cruise_accel, []
  def recorded(*args, **kwargs):
    calls.append((args, real(*args, **kwargs)))
    return calls[-1][1]
  with patch.object(module, 'get_cruise_accel', recorded):
    for frame, now, drive in planner_frames(ticks=30):
      del calls[:]
      planner.bump_ceiling_mps = 8.0
      planner.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
      (first, ordinary), (second, hump) = calls
      assert first[1] > 8.25 and second[1] == 8.0       # the ordinary request is worked out untouched, then the hump's
      assert second[3] == first[3]                       # both from the same previous request
      assert planner.a_cruise == min(ordinary, hump) and planner.bump_ceiling_applied is (hump < ordinary)
  assert planner.bump_ceiling_applied


@pytest.mark.parametrize('value', [None, math.nan, math.inf, -1.0, 0.0, 1.0, True, 8, '8', 400.0])
def test_planner_ignores_anything_that_is_not_a_lower_real_speed(value):
  from openpilot.selfdrive.controls.lib import longitudinal_planner as module
  free, fed = (module.LongitudinalPlanner(sonata(), init_v=12.) for _ in range(2))
  for frame, now, drive in planner_frames(ticks=12):
    free.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    fed.bump_ceiling_mps = value
    fed.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    assert not fed.bump_ceiling_applied
    assert fed.output_a_target == free.output_a_target and fed.a_cruise == free.a_cruise


@pytest.mark.parametrize('state', ['gasPressed', 'brakePressed', 'standstill', 'disengaged', 'long_off'])
def test_planner_does_not_apply_it_under_the_pedals_or_when_not_driving(state):
  from openpilot.selfdrive.controls.lib import longitudinal_planner as module
  free, fed = (module.LongitudinalPlanner(sonata(), init_v=12.) for _ in range(2))
  for frame, now, drive in planner_frames(ticks=12):
    if state == 'disengaged':
      frame['selfdriveState'].enabled = False
    elif state == 'long_off':
      frame['carControl'].longActive = False
    else:
      setattr(frame['carState'], state, True)
    free.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    fed.bump_ceiling_mps = 8.0
    fed.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
    assert not fed.bump_ceiling_applied
    assert fed.output_a_target == free.output_a_target


def test_lower_navigation_target_wins_and_higher_one_yields():
  from unittest.mock import patch
  from openpilot.selfdrive.controls.lib import longitudinal_planner as module
  for nav, applied in ((6.0, False), (11.9, True)):
    planner, alone = (module.LongitudinalPlanner(sonata(), init_v=12.) for _ in range(2))
    for frame, now, drive in planner_frames(ticks=30):
      planner.bump_ceiling_mps = 8.0
      with patch.object(module, 'navigation_ceiling', return_value=nav):
        planner.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
        alone.update(frame, now_ns=now, drive_id=drive, traffic_mode=False)
      assert planner.a_cruise <= alone.a_cruise + 1e-9
    assert planner.bump_ceiling_applied is applied
    assert (planner.a_cruise < alone.a_cruise - 0.2) is applied      # a navigation target below the hump's is not added to


def test_curve_feedback_is_not_credited_to_a_hump_slowdown():
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.starpilot.longitudinal.cruise_ceiling import CurveCeiling
  planner = LongitudinalPlanner(sonata(), init_v=12.)
  applied = False
  for tick, (frame, now, drive) in enumerate(planner_frames(ticks=60)):
    planner.bump_ceiling_mps = 11. if tick < 30 else 11.9
    planner.update(frame, now_ns=now, drive_id=drive, traffic_mode=False, curve_ceiling=CurveCeiling(11.65, now))
    if planner.bump_ceiling_applied:
      applied = True
      assert not planner.last_curve_ceiling_applied
  assert applied
  assert planner.last_curve_ceiling_applied and not planner.bump_ceiling_applied


# --- closed loop: the planner's cruise law, this car's measured response, the real ceiling ----------------------------------

def closed_loop(tmp_path, height, start_mph, *, brake_floor=None, edit=None):
  """The planner's cruise law and this car's measured response (0.98 of the request, 0.15 s late) driven by the real ceiling.
  Returns the rows and the lowest acceleration asked for."""
  from openpilot.selfdrive.controls.lib.longitudinal_planner import get_cruise_accel
  from openpilot.starpilot.navigation.intent import NAVIGATION_BRAKE_MAGNITUDE
  road = Road(tmp_path / 'bumps.json')
  road.learn(height=height, hump_at=400.0, distance=520.0)
  cp, dt = sonata(), 0.05
  set_speed = start_mph * MPH
  state = {'a': 0.0, 'pipe': deque([0.0] * 3, maxlen=3), 'lowest': 0.0}

  def control(ceiling, v):
    cruise = set_speed if ceiling is None else min(set_speed, ceiling)
    floor = -(NAVIGATION_BRAKE_MAGNITUDE if brake_floor is None else brake_floor) if ceiling is not None else -0.5
    state['a'] = get_cruise_accel(True, cruise, v, state['a'], 0.0, cp, dt, 0.0, True, base_brake_floor=floor)
    state['lowest'] = min(state['lowest'], state['a'])
    actual = 0.98 * state['pipe'][0]
    state['pipe'].append(state['a'])
    return v + actual * dt

  rows = road.drive(speed=set_speed, set_speed=set_speed, height=height, hump_at=400.0, distance=560.0, control=control, edit=edit)
  return rows, state['lowest']


@pytest.mark.parametrize('height,target_mph', [(TALL, 10.9), (STANDARD, 17.9)])
@pytest.mark.parametrize('start_mph', [20, 25, 30, 35, 40])
def test_arrives_at_the_comfort_speed_without_braking_hard(tmp_path, height, target_mph, start_mph):
  rows, lowest = closed_loop(tmp_path, height, start_mph)
  set_speed = start_mph * MPH
  at_hump = min((abs(d), v) for d, _, v in rows)[1]
  before = [v for d, c, v in rows if c is None and d > 0]
  assert max(before) - min(before) < 0.05                      # nothing happens before the ceiling is there
  assert at_hump / MPH == pytest.approx(target_mph, abs=0.4)   # on the hump at the comfort speed
  assert min(v for _, _, v in rows) / MPH >= target_mph - 0.3  # and never slower than it
  # the approach deceleration; from 40 mph a tall hump is just out of range, and the catch-up is capped at 1 m/s2
  assert (-1.0 - 1e-6 if (start_mph, height) == (40, TALL) else -0.85) <= lowest <= -0.6
  # and the car is let go again once it is over
  released = next(d for d, c, _ in rows if c is None and d < 5)
  assert -13.0 < released < -5.0
  assert rows[-1][1] is None and rows[-1][2] > at_hump + 0.8 * (set_speed - at_hump)


@pytest.mark.parametrize('height,target_mph', [(TALL, 10.9), (STANDARD, 17.9)])
def test_from_beyond_the_range_it_slows_as_far_as_one_metre_per_second_squared_allows(tmp_path, height, target_mph):
  rows, lowest = closed_loop(tmp_path, height, 45)
  at_hump = min((abs(d), v) for d, _, v in rows)[1]
  assert target_mph - 0.3 <= at_hump / MPH <= target_mph + 4.0
  assert -1.0 - 1e-6 <= lowest


@pytest.mark.parametrize('brake_floor', [1.0, 2.4])       # the ordinary braking capacity, and a sport profile's
@pytest.mark.parametrize('start_mph', [25, 35])
def test_ceiling_that_appears_late_never_asks_for_more_than_one_metre_per_second_squared(tmp_path, brake_floor, start_mph):
  # GPS comes back 40 m before the hump: the envelope is far below the car. Slow what can be slowed gently, and no more.
  def edit(sm, d):
    if d > 40:
      sm['gpsLocationExternal'].hasFix = False
  rows, lowest = closed_loop(tmp_path, TALL, start_mph, brake_floor=brake_floor, edit=edit)
  first = next(d for d, c, _ in rows if c is not None)
  assert first == pytest.approx(40.0, abs=2.0)
  assert -1.0 - 1e-6 <= lowest <= -0.9
  at_hump = min((abs(d), v) for d, _, v in rows)[1]
  assert at_hump < start_mph * MPH - 1.5
