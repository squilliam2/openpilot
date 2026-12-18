"""Sonata Hybrid left-turn timing at learned corners (starpilot/navigation/turn_corners.py, SONATA.md "Dec 17").

The roads here are made up: a north-south road and an east-west road crossing at an arbitrary place. The car's
northbound lane meets its westbound lane at the corner (0, 0) in local metres.
"""
import ast
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.starpilot.lateral.turn_initiation_preferences import KEY as TURN_KEY
from openpilot.starpilot.navigation import turn_corners as tc
from openpilot.starpilot.navigation.intent import TurnIntent

REPO = Path(__file__).parents[3]
LAT0, LON0 = 12.5, 45.25          # an arbitrary point, nobody's position
ARC = 10.0                         # the test car's turn radius, m
SPEED = 5.0                        # m/s, 11 mph
SERVICES = ("carState", "carControl", "deviceState", "longitudinalPlan")
SONATA = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
OTHER = interfaces[TOYOTA.TOYOTA_COROLLA_TSS2].get_non_essential_params(TOYOTA.TOYOTA_COROLLA_TSS2)


def left_turn(s, approach=110.0):
  """North on x = 0 into a left turn whose corner is the origin, then west on y = 0. (x, y, bearing)."""
  if s <= approach - ARC:
    return 0.0, s - approach, 0.0
  s -= approach - ARC
  if s <= math.pi / 2 * ARC:
    a = s / ARC
    return -ARC + ARC * math.cos(a), -ARC + ARC * math.sin(a), -math.degrees(a) % 360.0
  return -ARC - (s - math.pi / 2 * ARC), 0.0, 270.0


def right_turn(s, approach=110.0):
  """East on y = -3.5 (the other side of the east-west road) into a right turn south on x = -3.5."""
  x0, y0 = -3.5 - approach, -3.5
  if s <= approach - ARC:
    return x0 + s, y0, 90.0
  s -= approach - ARC
  if s <= math.pi / 2 * ARC:
    a = s / ARC
    return -3.5 - ARC + ARC * math.sin(a), y0 - ARC + ARC * math.cos(a), (90.0 + math.degrees(a)) % 360.0
  return -3.5, y0 - ARC - (s - math.pi / 2 * ARC), 180.0


def straight_north(s, start=-300.0):
  return 0.0, start + s, 0.0


class SM(dict):
  def update(self, *args, **kwargs):
    pass


def _intent(tmp_path, cp, monkeypatch):
  monkeypatch.setattr(tc, "storage_dir", lambda: tmp_path / "turns")
  params = Params(str(tmp_path / "params"))
  params.put_bool(TURN_KEY, True, block=True)
  return TurnIntent(params, cp)


def _drive(intent, path, length, *, left=lambda s: True, right=lambda s: False, torque=lambda s: 0., speed=SPEED,
           gps=True, accuracy=1.0, gps_lag_s=0.0, current=log.Desire.none, edit=None):
  """Drive the path at a constant speed. Returns [(travel, x, y, desire)] for every 20 Hz model frame."""
  now, out, s, stamp = 20_000_000_000, [], 0.0, 0
  frame = 0
  while s <= length:
    now += 50_000_000
    frame += 1
    s += speed * .05
    x, y, bearing = path(s)
    if frame % 2 == 0:            # 10 Hz device GPS
      stamp = now
      fix_x, fix_y, fix_bearing = x, y, bearing
    lat, lon = tc._geo(LAT0, LON0, fix_x, fix_y) if stamp else (0.0, 0.0)
    cs = SimpleNamespace(canValid=True, canTimeout=False, gearShifter="drive", vEgo=speed, standstill=speed == 0,
                         brakePressed=False, leftBlinker=left(s), rightBlinker=right(s), leftBlindspot=False,
                         rightBlindspot=False, steeringPressed=abs(torque(s)) >= 150, steeringTorque=torque(s), steeringAngleDeg=0.)
    data = {"carState": cs, "carControl": SimpleNamespace(latActive=True),
            "deviceState": SimpleNamespace(started=True, startedMonoTime=1),
            "longitudinalPlan": SimpleNamespace(shouldStop=False, modelMonoTime=now),
            "gpsLocationExternal": SimpleNamespace(latitude=lat, longitude=lon, bearingDeg=fix_bearing if stamp else 0.,
                                                   speed=speed, horizontalAccuracy=accuracy, hasFix=True, source="ublox")}
    sm = SM(data)
    sm.valid = dict.fromkeys((*SERVICES, "gpsLocationExternal"), True)
    sm.alive = dict.fromkeys((*SERVICES, "gpsLocationExternal"), True)
    sm.logMonoTime = dict.fromkeys(SERVICES, now)
    if gps and stamp:
      sm.logMonoTime["gpsLocationExternal"] = stamp - int(gps_lag_s * 1e9)
    if edit is not None:
      edit(sm)
    if intent.left_timing is not None:
      intent.left_timing.corners.gps = sm       # on the car: its own SubMaster for the device GPS services
    out.append((s, x, y, intent.select(sm, now, current, supported=True, model_stop=False)))
  return out


def _first(out, desire):
  return next(row for row in out if row[3] == desire)


def _learn_left(tmp_path, monkeypatch):
  _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 160.0, left=lambda s: 30.0 <= s <= 130.0)


def _corners(tmp_path):
  return tc.read_entries(tmp_path / "turns" / "corners.json")


def test_a_signalled_left_turn_teaches_its_corner(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  (corner,) = _corners(tmp_path)
  x, y = tc._local(LAT0, LON0, corner["lat"], corner["lon"])
  assert math.hypot(x, y) < .5
  assert abs(tc._wrap(corner["a"] - 0.0)) < 1.0 and abs(tc._wrap(corner["e"] - 270.0)) < 1.0 and corner["n"] == 1
  _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 160.0, left=lambda s: 30.0 <= s <= 130.0)
  (again,) = _corners(tmp_path)
  assert again["n"] == 2


def test_unsignalled_or_fast_turns_teach_nothing(tmp_path, monkeypatch):
  _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 160.0, left=lambda s: False)
  _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 160.0, left=lambda s: 30.0 <= s <= 130.0, speed=12.0)
  _drive(_intent(tmp_path, SONATA, monkeypatch), straight_north, 400.0, left=lambda s: 100.0 <= s <= 140.0)
  assert _corners(tmp_path) == []


@pytest.mark.parametrize("edit", [
  lambda sm: setattr(sm["carState"], "rightBlinker", True),  # hazards
  lambda sm: setattr(sm["carState"], "gearShifter", "reverse"),
  lambda sm: setattr(sm["carState"], "canTimeout", True),
  lambda sm: sm.valid.update(carState=False),
  lambda sm: sm.logMonoTime.update(carState=sm.logMonoTime["carState"] - 150_000_000),
])
def test_untrusted_or_ambiguous_signals_cannot_teach_a_new_corner(tmp_path, monkeypatch, edit):
  _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 160.0, edit=edit)
  assert _corners(tmp_path) == []


def test_unknown_place_sends_the_pulse_at_once_as_on_any_car(tmp_path, monkeypatch):
  signal = {"left": lambda s: s >= 20.0}
  ours = _drive(_intent(tmp_path / "s", SONATA, monkeypatch), left_turn, 100.0, **signal)
  theirs = _drive(_intent(tmp_path / "o", OTHER, monkeypatch), left_turn, 100.0, **signal)
  assert [row[3] for row in ours] == [row[3] for row in theirs]
  assert _first(ours, log.Desire.turnLeft)[0] == pytest.approx(20.0, abs=.3)


def test_a_known_corner_holds_the_pulse_until_the_turn_is_near(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0)
  s, x, y, _ = _first(out, log.Desire.turnLeft)
  release = tc.TURN_RADIUS * math.tan(math.radians(45.0)) + tc.PULSE_LEAD_S * SPEED   # 24 m before the corner
  assert -y == pytest.approx(release, abs=1.5)
  assert {row[3] for row in out if row[0] < s} == {log.Desire.none}
  assert {row[3] for row in out if row[0] >= s} == {log.Desire.turnLeft}       # then held on, as StarPilot does


def test_a_corner_learned_from_another_turn_releases_with_a_margin(tmp_path, monkeypatch):
  _drive(_intent(tmp_path, SONATA, monkeypatch), right_turn, 160.0, left=lambda s: False, right=lambda s: 30.0 <= s <= 130.0)
  assert len(_corners(tmp_path)) == 1
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0)
  _, _, y, _ = _first(out, log.Desire.turnLeft)
  release = tc.TURN_RADIUS + tc.PULSE_LEAD_S * SPEED + tc.CROSS_MARGIN_M
  assert -y == pytest.approx(release, abs=1.0)


def test_signal_given_inside_the_release_distance_goes_at_once(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 95.0)   # 15 m out
  assert _first(out, log.Desire.turnLeft)[0] == pytest.approx(95.0, abs=.3)


def _signal_frame(intent, *, tick, left=True, active=True, blocked=False, valid=True, stop=False, speed=SPEED,
                  brake=False, fault=False, plan_stop=False, lead=True, right=False, angle=0.):
  now = 20_000_000_000 + tick * 50_000_000
  sm = SM(carState=SimpleNamespace(canValid=True, canTimeout=False, gearShifter="drive", vEgo=speed,
                                   standstill=stop, brakePressed=brake, leftBlinker=left, rightBlinker=right,
                                   leftBlindspot=blocked, rightBlindspot=False, steeringPressed=False,
                                   steeringTorque=0., steerFaultTemporary=fault, steerFaultPermanent=False,
                                   steeringAngleDeg=angle),
          carControl=SimpleNamespace(latActive=active, currentCurvature=0.),
          deviceState=SimpleNamespace(started=True, startedMonoTime=1),
          longitudinalPlan=SimpleNamespace(shouldStop=plan_stop, modelMonoTime=now, hasLead=lead),
          radarState=SimpleNamespace(leadOne=SimpleNamespace(present=lead, dRel=4.0, vLead=0.)))   # stopped 4 m ahead
  sm.logMonoTime = dict.fromkeys((*SERVICES, "radarState"), now)
  sm.valid = dict.fromkeys((*SERVICES, "radarState"), True)
  sm.valid['carState'] = valid
  sm.alive = dict.fromkeys(SERVICES, True)
  intent.left_timing.corners.gps = sm
  return intent.select(sm, now, log.Desire.none, supported=True, model_stop=False)


@pytest.mark.parametrize('interruption', [{'blocked': True}, {'active': False}, {'valid': False},
                                          {'valid': False, 'left': False}, {'valid': False, 'stop': True}])
def test_no_second_left_pulse_after_interrupted_delivery(tmp_path, monkeypatch, interruption):
  intent = _intent(tmp_path, SONATA, monkeypatch)
  schedule = [{'left': False}, {}, {}, interruption, {}, {}, {'left': False}, {}]
  out = [_signal_frame(intent, tick=i, **kw) for i, kw in enumerate(schedule)]
  # ModelState.run consumes a rising edge. Returning turnLeft after one withheld frame is another pulse.
  assert [i for i, value in enumerate(out) if value == log.Desire.turnLeft and out[i - 1] != value] == [1, 7]


@pytest.mark.parametrize('gate', [{'blocked': True}, {'fault': True}, {'active': False}])
def test_gate_before_first_left_pulse_does_not_require_a_nudge(tmp_path, monkeypatch, gate):
  intent = _intent(tmp_path, SONATA, monkeypatch)
  assert _signal_frame(intent, tick=0, left=False) == log.Desire.none
  assert _signal_frame(intent, tick=1, **gate) == log.Desire.none
  assert _signal_frame(intent, tick=2) == log.Desire.turnLeft


def test_model_cue_is_not_deferred_or_reissued_when_the_brake_is_released(tmp_path, monkeypatch):
  intent = _intent(tmp_path, SONATA, monkeypatch)
  assert _signal_frame(intent, tick=0, left=False) == log.Desire.none
  for i in range(1, 130):
    assert _signal_frame(intent, tick=i, brake=i < 123) == log.Desire.turnLeft


def test_a_real_stop_can_restart_the_signal_turn_without_driver_torque(tmp_path, monkeypatch):
  intent = _intent(tmp_path, SONATA, monkeypatch)
  schedule = [{'left': False}, {}, {'plan_stop': True}, {'stop': True, 'speed': 0.}, {'plan_stop': True}, {}]
  out = [_signal_frame(intent, tick=i, **kw) for i, kw in enumerate(schedule)]
  assert [i for i, value in enumerate(out) if value == log.Desire.turnLeft] == [1, 5]


@pytest.mark.parametrize("lead", [True, False])
@pytest.mark.parametrize("first_cue", [False, True])
def test_sonata_acknowledges_a_stop_with_lateral_inactive_and_waits_for_authority(tmp_path, monkeypatch, first_cue, lead):
  from openpilot.starpilot.aol.runtime import ordinary_lateral_requested
  stopped = SimpleNamespace(standstill=True, vEgo=0., steerFaultTemporary=False, steerFaultPermanent=False)
  active = ordinary_lateral_requested(True, stopped, SONATA)
  assert not active
  intent = _intent(tmp_path, SONATA, monkeypatch)
  schedule = [{'left': False}, {'plan_stop': not first_cue}, {'plan_stop': True},
              {'stop': True, 'speed': 0., 'active': active, 'lead': lead}, {'active': False}, {'plan_stop': True}, {}]
  out = [_signal_frame(intent, tick=i, **kw) for i, kw in enumerate(schedule)]
  # A cue held through the stop goes when the stop request clears. One sent before the stop (the model forgets it
  # within seconds) goes once more as lateral returns, but only first in line: in a queue the single cue stands.
  expected = [6] if not first_cue else [1] if lead else [1, 6]
  assert [i for i, value in enumerate(out) if value == log.Desire.turnLeft] == expected


def test_sonata_creeping_in_a_queue_cannot_keep_pulsing_a_held_signal(tmp_path, monkeypatch):
  intent = _intent(tmp_path, SONATA, monkeypatch)
  # Route 28, two stationary intervals on one signal. The first departure was still under braking.
  stop = {'stop': True, 'speed': 0., 'active': False}
  schedule = [{'left': False}, {}, stop, stop, {'brake': True, 'speed': .32}, stop, stop,
              {'speed': .45}, {}, {'left': False}, {}]
  out = [_signal_frame(intent, tick=i, **kw) for i, kw in enumerate(schedule)]
  assert [i for i, value in enumerate(out) if value == log.Desire.turnLeft] == [1, 10]


@pytest.mark.parametrize("failure", [{"valid": False}, {"fault": True}, {"speed": 5.}, {"stop": False}])
def test_inactive_or_unreliable_stop_cannot_clear_a_planner_hold(tmp_path, monkeypatch, failure):
  intent = _intent(tmp_path, SONATA, monkeypatch)
  assert _signal_frame(intent, tick=0, plan_stop=True) == log.Desire.none
  stopped = {"stop": True, "speed": 0., "active": False, **failure}
  assert _signal_frame(intent, tick=1, **stopped) == log.Desire.none
  assert _signal_frame(intent, tick=2) == log.Desire.none


@pytest.mark.parametrize("valid", [False, True])
def test_cancel_at_speed_closes_the_old_signal_stop_hold_only_with_fresh_data(tmp_path, monkeypatch, valid):
  intent = _intent(tmp_path, SONATA, monkeypatch)
  assert _signal_frame(intent, tick=0, left=False) == log.Desire.none
  assert _signal_frame(intent, tick=1, plan_stop=True) == log.Desire.none
  # A canceled maneuver can be followed by many minutes above the 20 mph signal threshold.
  assert _signal_frame(intent, tick=2, left=False, speed=14., valid=valid) == log.Desire.none
  assert _signal_frame(intent, tick=3) == (log.Desire.turnLeft if valid else log.Desire.none)


@pytest.mark.parametrize("trouble", [{"gps": False}, {"accuracy": 0.0}, {"accuracy": 30.0}, {"gps_lag_s": 1.5}])
def test_without_a_good_fix_the_pulse_goes_at_once(tmp_path, monkeypatch, trouble):
  _learn_left(tmp_path, monkeypatch)
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0, **trouble)
  assert _first(out, log.Desire.turnLeft)[0] == pytest.approx(20.0, abs=.3)


@pytest.mark.parametrize('gap,step', [(4, 1.), (1, 70.)])
def test_a_new_gps_track_never_inherits_the_previous_road_heading(tmp_path, gap, step):
  owner = tc.TurnCorners(tmp_path / 'corners.json')
  key = 'gpsLocationExternal'
  stamp = 10_000_000_000
  fix = SimpleNamespace(latitude=LAT0, longitude=LON0, speed=5., bearingDeg=0., horizontalAccuracy=1.,
                        hasFix=True, source='ublox')
  sm = SM({key: fix})
  sm.valid, sm.logMonoTime = {key: True}, {key: stamp}
  owner.gps = sm
  owner.observe(stamp, False)
  assert owner.last_bearing == (stamp, 0.)
  fix.speed = -1.
  assert owner.fix(sm, stamp) is None
  fix.speed = .5
  fix.latitude, fix.longitude = tc._geo(LAT0, LON0, 0., step)
  stamp += gap * 1_000_000_000
  sm.logMonoTime[key] = stamp
  owner.observe(stamp, True)
  assert not owner.failed and owner.last_bearing is None


def test_the_driver_turning_left_releases_the_pulse(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0,
               torque=lambda s: 200.0 if s >= 40.0 else 0.0)
  assert _first(out, log.Desire.turnLeft)[0] == pytest.approx(40.0, abs=.3)


@pytest.mark.parametrize("speed", [5.0, 0.5])
def test_a_hold_never_outlasts_its_distance_or_time(tmp_path, speed):
  timing = tc.LeftTurnTiming(tc.TurnCorners(tmp_path / "corners.json"))
  timing.corners.left_corner = lambda now_ns: (100.0, 90.0, True)     # a corner that never comes nearer
  sm = SM(carState=SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=speed, steeringPressed=False, steeringTorque=0.,
                                   canValid=True, canTimeout=False, gearShifter="drive"))
  sm.logMonoTime, sm.valid, sm.alive = {"carState": 1}, {"carState": True}, {"carState": True}
  timing.corners.gps = sm                                               # no fix: only the hold's own limits act
  now, held = 1, 0.0
  timing.observe(sm, now)
  while timing.hold(sm, now):
    now += 50_000_000
    sm.logMonoTime["carState"] = now
    held += .05
    timing.observe(sm, now)
  budget = 100.0 - tc.release_distance(90.0, speed, True) + tc.HOLD_SLACK_M
  assert held == pytest.approx(min(budget / speed, tc.HOLD_MAX_S), abs=.1)
  neutral = SM(carState=SimpleNamespace(leftBlinker=False, rightBlinker=False, canValid=True, canTimeout=False))
  neutral.logMonoTime = {'carState': now}
  neutral.valid = neutral.alive = {'carState': True}
  timing.observe(neutral, now)  # a fresh neutral signal starts the next opportunity
  timing.observe(sm, now)
  assert timing.hold(sm, now) is True


def test_stopping_during_a_hold_does_not_use_it_up(tmp_path):
  timing = tc.LeftTurnTiming(tc.TurnCorners(tmp_path / "corners.json"))
  timing.corners.left_corner = lambda now_ns: (60.0, 90.0, True)
  moving = SM(carState=SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=5.0, steeringPressed=False, steeringTorque=0.,
                                       canValid=True, canTimeout=False, gearShifter="drive"))
  moving.logMonoTime, moving.valid, moving.alive = {"carState": 1}, {"carState": True}, {"carState": True}
  timing.corners.gps = moving
  timing.observe(moving, 1)
  assert timing.hold(moving, 1)
  # 60 s queued at a light: TurnIntent does not ask while the car is stopped
  assert timing.hold(moving, 60_000_000_000)
  assert timing.held_s <= tc.FRAME_CAP_S


def test_right_turns_lane_changes_and_other_cars_are_untouched(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  _drive(_intent(tmp_path, SONATA, monkeypatch), right_turn, 160.0, left=lambda s: False, right=lambda s: 30.0 <= s <= 130.0)
  assert len(_corners(tmp_path)) == 2
  signal = {"left": lambda s: False, "right": lambda s: s >= 20.0}
  ours = _drive(_intent(tmp_path, SONATA, monkeypatch), right_turn, 100.0, **signal)
  theirs = _drive(_intent(tmp_path / "o", OTHER, monkeypatch), right_turn, 100.0, **signal)
  assert _first(ours, log.Desire.turnRight)[0] == pytest.approx(20.0, abs=.3)
  assert [row[3] for row in ours] == [row[3] for row in theirs]
  lane_change = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0,
                       current=log.Desire.laneChangeLeft)
  assert {row[3] for row in lane_change} == {log.Desire.laneChangeLeft}
  # other cars never read or write corners, even with the GPS running
  other = _intent(tmp_path / "x", OTHER, monkeypatch)
  assert other.left_timing is None
  _drive(other, left_turn, 160.0, left=lambda s: 30.0 <= s <= 130.0)
  assert not (tmp_path / "x" / "turns").exists()


def test_corner_file_is_private_and_bounded(tmp_path):
  corners = tc.TurnCorners(tmp_path / "turns" / "corners.json")
  corners.entries = []
  for k in range(tc.MAX_ENTRIES + 25):
    corners.entries.append({"lat": 1.0 + k * 1e-3, "lon": 2.0, "a": 0.0, "e": 270.0, "n": 1})
  corners._save()
  path = tmp_path / "turns" / "corners.json"
  assert os.stat(path).st_mode & 0o777 == 0o600
  assert os.stat(path.parent).st_mode & 0o777 == 0o700
  kept = tc.read_entries(path)
  assert len(kept) == tc.MAX_ENTRIES and kept[-1]["lat"] == pytest.approx(1.0 + (tc.MAX_ENTRIES + 24) * 1e-3)
  assert os.path.getsize(path) <= tc.MAX_BYTES


@pytest.mark.parametrize("content", [b"", b"{", b"[]", b'{"version": 2, "corners": []}', b'{"version": 1, "corners": {}}',
                                     b"\xff\xfe", b'{"version": 1, "corners": [' + b"[" * 100000 + b"]]}",
                                     b" " * (tc.MAX_BYTES + 1)])
def test_a_corrupt_file_means_no_corners_and_no_failure(tmp_path, monkeypatch, content):
  (tmp_path / "turns").mkdir()
  (tmp_path / "turns" / "corners.json").write_bytes(content)
  assert tc.read_entries(tmp_path / "turns" / "corners.json") == []
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0)
  assert _first(out, log.Desire.turnLeft)[0] == pytest.approx(20.0, abs=.3)


def test_bad_entries_are_dropped_and_links_are_not_followed(tmp_path):
  good = {"lat": 1.0, "lon": 2.0, "a": 10.0, "e": 280.0, "n": 3}
  bad = [{"lat": float("nan"), "lon": 2.0, "a": 0.0, "e": 0.0, "n": 1}, {"lat": 1.0, "lon": 2.0, "a": 400.0, "e": 0.0, "n": 1},
         {"lat": 1.0, "lon": 2.0, "a": 0.0, "e": 0.0, "n": True}, {"lat": 1.0, "lon": 2.0, "a": 0.0, "e": 0.0, "n": 0},
         {"lat": "1", "lon": 2.0, "a": 0.0, "e": 0.0, "n": 1}, [1, 2], None]
  path = tmp_path / "corners.json"
  path.write_text(json.dumps({"version": 1, "corners": bad + [good]}))
  assert tc.read_entries(path) == [good]
  link = tmp_path / "link.json"
  link.symlink_to(path)
  assert tc.read_entries(link) == []


def test_nothing_is_logged_and_no_new_params():
  source = (REPO / "starpilot/navigation/turn_corners.py").read_text()
  tree = ast.parse(source)
  names = {node.id for node in ast.walk(tree) if isinstance(node, ast.Name)} | \
          {node.attr for node in ast.walk(tree) if isinstance(node, ast.Attribute)}
  assert not names & {"print", "cloudlog", "warning", "event", "error", "info", "debug", "Params", "put", "put_bool"}
  imported = {alias.name for node in ast.walk(tree) if isinstance(node, (ast.Import, ast.ImportFrom)) for alias in node.names}
  assert imported <= {"annotations", "bisect", "json", "math", "os", "Path", "starpilot_storage_root", "messaging"}


def test_only_the_sonata_opens_the_gps_and_modeld_is_untouched(tmp_path, monkeypatch):
  opened = []
  monkeypatch.setattr(tc, "gps_source", lambda: opened.append(1) or SM())
  for cp, count in ((OTHER, 0), (SONATA, 1)):
    intent = _intent(tmp_path / str(count), cp, monkeypatch)
    sm = SM(carState=SimpleNamespace(leftBlinker=True, rightBlinker=False))
    sm.logMonoTime, sm.valid, sm.alive = {}, {}, {}
    for now in range(3):
      intent.select(sm, now, log.Desire.none, supported=True, model_stop=False)
    assert len(opened) == count
  # modeld.py is a pinned FLM producer: the GPS is read by turn_corners itself, not added to modeld's SubMaster
  assert "gpsLocation" not in (REPO / "selfdrive/modeld/modeld.py").read_text()
