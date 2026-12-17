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
  def update(self, timeout=0):
    pass


def _intent(tmp_path, cp, monkeypatch):
  monkeypatch.setattr(tc, "storage_dir", lambda: tmp_path / "turns")
  params = Params(str(tmp_path / "params"))
  params.put_bool(TURN_KEY, True, block=True)
  return TurnIntent(params, cp)


def _drive(intent, path, length, *, left=lambda s: True, right=lambda s: False, torque=lambda s: 0., speed=SPEED,
           gps=True, accuracy=1.0, gps_lag_s=0.0, current=log.Desire.none):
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
  _drive(_intent(tmp_path, SONATA, monkeypatch), right_turn, 160.0, right=lambda s: 30.0 <= s <= 130.0)
  assert len(_corners(tmp_path)) == 1
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0)
  _, _, y, _ = _first(out, log.Desire.turnLeft)
  release = tc.TURN_RADIUS + tc.PULSE_LEAD_S * SPEED + tc.CROSS_MARGIN_M
  assert -y == pytest.approx(release, abs=1.0)


def test_signal_given_inside_the_release_distance_goes_at_once(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 95.0)   # 15 m out
  assert _first(out, log.Desire.turnLeft)[0] == pytest.approx(95.0, abs=.3)


@pytest.mark.parametrize("trouble", [{"gps": False}, {"accuracy": 30.0}, {"gps_lag_s": 1.5}])
def test_without_a_good_fix_the_pulse_goes_at_once(tmp_path, monkeypatch, trouble):
  _learn_left(tmp_path, monkeypatch)
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0, **trouble)
  assert _first(out, log.Desire.turnLeft)[0] == pytest.approx(20.0, abs=.3)


def test_the_driver_turning_left_releases_the_pulse(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  out = _drive(_intent(tmp_path, SONATA, monkeypatch), left_turn, 100.0, left=lambda s: s >= 20.0,
               torque=lambda s: 200.0 if s >= 40.0 else 0.0)
  assert _first(out, log.Desire.turnLeft)[0] == pytest.approx(40.0, abs=.3)


@pytest.mark.parametrize("speed", [5.0, 0.5])
def test_a_hold_never_outlasts_its_distance_or_time(tmp_path, speed):
  timing = tc.LeftTurnTiming(tc.TurnCorners(tmp_path / "corners.json"))
  timing.corners.left_corner = lambda now: (100.0, 90.0, True)     # a corner that never comes nearer
  sm = SM(carState=SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=speed, steeringPressed=False, steeringTorque=0.))
  sm.logMonoTime, sm.valid = {}, {}
  timing.corners.gps = sm                                               # no fix: only the hold's own limits act
  now, held = 0, 0.0
  timing.observe(sm, now)
  while timing.hold(sm, now):
    now += 50_000_000
    held += .05
    timing.observe(sm, now)
  budget = 100.0 - tc.release_distance(90.0, speed, True) + tc.HOLD_SLACK_M
  assert held == pytest.approx(min(budget / speed, tc.HOLD_MAX_S), abs=.1)
  timing.observe(SM(carState=SimpleNamespace(leftBlinker=False, rightBlinker=False)), now)   # the next signal starts over
  timing.observe(sm, now)
  assert timing.hold(sm, now) is True


def test_stopping_during_a_hold_does_not_use_it_up(tmp_path):
  timing = tc.LeftTurnTiming(tc.TurnCorners(tmp_path / "corners.json"))
  timing.corners.left_corner = lambda now: (60.0, 90.0, True)
  moving = SM(carState=SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=5.0, steeringPressed=False, steeringTorque=0.))
  moving.logMonoTime, moving.valid = {}, {}
  timing.corners.gps = moving
  timing.observe(moving, 0)
  assert timing.hold(moving, 0)
  # 60 s queued at a light: TurnIntent does not ask while the car is stopped
  assert timing.hold(moving, 60_000_000_000)
  assert timing.held_s <= tc.FRAME_CAP_S


def test_right_turns_lane_changes_and_other_cars_are_untouched(tmp_path, monkeypatch):
  _learn_left(tmp_path, monkeypatch)
  _drive(_intent(tmp_path, SONATA, monkeypatch), right_turn, 160.0, right=lambda s: 30.0 <= s <= 130.0)
  assert len(_corners(tmp_path)) == 2
  for path, signal in ((right_turn, {"right": lambda s: s >= 20.0}),):
    ours = _drive(_intent(tmp_path, SONATA, monkeypatch), path, 100.0, **signal)
    theirs = _drive(_intent(tmp_path / "o", OTHER, monkeypatch), path, 100.0, **signal)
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
