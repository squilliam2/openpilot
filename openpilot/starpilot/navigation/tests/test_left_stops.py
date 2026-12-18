"""Sonata Hybrid: signalled left turns through stops, where the car drops lateral authority (SONATA.md "Dec 17 (late)").

On route 23 lateral control was off at every one of 16 standstills (it drops below about 0.3 m/s and returns at
0.32-0.4 m/s), and the model's own desireState for a left cue fell from 1 to 0 within 7 s. modeld reacts only to a
rising edge of the desire, so "a cue" below is a frame that returns turnLeft after one that did not.

The roads are made up: north on x = 0 into a left turn whose corner is the origin (as in test_turn_corners.py).
"""
import math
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

LAT0, LON0 = 12.5, 45.25          # an arbitrary point, nobody's position
ARC = 10.0
SERVICES = ("carState", "carControl", "deviceState", "longitudinalPlan")
SONATA = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
STARPILOT = interfaces[TOYOTA.TOYOTA_COROLLA_TSS2].get_non_essential_params(TOYOTA.TOYOTA_COROLLA_TSS2)
LEFT = log.Desire.turnLeft


class SM(dict):
  def update(self, *args, **kwargs):
    pass


def left_turn(s, approach=110.0):
  if s <= approach - ARC:
    return 0.0, s - approach, 0.0
  s -= approach - ARC
  if s <= math.pi / 2 * ARC:
    a = s / ARC
    return -ARC + ARC * math.cos(a), -ARC + ARC * math.sin(a), -math.degrees(a) % 360.0
  return -ARC - (s - math.pi / 2 * ARC), 0.0, 270.0


def _intent(tmp_path, cp, monkeypatch):
  monkeypatch.setattr(tc, "storage_dir", lambda: tmp_path / "turns")
  params = Params(str(tmp_path / "params"))
  params.put_bool(TURN_KEY, True, block=True)
  return TurnIntent(params, cp)


def cues(out, desire=LEFT):
  return [i for i, d in enumerate(out) if d == desire and (i == 0 or out[i - 1] != desire)]


def frame(intent, *, tick, left=True, right=False, active=True, stop=False, speed=5.0, plan_stop=False, lead=False,
          lead_d=4.0, lead_v=0., radar=True, gps=None, gps_tick=None, angle=0.):
  """One 20 Hz model frame. Lateral authority, the lead ahead (radarState, stopped 4 m ahead unless given) and an
  optional device GPS fix are inputs."""
  now = 20_000_000_000 + tick * 50_000_000
  sm = SM(carState=SimpleNamespace(canValid=True, canTimeout=False, gearShifter="drive", vEgo=speed, aEgo=0.,
                                   standstill=stop, brakePressed=False, leftBlinker=left, rightBlinker=right,
                                   leftBlindspot=False, rightBlindspot=False, steeringPressed=False,
                                   steeringTorque=0., steerFaultTemporary=False, steerFaultPermanent=False,
                                   steeringAngleDeg=angle),
          carControl=SimpleNamespace(latActive=active, currentCurvature=0.),
          deviceState=SimpleNamespace(started=True, startedMonoTime=1),
          longitudinalPlan=SimpleNamespace(shouldStop=plan_stop, modelMonoTime=now, hasLead=lead),
          radarState=SimpleNamespace(leadOne=SimpleNamespace(present=lead, dRel=lead_d, vLead=lead_v)))
  sm.logMonoTime = dict.fromkeys(SERVICES, now)
  sm.logMonoTime["radarState"] = now if radar else now - 1_000_000_000
  sm.valid = dict.fromkeys((*SERVICES, "radarState"), True)
  sm.alive = dict.fromkeys(SERVICES, True)
  if gps is not None:
    sm["gpsLocationExternal"] = gps
    sm.valid["gpsLocationExternal"] = True
    sm.logMonoTime["gpsLocationExternal"] = 20_000_000_000 + (tick if gps_tick is None else gps_tick) * 50_000_000
  if intent.left_timing is not None:
    intent.left_timing.corners.gps = sm
  return intent.select(sm, now, log.Desire.none, supported=True, model_stop=False)


def run(intent, schedule):
  return [frame(intent, tick=i, **kw) for i, kw in enumerate(schedule)]


STOP = {'stop': True, 'speed': 0., 'active': False}
GREEN = [{'speed': .35}, {'speed': 1.}, {'speed': 2.}] + [{'speed': 3.} for _ in range(20)]


def red_light(planner_hold=False, standstill=True, wait=600):
  """The cue goes out while rolling (frame 1), then 30 s at a light with lateral off, then green."""
  approach = [{'left': False}] + [{} for _ in range(20)]
  if planner_hold:
    approach += [{'speed': 1.0, 'plan_stop': True}]           # the planner asks to stop while lateral is on
  approach += [{'speed': .2, 'active': False}]                # below 0.3 m/s the Sonata drops lateral
  still = STOP if standstill else {'speed': .2, 'active': False}
  return approach + [still] * wait + GREEN


# -- a cue sent before the stop goes once more at green, first in line ---------------------------------------------
@pytest.mark.parametrize("standstill", [True, False], ids=["standstill", "crawl"])
def test_a_cue_sent_before_a_red_light_goes_again_at_green_as_on_starpilot(tmp_path, monkeypatch, standstill):
  schedule = red_light(standstill=standstill)
  green = len(schedule) - len(GREEN)
  assert cues(run(_intent(tmp_path / "o", STARPILOT, monkeypatch), schedule)) == [1, green]
  assert cues(run(_intent(tmp_path / "s", SONATA, monkeypatch), schedule)) == [1, green]


def test_a_planner_stop_hold_then_a_lateral_off_stop_still_starts_the_turn_at_green(tmp_path, monkeypatch):
  # StarPilot keeps this hold for good on a car without lateral at rest; the Sonata clears it at the stop.
  schedule = red_light(planner_hold=True)
  green = len(schedule) - len(GREEN)
  assert cues(run(_intent(tmp_path / "o", STARPILOT, monkeypatch), schedule)) == [1]
  sonata = _intent(tmp_path / "s", SONATA, monkeypatch)
  assert cues(run(sonata, schedule)) == [1, green]
  assert sonata.signal_stop_hold is False


def test_right_turns_through_a_lateral_off_stop_are_exactly_starpilot(tmp_path, monkeypatch):
  for hold in (False, True):
    schedule = [dict(kw, right=kw.get('left', True), left=False) for kw in red_light(planner_hold=hold)]
    schedule[0]['right'] = False
    ours = run(_intent(tmp_path / f"s{hold}", SONATA, monkeypatch), schedule)
    assert ours == run(_intent(tmp_path / f"o{hold}", STARPILOT, monkeypatch), schedule)


# -- in a queue the single cue stands -------------------------------------------------------------------------------
def test_queue_creep_behind_a_lead_keeps_a_single_cue(tmp_path, monkeypatch):
  stop, creep = dict(STOP, lead=True), {'speed': .45, 'lead': True}
  schedule = [{'left': False}, {'lead': True}] + ([stop] * 40 + [{'speed': .2, 'active': False, 'lead': True}] + [creep] * 10) * 4
  assert cues(run(_intent(tmp_path, SONATA, monkeypatch), schedule)) == [1]


@pytest.mark.parametrize("where", ["middle", "last_frame"])
def test_a_lead_lost_for_a_moment_in_a_queue_does_not_cue_again(tmp_path, monkeypatch, where):
  stop = dict(STOP, lead=True)
  wait = [stop] * 30 + [STOP] + [stop] * 30 if where == "middle" else [stop] * 60 + [STOP]
  schedule = [{'left': False}, {'lead': True}] + wait + [{'speed': .45, 'lead': True}] * 10
  assert cues(run(_intent(tmp_path, SONATA, monkeypatch), schedule)) == [1]


@pytest.mark.parametrize("close,clear,again", [(20, 50, False), (10, 50, True), (10, 5, False), (600, 0, False)])
def test_a_car_close_ahead_for_a_second_or_half_the_stop_is_a_queue(tmp_path, monkeypatch, close, clear, again):
  # 1 s behind a car that then pulls away is still a queue; a car passing in front for 0.5 s is not.
  schedule = [{'left': False}, {'lead': True}] + [dict(STOP, lead=True)] * close + [STOP] * clear + GREEN
  green = len(schedule) - len(GREEN)
  assert cues(run(_intent(tmp_path, SONATA, monkeypatch), schedule)) == ([1, green] if again else [1])


def test_a_car_crossing_in_front_during_a_long_red_is_not_a_queue(tmp_path, monkeypatch):
  wait = [STOP] * 300 + [dict(STOP, lead=True, lead_d=6.)] * 12 + [STOP] * 300
  schedule = [{'left': False}, {}] + wait + GREEN
  assert cues(run(_intent(tmp_path, SONATA, monkeypatch), schedule)) == [1, len(schedule) - len(GREEN)]


@pytest.mark.parametrize("oncoming_d", [25., 6.])
def test_an_oncoming_car_yielded_to_is_not_a_queue(tmp_path, monkeypatch, oncoming_d):
  # Route 23 segment 8: a 3 s crawl at 0.2 m/s yielding before a left turn. Radar held an oncoming car (-8 m/s), then the
  # camera a car 11-16 m ahead moving off. StarPilot cued again as lateral returned.
  crawl = {'speed': .2, 'active': False}
  wait = ([crawl] * 40 + [dict(crawl, lead=True, lead_d=oncoming_d, lead_v=-8.)] * 15 +
          [dict(crawl, lead=True, lead_d=12.9, lead_v=1.5)] * 6)
  schedule = [{'left': False}] + [{} for _ in range(20)] + wait + GREEN
  green = len(schedule) - len(GREEN)
  assert cues(run(_intent(tmp_path / "o", STARPILOT, monkeypatch), schedule)) == [1, green]
  assert cues(run(_intent(tmp_path / "s", SONATA, monkeypatch), schedule)) == [1, green]


def test_without_fresh_radar_a_stop_counts_as_a_queue(tmp_path, monkeypatch):
  schedule = [{'left': False}, {}] + [dict(STOP, radar=False)] * 100 + GREEN
  assert cues(run(_intent(tmp_path, SONATA, monkeypatch), schedule)) == [1]


def test_no_cue_when_lateral_returns_long_after_the_stop(tmp_path, monkeypatch):
  # Lateral off at a crawl, then still off while rolling at 1 m/s for 2.5 s: the stop is too old to be the turn's.
  schedule = [{'left': False}, {}] + [STOP] * 40 + [{'speed': 1., 'active': False}] * 50 + GREEN
  assert cues(run(_intent(tmp_path, SONATA, monkeypatch), schedule)) == [1]


def test_no_cue_after_the_car_has_swung_into_the_turn(tmp_path, monkeypatch):
  schedule = ([{'left': False}] + [{'speed': 3., 'angle': a} for a in range(0, 400, 20)] +       # the turn
              [{'speed': 3., 'angle': a} for a in range(400, 0, -40)] +                           # the unwind
              [STOP] * 40 + [{'speed': .5}, {'speed': 2.}])                                       # a crosswalk stop
  assert cues(run(_intent(tmp_path, SONATA, monkeypatch), schedule)) == [1]


def test_left_right_left_without_a_neutral_reading_cues_the_last_left_as_on_starpilot(tmp_path, monkeypatch):
  # Hyundai's lamp-based blinker reads both sides on while the stalk changes side: no neutral frame.
  schedule = ([{'left': False}] + [{} for _ in range(10)] + [{'right': True} for _ in range(10)] +
              [{'left': False, 'right': True} for _ in range(20)] + [{'right': True} for _ in range(10)] + [{} for _ in range(20)])
  assert cues(run(_intent(tmp_path / "o", STARPILOT, monkeypatch), schedule)) == [1, 51]
  assert cues(run(_intent(tmp_path / "s", SONATA, monkeypatch), schedule)) == [1, 51]


# -- a held cue is not released in a queue far from the learned corner ----------------------------------------------
class Track:
  """Device GPS fixes along left_turn(s) at 10 Hz, at the car's own speed (no course below 2 m/s, as on the car)."""
  def __init__(self):
    self.s, self.stamp_tick, self.fix = 0.0, None, None

  def step(self, tick, speed):
    self.s += speed * .05
    if tick % 2 == 0 or self.fix is None:
      self.stamp_tick = tick
      x, y, bearing = left_turn(self.s)
      lat, lon = tc._geo(LAT0, LON0, x, y)
      self.fix = SimpleNamespace(latitude=lat, longitude=lon, bearingDeg=bearing, speed=speed, horizontalAccuracy=1.0,
                                 hasFix=True, source="ublox")
    return self.fix


def _learn_corner(tmp_path, monkeypatch):
  intent, track, tick = _intent(tmp_path, SONATA, monkeypatch), Track(), 0
  while track.s <= 160.0:
    tick += 1
    fix = track.step(tick, 5.0)
    frame(intent, tick=tick, left=30.0 <= track.s <= 130.0, gps=fix, gps_tick=track.stamp_tick)
  assert len(tc.read_entries(tmp_path / "turns" / "corners.json")) == 1


class Queue:
  def __init__(self, intent):
    self.intent, self.track, self.tick, self.out, self.where = intent, Track(), 0, [], []

  def go(self, n, speed, **kw):
    for _ in range(n):
      self.tick += 1
      fix = self.track.step(self.tick, speed)
      self.out.append(frame(self.intent, tick=self.tick, speed=speed, left=self.track.s >= 20.0, gps=fix,
                            gps_tick=self.track.stamp_tick, **kw))
      self.where.append(110.0 - self.track.s)      # to the corner along the road

  def cue_distances(self):
    return [round(self.where[i], 1) for i in cues(self.out)]


@pytest.mark.parametrize("wait", ["stopped_10s", "crawl_1.5mps"])
def test_a_held_cue_is_not_released_in_a_queue_far_from_the_learned_corner(tmp_path, monkeypatch, wait):
  _learn_corner(tmp_path, monkeypatch)
  queue = Queue(_intent(tmp_path, SONATA, monkeypatch))
  queue.go(200, 5.0)                                  # signal on 90 m out, rolling to 60 m before the corner: held
  assert LEFT not in queue.out and queue.intent.left_timing.holding
  if wait == "stopped_10s":
    queue.go(200, 0.0, stop=True, active=False)       # queued 10 s, lateral off at rest
    queue.go(100, 1.0)                                # the queue creeps 5 m
  else:
    queue.go(140, 1.5)                                # stop-and-go crawl, GPS gives no course
  assert all(d <= tc.release_distance(90.0, 1.5, True) + 1.0 for d in queue.cue_distances()), queue.cue_distances()


def test_stop_and_go_queue_at_a_learned_corner_cues_once_near_the_corner(tmp_path, monkeypatch):
  _learn_corner(tmp_path, monkeypatch)
  queue = Queue(_intent(tmp_path, SONATA, monkeypatch))
  queue.go(200, 5.0, lead=True)                       # held; the queue's tail is 60 m before the corner
  for _ in range(5):                                  # stop 8 s, creep 10 m, five times: 60 m -> 10 m
    queue.go(160, 0.0, stop=True, active=False, lead=True)
    queue.go(200, 1.0, lead=True)
  found = queue.cue_distances()
  assert len(found) == 1 and found[0] <= tc.release_distance(90.0, 1.0, True) + 1.0, found


def test_a_long_slow_roll_lets_the_old_course_go(tmp_path):
  owner = tc.TurnCorners(tmp_path / 'corners.json')
  stamp = 10_000_000_000
  fix = SimpleNamespace(latitude=LAT0, longitude=LON0, speed=5., bearingDeg=0., horizontalAccuracy=1., hasFix=True,
                        source='ublox')
  sm = SM(gpsLocationExternal=fix)
  sm.valid, sm.logMonoTime = {'gpsLocationExternal': True}, {'gpsLocationExternal': stamp}
  owner.gps = sm
  owner.observe(stamp, False)
  assert owner.last_bearing is not None
  y = 0.0
  for i in range(1, 700):                             # 70 s at 1 m/s with no course: 70 m, past BEARING_HOLD_M
    y += .1
    fix.latitude, fix.longitude = tc._geo(LAT0, LON0, 0.0, y)
    fix.speed = 1.0
    sm.logMonoTime['gpsLocationExternal'] = stamp + i * 100_000_000
    owner.observe(stamp + i * 100_000_000, False)
    if i == 550:
      assert owner.no_bearing_m <= tc.BEARING_HOLD_M
  assert owner.no_bearing_m > tc.BEARING_HOLD_M
