"""Sonata: the turn signal (or a route instruction) alone never starts a turn. With the signal on, the car starts the
turn by itself once the driving model detects it (or the driver starts it) and finishes it; it stops when the turn is
done, when the driver steers against it, or when nothing happens (false alarm). Other cars keep StarPilot's
behaviour. lateral/sonata_turn_start.py has the rule."""
import math
from types import SimpleNamespace as NS

import pytest

import openpilot.starpilot.navigation.intent as intent
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.starpilot.lateral.turn_initiation_preferences import KEY as TURN_KEY
from openpilot.starpilot.navigation.intent import TurnIntent

NOW = 20_000_000_000
LEFT, RIGHT = log.Desire.turnLeft, log.Desire.turnRight
SERVICES = ('carState', 'carControl', 'deviceState', 'longitudinalPlan')


def make(tmp_path, cp, *, allow_model_start=True):
  params = Params(str(tmp_path))
  params.put_bool(TURN_KEY, True, block=True)

  class SM(dict):
    valid = dict.fromkeys(SERVICES, True)
    alive = dict(valid)
    logMonoTime = dict.fromkeys(valid, NOW)
  sm = SM(carState=NS(canValid=True, canTimeout=False, gearShifter='drive', vEgo=6.7, standstill=False, leftBlinker=True,
                      rightBlinker=False, leftBlindspot=False, rightBlindspot=False, steeringPressed=False, steeringTorque=0.,
                      steeringAngleDeg=0.),
          carControl=NS(latActive=True), deviceState=NS(started=True, startedMonoTime=1),
          longitudinalPlan=NS(shouldStop=False, modelMonoTime=NOW))
  owner = TurnIntent(params, cp, allow_model_start=allow_model_start)
  owner.guidance.sample(NOW - 1)
  return owner, sm


def other_car_cp():
  from opendbc.car import structs
  cp = structs.CarParams.new_message(carFingerprint='real', brand='toyota', steerControlType='torque')
  cp.safetyConfigs = [structs.CarParams.SafetyConfig.new_message(safetyModel='toyota')]
  return cp


@pytest.fixture
def sonata(tmp_path):
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  owner, sm = make(tmp_path, cp)
  assert owner.location_gated
  return owner, sm


def select(owner, sm, forecast=False, now=NOW):
  owner.signal_model.current = lambda *_a, **_k: forecast
  for name in SERVICES:
    sm.logMonoTime[name] = now
  sm['longitudinalPlan'].modelMonoTime = now
  return owner.select(sm, now, log.Desire.none, supported=True, model_stop=False)


def signal(sm, left):
  sm['carState'].leftBlinker, sm['carState'].rightBlinker = left, not left
  return LEFT if left else RIGHT


def driver_steers(sm, left, angle, torque=200.):
  """Positive angle and torque are to the left; angle is how far into (or, if negative, against) the signal's side."""
  cs = sm['carState']
  cs.steeringPressed = torque != 0.
  cs.steeringTorque = torque if left else -torque
  cs.steeringAngleDeg = angle if left else -angle


STEP = 50_000_000  # model frames


class Drive:
  """Moves the clock and the car together, one model frame at a time."""
  def __init__(self, owner, sm, left):
    self.owner, self.sm, self.left, self.now = owner, sm, left, NOW
    self.turn = signal(sm, left)

  def frame(self, speed, angle, torque=0., forecast=False):
    cs = self.sm['carState']
    cs.vEgo = speed
    cs.standstill = speed < .1
    driver_steers(self.sm, self.left, angle, torque)
    self.now += STEP
    return select(self.owner, self.sm, forecast=forecast, now=self.now)

  def hold(self, seconds, speed, angle, torque=0., forecast=False):
    return [self.frame(speed, angle, torque, forecast) for _ in range(round(seconds / .05))]


def heading_deg(owner):
  return math.degrees(owner.turn_start.heading)


def test_signal_alone_never_turns_at_any_speed_below_20_mph(sonata):
  owner, sm = sonata
  for mph in (1, 3, 8, 12, 15, 19):
    for left in (True, False):
      d = Drive(owner, sm, left)
      assert set(d.hold(5., mph * 0.44704, 0.)) == {log.Desire.none}


@pytest.mark.parametrize('left', [True, False])
def test_model_detected_turn_is_started_and_finished_by_the_car(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert set(d.hold(1., 5., 0.)) == {log.Desire.none}
  out = d.hold(1., 5., 0., forecast=True)  # the model detects the turn
  first = out.index(d.turn)
  assert .3 <= first * .05 <= .45 and set(out[first:]) == {d.turn}  # 0.1 s to confirm + 0.3 s held
  assert owner.turn_start.reason == 'model'
  assert set(d.hold(3., 4., 220.)) == {d.turn}  # the car makes the turn; the forecast fades, the turn goes on
  assert math.degrees(owner.turn_start.turned) > 45.
  assert set(d.hold(.45, 5., 5.)) == {d.turn}  # straightening out, signal still on
  d.hold(.1, 5., 5.)
  assert owner.turn_start.event == 'finished' or not owner.turn_start.armed
  # The same signal never starts another turn from the model, and nothing turns on its own afterwards.
  assert set(d.hold(10., 8., 0., forecast=True)) == {log.Desire.none}
  assert d.turn in d.hold(4., 4., 180., torque=200.)  # the driver can still start one


def test_a_flicker_of_detection_is_not_enough(sonata):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  for _ in range(20):
    assert set(d.hold(.3, 5., 0., forecast=True)) == {log.Desire.none}
    assert set(d.hold(.1, 5., 0.)) == {log.Desire.none}


def test_model_detection_above_15_mph_does_not_start_a_turn(sonata):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  for mph in (16, 18, 25):
    assert set(d.hold(3., mph * 0.44704, 0., forecast=True)) == {log.Desire.none}


@pytest.mark.parametrize('left', [True, False])
def test_false_alarm_stops_after_50_m_and_stays_stopped(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert d.turn in d.hold(.7, 5., 0., forecast=True)
  out = d.hold(12., 5., 0.)  # no turn comes: 60 m straight
  assert d.turn in out[:150] and set(out[-30:]) == {log.Desire.none}
  assert owner.turn_start.blocked
  assert set(d.hold(5., 5., 0., forecast=True)) == {log.Desire.none}
  sm['carState'].leftBlinker = sm['carState'].rightBlinker = False
  now = d.now + STEP
  select(owner, sm, now=now)
  d = Drive(owner, sm, left)
  d.now = now
  assert d.turn in d.hold(.7, 5., 0., forecast=True)  # a fresh signal can be detected again


def test_stopping_at_the_line_restarts_the_false_alarm_count(sonata):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  assert LEFT in d.hold(.7, 5., 0., forecast=True)  # detected while slowing toward the junction
  assert set(d.hold(6., 5., 0.)) == {LEFT}  # 30 m to the line (stop-hold keeps it from turning before stopping)
  sm['carState'].standstill = True
  d.hold(3., 0., 0.)
  sm['carState'].gasPressed = True
  assert set(d.hold(6., 5., 0., forecast=True)) == {LEFT}  # confirmed pull-away: another 30 m without a cancel
  assert set(d.hold(3., 4., 220.)) == {LEFT}


@pytest.mark.parametrize('left', [True, False])
def test_steering_against_the_turn_cancels_it_until_the_signal_is_reset(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert d.turn in d.hold(.7, 5., 0., forecast=True)
  out = d.hold(.4, 5., -20., torque=-200.)  # held against the turn for 0.4 s
  assert out[-1] == log.Desire.none and owner.turn_start.blocked
  assert set(d.hold(3., 5., 0., forecast=True)) == {log.Desire.none}
  assert set(d.hold(4., 4., 180., torque=200., forecast=True)) == {log.Desire.none}  # not even the driver
  sm['carState'].leftBlinker = sm['carState'].rightBlinker = False
  now = d.now + STEP
  select(owner, sm, now=now)
  d = Drive(owner, sm, left)
  d.now = now
  assert set(d.hold(1., 5., 0.)) == {log.Desire.none}  # re-signalled: still needs the model or the driver
  assert d.turn in d.hold(1., 5., 0., forecast=True)


@pytest.mark.parametrize('left', [True, False])
@pytest.mark.parametrize('length', [9., 10., 12., 15., 25.])
def test_swerving_into_a_turn_lane_is_never_a_driver_started_turn(sonata, left, length):
  """A 3.5 m sideways move over `length` metres at walking-to-town speeds, the driver pushing the whole way and not
  counter-steering on the way out. 9 m needs the wheel at full lock (about 480 degrees, far more than a real turn);
  none of them starts a turn."""
  owner, sm = sonata
  for speed in (2., 4., 7.):
    d = Drive(owner, sm, left)
    t, out = 0., []
    while speed * t <= length:
      x = speed * t
      curvature = 1.75 * (math.pi / length) ** 2 * math.cos(math.pi * x / length)
      angle = math.degrees(math.atan(curvature * owner.turn_start.wheelbase)) * owner.turn_start.steer_ratio
      out.append(d.frame(speed, angle, torque=200.))
      t += .05
    assert set(out) == {log.Desire.none}, (speed, length, max(heading_deg(owner), 0))
    sm['carState'].leftBlinker = sm['carState'].rightBlinker = False
    select(owner, sm, now=d.now + STEP)


@pytest.mark.parametrize('left', [True, False])
def test_wheel_turned_without_the_driver_or_the_model_does_not_start_a_turn(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert set(d.hold(5., 4., 200.)) == {log.Desire.none}  # a tight bend the car follows on its own
  assert heading_deg(owner) > 40.


@pytest.mark.parametrize('left', [True, False])
def test_driver_starting_a_real_turn_arms_it_once_the_car_is_turning(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert set(d.hold(2., 4., 0.)) == {log.Desire.none}
  out = d.hold(4., 4., 180., torque=200.)  # the driver turns in at 9 mph
  first = out.index(d.turn)
  assert set(out[:first]) == {log.Desire.none} and set(out[first:]) == {d.turn}
  assert 2. < first * .05 < 3.  # not before the car has swung round about 40 degrees
  assert owner.turn_start.reason == 'driver'
  assert set(d.hold(3., 4., 170.)) == {d.turn}  # driver lets go mid-turn: the car keeps turning
  assert set(d.hold(.45, 4., 10.)) == {d.turn}  # coming out of the turn; the signal has not cancelled itself
  d.hold(.1, 4., 10.)
  assert set(d.hold(5., 8., 0.)) == {log.Desire.none}  # finished, and stays finished
  assert set(d.hold(.5, 4., 100., torque=200.)) == {log.Desire.none}  # a nudge on the straight is not a new turn


@pytest.mark.parametrize("left", [True, False])
@pytest.mark.parametrize("path", ["same", "opposite", "stale", "conditioned"])
def test_custom_sonata_requires_physical_turn_and_fresh_neutral_path(tmp_path, left, path):
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  owner, sm = make(tmp_path, cp, allow_model_start=False)
  d = Drive(owner, sm, left)
  assert set(d.hold(2., 4., 0., forecast=True)) == {log.Desire.none}
  assert not owner.turn_start.armed

  curvature = -.03 if left else .03
  if path == "opposite":
    curvature *= -1
  out = []
  for _ in range(80):
    model = NS(timestampEof=d.now - (200_000_000 if path == "stale" else 0), action=NS(desiredCurvature=curvature))
    owner.observe_driver_path(model, desire=d.turn if path == "conditioned" else log.Desire.none, model_ns=d.now,
                              now_ns=d.now, now_boot_ns=d.now, valid=True, clock_skew_ns=0)
    out.append(d.frame(4., 180., torque=200., forecast=True))
  if path == "same":
    assert d.turn in out and owner.turn_start.reason == 'driver'
  else:
    assert set(out) == {log.Desire.none}


def test_signal_switched_to_the_other_side_starts_over(sonata):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  assert LEFT in d.hold(.7, 5., 0., forecast=True)
  d2 = Drive(owner, sm, False)
  d2.now = d.now
  assert set(d2.hold(2., 5., 0.)) == {log.Desire.none}


def test_other_cars_keep_starpilot_behaviour(tmp_path):
  owner, sm = make(tmp_path, other_car_cp())
  assert not owner.location_gated
  assert select(owner, sm) == LEFT


def navigating(monkeypatch, distance, modifier='left'):
  nav = NS(sessionId=1, startedMonoTime=1, instruction=NS(maneuverType='turn', maneuverModifier=modifier, distanceMeters=distance))
  monkeypatch.setattr(intent, 'current_instruction', lambda *_a, **_k: nav)


def test_route_instruction_with_signal_waits_for_the_model_to_detect_the_turn(sonata, monkeypatch):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  for distance in (85., 60., 40., 20., 5., 0.):
    navigating(monkeypatch, distance)
    assert set(d.hold(1., 4., 0.)) == {log.Desire.none}
  assert LEFT in d.hold(.7, 4., 0., forecast=True)


def test_other_cars_keep_starpilot_route_turns(tmp_path, monkeypatch):
  owner, sm = make(tmp_path, other_car_cp())
  navigating(monkeypatch, 40.)
  assert select(owner, sm) == LEFT


class Forecast(dict):
  valid = dict.fromkeys(SERVICES, True)
  alive = dict(valid)
  logMonoTime = dict.fromkeys(SERVICES, NOW)
  recv_time = dict.fromkeys(SERVICES, NOW / 1e9)


def forecast_sm(speed, accel, **car):
  cs = NS(leftBlinker=True, rightBlinker=False, canValid=True, canTimeout=False, standstill=False, steerFaultTemporary=False,
          steerFaultPermanent=False, gearShifter='drive', leftBlindspot=False, rightBlindspot=False, vEgo=speed, aEgo=accel)
  cs.__dict__.update(car)
  return Forecast(carState=cs, carControl=NS(latActive=True), deviceState=NS(started=True, startedMonoTime=1),
                  longitudinalPlan=NS(shouldStop=car.pop('shouldStop', False), modelMonoTime=NOW))


def test_sonata_forecast_also_looks_when_pulling_away_slowly():
  from openpilot.starpilot.lateral.signal_turn import SignalTurnEvidence
  from openpilot.starpilot.lateral.sonata_turn_start import SonataTurnForecast
  sonata_check, starpilot_check = SonataTurnForecast(), SignalTurnEvidence()
  braking, pulling_away, cruising = forecast_sm(6., -1.), forecast_sm(3., .8), forecast_sm(8., .3)
  assert sonata_check.context(braking, NOW) == starpilot_check.context(braking, NOW) == (1, -1)
  assert sonata_check.context(pulling_away, NOW) == (1, -1) and starpilot_check.context(pulling_away, NOW) is None
  assert sonata_check.context(cruising, NOW) is None  # 18 mph and not slowing: not looking
  assert sonata_check.context(forecast_sm(0., 0., standstill=True), NOW) is None
  stopping = forecast_sm(3., -1.)
  stopping['longitudinalPlan'].shouldStop = True
  assert sonata_check.context(stopping, NOW) is None


def forecast_frames(check, left_turn_probabilities, speed=5.4, accel=0.):
  """Feeds a forecast check one driving-model frame every 50 ms; returns what it said after each frame."""
  out = []
  for i, p in enumerate(left_turn_probabilities):
    now = NOW + i * 50_000_000
    sm = forecast_sm(speed, accel)
    sm.logMonoTime = dict.fromkeys(SERVICES, now)
    sm.recv_time = dict.fromkeys(SERVICES, now / 1e9)
    sm['longitudinalPlan'].modelMonoTime = now
    horizon = [1. - p, p, 0., 0., 0., 0., 0., 0.]
    model = NS(meta=NS(desirePrediction=horizon * 4, laneChangeState=log.LaneChangeState.off), timestampEof=now,
               action=NS(shouldStop=False))
    out.append(check.observe(sm, model, model_ns=now, now_ns=now, now_boot_ns=now, valid=True, enabled=True))
  return out


def test_sonata_forecast_keeps_counting_through_a_dip():
  from openpilot.starpilot.lateral.signal_turn import SignalTurnEvidence
  from openpilot.starpilot.lateral.sonata_turn_start import SonataTurnForecast
  wavering = [.65, .62, .55, .48, .58, .61, .52, .45, .5, .57, .6, .53, .49, .55, .62, .58]  # a real-turn shape
  sonata = forecast_frames(SonataTurnForecast(), wavering)
  assert all(sonata[2:])  # confirmed after 100 ms and kept through the dips
  assert not any(forecast_frames(SignalTurnEvidence(), wavering)[3:])  # StarPilot's check starts over at every dip
  # Never reaching 60 % never counts, and a drop below 40 % starts over.
  assert not any(forecast_frames(SonataTurnForecast(), [.55] * 20))
  dropped = forecast_frames(SonataTurnForecast(), [.65, .62, .6, .35, .5, .55])
  assert dropped[2] and not any(dropped[3:])


def test_sonata_forecast_looks_up_to_15_mph_without_braking():
  from openpilot.starpilot.lateral.signal_turn import SignalTurnEvidence
  from openpilot.starpilot.lateral.sonata_turn_start import SonataTurnForecast
  rolling_13_mph = forecast_sm(13 * 0.44704, 0.)
  assert SonataTurnForecast().context(rolling_13_mph, NOW) == (1, -1)
  assert SignalTurnEvidence().context(rolling_13_mph, NOW) is None
  assert SonataTurnForecast().context(forecast_sm(16 * 0.44704, 0.), NOW) is None
  assert SonataTurnForecast().context(forecast_sm(16 * 0.44704, -1.), NOW) == (1, -1)  # braking: as StarPilot (the turn
  # start itself still waits for 15 mph)


@pytest.mark.parametrize('left', [True, False])
def test_a_brief_touch_against_the_turn_does_not_cancel_it(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert d.turn in d.hold(.7, 5., 0., forecast=True)
  assert set(d.hold(.2, 5., -20., torque=-200.)) == {log.Desire.none}
  assert not owner.turn_start.blocked
  assert set(d.hold(1., 5., 90.)) == {d.turn} and not owner.turn_start.blocked


@pytest.mark.parametrize('left', [True, False])
def test_steering_against_the_signal_before_the_turn_does_not_block_it(sonata, left):
  """Dec 2 drives: a correction toward the other side on the approach (one frame to 0.8 s) blocked the car from
  starting 4 of 22 turns for the rest of the signal. Only a turn the car is already making can be cancelled."""
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert set(d.hold(1.2, 5., -10., torque=-200.)) == {log.Desire.none}
  assert set(d.hold(1., 5., 0.)) == {log.Desire.none}
  assert d.turn in d.hold(1., 5., 0., forecast=True)
  assert owner.turn_start.reason == 'model'


@pytest.mark.parametrize('left', [True, False])
def test_stopping_in_the_intersection_holds_the_wheel_until_the_car_pulls_away(sonata, left):
  """Dec 2: the car started a left turn while the owner stopped in the middle of the intersection for oncoming cars."""
  owner, sm = sonata
  d = Drive(owner, sm, left)
  cs = sm['carState']
  cs.aEgo = -1.0
  assert d.turn in d.hold(.6, 5., 0., forecast=True)  # rolling up to the junction: the car starts the turn
  cs.brakePressed = True  # even light pedal pressure pauses automatic turn initiation
  assert set(d.hold(1., 4., 0., forecast=True)) == {log.Desire.none} and owner.turn_start.waiting
  cs.aEgo = -0.5
  assert set(d.hold(3., 0.5, 0., forecast=True)) == {log.Desire.none}  # creeping / stopped: still waiting
  assert owner.turn_start.armed and not owner.turn_start.blocked
  cs.brakePressed = False
  cs.aEgo = 1.2
  assert set(d.hold(.5, 2., 0., forecast=True)) == {log.Desire.none} and owner.turn_start.waiting
  cs.gasPressed = True
  assert set(d.hold(.5, 2., 0.)) == {log.Desire.none} and owner.turn_start.waiting
  out = d.hold(1., 2., 0., forecast=True)
  assert out[-1] == d.turn and not owner.turn_start.waiting
  assert set(d.hold(3., 4., 220.)) == {d.turn}  # and once into the turn, braking never stops it halfway
  cs.aEgo = -2.5
  assert set(d.hold(1., 2., 220.)) == {d.turn}


def test_a_gentle_approach_is_not_waiting(sonata):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  sm['carState'].aEgo = -1.0
  assert set(d.hold(1., 5., 0., forecast=True)[-4:]) == {d.turn} and not owner.turn_start.waiting


def forecast_frames_lr(check, pairs, speed=5.4):
  """Like forecast_frames, with (left, right) turn forecasts; the signal is on to the left."""
  out = []
  for i, (pl, pr) in enumerate(pairs):
    now = NOW + i * 50_000_000
    sm = forecast_sm(speed, 0.)
    sm.logMonoTime = dict.fromkeys(SERVICES, now)
    sm.recv_time = dict.fromkeys(SERVICES, now / 1e9)
    sm['longitudinalPlan'].modelMonoTime = now
    horizon = [1. - pl - pr, pl, pr, 0., 0., 0., 0., 0.]
    model = NS(meta=NS(desirePrediction=horizon * 4, laneChangeState=log.LaneChangeState.off), timestampEof=now,
               action=NS(shouldStop=False))
    out.append(check.observe(sm, model, model_ns=now, now_ns=now, now_boot_ns=now, valid=True, enabled=True))
  return out


def test_sonata_forecast_requires_the_signalled_side_to_lead():
  from openpilot.starpilot.lateral.signal_turn import SignalTurnEvidence
  from openpilot.starpilot.lateral.sonata_turn_start import SonataTurnForecast
  other_way = [(.15, .55)] * 10  # signalling left; the model leans right
  assert not any(forecast_frames_lr(SonataTurnForecast(), other_way))
  assert not any(forecast_frames_lr(SignalTurnEvidence(), other_way))
  assert not any(forecast_frames_lr(SonataTurnForecast(), [(.35, .35)] * 10))
  assert all(forecast_frames_lr(SonataTurnForecast(), [(.5, .21)] * 10)[2:])
