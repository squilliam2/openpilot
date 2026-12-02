"""Sonata: nothing but the driver starts a turn. Not the turn signal, not a route instruction, not the driving
model's own guess. Once the driver has steered into the turn well past a lane change, the car helps finish it; the
help ends when the wheel comes back to centre, and steering against it cancels it until the signal is switched off
and on again. Other cars keep StarPilot's behaviour."""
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


def make(tmp_path, cp):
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
  owner = TurnIntent(params, cp)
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
      assert set(d.hold(3., mph * 0.44704, 0., forecast=True)) == {log.Desire.none}


def test_stopped_in_a_queue_then_rolling_does_not_turn(sonata):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  sm['carState'].standstill = True
  assert set(d.hold(2., 0., 0.)) == {log.Desire.none}
  sm['carState'].standstill = False
  assert set(d.hold(3., 2., 3., forecast=True)) == {log.Desire.none}


@pytest.mark.parametrize('left', [True, False])
@pytest.mark.parametrize('length', [9., 10., 12., 15., 25.])
def test_swerving_into_a_turn_lane_is_never_the_turn(sonata, left, length):
  """A 3.5 m sideways move over `length` metres at walking-to-town speeds, the driver pushing the whole way and not
  counter-steering on the way out. 9 m needs the wheel at full lock (about 480 degrees, far more than a real turn);
  none of them arms."""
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
def test_wheel_turned_without_the_driver_does_not_arm(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert set(d.hold(5., 4., 200., forecast=True)) == {log.Desire.none}  # a tight bend the car follows on its own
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
  assert set(d.hold(3., 4., 170.)) == {d.turn}  # driver lets go mid-turn: the car keeps turning
  assert set(d.hold(.45, 4., 10.)) == {d.turn}  # coming out of the turn; the signal has not cancelled itself
  d.hold(.1, 4., 10.)
  assert set(d.hold(5., 8., 0., forecast=True)) == {log.Desire.none}  # finished, and stays finished
  assert set(d.hold(.5, 4., 100., torque=200.)) == {log.Desire.none}  # a nudge on the straight is not a new turn
  assert d.turn in d.hold(4., 4., 180., torque=200.)  # only the driver can start another one


@pytest.mark.parametrize('left', [True, False])
def test_steering_against_the_turn_cancels_it_until_the_signal_is_reset(sonata, left):
  owner, sm = sonata
  d = Drive(owner, sm, left)
  assert d.turn in d.hold(4., 4., 180., torque=200.)
  assert d.frame(4., 150., torque=-200.) == log.Desire.none
  assert set(d.hold(3., 4., 180., torque=200., forecast=True)) == {log.Desire.none}  # not even the driver
  sm['carState'].leftBlinker = sm['carState'].rightBlinker = False
  d.now += STEP
  assert select(owner, sm, now=d.now) == log.Desire.none
  now = d.now
  d = Drive(owner, sm, left)
  d.now = now
  assert set(d.hold(1., 4., 0., forecast=True)) == {log.Desire.none}  # re-signalled: still needs the driver
  assert d.turn in d.hold(4., 4., 180., torque=200.)


def test_signal_switched_to_the_other_side_starts_over(sonata):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  assert LEFT in d.hold(4., 4., 180., torque=200.)
  d2 = Drive(owner, sm, False)
  d2.now = d.now
  assert set(d2.hold(2., 4., 0., forecast=True)) == {log.Desire.none}


def test_other_cars_keep_starpilot_behaviour(tmp_path):
  owner, sm = make(tmp_path, other_car_cp())
  assert not owner.location_gated
  assert select(owner, sm) == LEFT


def navigating(monkeypatch, distance, modifier='left'):
  nav = NS(sessionId=1, startedMonoTime=1, instruction=NS(maneuverType='turn', maneuverModifier=modifier, distanceMeters=distance))
  monkeypatch.setattr(intent, 'current_instruction', lambda *_a, **_k: nav)


def test_route_instruction_with_signal_waits_for_the_driver(sonata, monkeypatch):
  owner, sm = sonata
  d = Drive(owner, sm, True)
  for distance in (85., 60., 40., 20., 5., 0.):
    navigating(monkeypatch, distance)
    assert set(d.hold(1., 4., 0., forecast=True)) == {log.Desire.none}
  assert LEFT in d.hold(4., 4., 180., torque=200.)


def test_other_cars_keep_starpilot_route_turns(tmp_path, monkeypatch):
  owner, sm = make(tmp_path, other_car_cp())
  navigating(monkeypatch, 40.)
  assert select(owner, sm) == LEFT
