"""Sonata: nothing but the driver starts a turn. Not the turn signal, not a route instruction, not the driving
model's own guess. Once the driver has steered into the turn well past a lane change, the car helps finish it; the
help ends when the wheel comes back to centre, and steering against it cancels it until the signal is switched off
and on again. Other cars keep StarPilot's behaviour."""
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


def test_signal_alone_never_turns_at_any_speed_below_20_mph(sonata):
  owner, sm = sonata
  for mph in (1, 3, 8, 12, 15, 19):
    for left in (True, False):
      sm['carState'].vEgo = mph * 0.44704
      signal(sm, left)
      for _ in range(50):
        assert select(owner, sm) == log.Desire.none


def test_the_models_own_turn_guess_never_starts_a_turn(sonata):
  owner, sm = sonata
  for left in (True, False):
    signal(sm, left)
    for _ in range(50):
      assert select(owner, sm, forecast=True) == log.Desire.none


def test_stopped_in_a_queue_then_rolling_does_not_turn(sonata):
  owner, sm = sonata
  sm['carState'].standstill, sm['carState'].vEgo = True, 0.
  assert select(owner, sm) == log.Desire.none
  sm['carState'].standstill, sm['carState'].vEgo = False, 2.
  for _ in range(50):
    assert select(owner, sm, forecast=True) == log.Desire.none


@pytest.mark.parametrize('left', [True, False])
def test_nudging_toward_a_turn_lane_is_not_the_turn(sonata, left):
  owner, sm = sonata
  signal(sm, left)
  for angle in (5., 20., 45., 80.):  # moving over into a turn lane or around a parked car
    driver_steers(sm, left, angle)
    assert select(owner, sm) == log.Desire.none
  driver_steers(sm, left, 0., torque=0.)
  for _ in range(50):
    assert select(owner, sm, forecast=True) == log.Desire.none


@pytest.mark.parametrize('left', [True, False])
def test_wheel_turned_without_the_driver_does_not_arm(sonata, left):
  owner, sm = sonata
  signal(sm, left)
  driver_steers(sm, left, 120., torque=0.)  # a tight bend the car is following on its own
  for _ in range(50):
    assert select(owner, sm, forecast=True) == log.Desire.none


@pytest.mark.parametrize('left', [True, False])
def test_driver_starting_the_turn_arms_it_until_the_wheel_is_back_to_centre(sonata, left):
  owner, sm = sonata
  turn = signal(sm, left)
  assert select(owner, sm) == log.Desire.none
  driver_steers(sm, left, 95.)
  assert select(owner, sm) == turn
  driver_steers(sm, left, 150., torque=0.)  # driver lets go mid-turn: the car keeps turning
  now = NOW
  for _ in range(40):
    now += 50_000_000
    assert select(owner, sm, now=now) == turn
  driver_steers(sm, left, 10., torque=0.)  # coming out of the turn; the signal has not cancelled itself
  for _ in range(9):
    now += 50_000_000
    assert select(owner, sm, now=now) == turn
  for _ in range(3):
    now += 50_000_000
    select(owner, sm, now=now)
  for _ in range(100):  # half a second straight: finished, and it stays finished with the signal still on
    now += 50_000_000
    assert select(owner, sm, now=now, forecast=True) == log.Desire.none
  driver_steers(sm, left, 100.)  # only the driver can start another one
  now += 50_000_000
  assert select(owner, sm, now=now) == turn


@pytest.mark.parametrize('left', [True, False])
def test_steering_against_the_turn_cancels_it_until_the_signal_is_reset(sonata, left):
  owner, sm = sonata
  turn = signal(sm, left)
  driver_steers(sm, left, 95.)
  assert select(owner, sm) == turn
  driver_steers(sm, left, 60., torque=-200.)
  assert select(owner, sm) == log.Desire.none
  for angle in (60., 120., 150.):  # nothing brings it back while the same signal stays on, not even the driver
    driver_steers(sm, left, angle)
    assert select(owner, sm, forecast=True) == log.Desire.none
  sm['carState'].leftBlinker = sm['carState'].rightBlinker = False
  driver_steers(sm, left, 0., torque=0.)
  assert select(owner, sm) == log.Desire.none
  signal(sm, left)
  assert select(owner, sm, forecast=True) == log.Desire.none  # re-signalling clears the cancel, still needs the driver
  driver_steers(sm, left, 95.)
  assert select(owner, sm) == turn


def test_signal_switched_to_the_other_side_starts_over(sonata):
  owner, sm = sonata
  signal(sm, True)
  driver_steers(sm, True, 95.)
  assert select(owner, sm) == LEFT
  signal(sm, False)
  driver_steers(sm, False, 0., torque=0.)
  for _ in range(20):
    assert select(owner, sm, forecast=True) == log.Desire.none


def test_other_cars_keep_starpilot_behaviour(tmp_path):
  owner, sm = make(tmp_path, other_car_cp())
  assert not owner.location_gated
  assert select(owner, sm) == LEFT


def navigating(monkeypatch, distance, modifier='left'):
  nav = NS(sessionId=1, startedMonoTime=1, instruction=NS(maneuverType='turn', maneuverModifier=modifier, distanceMeters=distance))
  monkeypatch.setattr(intent, 'current_instruction', lambda *_a, **_k: nav)


def test_route_instruction_with_signal_waits_for_the_driver(sonata, monkeypatch):
  owner, sm = sonata
  for distance in (85., 60., 40., 20., 5., 0.):
    navigating(monkeypatch, distance)
    for _ in range(20):
      assert select(owner, sm, forecast=True) == log.Desire.none
  driver_steers(sm, True, 95.)
  assert select(owner, sm) == LEFT


def test_other_cars_keep_starpilot_route_turns(tmp_path, monkeypatch):
  owner, sm = make(tmp_path, other_car_cp())
  navigating(monkeypatch, 40.)
  assert select(owner, sm) == LEFT
