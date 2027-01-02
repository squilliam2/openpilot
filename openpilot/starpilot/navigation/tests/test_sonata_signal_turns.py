"""Sonata Hybrid with Automatic Turn Initiation on: the driver signals, the model decides when the turn starts.

The owner: "I want to be able signal and then the model picks up if it needs to turn based on the road view and the speed
I'm going." The rule is StarPilot's (fce7a8f833). The Sonata differs in one thing: this car drops lateral control at every stop,
so the stop is taken note of without it. A navigation route starts the signaled turn as in StarPilot.
"""
from types import SimpleNamespace as NS

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.starpilot.lateral.tests.test_signal_turn import matching_forecast
from openpilot.starpilot.lateral.turn_initiation_preferences import KEY
from openpilot.starpilot.navigation.intent import TurnIntent

START = 20_000_000_000
SERVICES = ('carState', 'carControl', 'deviceState', 'longitudinalPlan')
SIDES = pytest.mark.parametrize('right', [False, True])


class SM(dict):
  pass


class Drive:
  def __init__(self, path, right):
    params = Params(str(path))
    params.put_bool(KEY, True, block=True)
    self.owner = TurnIntent(params, interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID))
    self.owner.guidance.sample(START - 1)
    self.now, self.right = START, right
    self.idle_status = None
    self.turn = log.Desire.turnRight if right else log.Desire.turnLeft

  def frame(self, mph, *, forecast=True, accel=0., stop=False, signal=True, model_stop=False, desire=log.Desire.none, end=None,
            lateral=None, **state):
    """One model frame. As in this car, lateral control is off while it stands."""
    self.now += 50_000_000
    speed = mph * CV.MPH_TO_MS
    car = NS(canValid=True, canTimeout=False, gearShifter='drive', vEgo=speed, aEgo=accel, standstill=stop, brakePressed=False,
             steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False, leftBlindspot=False, rightBlindspot=False,
             leftBlinker=signal and not self.right, rightBlinker=signal and self.right)
    car.__dict__.update(state)
    sm = SM(carState=car, carControl=NS(latActive=not stop if lateral is None else lateral), deviceState=NS(started=True, startedMonoTime=1),
            longitudinalPlan=NS(shouldStop=False, speeds=[speed if end is None else end], modelMonoTime=self.now))
    sm.valid = sm.alive = dict.fromkeys(SERVICES, True)
    sm.logMonoTime = dict.fromkeys(SERVICES, self.now)
    sm.recv_time = dict.fromkeys(SERVICES, self.now / 1e9)
    if self.idle_status is not None:
      service = 'starpilotNavigation'
      sm[service] = NS(navigation=NS(version=2, status=self.idle_status, controlValid=False, startedMonoTime=1, frameMonoTime=self.now))
      sm.valid[service] = True
      sm.logMonoTime[service] = self.now
    args = {'supported': True, 'model_stop': model_stop}
    if not forecast:
      self.owner.signal_model.reset()
      return self.owner.select(sm, self.now, desire, **args)
    with matching_forecast(self.owner, sm, self.now):
      return self.owner.select(sm, self.now, desire, **args)

  def starts(self, frames, *args, **kwargs):
    """How many times the network would see a new turn wish: it reacts to the rising edge only."""
    wishes = [self.owner.hint_active] + [self.frame(*args, **kwargs) == self.turn for _ in range(frames)]
    return sum(now and not before for before, now in zip(wishes, wishes[1:], strict=False))


@SIDES
@pytest.mark.parametrize('mph', [2, 5, 10, 15, 19, 25, 30, 45])
def test_the_signal_alone_never_starts_a_turn(tmp_path, right, mph):
  drive = Drive(tmp_path, right)
  assert drive.starts(100, mph, forecast=False, accel=-1.) == 0


@SIDES
def test_signal_at_45_mph_and_slow_into_the_corner(tmp_path, right):
  drive = Drive(tmp_path, right)
  assert drive.starts(20, 45, accel=-1.5) == 0
  assert drive.starts(20, 35, accel=-1.5) == 0
  assert drive.starts(20, 28, forecast=False, accel=-1.5) == 0  # braking is not enough
  assert drive.starts(20, 28, accel=-1.5) == 1
  assert drive.starts(60, 15, accel=-1.) == 0  # the same turn: one start


@SIDES
@pytest.mark.parametrize('state', [{'accel': 0.}, {'steeringPressed': True, 'accel': -1.}])
def test_from_20_mph_up_a_turn_needs_braking_and_no_hand_on_the_wheel(tmp_path, right, state):
  drive = Drive(tmp_path, right)
  assert drive.starts(40, 25, **state) == 0
  assert drive.starts(5, 18, **state) == 1  # below 20 mph the forecast decides alone


@SIDES
@pytest.mark.parametrize('before', [True, False])
def test_the_turn_after_a_stop_starts_when_the_model_forecasts_it(tmp_path, right, before):
  drive = Drive(tmp_path, right)
  assert drive.starts(20, 12, forecast=before) == int(before)
  assert drive.starts(10, 3, forecast=False, model_stop=True, brakePressed=True) == 0
  for _ in range(3):  # a queue that moves up
    assert drive.starts(200, 0, stop=True, model_stop=True, brakePressed=True) == 0
    assert drive.starts(40, 2, forecast=False) == 0
    assert drive.starts(10, 1, forecast=False, model_stop=True, brakePressed=True) == 0
  assert drive.starts(200, 0, stop=True, model_stop=True, brakePressed=True) == 0
  assert drive.starts(3, 1, model_stop=True) == 0  # the model still wants to stand
  assert drive.starts(60, 4) == 1


@SIDES
@pytest.mark.parametrize('mph', [4, 12])
def test_the_drivers_foot_on_the_brake_holds_nothing_back(tmp_path, right, mph):
  # As in StarPilot: only the model's forecast, a stop and the blind spot decide.
  drive = Drive(tmp_path, right)
  assert drive.starts(20, mph, accel=-.8, brakePressed=True, forecast=False) == 0
  assert drive.starts(20, mph, accel=-.8, brakePressed=True) == 1


@SIDES
def test_no_start_while_the_plan_slows_to_a_crawl_or_a_car_is_beside(tmp_path, right):
  drive = Drive(tmp_path, right)
  assert drive.starts(20, 10, end=1.) == 0
  assert drive.starts(20, 10, **{'rightBlindspot' if right else 'leftBlindspot': True}) == 0
  assert drive.starts(20, 10) == 1


@SIDES
def test_a_new_signal_is_a_new_turn_and_other_wishes_pass(tmp_path, right):
  drive = Drive(tmp_path, right)
  assert drive.starts(20, 10) == 1
  assert drive.frame(10, signal=False) == log.Desire.none
  assert drive.starts(20, 10) == 1
  for state in ({'mph': 10}, {'mph': 0, 'stop': True}, {'mph': 3, 'brakePressed': True}):
    assert drive.frame(desire=log.Desire.laneChangeLeft, **state) == log.Desire.laneChangeLeft


@SIDES
def test_a_stop_without_the_standstill_flag_ends_too(tmp_path, right):
  drive = Drive(tmp_path, right)
  assert drive.starts(20, 12) == 1
  assert drive.starts(10, 3, forecast=False, model_stop=True, brakePressed=True) == 0
  assert drive.starts(40, .6, forecast=False, model_stop=True, lateral=False) == 0  # below .3 m/s, but never at 0
  assert drive.starts(3, 1, model_stop=True) == 0
  assert drive.starts(40, 3) == 1


def follow_route(monkeypatch, right):
  route = NS(sessionId='s', startedMonoTime=1, source='mapbox', instruction=NS(distanceMeters=30., maneuverType='turn',
             maneuverModifier='right' if right else 'left'))
  def current(sm, now_ns):
    route.frameMonoTime = route.locationMonoTime = now_ns
    return route
  monkeypatch.setattr('openpilot.starpilot.navigation.intent.current_instruction', current)


@SIDES
@pytest.mark.parametrize('signal', [True, False])
def test_a_route_starts_the_signaled_turn_as_in_starpilot(tmp_path, right, signal, monkeypatch):
  follow_route(monkeypatch, right)
  drive = Drive(tmp_path, right)
  assert drive.starts(60, 15, forecast=False, signal=signal) == int(signal)


@SIDES
@pytest.mark.parametrize('flag', [True, False])
def test_a_route_turn_starts_again_after_a_stop_with_or_without_the_standstill_flag(tmp_path, right, flag, monkeypatch):
  follow_route(monkeypatch, right)
  drive = Drive(tmp_path, right)
  assert drive.starts(10, 3, forecast=False, model_stop=True, brakePressed=True) == 0
  assert drive.starts(40, 0 if flag else .6, forecast=False, model_stop=True, stop=flag, lateral=False) == 0
  assert drive.starts(5, 1, forecast=False, model_stop=True) == 0  # still asked to stand
  assert drive.starts(40, 3, forecast=False) == 1


@SIDES
@pytest.mark.parametrize('flag', [True, False])
def test_a_route_turn_starts_when_the_signal_comes_only_after_the_stop(tmp_path, right, flag, monkeypatch):
  follow_route(monkeypatch, right)
  drive = Drive(tmp_path, right)
  assert drive.starts(20, 6, forecast=False, model_stop=True, signal=False) == 0
  assert drive.starts(40, 0 if flag else .2, forecast=False, model_stop=True, signal=False, stop=flag, lateral=False) == 0
  assert drive.starts(5, 1, forecast=False, model_stop=True) == 0  # the stop request lags the start
  assert drive.starts(40, 3, forecast=False) == 1


@SIDES
def test_a_stop_with_the_hazard_lights_on_ends_too(tmp_path, right):
  drive = Drive(tmp_path, right)
  both = {'leftBlinker': True, 'rightBlinker': True}
  assert drive.starts(20, 6, forecast=False, model_stop=True) == 0
  assert drive.starts(40, 0, forecast=False, model_stop=True, stop=True, **both) == 0
  assert drive.starts(5, 1, model_stop=True) == 0
  assert drive.starts(40, 3) == 1


@SIDES
@pytest.mark.parametrize('status', ['noDestination', 'disabled', 'routing'])
def test_idle_navigation_observes_sonata_stop_without_lateral_authority(tmp_path, right, status):
  drive = Drive(tmp_path, right)
  drive.owner.auto_drive = NS(sample=lambda now_ns: True)
  drive.idle_status = 'noDestination'
  assert drive.starts(10, 3, forecast=False, model_stop=True, brakePressed=True) == 0
  assert drive.owner.signal_stop_hold
  drive.idle_status = status
  assert drive.starts(20, 0, stop=True, model_stop=True, brakePressed=True) == 0
  assert drive.owner.signal_stop_completed == (status != 'routing')
  assert drive.starts(10, 4, forecast=False) == 0
  assert drive.starts(30, 4) == int(status != 'routing')


@SIDES
def test_steering_disengagement_blocks_a_fresh_hint_during_lateral_control_lag(tmp_path, right):
  drive = Drive(tmp_path, right)
  assert drive.starts(4, 12, lateral=True, steeringDisengage=True) == 0
  assert drive.starts(4, 12, lateral=False, steeringDisengage=False) == 0
  assert drive.starts(4, 12, lateral=True, steeringDisengage=False) == 1
