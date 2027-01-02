"""Route lateral wishes must honor the same exclusive signal decline as the planner."""
from types import SimpleNamespace as NS

import pytest

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.starpilot.navigation import intent
from openpilot.starpilot.navigation.tests.test_intent import NOW, sm as sm_fixture

sm = sm_fixture
D = log.Desire


@pytest.fixture(params=['left', 'right'])
def turn(sm, tmp_path, request, monkeypatch):
  monkeypatch.setattr(intent, '_cue_override', intent.RouteOverride())
  monkeypatch.setattr(intent, '_declined', [None])
  monkeypatch.setattr(intent, '_lane_seen', [None, 0])
  params = Params(str(tmp_path))
  params.put_bool('NavAutoDrive', True, block=True)
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  cp.openpilotLongitudinalControl = True
  cs, nav = sm['carState'], sm['starpilotNavigation'].navigation
  cs.leftBlinker = cs.rightBlinker = cs.steeringPressed = cs.steeringDisengage = False
  cs.steeringTorque = cs.steeringAngleDeg = cs.aEgo = 0.
  sm['longitudinalPlan'] = NS(modelMonoTime=NOW, shouldStop=False)
  sm.logMonoTime['longitudinalPlan'] = NOW
  sm.valid['longitudinalPlan'] = sm.alive['longitudinalPlan'] = True
  step = nav.instruction
  step.maneuverModifier, step.text = request.param, 'first'
  step.remainingDistanceMeters = 400.
  nav.nextManeuver = NS(maneuverType='', maneuverModifier='', distanceMeters=0.)
  return NS(cp=cp, sm=sm, nav=nav, step=step, cs=cs, owner=intent.TurnIntent(params, cp), params=params,
            opposite='rightBlinker' if request.param == 'left' else 'leftBlinker',
            desire=D.turnLeft if request.param == 'left' else D.turnRight)


def update(turn, ms=0, desired=D.none, *, stale=False):
  now = NOW + ms * 1_000_000
  turn.sm.logMonoTime = dict.fromkeys(turn.sm.logMonoTime, now)
  turn.nav.frameMonoTime = turn.nav.locationMonoTime = now - (3_000_000_000 if stale else 0)
  return turn.owner.select(turn.sm, now, desired, supported=True, model_stop=False)


@pytest.mark.parametrize('kind', ['turn', 'end of road'])
def test_acquired_against_stalk(turn, kind):
  turn.step.maneuverType = kind
  setattr(turn.cs, turn.opposite, True)
  assert update(turn) == D.none
  assert intent.turn_cue(turn.sm, turn.cp, NOW, auto_drive=True) == ''
  assert intent._declined[0] is None
  assert intent.cruise_ceiling(turn.sm, turn.cp, NOW, 20., auto_drive=True) is None
  assert update(turn, 50, D.laneChangeLeft) == D.laneChangeLeft
  setattr(turn.cs, turn.opposite, False)
  turn.nav.revision = 'updated'
  turn.step.distanceMeters, turn.step.remainingDistanceMeters = 10., 380.
  assert update(turn, 100, stale=True) == D.none
  assert update(turn, 150) == D.none
  assert intent.turn_cue(turn.sm, turn.cp, NOW + 150_000_000, auto_drive=True) == ''
  assert turn.owner.lane_request == 0 and turn.owner.route_desire == D.none
  turn.step.remainingDistanceMeters = 340.
  assert update(turn, 200) == turn.desire
  assert intent.turn_cue(turn.sm, turn.cp, NOW + 200_000_000, auto_drive=True) in ('autoLeft', 'autoRight')


@pytest.mark.parametrize('distance,declines', [(249.9, True), (250., True), (250.1, False)])
def test_signal_near_bound(turn, distance, declines):
  turn.step.distanceMeters = distance
  turn.step.remainingDistanceMeters = distance + 370.
  setattr(turn.cs, turn.opposite, True)
  assert update(turn) == D.none
  if declines:
    assert turn.owner.lane_request == 0
  setattr(turn.cs, turn.opposite, False)
  turn.step.distanceMeters, turn.step.remainingDistanceMeters = 30., 400.
  assert update(turn, 50) == (D.none if declines else turn.desire)


@pytest.mark.parametrize('armed', [False, True])
def test_exclusive_opposition_before_and_after_arm(turn, armed):
  assert update(turn) == turn.desire
  t = 1100 if armed else 50
  assert update(turn, t) == turn.desire
  assert turn.owner.override.armed == armed
  setattr(turn.cs, turn.opposite, True)
  assert update(turn, t + 50) == D.none
  setattr(turn.cs, turn.opposite, False)
  assert update(turn, t + 100) == D.none
  turn.nav.sessionId = 'new'
  assert update(turn, t + 150) == turn.desire


def test_hazards_preserve_armed_override(turn):
  assert update(turn) == update(turn, 1100) == turn.desire
  turn.cs.leftBlinker = turn.cs.rightBlinker = True
  assert update(turn, 1150) == D.none
  assert turn.owner.override.declined_turn is None
  turn.cs.leftBlinker = turn.cs.rightBlinker = False
  assert update(turn, 1200) == D.none


@pytest.mark.parametrize('fault', ['stale', 'canTimeout', 'reverse', 'disabled'])
def test_invalid_frame_cannot_decline_new_turn(turn, fault):
  setattr(turn.cs, turn.opposite, True)
  turn.cs.canTimeout = fault == 'canTimeout'
  turn.cs.gearShifter = 'reverse' if fault == 'reverse' else 'drive'
  turn.nav.controlValid = fault != 'disabled'
  assert update(turn, stale=fault == 'stale') == D.none
  turn.cs.canTimeout, turn.cs.gearShifter, turn.nav.controlValid = False, 'drive', True
  setattr(turn.cs, turn.opposite, False)
  assert update(turn, 50) == turn.desire


def test_held_stalk_between_turns(turn):
  opposite = 'left' if turn.opposite == 'leftBlinker' else 'right'
  second = turn.step.maneuverModifier
  turn.step.maneuverModifier = opposite
  setattr(turn.cs, turn.opposite, True)
  assert update(turn) == (D.turnLeft if opposite == 'left' else D.turnRight)
  turn.step.maneuverModifier, turn.step.text = second, 'next'
  assert update(turn, 50) == D.none
  setattr(turn.cs, turn.opposite, False)
  assert update(turn, 100) == D.none
  turn.step.text = 'third'
  assert update(turn, 150) == turn.desire


def test_other_vehicle_keeps_existing_arming(turn):
  turn.cp.carFingerprint = CAR.HYUNDAI_SONATA
  turn.owner = intent.TurnIntent(turn.params, turn.cp)
  setattr(turn.cs, turn.opposite, True)
  assert update(turn) == turn.desire


def test_navigation_off_does_not_arm_decline(turn):
  turn.params.put_bool('NavAutoDrive', False, block=True)
  setattr(turn.cs, turn.opposite, True)
  assert update(turn) == D.none
  assert turn.owner.override.declined_turn is None
  assert intent._declined[0] is None


def test_route_cue_remembers_an_armed_steering_disengagement(turn):
  for ms, disengage in ((0, False), (1100, False), (1150, True), (1200, False)):
    turn.cs.steeringDisengage = disengage
    expected = turn.desire if ms < 1150 else D.none
    assert update(turn, ms) == expected
    cue = intent.turn_cue(turn.sm, turn.cp, NOW + ms * 1_000_000, auto_drive=True)
    assert (cue in ('autoLeft', 'autoRight')) == (expected != D.none)
