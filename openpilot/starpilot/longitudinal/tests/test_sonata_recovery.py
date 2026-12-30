"""Trim only the optional high part of a recovery behind a confirmed lead."""
import math

import pytest

from openpilot.cereal import log
from openpilot.starpilot.longitudinal.encouragement import Encouragement, sonata_recovery_ceiling
from openpilot.starpilot.longitudinal.tests.test_encouragement import cp, frame, sonata


def scene(tick):
  sm, now = frame(tick)
  sm['carState'].vEgo, sm['carState'].aEgo = 20., .1
  sm['modelV2'].velocity.x = [20.] * 33
  sm['modelV2'].orientationRate.z = [0.] * 33
  lead = sm['radarState'].leadOne
  lead.present, lead.radar, lead.radarTrackId, lead.modelProb = True, True, 7, .95
  lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK = 56., 2., 22., 22., 0.
  args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 30., 'model_accel': .08, 'mpc_accel': 1.2,
          'cruise_accel': 1.2, 'lateral_accel': 0., 'blocked': False, 'converge': True, 'uncapped': True, 'follow_seconds': 1.45}
  return sm, args


def run(params, *, radar=True, enabled=True):
  owner = Encouragement()
  values = []
  for i in range(85):
    sm, args = scene(i)
    sm['radarState'].leadOne.radar = radar
    args['converge'] = enabled
    values.append(owner.update(sm, params, **args))
  return values, owner


@pytest.mark.parametrize('reason', ['absent', 'unconfirmed', 'id', 'weak', 'low_speed', 'wheel', 'signal', 'changing',
                                    'pulling_away', 'speed', 'invalid', 'clear'])
def test_recovery_exclusions(reason):
  sm, _ = scene(0)
  car, lead = sm['carState'], sm['radarState'].leadOne
  goal = 23.
  if reason == 'absent':
    lead.present = False
  elif reason == 'unconfirmed':
    lead.radar = False
  elif reason == 'id':
    lead.radarTrackId = 0
  elif reason == 'weak':
    lead.modelProb = .5
  elif reason == 'low_speed':
    car.vEgo = 13.
    lead.vLead = lead.vLeadK = 15.
  elif reason == 'wheel':
    car.steeringPressed = True
  elif reason == 'signal':
    car.rightBlinker = True
  elif reason == 'changing':
    sm['modelV2'].meta.laneChangeState = log.LaneChangeState.laneChangeStarting
  elif reason == 'pulling_away':
    lead.aLeadK = .5
  elif reason == 'speed':
    lead.vLead = lead.vLeadK = 25.
  elif reason == 'invalid':
    lead.vLeadK = math.nan
  elif reason == 'clear':
    goal = 30.
  assert sonata_recovery_ceiling(sm, .9, .15, 30., goal) == .9


def test_keep_initial_response_model_and_limits():
  sm, _ = scene(0)
  for request in (-3.5, -.1, 0., .15, .5):
    assert sonata_recovery_ceiling(sm, request, -.2, 30., 23.) == request
  assert sonata_recovery_ceiling(sm, .9, .1, 30., 23.) == pytest.approx(.7)
  assert sonata_recovery_ceiling(sm, .9, .85, 30., 23.) == pytest.approx(.85)
  assert sonata_recovery_ceiling(sm, .9, .15, 30., 29.8) == pytest.approx(.8)
  sm['radarState'].leadOne.aLeadK = .25
  assert sonata_recovery_ceiling(sm, .9, .15, 30., 23.) == pytest.approx(.8)


def test_steady_road_activation_and_ramp_after_lost_confirmation():
  values, owner = run(sonata())
  reference, _ = run(sonata(), radar=False)
  assert values[-1] < reference[-1]
  assert values[-1] == pytest.approx(reference[-1] - .2)
  assert all(a == b for a, b in zip(values, reference, strict=True) if b <= .5)
  sm, args = scene(len(values))
  sm['radarState'].leadOne.modelProb = .5
  resumed = owner.update(sm, sonata(), **args)
  assert values[-1] < resumed <= values[-1] + owner.build_rate * args['dt'] + 1e-9


@pytest.mark.parametrize('reason', ['stale', 'cut_in', 'brake', 'gas', 'blocked', 'ceiling'])
def test_recovery_yields_at_once(reason):
  _, owner = run(sonata())
  sm, args = scene(85)
  if reason == 'stale':
    sm.logMonoTime['radarState'] -= 500_000_000
  elif reason == 'cut_in':
    lead = sm['radarState'].leadOne
    lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = 18., 11., 11., -9.
  elif reason == 'brake':
    sm['carState'].brakePressed = True
  elif reason == 'gas':
    sm['carState'].gasPressed = True
  elif reason == 'blocked':
    args['blocked'] = True
  elif reason == 'ceiling':
    args['mpc_accel'] = -.7
  assert owner.update(sm, sonata(), **args) <= args['model_accel']


def test_only_sonata_with_convergence():
  assert run(cp())[0] == run(cp(), radar=False)[0]
  assert run(sonata(), enabled=False)[0] == run(sonata(), radar=False, enabled=False)[0]


@pytest.mark.parametrize(('distance', 'probability', 'expected'), [
  (56., .95, .7), (58., .95, .7), (59., .95, .8), (59.9, .95, .89), (60., .95, .9), (81., .95, .9),
  (56., .875, .8), (59., .875, .85), (56., .8, .9), (56., .79, .9), (0., .95, .9), (math.nan, .95, .9),
])
def test_fade_out_before_distant_classification_or_lost_confidence(distance, probability, expected):
  sm, _ = scene(0)
  lead = sm['radarState'].leadOne
  lead.dRel, lead.modelProb = distance, probability
  assert sonata_recovery_ceiling(sm, .9, .1, 30., 23.) == pytest.approx(expected)


@pytest.mark.parametrize('distance', [60., 68., 77., 81.])
def test_sustained_distant_recovery_is_unchanged(distance):
  with_radar, without_radar = Encouragement(), Encouragement()
  for tick in range(100):
    sm, args = scene(tick)
    lead = sm['radarState'].leadOne
    lead.dRel = distance
    got = with_radar.update(sm, sonata(), **args)
    lead.radar = False
    assert got == without_radar.update(sm, sonata(), **args)
