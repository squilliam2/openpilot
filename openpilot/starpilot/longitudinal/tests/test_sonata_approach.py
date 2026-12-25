"""Separate a slowing fused cut-in from a closer, unassociated radar track."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.sonata_approach import COAST_LIMIT, SonataApproach
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import road, sonata


def sample(i, *, y=0., braking=False, slope=0.):
  sm, now = road(i)
  sm['carState'].vEgo = 30.
  sm['carState'].aEgo = -.1
  sm['carState'].vCruise = 117.
  t = i * .05
  x = 61. - 6. * t
  model = sm['modelV2']
  model.velocity.x = [30.] * 33
  model.position.y = [slope * z for z in model.position.x]
  model.action.desiredAcceleration = -.15
  model.laneLineProbs = [.2, .98, .98, .2]
  model.init('laneLines', 4)
  for line, offset in zip(model.laneLines, [-5., -1.8, 1.8, 5.], strict=True):
    line.x = list(model.position.x)
    line.y = [offset + slope * z for z in model.position.x]
  model.init('leadsV3', 1)
  vision = model.leadsV3[0]
  vision.x, vision.y, vision.v, vision.prob = [95.], [-y], [24.], .55
  if braking:
    lead = sm['radarState'].leadOne
    lead.radar = lead.present = True
    lead.dRel, lead.yRel, lead.radarTrackId = 60. - 6. * t - 2. * t ** 2, y, 22
    lead.modelProb, lead.aLeadK = .99, -2.
    lead.vRel = -6. - 4. * t
    lead.vLead = lead.vLeadK = 30. + lead.vRel
  else:
    sm['radarTracks'] = NS(points=[NS(dRel=x, vRel=-6., yRel=y, trackId=13)], errors=NS(to_dict=dict))
    sm.logMonoTime['radarTracks'] = now - 5_000_000
    sm.valid['radarTracks'] = sm.alive['radarTracks'] = sm.seen['radarTracks'] = True
    sm.recv_time['radarTracks'] = (now - 5_000_000) / 1.e9
  return sm, now


def step(owner, sm, now, *, target=-.1, previous=-.1, active=True, drive=1):
  return owner.limit(sm, target, previous, now, drive, active=active)


def fill(*, fused=False):
  owner = SonataApproach()
  for i in range(25):
    sm, now = sample(i, braking=fused and i >= 16)
    step(owner, sm, now)
  return owner


def test_raw_track_only_reinforces_existing_model_and_planner_slowdown():
  owner = SonataApproach()
  last = -.1
  for i in range(38):
    sm, now = sample(i)
    result = step(owner, sm, now, previous=last)
    if i < 14:
      assert result == -.1
    assert -COAST_LIMIT <= result <= -.1
    assert last - result <= .03500001
    last = result
  assert last == -COAST_LIMIT
  for i, req in enumerate([.5, 0., -.01, -1., -3.5], 38):
    assert step(owner, *sample(i), target=req) == req
  sm, now = sample(44)
  sm['modelV2'].action.desiredAcceleration = 0.
  assert step(owner, sm, now) == -.1


@pytest.mark.parametrize('fused', [True, False])
@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('slope', [0., .045, -.045])
def test_adjacent_even_if_return_is_near_the_car_axis(fused, side, slope):
  owner = SonataApproach()
  for i in range(26):
    y = side * 3.4 - slope * (61. - 6. * i * .05)
    assert step(owner, *sample(i, y=y, slope=slope, braking=fused and i >= 12)) == -.1


@pytest.mark.parametrize('fused', [True, False])
@pytest.mark.parametrize('change', ['gas', 'brake', 'steering', 'blink', 'lane_change', 'can', 'stale', 'invalid', 'gap',
                                    'drive', 'disabled', 'track', 'weak_lanes', 'duplicate', 'lane_width', 'nonfinite', 'opening'])
def test_loss_of_evidence_cancels_in_same_frame(fused, change):
  owner = fill(fused=fused)
  sm, now = sample(25, braking=fused)
  cs = sm['carState']
  lead = sm['radarState'].leadOne if fused else sm['radarTracks'].points[0]
  match change:
    case 'gas':
      cs.gasPressed = True
    case 'brake':
      cs.brakePressed = True
    case 'steering':
      cs.steeringPressed = True
    case 'blink':
      cs.leftBlinker = True
    case 'lane_change':
      sm['modelV2'].meta.laneChangeState = log.LaneChangeState.laneChangeStarting
    case 'can':
      cs.canValid = False
    case 'stale':
      sm.logMonoTime['modelV2'] -= 200_000_000
    case 'invalid':
      sm.valid['radarState'] = False
    case 'gap':
      now += 200_000_000
    case 'track':
      if fused:
        lead.radarTrackId += 1
      else:
        lead.trackId += 1
    case 'weak_lanes':
      sm['modelV2'].laneLineProbs = [.1, .1, .9, .1]
    case 'duplicate':
      sm.logMonoTime['modelV2'] -= 50_000_000
    case 'lane_width':
      sm['modelV2'].laneLines[1].y = [-5.] * 33
    case 'nonfinite':
      lead.dRel = float('nan')
    case 'opening':
      lead.vRel = 2.
  assert step(owner, sm, now, active=change != 'disabled', drive=2 if change == 'drive' else 1) == -.1


def test_established_traffic_and_broken_or_repeated_observations_do_not_rearm():
  owner = SonataApproach()
  for i in range(30):
    sm, now = sample(i, braking=True)
    assert step(owner, sm, now) == -.1
  owner = SonataApproach()
  for i in range(15):
    sm, now = sample(i, braking=i >= 5)
    if i in (7, 10, 13):
      sm['radarState'].leadOne.vLead += 1.
    assert step(owner, sm, now) == -.1


def test_confirmed_braking_cut_in_preserves_stronger_request_and_mpc_ownership():
  owner = SonataApproach()
  for i in range(25):
    sm, now = sample(i, braking=i >= 13)
    result = step(owner, sm, now)
    if i < 16:
      assert result == -.1
    else:
      assert -1.5 <= result < -.1
  assert step(owner, *sample(25, braking=True), target=-3.5) == -3.5
  assert step(owner, *sample(26, braking=True), target=-2.5) == -2.5


def test_planner_keeps_raw_return_out_of_fused_lead_and_respects_brake():
  planners = [LongitudinalPlanner(sonata(), init_v=30.) for _ in range(2)]
  planners[0].sonata_approach = None
  changed = 0
  for i in range(34):
    sm, now = sample(i)
    sm['carState'].brakePressed = i == 33
    for p in planners:
      p.update(sm, now_ns=now, drive_id=1)
    assert not sm['radarState'].leadOne.present and not sm['radarState'].leadTwo.present
    assert not planners[1].output_should_stop
    if planners[1].output_a_target < planners[0].output_a_target - .0001:
      changed += 1
  assert changed > 5
  assert planners[1].sonata_approach.track.frames == 0


@pytest.mark.parametrize('attr,value', [('radarUnavailable', True), ('carFingerprint', 'HYUNDAI_SONATA'),
                                        ('openpilotLongitudinalControl', False)])
def test_other_configurations_leave_the_planner_alone(attr, value):
  cp = sonata()
  setattr(cp, attr, value)
  assert LongitudinalPlanner(cp).sonata_approach is None


@pytest.mark.parametrize('failure', ['long_follow', 'light', 'rolling', 'rapid_native', 'no_match', 'late', 'radar_fault'])
def test_no_extra_braking_without_a_new_hard_braking_primary(failure):
  owner = SonataApproach()
  for i in range(41):
    sm, now = sample(i, braking=i >= 4)
    lead = sm['radarState'].leadOne
    request, previous = -.1, -.1
    if failure == 'long_follow' and i < 28:
      lead.vLead = lead.vLeadK = 24.
    if failure == 'light':
      lead.vRel = -6. - .1 * i
      lead.vLead = lead.vLeadK = 30. + lead.vRel
    if failure == 'rolling':
      # Substantial drop in speed but still plenty of stopping distance.
      lead.dRel = 99. - .15 * i - .0035 * i ** 2
      lead.vRel = -3. - .14 * i
      lead.vLead = lead.vLeadK = 30. + lead.vRel
    if failure == 'rapid_native':
      request = -.27
    if failure == 'no_match':
      lead.radar = False
    if failure == 'late' and i < 12:
      lead.modelProb = .4
    if failure == 'radar_fault':
      sm['radarState'].radarErrors.canError = True
    assert step(owner, sm, now, target=request, previous=previous) == request
