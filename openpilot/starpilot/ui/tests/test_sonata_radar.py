"""Check an unpaired radar return without inventing a longitudinal lead."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.starpilot.ui import sonata_radar as sr


class State(dict):
  def all_checks(self, services):
    return self.good


def scene():
  def line(y):
    return NS(x=[i * 4. for i in range(33)], y=[y] * 33)

  model = NS(laneLines=[line(-5), line(-1.75), line(1.75), line(5)], laneLineProbs=[.3, .98, .98, .3],
             meta=NS(laneChangeState=log.LaneChangeState.off), position=line(0.),
             leadsV3=[NS(x=[98.], y=[0.], v=[25.], prob=.48)])
  car = NS(vEgo=30., canValid=True, canTimeout=False, leftBlinker=False, rightBlinker=False, standstill=False, brakePressed=False, steeringPressed=False)
  sm = State(modelV2=model, carState=car, radarState=NS(leadOne=NS(present=True, dRel=95.), leadTwo=NS(present=False)))
  sm.good = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  pt = NS(trackId=14, dRel=60., yRel=0., vRel=-5.)
  event = NS(valid=True, radarTracks=NS(points=[pt], errors=NS(to_dict=lambda: {'canError': False})))
  return sm, event, pt


def tick(reader, sm, event, i):
  stamp = 5_000_000_000 + i * 50_000_000
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  event.logMonoTime = stamp
  for p in event.radarTracks.points:
    p.dRel = 60. + p.vRel * .05 * i
  return reader.update(sm, event, stamp)


@pytest.mark.parametrize('y', [-4., -3.5, -2., -1.1, -.9, .9, 1.1, 2., 3.5, 4.])
def test_adjacent_or_merging_car_cannot_create_advisory(y):
  sm, event, pt = scene()
  pt.yRel = y
  sm['modelV2'].leadsV3[0].y = [-y]
  reader = sr.SonataRadar()
  for i in range(50):
    assert tick(reader, sm, event, i) is None


@pytest.mark.parametrize('x,y', [(98., -3.4), (98., 3.4), (150., 0.), (98., float('nan')), (float('nan'), 0.)])
def test_camera_outside_lane_or_coverage_clears_advisory_immediately(x, y):
  sm, event, _ = scene()
  reader = sr.SonataRadar()
  for i in range(15):
    tick(reader, sm, event, i)
  assert reader.visible is not None
  lead = sm['modelV2'].leadsV3[0]
  lead.x, lead.y = [x], [y]
  assert tick(reader, sm, event, 15) is None
  assert reader.check.votes == 0


def test_new_camera_frame_can_revoke_but_not_add_votes_without_a_radar_packet():
  sm, event, _ = scene()
  reader = sr.SonataRadar()
  for i in range(15):
    tick(reader, sm, event, i)
  assert reader.visible is not None
  sm['modelV2'].leadsV3[0].y = [3.4]
  sm.logMonoTime['modelV2'] += 25_000_000
  assert reader.update(sm, None, sm.logMonoTime['modelV2']) is None
  assert reader.check.votes == 0
  sm['modelV2'].leadsV3[0].y = [0.]
  for i in range(15, 18):
    assert tick(reader, sm, event, i) is None
  assert tick(reader, sm, event, 18) is not None


def test_same_target_on_bend_and_separate_adjacent_return():
  sm, event, pt = scene()
  pt.yRel = -3.5
  model = sm['modelV2']
  for l in [model.position, *model.laneLines]:
    l.y = [y + 3.5 for y in l.y]
  model.leadsV3[0].y = [3.5]
  event.radarTracks.points.append(NS(trackId=11, yRel=0., vRel=-8.))
  reader = sr.SonataRadar()
  for i in range(14):
    assert tick(reader, sm, event, i) is None
  assert tick(reader, sm, event, 14).track == 14
  assert sm['radarState'].leadOne.dRel == 95. and not sm['radarState'].leadTwo.present


@pytest.mark.parametrize('condition', ['leftBlinker', 'rightBlinker', 'steeringPressed', 'brakePressed', 'standstill',
                                        'lost', 'stale', 'invalid', 'errors', 'id', 'jump', 'lane', 'path', 'confidence',
                                        'matched', 'secondary', 'changing', 'oncoming', 'uncertain', 'clock', 'empty'])
def test_fresh_independent_evidence_or_clear(condition):
  sm, event, pt = scene()
  reader = sr.SonataRadar()
  for i in range(20):
    tick(reader, sm, event, i)
  assert reader.visible is not None
  model = sm['modelV2']
  if condition in vars(sm['carState']):
    setattr(sm['carState'], condition, True)
  elif condition == 'lost':
    event.radarTracks.points = []
  elif condition == 'stale':
    assert reader.update(sm, None, event.logMonoTime + sr.MAX_AGE + 1) is None
    return
  elif condition == 'invalid':
    sm.good = False
  elif condition == 'errors':
    event.radarTracks.errors.to_dict = lambda: {'canError': True}
  elif condition == 'id':
    pt.trackId += 1
  elif condition == 'jump':
    pt.vRel -= 3.
  elif condition == 'lane':
    model.laneLines[1].y = [-.1] * 33
  elif condition == 'path':
    model.position.x[5] = float('nan')
  elif condition == 'confidence':
    model.laneLineProbs[1] = .5
  elif condition == 'matched':
    sm['radarState'].leadOne.dRel = 57.
  elif condition == 'secondary':
    sm['radarState'].leadTwo = NS(present=True, dRel=30.)
  elif condition == 'changing':
    model.meta.laneChangeState = log.LaneChangeState.laneChangeStarting
  elif condition == 'oncoming':
    pt.vRel = -35.
  elif condition == 'uncertain':
    model.leadsV3[0].prob = .01
    for i in range(20, 23):
      tick(reader, sm, event, i)
    assert tick(reader, sm, event, 23) is None
    return
  elif condition == 'clock':
    assert tick(reader, sm, event, 19) is None
    return
  elif condition == 'empty':
    model.leadsV3 = []
  assert tick(reader, sm, event, 20) is None


def test_other_vehicles_and_disabled_view_do_not_subscribe(monkeypatch):
  monkeypatch.setattr(sr.messaging, 'sub_sock', lambda *a, **kw: pytest.fail('unexpected socket'))
  reader = sr.SonataRadar()
  cp = NS(carFingerprint='HYUNDAI_SONATA', openpilotLongitudinalControl=True, radarUnavailable=False)
  assert reader.sample(None, cp, True) is None
  cp.carFingerprint = 'HYUNDAI_SONATA_HYBRID'
  assert reader.sample(None, cp, False) is None
  cp.radarUnavailable = True
  assert reader.sample(None, cp, True) is None


@pytest.mark.parametrize('fault', ['stale', 'future', 'invalid', 'dead', 'canInvalid', 'timeout', 'modelRate', 'radarRate'])
def test_compact_display_requires_fresh_car_state_between_radar_scans(fault):
  sm, event, _ = scene()
  reader = sr.SonataRadar()
  # With the display draining its inbox at 25 Hz only carState misses
  # the transport's expected rate. Keep both perception rate checks.
  slow = {'carState'}
  sm.all_checks = lambda names: not slow.intersection(names)
  for i in range(16):
    tick(reader, sm, event, i)
  shown = reader.visible
  assert shown is not None
  now = event.logMonoTime + sr.CAR_STATE_MAX_AGE_NS
  assert reader.update(sm, None, now) == shown
  if fault == 'stale':
    now += 1
  elif fault == 'future':
    sm.logMonoTime['carState'] = now + 1
  elif fault == 'invalid':
    sm.valid['carState'] = False
  elif fault == 'dead':
    sm.alive['carState'] = False
  elif fault == 'canInvalid':
    sm['carState'].canValid = False
  elif fault == 'timeout':
    sm['carState'].canTimeout = True
  else:
    slow.add('modelV2' if fault == 'modelRate' else 'radarState')
  assert reader.update(sm, None, now) is None
  assert reader.check.votes == reader.recent.track.votes == 0
