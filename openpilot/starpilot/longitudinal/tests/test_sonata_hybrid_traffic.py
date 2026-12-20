from dataclasses import replace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.encouragement import Encouragement, NEIGHBOR_MAX_BOOST
from openpilot.starpilot.longitudinal.lead_approach import LeadApproach, project
from openpilot.starpilot.longitudinal.sonata_pass import PassRecovery
from openpilot.starpilot.longitudinal.tests.test_adjacent_gate import sonata, with_tracks
from openpilot.starpilot.longitudinal.tests.test_encouragement import frame
from openpilot.starpilot.longitudinal.tests.test_lead_approach import KEY, NOW, sample


def road(i, points, *, stale=False):
  sm, now = frame(i)
  sm['carState'].vEgo = 20.
  sm['carState'].aEgo = .10
  model = sm['modelV2']
  model.velocity.x = [20.] * 33
  model.orientationRate.z = [0.] * 33
  model.position.x, model.position.y = [i * 4. for i in range(33)], [0.] * 33
  sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
  with_tracks(sm, points, now=now, age_ns=300_000_000 if stale else 5_000_000)
  return sm, now


FAR = [(65., -3., 0., 99)]


def near(i):
  return [(2.4 - .1 * i, 3.3, -2., 7)]


@pytest.mark.parametrize('fault', ['fresh', 'stale', 'empty', 'still_ahead', 'no_progress', 'new_track', 'new_drive',
                                   'blink', 'invalid_path', 'closing', 'lost', 'nonfinite', 'reverse_time', 'duplicate'])
def test_pass_recovery_needs_continuous_evidence(fault):
  p = PassRecovery()
  for i in range(22):
    points = near(i)
    if fault == 'still_ahead':
      points = near(i - 10)
    elif fault == 'no_progress':
      points = near(21)
    elif fault == 'new_track' and i >= 16:
      points = [(*points[0][:3], 8)]
    sm, now = road(i, points)
    assert p.update(sm, 1, now, True) == (0., 1.)
  for i in range(22, 29):
    pts = FAR
    if i == 23:
      if fault == 'empty':
        pts = []
      elif fault == 'closing':
        pts = [(24., 0., -1., 5)]
      elif fault == 'nonfinite':
        pts = [(24., float('nan'), -2., 5)]
    sm, now = road(i, pts, stale=(fault == 'stale' and i == 23))
    if fault == 'blink' and i == 23:
      sm['carState'].leftBlinker = True
    if fault == 'invalid_path' and i == 23:
      sm['modelV2'].position.x = []
    if fault == 'lost' and i == 23:
      sm.valid['radarTracks'] = False
    if fault in ('reverse_time', 'duplicate') and i == 23:
      sm.logMonoTime['radarTracks'] -= 50_000_000 if fault == 'duplicate' else 60_000_000
    rate, limit = p.update(sm, 2 if fault == 'new_drive' else 1, now, False)
    assert limit == 1.
    # The first clear frame arms the recovery. Faults injected on the
    # following frame must cancel it for the rest of the sequence.
    armed = fault not in ('still_ahead', 'no_progress', 'new_track', 'new_drive')
    assert (rate > 0.) == (armed and (i == 22 or fault == 'fresh'))


def test_following_neighbor_tapers_recovery_and_hold_takes_priority():
  p = PassRecovery()
  for i in range(22):
    sm, now = road(i, near(i))
    p.update(sm, 1, now, True)
  for i in range(22, 27):
    sm, now = road(i, FAR)
    rate, limit = p.update(sm, 1, now, False)
  assert rate > 0. and limit == 1.
  sm, now = road(27, [(35., -4.875, -3., 8)])
  rate, limit = p.update(sm, 1, now, False)
  assert rate == 0. and limit == pytest.approx(.5)
  sm, now = road(28, [(35., -4.7, -3., 8)])
  assert p.update(sm, 1, now, True) == (0., 1.)


@pytest.mark.parametrize('reason', ['host', 'radar', 'renewed_hold', 'braking', 'stop', 'driver', 'ceiling', 'lead'])
def test_extra_never_stored_in_regular_boost(reason):
  cp = sonata()
  active, reference = Encouragement(), Encouragement()
  for i in range(61):
    held = 24 <= i <= 45 or (i == 60 and reason == 'renewed_hold')
    sm, now = road(i, near(i - 24) if 24 <= i <= 45 else FAR)
    if i == 60:
      if reason == 'stop':
        sm['modelV2'].action.shouldStop = True
      elif reason == 'driver':
        sm['carState'].brakePressed = True
      elif reason == 'lead':
        sm['radarState'].leadOne.present = True
      elif reason == 'radar':
        sm.valid['radarTracks'] = False
    args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 25., 'cruise_accel': 1., 'lateral_accel': 0.,
            'follow_seconds': 1.5, 'blocked': i == 60 and reason == 'host', 'converge': True, 'uncapped': True,
            'neighbor': held, 'model_accel': -1. if i == 60 and reason == 'braking' else .10,
            'mpc_accel': -1.5 if i == 60 and reason == 'ceiling' else 1.}
    request = active.update(sm, cp, **args)
    sm.valid['radarTracks'] = False
    before = reference.update(sm, cp, **args)
    assert active.boost == reference.boost
    assert request <= .60 + 1e-9
    if 46 <= i <= 48:
      assert request == pytest.approx(NEIGHBOR_MAX_BOOST)
    if i == 49:
      assert request < before
    if i == 59:
      assert request > before
    if held:
      assert request <= NEIGHBOR_MAX_BOOST
    if i == 60:
      assert active.pass_recovery.extra == 0.
      assert request == before


@pytest.mark.parametrize(('personality', 'demand'), [('relaxed', .10), ('standard', .149), ('standard', .24)])
def test_planner_after_passing_then_cut_in(monkeypatch, personality, demand):
  candidate, reference = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2)]
  # Leave the neighbor hold, personality boost and planner running on both.
  monkeypatch.setattr(reference.encouragement.pass_recovery, 'update', lambda *args: (0., 1.))
  delta = []
  for i in range(80):
    points = near(i - 24) if 24 <= i <= 45 else FAR
    if i >= 69:
      points = [(30. - .2 * (i - 69), 0., -4., 8)]
    sm, now = road(i, points)
    sm['selfdriveState'].personality = personality
    sm['carState'].vCruise = 25. * 3.6
    sm['modelV2'].action.desiredAcceleration = demand if i < 69 else -.8
    if i >= 69:
      lead = sm['radarState'].leadOne
      lead.present = lead.radar = True
      lead.radarTrackId, lead.dRel, lead.vRel, lead.modelProb = 8, points[0][0], -4., .99
      lead.vLead = lead.vLeadK = 16.
      lead.aLeadK, lead.aLeadTau = 0., 1.5
    for planner in (candidate, reference):
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
      assert planner.output_a_target <= planner.a_cruise + 1e-6
    delta.append(candidate.output_a_target - reference.output_a_target)
    if i <= 45 or demand >= .15:
      assert delta[-1] == pytest.approx(0., abs=1.e-6)
    if 46 <= i < 69:
      # Do not add speed into a car that could change lanes immediately after the pass.
      assert sum(delta) <= 1.e-5
    if i >= 69:
      assert candidate.output_a_target <= -.8 + 1.e-6
      assert candidate.encouragement.pass_recovery.extra == 0.
  if demand < .15:
    assert min(delta) < 0. < max(delta[:69])


def approach():
  sm, cp, messages = sample()
  cp.carFingerprint = CAR.HYUNDAI_SONATA_HYBRID
  messages['carState'].__dict__.update(vEgo=5., aEgo=-.45, leftBlinker=False, rightBlinker=False)
  messages['modelV2'].action.desiredAcceleration = -.4
  messages['selfdriveState'].experimentalMode = True
  radar = messages['radarState']
  radar.leadOne.__dict__.update(radarTrackId=7, radar=True, modelProb=.98, dRel=16., vLead=3.45, aLeadK=-.5)
  radar.radarErrors = type('Errors', (), {'to_dict': lambda self: {}})()
  return sm, cp, messages


@pytest.mark.parametrize('case', ['steady', 'new_track', 'gas_car', 'vision_only', 'radar_only', 'no_decel', 'high_speed',
                                  'low_speed', 'blink', 'cut_in', 'high_closing', 'radar_error', 'standstill', 'pedal'])
def test_rolling_buffer_is_confined_to_a_confirmed_gentle_approach(case):
  sm, cp, raw = approach()
  car, radar = raw['carState'], raw['radarState']
  if case == 'gas_car':
    cp.carFingerprint = CAR.HYUNDAI_SONATA
  elif case == 'vision_only':
    radar.leadOne.radar = False
  elif case == 'radar_only':
    radar.leadOne.modelProb = 0.
  elif case == 'no_decel':
    car.aEgo = 0.
  elif case == 'high_speed':
    car.vEgo = 6.
  elif case == 'low_speed':
    car.vEgo = 4.
  elif case == 'blink':
    car.leftBlinker = True
  elif case == 'cut_in':
    radar.leadOne.dRel = 9.
  elif case == 'high_closing':
    radar.leadOne.vLead = 1.5
  elif case == 'radar_error':
    radar.radarErrors.to_dict = lambda: {'canError': True}
  elif case == 'standstill':
    car.standstill = True
  elif case == 'pedal':
    car.gasPressed = True
  policy, standard = LeadApproach(), LeadApproach()
  for i in range(23):
    if case == 'new_track':
      radar.leadOne.radarTrackId = i // 7
    now = NOW + i * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm.logMonoTime, now - 2_000_000)
    current = project(sm, cp, now, KEY)
    follow = policy.step(KEY, current, 1.45)
    usual = standard.step(KEY, replace(current, rolling_track=-1) if current is not None else None, 1.45)
    if case == 'steady' and i >= 10:
      assert usual is not None and follow is not None and usual < follow <= usual + .250001
    else:
      assert usual == follow
  assert policy.step(None, None, 1.45) is None
