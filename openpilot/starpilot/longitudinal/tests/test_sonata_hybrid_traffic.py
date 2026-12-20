from dataclasses import replace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.encouragement import HELP_RELEASE_RATE
from openpilot.starpilot.longitudinal.lead_approach import LeadApproach, project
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


@pytest.mark.parametrize(('personality', 'demand'), [('relaxed', .10), ('standard', .149), ('standard', .24)])
def test_planner_after_passing_then_cut_in(monkeypatch, personality, demand):
  """Pass a slower car in the next lane, then a car cuts in 30 m ahead closing at 4 m/s while the model brakes. Letting
  help go gradually (encouragement.HELP_RELEASE_RATE) must not change the answer to the cut-in in any frame, and the
  plan brakes at least as hard as the model asks."""
  import openpilot.starpilot.longitudinal.encouragement as E
  rate = E.HELP_RELEASE_RATE
  assert rate > 0.
  candidate, reference = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2)]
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
    for planner, release in ((candidate, rate), (reference, 0.)):
      monkeypatch.setattr(E, 'HELP_RELEASE_RATE', release)
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
      assert planner.output_a_target <= planner.a_cruise + 1e-6
    if i >= 69:
      assert candidate.output_a_target <= -.8 + 1.e-6
      assert candidate.output_a_target == reference.output_a_target
      assert candidate.encouragement.boost == 0.


def test_planner_cut_in_while_help_is_being_let_go(monkeypatch):
  """Help built on a clear road is being let go beside a slower car in the next lane (40 m ahead, 2 m/s slower) when that
  car moves over 26 m ahead (route 38 58:03). The help is gone on the cut-in frame, and from then on the plan never asks
  for more than when help drops at once (vEgo is held here, so the speed carried in is only in the planner's state)."""
  import openpilot.starpilot.longitudinal.encouragement as E
  rate = E.HELP_RELEASE_RATE
  candidate, reference = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2)]
  outputs = []
  for i in range(160):
    points = FAR if i < 120 else [(40. - .1 * (i - 120), -3.5, -2., 9)]
    cut_in = i >= 126
    if cut_in:
      points = [(26. - .1 * (i - 126), -.2, -2., 9)]
    sm, now = road(i, points)
    sm['carState'].vCruise = 24. * 3.6  # 9 mph under: help builds to its ceiling
    sm['modelV2'].action.desiredAcceleration = .05
    if cut_in:
      lead = sm['radarState'].leadOne
      lead.present = lead.radar = True
      lead.radarTrackId, lead.dRel, lead.vRel, lead.modelProb = 9, points[0][0], -2., .99
      lead.vLead = lead.vLeadK = 18.
      lead.aLeadK, lead.aLeadTau = 0., 1.5
    for planner, release in ((candidate, rate), (reference, 0.)):
      monkeypatch.setattr(E, 'HELP_RELEASE_RATE', release)
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
    outputs.append((candidate.output_a_target, reference.output_a_target))
  assert outputs[119][0] > .4  # help had built
  # beside the neighbor the help is let go gradually, not in one frame...
  assert outputs[120][0] > outputs[120][1] + .1
  assert all(a[0] - b[0] <= rate * .05 + 1e-6 for a, b in zip(outputs[119:126], outputs[120:126], strict=False))
  # ...and the cut-in ends it in its first frame: the model's own request, then the MPC brakes for the new lead
  assert outputs[126][0] == pytest.approx(.05) == outputs[126][1]
  assert all(c <= r + 1e-6 for c, r in outputs[126:])
  assert min(c for c, _ in outputs[126:]) < -.5


def test_planner_close_cut_in_after_a_slower_next_lane_car_was_held():
  """A slower next-lane car is held from 20 m all the way in (2 m/s slower: never under two seconds from drawing level;
  no distance floor since route 38 at about 2:07:24 a car 2-3 m/s slower moved over 15.3 m ahead), and then moves over
  12 m ahead. The help is let go to the cap, the cut-in ends it in its first frame and the plan brakes within half a
  second."""
  from openpilot.starpilot.longitudinal.encouragement import NEIGHBOR_MAX_BOOST
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  outputs, held = [], []
  first = 200  # 12 m ahead
  for i in range(first + 20):
    distance = 20. - .1 * (i - 120)  # 2 m/s slower, from 20 m at tick 120
    cut_in = i >= first
    points = FAR if i < 120 else [(distance, -.2 if cut_in else -3.5, -2., 9)]
    sm, now = road(i, points)
    sm['carState'].vCruise = 24. * 3.6  # 9 mph under: help builds to its ceiling
    sm['modelV2'].action.desiredAcceleration = .05
    if cut_in:
      lead = sm['radarState'].leadOne
      lead.present = lead.radar = True
      lead.radarTrackId, lead.dRel, lead.vRel, lead.modelProb = 9, distance, -2., .99
      lead.vLead = lead.vLeadK = 18.
      lead.aLeadK, lead.aLeadTau = 0., 1.5
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    outputs.append(planner.output_a_target)
    held.append(planner.adjacent_gate.active)
  assert outputs[119] > .4 and all(held[120:first])  # built on the clear road, then held from 20 m down to 12 m
  # let go gradually (never a step of more than the release rate), down to the cap
  assert all(a - b <= HELP_RELEASE_RATE * .05 + 1e-6 for a, b in zip(outputs[119:first - 1], outputs[120:first], strict=True))
  assert outputs[first - 1] <= .05 + NEIGHBOR_MAX_BOOST + 1e-6
  assert outputs[first] == pytest.approx(.05)  # ...and the help goes in the cut-in's first frame
  assert planner.encouragement.boost == 0.
  assert min(outputs[first:first + 10]) < -.5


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
