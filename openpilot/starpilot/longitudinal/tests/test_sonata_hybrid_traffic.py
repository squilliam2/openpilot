from dataclasses import replace

import pytest

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.lead_approach import LeadApproach, project
from openpilot.starpilot.longitudinal.tests.test_encouragement import frame
from openpilot.starpilot.longitudinal.tests.test_lead_approach import KEY, NOW, sample


def sonata():
  params = HyundaiInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  params.openpilotLongitudinalControl = True
  params.radarUnavailable = False
  return params


def road(i):
  sm, now = frame(i)
  sm['carState'].vEgo = 20.
  sm['carState'].aEgo = .10
  model = sm['modelV2']
  model.velocity.x = [20.] * 33
  model.orientationRate.z = [0.] * 33
  model.position.x, model.position.y = [i * 4. for i in range(33)], [0.] * 33
  sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
  return sm, now


def cut_in(sm, distance, closing, track_id):
  lead = sm['radarState'].leadOne
  lead.present = lead.radar = True
  lead.radarTrackId, lead.dRel, lead.vRel, lead.modelProb = track_id, distance, closing, .99
  lead.vLead = lead.vLeadK = 20. + closing
  lead.aLeadK, lead.aLeadTau = 0., 1.5


@pytest.mark.parametrize(('personality', 'demand'), [('relaxed', .10), ('standard', .149), ('standard', .24)])
def test_planner_help_then_cut_in(monkeypatch, personality, demand):
  """Help on a clear road, then a car cuts in 30 m ahead closing at 4 m/s while the model brakes. Letting help go
  gradually (encouragement.HELP_RELEASE_RATE) must not change the answer to the cut-in in any frame, and the plan
  brakes at least as hard as the model asks."""
  import openpilot.starpilot.longitudinal.encouragement as E
  rate = E.HELP_RELEASE_RATE
  assert rate > 0.
  candidate, reference = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2)]
  for i in range(80):
    sm, now = road(i)
    sm['selfdriveState'].personality = personality
    sm['carState'].vCruise = 25. * 3.6
    sm['modelV2'].action.desiredAcceleration = demand if i < 69 else -.8
    if i >= 69:
      cut_in(sm, 30. - .2 * (i - 69), -4., 8)
    for planner, release in ((candidate, rate), (reference, 0.)):
      monkeypatch.setattr(E, 'HELP_RELEASE_RATE', release)
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
      assert planner.output_a_target <= planner.a_cruise + 1e-6
    if i >= 69:
      assert candidate.output_a_target <= -.8 + 1.e-6
      assert candidate.output_a_target == reference.output_a_target
      assert candidate.encouragement.boost == 0.


@pytest.mark.parametrize(('start', 'closing'), [(26., -2.), (12., -2.)])
def test_planner_cut_in_with_help_at_its_ceiling(monkeypatch, start, closing):
  """Help is at its ceiling on a clear road (9 mph under) when a car in the next lane moves over 26 m ahead, 2 m/s
  slower (route 38 58:03), or 12 m ahead. Since Dec 20 nothing holds the help while that car is still in the next lane
  (owner: "ignore the cars in the next lane"), so the cut-in itself must end it: the help is gone in its first frame,
  from then on the plan never asks for more than when help drops at once, and it brakes within half a second (vEgo is
  held here, so the speed carried in is only in the planner's state)."""
  import openpilot.starpilot.longitudinal.encouragement as E
  rate = E.HELP_RELEASE_RATE
  candidate, reference = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2)]
  outputs = []
  first = 126
  for i in range(first + 34):
    sm, now = road(i)
    sm['carState'].vCruise = 24. * 3.6  # 9 mph under: help builds to its ceiling
    sm['modelV2'].action.desiredAcceleration = .05
    if i >= first:
      cut_in(sm, start + .1 * closing * (i - first), closing, 9)
    for planner, release in ((candidate, rate), (reference, 0.)):
      monkeypatch.setattr(E, 'HELP_RELEASE_RATE', release)
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
    outputs.append((candidate.output_a_target, reference.output_a_target))
  assert outputs[first - 1][0] > .6  # help had built
  assert outputs[first][0] == pytest.approx(.05) == outputs[first][1]  # the model's own request, in the first frame
  assert candidate.encouragement.boost == 0.
  assert all(c <= r + 1e-6 for c, r in outputs[first:])
  assert min(c for c, _ in outputs[first:first + 10]) < -.5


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


@pytest.mark.parametrize("lead", [False, True])
def test_sonata_pedal_release_rechecks_limits_and_restarts_timing(monkeypatch, lead):
  from openpilot.selfdrive.controls.lib import longitudinal_planner

  reports = []
  monkeypatch.setattr(longitudinal_planner.cloudlog, 'info', lambda row: reports.append(row))
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  for i in range(55):
    sm, now = road(i)
    car = sm['carState']
    car.vCruise = 25. * 3.6
    car.gasPressed = 22 <= i < 45
    if i >= 45 and lead:
      cut_in(sm, 26. - (i - 45) * .2, -4., 8)
      sm['modelV2'].action.desiredAcceleration = -.8
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    if car.gasPressed:
      assert planner.sonata_limiter is None
    if i >= 45:
      assert planner.far_lead_approach.easing == 0.
      assert planner.output_a_target <= planner.a_cruise + 1e-6
      if lead:
        assert planner.output_a_target <= -.8 + 1e-6
      else:
        assert planner.output_a_target >= -.01
  records = [r for r in reports if isinstance(r, dict) and r.get('event') == 'sonataSpeedLimitSource']
  assert len(records) == 3
  assert records[-1]['source_s'] == 0.
  assert records[-1]['ease'] == 0.


def override_frame(i, *, gas, speed=20., target=20.25):
  sm, now = road(i)
  cs = sm['carState']
  cs.vEgo, cs.aEgo, cs.gasPressed, cs.vCruise = speed, -.48, gas, target * 3.6
  sm['controlsState'].longControlState = 'off' if gas else 'pid'
  sm['carControl'].longActive = not gas
  sm['carControl'].orientationNED = [0., -.02, 0.]
  sm['modelV2'].action.desiredAcceleration = .03
  sm['modelV2'].init('leadsV3', 3)
  return sm, now


def test_sonata_clear_handoff_keeps_cruise_state_and_leaves_positive_requests_alone():
  from openpilot.selfdrive.controls.lib.longitudinal_planner import get_coast_accel

  planner = LongitudinalPlanner(sonata(), init_v=20.)
  for i in range(24):
    sm, now = override_frame(i, gas=i == 0)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    if i < 3:
      assert planner.a_cruise < -.35
      assert planner.output_a_target == pytest.approx(get_coast_accel(-.02))
    if i >= 11:
      assert planner.sonata_override_ns is None
      assert planner.output_a_target <= planner.a_cruise + 1e-6


@pytest.mark.parametrize('case', ['over', 'signal', 'lane_change', 'brake', 'model', 'stop', 'radar', 'uncertain', 'stale',
                                  'gap', 'missed_frames', 'drive', 'fault', 'decel', 'road_grade', 'invalid', 'low_speed'])
def test_handoff_cancels_on_first_constrained_tick(case):
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  sm, now = override_frame(0, gas=True)
  planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
  assert planner.sonata_override_ns == now
  sm, now = override_frame({'gap': 12, 'missed_frames': 4}.get(case, 1), gas=False,
                           target=19. if case == 'over' else 20.25, speed=13. if case == 'low_speed' else 20.)
  if case == 'signal':
    sm['carState'].rightBlinker = True
  if case == 'lane_change':
    sm['modelV2'].meta.laneChangeState = 'laneChangeStarting'
  if case == 'brake':
    sm['carState'].brakePressed = True
  if case == 'model':
    sm['modelV2'].action.desiredAcceleration = -.9
  if case == 'stop':
    sm['modelV2'].action.shouldStop = True
  if case == 'radar':
    cut_in(sm, 22., -4., 5)
  if case == 'uncertain':
    sm['modelV2'].leadsV3[0].prob = .5
  if case == 'stale':
    sm.logMonoTime['radarState'] -= 350_000_000
  if case == 'fault':
    sm['carState'].canTimeout = True
  if case == 'decel':
    sm['controlsState'].forceDecel = True
  if case == 'road_grade':
    sm['carControl'].orientationNED = []
  if case == 'invalid':
    sm.valid['modelV2'] = False
  planner.update(sm, now_ns=now, drive_id=2 if case == 'drive' else 1, experimental_speed_nudge=True)
  assert planner.sonata_override_ns is None
  assert planner.output_a_target <= planner.a_cruise + 1e-6
  if case == 'model':
    assert planner.output_a_target <= -.9 + 1e-6
