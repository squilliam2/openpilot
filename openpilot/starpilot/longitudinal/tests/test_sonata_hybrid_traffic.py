import math
from collections import deque

import pytest

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.starpilot.longitudinal.lead_approach import LeadApproach, project
from openpilot.starpilot.longitudinal.tests.test_encouragement import configure_sonata_dash, frame, sonata_selection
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


def drive_up_to(lead_speed, distance, *, speed, personality, seconds, dead_time=.1, lag=.3):
  """Closed loop with radard's own lead filter: drive up to a car of lead_speed(t) and return the smallest gap."""
  planner, track = LongitudinalPlanner(sonata(), init_v=speed), Track(7, lead_speed(0.), KalmanParams(.05))
  v, a, gap, smallest, pending = speed, 0., distance, distance, deque([0.] * round(dead_time / .05))
  for i in range(round(seconds / .05)):
    sm, now = road(i)
    CS, model, ahead = sm['carState'], sm['modelV2'], lead_speed(i * .05)
    CS.vCruise, CS.vEgo, CS.aEgo, CS.standstill = speed * 3.6, v, a, v < .01
    model.velocity.x, model.action.desiredAcceleration = [v] * 33, .05
    sm['selfdriveState'].personality = personality
    sm['carControl'].orientationNED = [0., 0., 0.]
    track.update(gap, 0., ahead - v, ahead)
    for name, value in track.get_RadarState(.99).items():
      setattr(sm['radarState'].leadOne, name, value)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=False)
    pending.append(float(planner.output_a_target))
    a += (pending.popleft() - a) * (1. - math.exp(-.05 / lag))
    after = max(0., v + a * .05)
    gap += (ahead - (v + after) / 2.) * .05
    v, smallest = after, min(smallest, gap)
    if gap <= 0. or v < .05 and ahead < .05:
      break
  return smallest


@pytest.mark.parametrize('personality', ['relaxed', 'standard', 'aggressive'])
@pytest.mark.parametrize(('speed', 'slower', 'distance'), [(25., 9., 70.), (30., 6., 70.), (33.5, 9., 110.)])
def test_stops_for_a_steady_car_that_then_brakes_hard(speed, slower, distance, personality):
  """A slower car that holds its speed gives no warning. After 6 s it brakes at 3.5 m/s^2, the hardest openpilot may."""
  def lead_speed(t):
    since = max(t - 6., 0.)
    return max(speed - slower - (2.5 * min(since, .7) ** 2 + 3.5 * max(since - .7, 0.)), 0.)
  assert drive_up_to(lead_speed, distance, speed=speed, personality=personality, seconds=22.) > 1.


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
@pytest.mark.parametrize('seeded, same_target', [(False, True), (True, True), (True, False)])
@pytest.mark.parametrize('range_dt', [.1, .05])
def test_planner_cut_in_with_help_at_its_ceiling(monkeypatch, tmp_path, start, closing, seeded, same_target, range_dt):
  """Synthetic Relaxed cut-in at fixed ego speed, with assistance at its ceiling.

  The lead appears either 26 m or 12 m ahead. Acceleration help must clear
  immediately and stay off. The braking times here are planner targets for
  this fixture, not measurements of a recorded event or the car's response.
  """
  import openpilot.starpilot.longitudinal.encouragement as E
  configure_sonata_dash(monkeypatch, tmp_path, seeded)
  rate = E.HELP_RELEASE_RATE
  candidate, reference = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2)]
  selected = sonata_selection(24.) if seeded and same_target else 24.
  effective = candidate.dash_speed.planner_target(selected)
  assert effective == pytest.approx(24. if same_target else (24. + .407 * .44704) / 1.0263, abs=1e-5)
  outputs = []
  first = 126
  for i in range(first + 34):
    sm, now = road(i)
    sm['carState'].vCruise = selected * 3.6
    sm['modelV2'].action.desiredAcceleration = .05
    if i >= first:
      # The original stress test closes twice as fast as reported. Also run at the actual 50 ms frame spacing.
      cut_in(sm, start + range_dt * closing * (i - first), closing, 9)
    for planner, release in ((candidate, rate), (reference, 0.)):
      monkeypatch.setattr(E, 'HELP_RELEASE_RATE', release)
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
    if i >= first:
      assert candidate.encouragement.boost == 0.
    outputs.append((candidate.output_a_target, reference.output_a_target))
  assert outputs[first - 1][0] > .6  # help had built
  assert outputs[first][0] == pytest.approx(.05) == outputs[first][1]  # the model's own request, in the first frame
  assert all(c <= r + 1e-6 for c, r in outputs[first:])
  # Keep the original 450 ms bound at the same 4 m/s effective deficit and original lead trajectory.
  if same_target and range_dt == .1:
    assert min(c for c, _ in outputs[first:first + 10]) < -.5
  # A 24 m/s dash selection has a smaller gap. Test both lead trajectories through 500 ms, including the endpoint.
  assert min(c for c, _ in outputs[first:first + 7]) < 0.
  assert min(c for c, _ in outputs[first:first + 11]) < -.5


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


def test_buffer_behind_a_rolling_lead_is_the_same_on_every_car():
  sm, cp, raw = approach()
  policy, standard = LeadApproach(), LeadApproach()
  other = type(cp)()
  other.__dict__.update(cp.__dict__)
  other.carFingerprint = CAR.HYUNDAI_SONATA
  for i in range(23):
    now = NOW + i * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm.logMonoTime, now - 2_000_000)
    follow = policy.step(KEY, project(sm, cp, now, KEY), 1.45)
    assert follow == standard.step(KEY, project(sm, other, now, KEY), 1.45)
    assert follow is not None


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
      assert planner.early_lead_braking.ceiling == math.inf
    if i >= 45:
      assert planner.output_a_target <= planner.a_cruise + 1e-6
      if lead:
        assert planner.output_a_target <= -.8 + 1e-6
      else:
        assert planner.output_a_target >= -.01
  records = [r for r in reports if isinstance(r, dict) and r.get('event') == 'sonataSpeedLimitSource']
  assert len(records) == 3
  assert records[-1]['source_s'] == 0.
  assert records[-1]['early'] == 9.  # no part in it yet


def override_frame(i, *, gas, speed=20., target=20.25, seeded=False):
  sm, now = road(i)
  cs = sm['carState']
  # Handoff eligibility compares against the calibrated planner target. Preserve a raw cluster case as well.
  selection = sonata_selection(target) if seeded else target
  cs.vEgo, cs.aEgo, cs.gasPressed, cs.vCruise = speed, -.48, gas, selection * 3.6
  sm['controlsState'].longControlState = 'off' if gas else 'pid'
  sm['carControl'].longActive = not gas
  sm['carControl'].orientationNED = [0., -.02, 0.]
  sm['modelV2'].action.desiredAcceleration = .03
  sm['modelV2'].init('leadsV3', 3)
  return sm, now


def test_sonata_cluster_correction_cancels_handoff_above_planner_target(monkeypatch, tmp_path):
  configure_sonata_dash(monkeypatch, tmp_path, True)
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  for i in range(14):
    sm, now = override_frame(i, gas=i == 0, target=20.25)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    assert planner.dash_speed.planner_target(sm['carState'].vCruise / 3.6) < sm['carState'].vEgo
    assert planner.sonata_override_ns is None
    assert planner.output_a_target <= planner.a_cruise + 1e-6


@pytest.mark.parametrize('seeded', [False, True])
def test_sonata_clear_handoff_keeps_cruise_state_and_leaves_positive_requests_alone(monkeypatch, tmp_path, seeded):
  from openpilot.selfdrive.controls.lib.longitudinal_planner import get_coast_accel

  configure_sonata_dash(monkeypatch, tmp_path, seeded)
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  for i in range(24):
    sm, now = override_frame(i, gas=i == 0, seeded=seeded)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    if i < 3:
      assert planner.a_cruise < -.35
      assert planner.output_a_target == pytest.approx(get_coast_accel(-.02))
    if i >= 11:
      assert planner.sonata_override_ns is None
      assert planner.output_a_target <= planner.a_cruise + 1e-6


@pytest.mark.parametrize('case', ['over', 'signal', 'lane_change', 'brake', 'model', 'stop', 'radar', 'uncertain', 'stale',
                                  'gap', 'missed_frames', 'drive', 'fault', 'decel', 'road_grade', 'invalid', 'low_speed'])
@pytest.mark.parametrize('seeded', [False, True])
def test_handoff_cancels_on_first_constrained_tick(case, monkeypatch, tmp_path, seeded):
  configure_sonata_dash(monkeypatch, tmp_path, seeded)
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  sm, now = override_frame(0, gas=True, seeded=seeded)
  planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
  assert planner.sonata_override_ns == now
  sm, now = override_frame({'gap': 12, 'missed_frames': 4}.get(case, 1), gas=False,
                           target=19. if case == 'over' else 20.25, speed=13. if case == 'low_speed' else 20., seeded=seeded)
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


@pytest.mark.parametrize('demand', [0., .15, .3, .8])
def test_traffic_coming_on_in_a_climb_adds_no_push(demand):
  """Traffic ships with the help at 200 %. Turning it on during a climb doubled the help in one frame (1.0 to 1.9 m/s^2)."""
  from openpilot.selfdrive.controls.plannerd import personality_boost_scale

  shipped = {'relaxed': 1., 'standard': 1., 'aggressive': 1., 'traffic': 2.}
  requests: dict[bool, list[float]] = {}
  for limited in (True, False):
    planner = LongitudinalPlanner(sonata(), init_v=24.)
    requests[limited] = []
    for i in range(120):
      sm, now = road(i)
      sm['selfdriveState'].personality = 'standard'
      sm['carState'].vEgo, sm['carState'].vCruise = 24., 31. * 3.6
      sm['modelV2'].velocity.x = [24.] * 33
      sm['modelV2'].action.desiredAcceleration = demand
      traffic = i >= 100
      scale = personality_boost_scale(planner.CP, shipped, 'standard', traffic)
      planner.personality_boost_scale = scale if limited else shipped['traffic' if traffic else 'standard']
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True, traffic_mode=traffic)
      requests[limited].append(planner.output_a_target)
  assert max(abs(b - a) for a, b in zip(requests[True][95:], requests[True][96:], strict=False)) < .05
  assert requests[False][100] - requests[False][99] > .15
  assert requests[True][:100] == requests[False][:100]


def test_only_the_sonatas_traffic_help_is_limited():
  from openpilot.selfdrive.controls.plannerd import personality_boost_scale

  scales = {'relaxed': 2., 'standard': 1.5, 'aggressive': 0., 'traffic': 2.}
  other = HyundaiInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)
  for cp in (sonata(), other):
    for name in ('relaxed', 'standard', 'aggressive'):
      for traffic in (False, None):
        assert personality_boost_scale(cp, scales, name, traffic) == scales[name]
  assert personality_boost_scale(other, scales, 'standard', True) == 2.
  assert personality_boost_scale(sonata(), scales, 'standard', True) == 1.
  for saved in (0., .5, 1.):  # a lower choice stays
    assert personality_boost_scale(sonata(), {**scales, 'traffic': saved}, 'standard', True) == saved
  assert personality_boost_scale(sonata(), {}, 'standard', True) == 1.


def test_standard_extra_boost_preserves_sonata_clear_road_ramp():
  # At Standard 50%, the normal acceleration bias is half of Aggressive.
  # Add Extra Boost has its own ramp. Keep it at the previous Sonata rate.
  active, reference, off, zero = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(4)]
  active.personality_boost_scale = off.personality_boost_scale = 1.
  zero.personality_boost_scale = 0.
  largest = 0.
  for i in range(80):
    sm, now = road(i)
    sm['selfdriveState'].personality = 'standard'
    sm['carState'].vCruise = 25. * 3.6
    sm['modelV2'].action.desiredAcceleration = .10 if i < 69 else -.8
    if i >= 69:
      cut_in(sm, 30. - .2 * (i - 69), -4., 8)
    for p in (active, reference, off, zero):
      p.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=p is not off)
      assert p.mpc.solution_status == 0
      assert p.output_a_target <= p.a_cruise + 1e-6
      if i >= 69:
        assert p.output_a_target <= -.8 + 1.e-6
        assert p.extra_boost_mps2 == 0.
    assert active.output_a_target == pytest.approx(reference.output_a_target, abs=1e-6)
    assert off.extra_boost_mps2 == zero.extra_boost_mps2 == 0.
    largest = max(largest, active.output_a_target - off.output_a_target)
  assert largest > .05


def test_sonata_standard_matches_saved_strength_and_honors_off(tmp_path):
  from openpilot.common.params import Params
  from openpilot.starpilot.longitudinal.encouragement import BOOST_KEYS, BOOST_STRENGTH_KEYS, KEY as EXTRA, NudgePreferences

  params = Params(str(tmp_path))
  params.put_bool(EXTRA, True, block=True)
  params.put(BOOST_KEYS['standard'], 80., block=True)
  sonata_reader = NudgePreferences(params, sonata_standard=True)
  other_reader = NudgePreferences(params)
  settings = ((None, .8, .4), (25., .75, .25), (50., 1., .5), (100., 1.5, 1.), (200., 2., 2.),
              (0., 0., 0.), (-1., 0., 0.), (float('nan'), 0., 0.), (201., 0., 0.), (50., 1., .5))
  for tick, (raw, expected, other) in enumerate(settings, 1):
    if raw is not None:
      params.put(BOOST_STRENGTH_KEYS['standard'], raw, block=True)
    for reader, value in ((sonata_reader, expected), (other_reader, other)):
      assert reader.sample(tick * 1_000_000_000)
      assert reader.boost_scales['standard'] == pytest.approx(value)
    for name in ('aggressive', 'traffic', 'relaxed'):
      assert sonata_reader.boost_scales[name] == other_reader.boost_scales[name]
