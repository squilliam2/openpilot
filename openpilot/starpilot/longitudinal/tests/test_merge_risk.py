"""Sonata Hybrid Converge. Exercise both lane evidence and speed feedback before a late merge."""
from collections import deque
import math
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.merge_risk import MergeRisk, SERVICE, eligible
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import road, sonata, cut_in

DT = .05


def observe(sm, now, distance, lateral, closing, track=9):
  point = SimpleNamespace(trackId=track, dRel=distance, yRel=lateral, vRel=-closing)
  sm[SERVICE] = SimpleNamespace(points=[point], errors=SimpleNamespace(to_dict=dict))
  sm.seen[SERVICE] = sm.valid[SERVICE] = sm.alive[SERVICE] = sm.freq_ok[SERVICE] = True
  sm.logMonoTime[SERVICE] = now - 5_000_000
  sm.recv_time[SERVICE] = sm.logMonoTime[SERVICE] / 1.e9


def limit(gate, sm, now, request=1., model=.1, drive_id=1, enabled=True):
  return gate.limit(sm, request, model, now_ns=now, drive_id=drive_id, enabled=enabled)


def test_only_sonata_hybrid_with_radar_and_openpilot_long():
  cp = sonata()
  assert eligible(cp)
  cp.radarUnavailable = True
  assert not eligible(cp)
  cp.radarUnavailable = False
  cp.openpilotLongitudinalControl = False
  assert not eligible(cp)
  cp.openpilotLongitudinalControl = True
  cp.carFingerprint = CAR.HYUNDAI_SONATA
  assert not eligible(cp)


@pytest.mark.parametrize('side', [-1., 1.])
def test_parallel_pass_does_not_limit_but_sustained_motion_into_path_does(side):
  steady, merging, moving_path = MergeRisk(), MergeRisk(), MergeRisk()
  for i in range(24):
    sm, now = road(i)
    observe(sm, now, 24. - .1 * i, side * (3.5 + .12 * (-1)**i), 2.)
    assert limit(steady, sm, now) == 1.
    observe(sm, now, 24. - .1 * i, side * (3.6 - .075 * i), 2.)
    result = limit(merging, sm, now)
    observe(sm, now, 24. - .1 * i, side * 3.6, 2.)
    sm['modelV2'].position.y = [-side * .075 * i] * 33
    assert limit(moving_path, sm, now) == 1.
  assert .1 <= result < .5
  assert limit(merging, sm, now, request=-1., model=-.5) == -1.
  assert limit(merging, sm, now, request=.6, model=.6) == .6


@pytest.mark.parametrize('case', ['stale', 'invalid', 'fault', 'stopped', 'other_side', 'receding', 'far_lane',
                                  'changing_id', 'bad_path', 'lead', 'duplicate', 'not_finite', 'disabled'])
def test_no_risk_from_unusable_or_unrelated_points(case):
  gate = MergeRisk()
  for i in range(20):
    sm, now = road(i)
    observe(sm, now, 26. - .25 * i, 3.5, 5.)
    point = sm[SERVICE].points[0]
    if case == 'stale':
      sm.logMonoTime[SERVICE] -= 500_000_000
    elif case == 'invalid':
      sm.valid[SERVICE] = False
    elif case == 'fault':
      sm[SERVICE].errors = SimpleNamespace(to_dict=lambda: {'canError': True})
    elif case == 'stopped':
      point.vRel = -20.
    elif case == 'other_side':
      point.yRel *= (-1)**i
    elif case == 'receding':
      point.vRel = 2.
    elif case == 'far_lane':
      point.yRel = 6.5
    elif case == 'changing_id':
      point.trackId = i
    elif case == 'bad_path':
      sm['modelV2'].position.x = [0.] * 33
    elif case == 'lead':
      cut_in(sm, point.dRel, -5., 9)
    elif case == 'duplicate':
      sm.logMonoTime[SERVICE] -= (i % 4) * 50_000_000
      point.trackId = i // 4
    elif case == 'not_finite':
      point.yRel = math.nan
    assert limit(gate, sm, now, enabled=case != 'disabled') == 1.


def test_recovery_slews_on_loss_and_clears_across_drives():
  gate = MergeRisk()
  for i in range(24):
    sm, now = road(i)
    observe(sm, now, 27. - .25 * i, -3.5, 5.)
    low = limit(gate, sm, now)
  assert low == pytest.approx(.1)
  sm, now = road(24)
  assert low < limit(gate, sm, now) < low + .05
  assert limit(gate, sm, now, drive_id=2) == 1.
  assert not gate.tracks and not gate.approaching and not gate.paced


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('closing,initial', [(2., 28.), (2.5, 31.), (5., 11.)])
def test_ordinary_pass_and_drawing_level_match_empty_lane(side, closing, initial):
  empty, passing = [LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2)]
  peak = 0.
  for i in range(120):
    sm, now = road(i)
    sm['carState'].vCruise = 26. * 3.6
    sm['selfdriveState'].personality = 'standard'
    sm['modelV2'].action.desiredAcceleration = .05
    empty.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    observe(sm, now, initial - i * DT * closing, side * (3.5 + .08 * (-1)**i), closing)
    passing.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    assert passing.output_a_target == empty.output_a_target
    peak = max(peak, passing.output_a_target)
  assert peak == pytest.approx(1.)


@pytest.mark.parametrize('change', ['none', 'inward', 'slowdown'])
def test_matching_pace_before_our_acceleration(change):
  gate = MergeRisk()
  gap = 31.
  for i in range(108):
    sm, now = road(i)
    speed_gain = max(0., (i - 20) * DT)
    sm['carState'].vEgo = 20. + speed_gain
    closing = speed_gain + (min(1.5, speed_gain) if change == 'slowdown' else 0.)
    inward = max(0., i - 85) * .07 if change == 'inward' else 0.
    observe(sm, now, gap, 3.5 - inward, closing)
    command = limit(gate, sm, now)
    gap -= closing * DT
    if change == 'none':
      assert command == 1.
  if change != 'none':
    assert command < .5


def simulate(seconds, target, tracks, *, delay=.1, lag=.3, enabled=True, gap=32., lead_speed=18.5):
  # Fixed-speed tests miss the extra closing speed already built before lead recognition.
  speed, acceleration = 20., 0.
  planner = LongitudinalPlanner(sonata(), init_v=speed)
  queue = deque([0.] * round(delay / DT))
  merge = round(seconds / DT)
  commands = []
  minimum = gap
  for i in range(merge + 160):
    sm, now = road(i)
    car, model = sm['carState'], sm['modelV2']
    car.vCruise, car.vEgo, car.aEgo = target * 3.6, speed, acceleration
    sm['selfdriveState'].personality = 'standard'
    model.action.desiredAcceleration = .05
    model.velocity.x = [speed] * 33
    if i >= merge:
      cut_in(sm, gap, lead_speed - speed, 9)
      lead = sm['radarState'].leadOne
      lead.vLead = lead.vLeadK = lead_speed
    elif tracks:
      observe(sm, now, gap, 3.4, speed - lead_speed)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=enabled)
    assert planner.mpc.solution_status == 0
    commands.append(float(planner.output_a_target))
    if i == merge:
      assert planner.encouragement.boost == 0.
      assert commands[-1] <= .05001
    queue.append(commands[-1])
    acceleration += (queue.popleft() - acceleration) * (1. - math.exp(-DT / lag))
    gap += (lead_speed - speed) * DT - acceleration * DT**2 / 2.
    minimum = min(minimum, gap)
    speed += acceleration * DT
    if gap <= 0.:
      break
  return minimum, commands


@pytest.mark.parametrize('seconds,target', [(5., 31.), (6., 31.), (7., 31.), (7., 26.)])
def test_late_cut_in_reserve(seconds, target):
  baseline, initial = simulate(seconds, target, False)
  clearance, limited = simulate(seconds, target, True)
  assert clearance > max(1., baseline + 1.)
  assert min(limited) > min(initial)
  assert max(initial) == pytest.approx(1.)


def test_disabled_extra_boost_is_identical():
  assert simulate(6., 31., False, enabled=False) == simulate(6., 31., True, enabled=False)


@pytest.mark.parametrize('gap,lead_speed', [(24., 19.), (28., 17.5)])
def test_increasing_closure_in_shorter_gap(gap, lead_speed):
  baseline, _ = simulate(6., 31., False, gap=gap, lead_speed=lead_speed)
  clearance, _ = simulate(6., 31., True, gap=gap, lead_speed=lead_speed)
  assert clearance > max(1., baseline + 1.)
