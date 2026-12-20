"""Sonata Hybrid Converge. Only a next-lane car moving into our lane eases extra boost; a car that stays in its lane,
however much slower, and every car while we signal or change lanes ourselves, are ignored (the owner's instruction)."""
from collections import deque
import math
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.merge_risk import LaneChangeState, LeadTransition, MergeRisk, OWN_CHANGE_HOLD_NS, SERVICE, eligible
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
    observe(sm, now, 27. - .25 * i, -(3.6 - .1 * i), 5.)
    low = limit(gate, sm, now)
  assert low == pytest.approx(.1)
  sm, now = road(24)
  assert low < limit(gate, sm, now) < low + .05
  assert limit(gate, sm, now, drive_id=2) == 1.
  assert not gate.tracks


@pytest.mark.parametrize('signal', ['left', 'right', 'lane_change'])
def test_own_lane_change_ignores_next_lane_cars(signal):
  """A car moving over is ignored while we signal or change lanes and for OWN_CHANGE_HOLD_NS after; then the same
  motion counts again exactly as on a road where we never signaled."""
  own, hold = 40, round(OWN_CHANGE_HOLD_NS * 1.e-9 / DT)
  resume = own - 1 + hold
  gate, reference = MergeRisk(), MergeRisk()
  for i in range(resume + 40):
    sm, now = road(i)
    if i < own and signal == 'lane_change':
      sm['modelV2'].meta.laneChangeState = LaneChangeState.laneChangeStarting
    elif i < own:
      setattr(sm['carState'], f'{signal}Blinker', True)
    # a fresh car moving over in each window
    start = 0 if i < own else own if i < resume else resume
    observe(sm, now, 27. - .25 * (i - start), 3.6 - .1 * (i - start), 5.)
    command = limit(gate, sm, now)
    if i < resume:
      assert command == 1.
    else:
      assert command == limit(reference, sm, now)
  assert command < .5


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
    if change != 'inward':
      assert command == 1.
  if change == 'inward':
    assert command < .5


DRIFT_SECONDS = 1.5


def simulate(seconds, target, tracks, *, delay=.1, lag=.3, enabled=True, gap=32., lead_speed=18.5, warnings=None, drift=0.,
             lead_transition=True):
  # Fixed-speed tests miss the extra closing speed already built before lead recognition.
  # drift: m/s the next-lane car moves toward our lane over the DRIFT_SECONDS before it becomes the lead.
  speed, acceleration = 20., 0.
  planner = LongitudinalPlanner(sonata(), init_v=speed)
  if not lead_transition:
    planner.lead_transition = None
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
      observe(sm, now, gap, 3.4 - drift * max(0., (i - merge) * DT + DRIFT_SECONDS), speed - lead_speed)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=enabled)
    assert planner.mpc.solution_status == 0
    commands.append(float(planner.output_a_target))
    if warnings is not None and planner.fcw:
      warnings.append(i)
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


@pytest.mark.parametrize('seconds,target,gap,lead_speed', [(5., 31., 32., 18.5), (6., 31., 32., 18.5), (7., 31., 32., 18.5),
                                                          (7., 26., 32., 18.5), (6., 31., 24., 19.), (6., 31., 28., 17.5)])
def test_slower_car_staying_in_its_lane_is_ignored(seconds, target, gap, lead_speed):
  # The owner asked for no rule that applies to every slower car in the next lane: same commands as an empty lane.
  steady = simulate(seconds, target, True, gap=gap, lead_speed=lead_speed)
  assert steady == simulate(seconds, target, False, gap=gap, lead_speed=lead_speed)


@pytest.mark.parametrize('seconds', [5., 6.])
def test_car_moving_over_before_cut_in(seconds):
  merge = round(seconds / DT)
  baseline, initial = simulate(seconds, 31., False)
  clearance, limited = simulate(seconds, 31., True, drift=1.)
  assert clearance > baseline + .5
  assert limited[merge - 1] < .6 < initial[merge - 1]
  assert max(initial) == pytest.approx(1.)


def test_disabled_extra_boost_is_identical():
  assert simulate(6., 31., False, enabled=False) == simulate(6., 31., True, enabled=False, drift=1.)


def test_close_lead_responds_only_after_native_warning():
  # At set speed (no extra boost) a car cuts in 28 m ahead, 7 m/s slower.
  warnings = []
  clearance, commands = simulate(2., 20., False, gap=28., lead_speed=13., warnings=warnings)
  plain, reference = simulate(2., 20., False, gap=28., lead_speed=13., lead_transition=False)
  # The ordinary planner owns the warning and every command up to it.
  assert warnings and warnings[0] == 42
  assert commands[:43] == reference[:43]
  assert -3.5 <= min(commands) < min(reference)
  assert clearance > plain > 0.


@pytest.mark.parametrize('case', ['confirmed', 'unfused', 'unmatched', 'parallel', 'single', 'switched', 'old_radar', 'old_model',
                                  'new_drive', 'disabled', 'brake', 'gas', 'turn', 'error', 'receding', 'jump', 'far', 'nan',
                                  'existing', 'interrupted', 'no_lead', 'no_path', 'off_path', 'duplicate_fusion',
                                  'no_warning', 'earlier_warning', 'track_loss', 'pedal_after_warning'])
def test_only_fresh_confirmed_new_lead_can_drop_forecast(case):
  gate = LeadTransition()
  fired = []
  for i in range(24):
    sm, now = road(i)
    car, radar = sm['carState'], sm['radarState']
    radar.mdMonoTime = sm.logMonoTime['modelV2']
    observe(sm, now, 10. - .2 * i, 3.4, 4.)
    if case == 'existing' or (case != 'no_lead' and i >= 10):
      cut_in(sm, 10. - .2 * i, -4., 9)
    if i == 11:
      lead = radar.leadOne
      if case == 'unfused':
        lead.radar = False
      elif case == 'unmatched':
        lead.modelProb = .7
      elif case == 'parallel':
        lead.yRel = 3.5
      elif case == 'single':
        lead.present = False
      elif case == 'switched':
        lead.radarTrackId = 10
      elif case == 'old_radar':
        sm.logMonoTime['radarState'] -= 300_000_000
      elif case == 'old_model':
        sm.valid['modelV2'] = False
      elif case == 'brake':
        car.brakePressed = True
      elif case == 'gas':
        car.gasPressed = True
      elif case == 'turn':
        car.leftBlinker = True
      elif case == 'error':
        sm.freq_ok['radarState'] = False
      elif case == 'receding':
        lead.vRel = 1.
      elif case == 'jump':
        lead.dRel = 3.
      elif case == 'far':
        lead.dRel = 45.
      elif case == 'nan':
        lead.vLead = math.nan
      elif case == 'no_path':
        sm['modelV2'].position.x = []
      elif case == 'off_path':
        sm['modelV2'].position.y = [3.] * 33
      elif case == 'duplicate_fusion':
        radar.mdMonoTime -= 50_000_000
    if case == 'interrupted' and i == 10:
      sm.valid['carState'] = False
    if i == 16:
      if case == 'track_loss':
        radar.leadOne.present = False
      elif case == 'pedal_after_warning':
        car.brakePressed = True
    drive = 2 if case == 'new_drive' and i >= 11 else 1
    warning = {'earlier_warning': 9, 'no_warning': -1}.get(case, 13)
    weight = gate.change_weight(sm, enabled=case != 'disabled', now_ns=now, drive_id=drive, previous_fcw=i == warning)
    assert .6 <= weight <= 1.
    if weight < 1.:
      fired.append(i)
  if case in ('track_loss', 'pedal_after_warning'):
    assert fired == [13, 14, 15]
  else:
    assert fired == (list(range(13, 23)) if case == 'confirmed' else [])


@pytest.mark.parametrize('gap,lead_speed', [(24., 12.), (28., 13.), (30., 12.)])
@pytest.mark.parametrize('delay,lag', [(.1, .2), (.1, .3), (.2, .45), (.5, .3)])
def test_preserve_warning_on_rapid_closure(gap, lead_speed, delay, lag):
  warnings = []
  simulate(2., 20., False, gap=gap, lead_speed=lead_speed, delay=delay, lag=lag, warnings=warnings)
  assert warnings and warnings[0] == round(2. / DT) + 2
