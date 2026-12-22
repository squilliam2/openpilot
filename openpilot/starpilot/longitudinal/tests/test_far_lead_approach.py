"""Sonata Hybrid: let off for a slower car ahead first, brake only for what letting off leaves (route 0000003d, Dec 21)."""
import math
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.far_lead_approach import (APPLY_RATE, FLICKER_NS, GAP_SHARE, HARD_BRAKING_NS, MARGIN, MAX_BRAKING, MAX_COAST,
                                                                MIN_COAST, MIN_EASE, MIN_FOLLOW_SECONDS, MIN_GAP_OFFSET,
                                                                MIN_SPEED, NEW_TRACK_NS, REACTION_SECONDS, RELEASE_RATE, SPARE_BLEND, STOP_DISTANCE,
                                                                FarLeadApproach, coast_decel, eligible, lead_easing)
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import sonata

DT_NS = 50_000_000
FOLLOW = 1.45
SPEED = 33.5  # 75 mph
COAST = coast_decel(SPEED, 0.)


def car_ahead(distance=104., speed=26.8, accel=0., *, radar=True, prob=.9, present=True, track=7):
  return SimpleNamespace(radarTrackId=track, present=present, dRel=distance, vLead=speed, vLeadK=speed, aLeadK=accel, modelProb=prob, radar=radar)


class Samples(dict):
  pass


def radar(*leads, now=1_000_000_000, pitch=0.):
  leads = list(leads) + [car_ahead(present=False)] * (2 - len(leads))
  errors = SimpleNamespace(to_dict=dict)
  sm = Samples(radarState=SimpleNamespace(leadOne=leads[0], leadTwo=leads[1], radarErrors=errors))
  sm['carState'] = SimpleNamespace(leftBlinker=False, rightBlinker=False)
  sm['carControl'] = SimpleNamespace(orientationNED=[0., pitch, 0.])
  sm['modelV2'] = SimpleNamespace(meta=SimpleNamespace(laneChangeState='off'), action=SimpleNamespace(shouldStop=False))
  sm.valid = sm.alive = sm.seen = dict.fromkeys(sm, True)
  sm.logMonoTime = dict.fromkeys(sm.valid, now)
  sm.recv_time = dict.fromkeys(sm.valid, now / 1e9)
  return sm


def run(gate, request, leads, ticks=1, *, start=0, speed=SPEED, blocked=False, drive_id=1):
  out = None
  for tick in range(start, start + ticks):
    out = gate.limit(radar(*leads, now=1_000_000_000 + tick * DT_NS), request, v_ego=speed, follow_seconds=FOLLOW, now_ns=1_000_000_000 + tick * DT_NS,
                     drive_id=drive_id, blocked=blocked)
  return out


def steady(distance=104., lead_speed=26.8, speed=SPEED):
  room = distance - (FOLLOW * lead_speed + STOP_DISTANCE)
  return -MARGIN * (speed - lead_speed) ** 2 / (2. * room)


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
  assert not eligible(object())


def test_planner_owns_one_only_for_the_sonata_hybrid():
  assert LongitudinalPlanner(sonata(), init_v=20.).far_lead_approach is not None
  cp = sonata()
  cp.carFingerprint = CAR.HYUNDAI_SONATA
  assert LongitudinalPlanner(cp, init_v=20.).far_lead_approach is None


def test_route_3d_77_08_approach_brakes_at_the_steady_floor():
  # a car 104 m ahead and 15 mph slower at 75 mph: the plan asked for -1.15 m/s^2 where about -0.38 reaches the gap
  floor, weight, urgent = lead_easing(car_ahead(), SPEED, FOLLOW, COAST)
  assert floor == pytest.approx(steady()) and -.55 < floor < -.4
  assert weight == 1. and not urgent
  gate = FarLeadApproach()
  outputs = [run(gate, -1.15, [car_ahead()], start=tick) for tick in range(40)]
  # a car first seen: nothing for NEW_TRACK_NS, then comes in at APPLY_RATE and holds the floor
  settle = NEW_TRACK_NS // DT_NS
  assert outputs[:settle] == [-1.15] * settle
  assert all(b - a <= APPLY_RATE * DT_NS * 1e-9 + 1e-9 for a, b in zip(outputs, outputs[1:], strict=False))
  assert outputs[-1] == pytest.approx(steady())


@pytest.mark.parametrize('request_accel', [-.3, 0., .4])
def test_plan_that_already_brakes_less_passes_as_it_is(request_accel):
  gate = FarLeadApproach()
  assert run(gate, request_accel, [car_ahead()], 40) == request_accel


@pytest.mark.parametrize('case', ['vision_only', 'unsure', 'inside_gap', 'closing_fast', 'hard_braking', 'stopping',
                                  'slow', 'blocked', 'second_lead_close', 'not_finite', 'no_lead'])
def test_plan_answer_kept_when_there_is_no_time_to_let_off(case):
  leads = [car_ahead()]
  speed, blocked, request = SPEED, False, -1.15
  if case == 'vision_only':
    leads = [car_ahead(radar=False)]
  elif case == 'unsure':
    leads = [car_ahead(prob=.3)]
  elif case == 'inside_gap':
    leads = [car_ahead(distance=33.)]
  elif case == 'closing_fast':
    leads, request = [car_ahead(distance=60., speed=20.)], -4.   # 4.4 s away
  elif case == 'hard_braking':
    leads = [car_ahead(accel=-2.)]
  elif case == 'stopping':
    leads, request = [car_ahead(distance=45., speed=28., accel=-1.95)], -1.9
  elif case == 'slow':
    speed, leads = MIN_SPEED, [car_ahead(distance=20., speed=3.5)]
  elif case == 'blocked':
    blocked = True
  elif case == 'second_lead_close':
    leads = [car_ahead(), car_ahead(distance=30., speed=30.)]
  elif case == 'not_finite':
    leads = [car_ahead(distance=math.nan)]
  elif case == 'no_lead':
    leads = []
  gate = FarLeadApproach()
  assert run(gate, request, leads, 60, speed=speed, blocked=blocked) == request


def test_letting_off_comes_before_braking():
  # 55 m behind a car 13 mph slower at 36 mph: ending at the full following gap would take -0.63, letting off -0.54 keeps
  # the smaller gap.
  coast, lead = coast_decel(16., 0.), car_ahead(distance=55., speed=10.)
  need = MARGIN * 6. ** 2 / (2. * (55. - (GAP_SHARE * FOLLOW * 10. + MIN_GAP_OFFSET)))
  assert need < coast < MARGIN * 6. ** 2 / (2. * (55. - (FOLLOW * 10. + STOP_DISTANCE)))
  assert run(FarLeadApproach(), -1.15, [lead], 60, speed=16.) == pytest.approx(-coast)
  # ...even with the car already inside the following gap, as after a cut-in that is a second old
  assert run(FarLeadApproach(), -1.15, [car_ahead(distance=40., speed=26.5)], 60, speed=27.) == pytest.approx(-COAST)


def test_more_than_letting_off_only_as_far_as_the_smaller_gap_needs():
  lead = car_ahead(distance=50., speed=10.)
  need = MARGIN * 6. ** 2 / (2. * (50. - (GAP_SHARE * FOLLOW * 10. + MIN_GAP_OFFSET)))
  assert need > coast_decel(16., 0.)
  assert run(FarLeadApproach(), -1.6, [lead], 60, speed=16.) == pytest.approx(-need)


def test_a_shorter_following_time_does_not_shrink_the_smaller_gap_further():
  # "Close lane-change gap" plans for 0.75 s: letting off may still not use up more than a following time of 1 s allows.
  lead = car_ahead(distance=40., speed=29.)
  assert lead_easing(lead, SPEED, .75, COAST) == lead_easing(lead, SPEED, .5, COAST)
  need = MARGIN * 4.5 ** 2 / (2. * (40. - (GAP_SHARE * MIN_FOLLOW_SECONDS * 29. + MIN_GAP_OFFSET)))
  assert lead_easing(lead, SPEED, .75, COAST)[0] == pytest.approx(-need) and need > COAST


@pytest.mark.parametrize('speed,flat', [(4., .35), (11., .42), (15.6, .53), (20., .6), (40., .6)])
def test_coasting_follows_speed_and_grade(speed, flat):
  assert coast_decel(speed, 0.) == pytest.approx(flat)
  assert coast_decel(speed, .02) == pytest.approx(min(flat + 9.81 * math.sin(.02), MAX_COAST)) or speed == 4.
  assert coast_decel(speed, .1) == MAX_COAST       # climbing slows the car more by itself
  assert coast_decel(speed, -.1) == MIN_COAST      # downhill it hardly slows


def test_grade_reaches_the_limit():
  lead = car_ahead(distance=55., speed=10.)
  out = {}
  for pitch in (-.03, 0., math.nan):
    gate = FarLeadApproach()
    for tick in range(60):
      now = 1_000_000_000 + tick * DT_NS
      out[pitch] = gate.limit(radar(lead, now=now, pitch=pitch), -1.15, v_ego=16., follow_seconds=FOLLOW, now_ns=now, drive_id=1,
                              blocked=False)
  assert out[-.03] > out[0.] == out[math.nan]


def test_a_braking_car_counts_at_the_speed_it_is_heading_for():
  steady_floor = lead_easing(car_ahead(), SPEED, FOLLOW, COAST)[0]
  slowing_floor, weight, _ = lead_easing(car_ahead(accel=-1.), SPEED, FOLLOW, COAST)
  assert slowing_floor < steady_floor and weight == 1.


def test_easing_fades_as_stopping_behind_a_braking_car_gets_hard():
  weights = [lead_easing(car_ahead(distance=50., speed=33.5, accel=-a), SPEED, FOLLOW, COAST)[1] for a in (.5, 1., 1.5, 1.8, 1.99)]
  assert weights[:2] == [1., 1.] and weights == sorted(weights, reverse=True) and 0. < weights[-1] < .8


@pytest.mark.parametrize('speed', [25., 29., 33.5, 38.])
def test_there_is_always_room_to_stop_should_the_car_ahead_brake_as_hard_as_this_car_can(speed):
  # Both brake at MAX_BRAKING, this car REACTION_SECONDS later: no easing where that would end in contact.
  lead_speed = speed - 3.
  contact = (speed ** 2 - lead_speed ** 2) / (2. * MAX_BRAKING) + speed * REACTION_SECONDS
  def weight(distance, accel):
    return lead_easing(car_ahead(distance=distance, speed=lead_speed, accel=accel), speed, FOLLOW, COAST)[1]
  for accel in (0., -.5, -1.):   # a car that holds its speed can brake just as hard a moment later
    assert weight(contact, accel) == 0.
    assert 0. < weight(contact + SPARE_BLEND / 2., accel) < weight(contact + SPARE_BLEND, accel)
  # following at the usual distance and the same speed there is room to spare
  assert lead_easing(car_ahead(distance=FOLLOW * speed + STOP_DISTANCE, speed=speed), speed, FOLLOW, COAST)[1] == 1.


def test_a_car_ahead_that_leaves_the_lane_does_not_add_braking():
  # The plan holds its braking for a few frames after the lead is gone; dropping the easing at once asked for -1.32 after -0.94.
  gate = FarLeadApproach()
  before = run(gate, -1.15, [car_ahead()], 40)
  outputs = [step(gate, request, [], tick) for tick, request in enumerate((-1.15, -1.1, -.9, -.6, -.2, 0., .3), start=40)]
  assert outputs[0] == pytest.approx(before - RELEASE_RATE * DT_NS * 1e-9)
  assert min(outputs) >= -1.15 and outputs[-1] == .3 and gate.easing == 0.
  assert step(gate, -2., [], 47) == -2.


def test_no_easing_for_three_seconds_after_a_car_ahead_brakes_hard():
  # route 0000003d 57:14: a car ahead dropping from 45 to 30 mph keeps the plan's full answer
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) == pytest.approx(steady())
  assert run(gate, -1.6, [car_ahead(accel=-2.)], start=40) == -1.6   # at once
  hold_ticks = HARD_BRAKING_NS // DT_NS
  assert run(gate, -1.15, [car_ahead()], hold_ticks - 1, start=41) == -1.15
  after = run(gate, -1.15, [car_ahead()], 1, start=40 + hold_ticks)
  assert -1.15 < after <= -1.15 + APPLY_RATE * DT_NS * 1e-9 + 1e-9
  assert run(gate, -1.15, [car_ahead()], 40, start=41 + hold_ticks) == pytest.approx(steady())


def test_easing_is_given_back_over_a_few_frames_unless_it_is_urgent():
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) == pytest.approx(steady())
  nearer = car_ahead(distance=95.)      # less room to stop
  floor, weight, _ = lead_easing(nearer, SPEED, FOLLOW, COAST)
  allowed = -1.15 + weight * (floor + 1.15)
  assert -1.15 < allowed < steady() - 2 * RELEASE_RATE * DT_NS * 1e-9
  outputs = [run(gate, -1.15, [nearer], start=tick) for tick in range(40, 50)]
  assert outputs[0] == pytest.approx(steady() - RELEASE_RATE * DT_NS * 1e-9)
  assert outputs[-1] == pytest.approx(allowed)
  # a car that is reached in 4 s or less: at once
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  assert run(gate, -3., [car_ahead(distance=50., speed=20.)], start=40) == -3.


def test_easing_that_is_let_go_never_adds_acceleration():
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  assert gate.easing > .25
  assert run(gate, .3, [car_ahead()], start=40) == .3      # the plan no longer brakes
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  assert run(gate, -.1, [car_ahead(distance=52.)], start=40) <= 0.


def test_new_drive_and_stale_frames_start_from_nothing():
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  assert run(gate, -1.15, [car_ahead()], start=40, drive_id=2) == -1.15
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  # Do not carry a previous adjustment across a missing second.
  assert run(gate, -1.3, [car_ahead()], start=60) == -1.3
  assert gate.easing == 0.


@pytest.mark.parametrize('case', ['lost', 'vision', 'low_prob', 'second_uncertain', 'cutin', 'no_id',
                                  'radar_fault', 'invalid', 'stale', 'model_stale', 'future', 'dead', 'unseen'])
def test_confirmation_loss_cancels_existing_easing(case):
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) == pytest.approx(steady())
  now = 3_000_000_000
  leads = {'lost': [], 'vision': [car_ahead(60, 15, radar=False)], 'low_prob': [car_ahead(60, 15, prob=.2)],
           'second_uncertain': [car_ahead(), car_ahead(60, 15, prob=.2)], 'cutin': [car_ahead(60, 20)],
           'no_id': [car_ahead(track=-1)]}.get(case, [car_ahead()])
  sm = radar(*leads, now=now)
  if case == 'radar_fault':
    sm['radarState'].radarErrors.to_dict = lambda: {'canError': True}
  elif case == 'invalid':
    sm.valid = dict(sm.valid, radarState=False)
  elif case in ('stale', 'model_stale'):
    sm.logMonoTime['modelV2' if case == 'model_stale' else 'radarState'] -= 300_000_000
  elif case == 'future':
    sm.recv_time['radarState'] += 1.
  elif case == 'dead':
    sm.alive = dict(sm.alive, radarState=False)
  elif case == 'unseen':
    sm.seen = dict(sm.seen, modelV2=False)
  assert gate.limit(sm, -3., v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now, drive_id=1, blocked=False) == -3.
  assert gate.easing == 0.


def test_hard_braking_during_block_preserves_cooldown():
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) == pytest.approx(steady())
  assert run(gate, -2., [car_ahead(accel=-2.)], start=40, blocked=True) == -2.
  assert run(gate, -1.15, [car_ahead()], 40, start=41) == -1.15


@pytest.mark.parametrize('lead_speed', [0., 2., 3.])
@pytest.mark.parametrize('ego', [16., 25., 33.5, 40.])
def test_stopped_queue_never_gets_comfort_relief(ego, lead_speed):
  # Even with plenty of room and TTC, do not relax the planner for stopped or crawling traffic.
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) > -1.15
  lead = car_ahead(distance=360., speed=lead_speed)
  assert run(gate, -3.5, [lead], start=40, ticks=40, speed=ego) == -3.5
  assert gate.easing == 0.


def test_stored_relief_cannot_erase_braking_on_same_track():
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) > -1.15
  assert run(gate, -.25, [car_ahead()], start=40) == -.25
  assert gate.easing == 0.


@pytest.mark.parametrize('bad_slot', [0, 1])
def test_a_radar_dropout_lets_the_easing_run_down_and_a_longer_one_ends_it(bad_slot):
  gate = FarLeadApproach()
  leads = [car_ahead(), car_ahead(track=9)]
  before = run(gate, -1.15, leads, 40)
  assert before > -1.15
  leads[bad_slot].radar = False
  step_down = RELEASE_RATE * DT_NS * 1e-9
  outputs = [run(gate, -1.15, leads, start=tick) for tick in range(40, 40 + FLICKER_NS // DT_NS + 2)]
  assert outputs[0] == pytest.approx(before - step_down)
  assert all(a - b <= step_down + 1e-9 for a, b in zip(outputs, outputs[1:], strict=False))
  assert outputs[-1] == -1.15 and gate.easing == 0.
  # hard braking asked for by the plan is never held back meanwhile
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead(), car_ahead(track=9)], 40)
  assert run(gate, -2., leads, start=40) == -2.


@pytest.mark.parametrize('case', ['stop', 'stale_car'])
def test_uncertain_path_cancels_easing_before_the_lead_changes(case):
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) > -1.15
  now = 1_000_000_000 + 40 * DT_NS
  sm = radar(car_ahead(), now=now)
  if case == 'stop':
    sm['modelV2'].action.shouldStop = True
  if case == 'stale_car':
    sm.logMonoTime['carState'] -= 300_000_000
  assert gate.limit(sm, -1.15, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now, drive_id=1, blocked=False) == -1.15
  assert gate.easing == 0.


def frame(leads, tick, *, blinker=False, lane_change='off'):
  sm = radar(*leads, now=1_000_000_000 + tick * DT_NS)
  sm['carState'].leftBlinker = blinker
  sm['modelV2'].meta.laneChangeState = lane_change
  return sm


def step(gate, request, leads, tick, **kw):
  return gate.limit(frame(leads, tick, **kw), request, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=1_000_000_000 + tick * DT_NS,
                    drive_id=1, blocked=False)


def test_a_one_frame_track_flicker_keeps_the_easing():
  # route 38 (r38b +632 s): the radar swapped the lead's track for one frame. Dropping the easing then asked for
  # -0.99 m/s^2 for 0.2 s where -0.6 was enough.
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 60) == pytest.approx(steady())
  kept = step(gate, -1.25, [car_ahead(distance=127., track=9)], 60)   # a farther car for one frame: kept, not grown
  assert kept == pytest.approx(-1.25 + (steady() + 1.15))
  back = step(gate, -1.25, [car_ahead()], 61)                        # the known track is back: it may grow again
  assert back == pytest.approx(-1.25 + (steady() + 1.15) + APPLY_RATE * DT_NS * 1e-9)


def test_a_second_lead_on_the_same_track_does_not_stop_the_easing():
  # route 38 (r38b +631 s): leadTwo appeared with the nearest car's track as the approach began
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 60) == pytest.approx(steady())
  assert run(gate, -1.3, [car_ahead(), car_ahead()], 20, start=60) == pytest.approx(steady())


def test_a_new_nearest_track_holds_the_easing_until_it_is_a_second_old():
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 60) == pytest.approx(steady())
  settle = NEW_TRACK_NS // DT_NS
  new = car_ahead(track=9)
  held = [step(gate, -1.25, [new], tick) for tick in range(60, 60 + settle)]
  assert held == [pytest.approx(-1.25 + (steady() + 1.15))] * settle
  assert step(gate, -1.25, [new], 60 + settle) > held[-1]


def test_a_new_track_still_gets_its_own_floor_at_once():
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 60) == pytest.approx(steady())
  nearer = car_ahead(distance=100., track=9)
  floor = lead_easing(nearer, SPEED, FOLLOW, COAST)[0]
  assert floor < steady()
  assert step(gate, -1.15, [nearer], 60) == pytest.approx(max(floor, -1.15))


@pytest.mark.parametrize('case', ['signal', 'maneuver'])
def test_signalling_changes_nothing(case):
  # The car being approached is usually the one being passed: braking harder for it as the driver signals is wrong.
  kw = {'blinker': True} if case == 'signal' else {'lane_change': 'laneChangeStarting'}
  plain, signalling = FarLeadApproach(), FarLeadApproach()
  for tick in range(60):
    assert step(signalling, -1.15, [car_ahead()], tick, **kw) == step(plain, -1.15, [car_ahead()], tick)
  assert signalling.output == pytest.approx(steady())


def test_a_lead_that_is_not_closing_asks_for_no_more_than_the_least_slowing():
  floor, weight, urgent = lead_easing(car_ahead(speed=SPEED + 1.), SPEED, FOLLOW, COAST)
  assert (floor, weight, urgent) == (-MIN_EASE, 1., False)
  # a second, faster car ahead does not stop the easing for the slower one
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead(), car_ahead(distance=150., speed=SPEED + 1., track=9)], 60) == pytest.approx(steady())


@pytest.mark.parametrize('track', [7, 9])
@pytest.mark.parametrize('distance,speed', [(46., 32.), (57., 28.), (68., 26.)])
def test_current_room_and_closing_speed_bound_previously_established_easing(track, distance, speed):
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 60)
  lead = car_ahead(distance, speed, track=track)
  floor, weight, _ = lead_easing(lead, SPEED, FOLLOW, COAST)
  allowed = weight * max(0., floor + 1.15)
  assert allowed < 1.15 + steady()
  outputs = [step(gate, -1.15, [lead], tick) for tick in range(60, 70)]
  assert outputs == sorted(outputs, reverse=True)
  assert outputs[-1] == pytest.approx(-1.15 + allowed)


@pytest.mark.parametrize('reverse', [True, False])
@pytest.mark.parametrize('distance,speed', [(95., 27.), (104., 29.), (120., 25.)])
def test_nearest_tied_and_farther_limiting_leads_must_settle_in_either_slot(reverse, distance, speed):
  gate = FarLeadApproach()
  run(gate, 0., [car_ahead()], 25)
  leads = [car_ahead(), car_ahead(distance, speed, track=8)]
  if reverse:
    leads.reverse()
  for tick in range(25, 45):
    assert step(gate, -1.15, leads, tick) == -1.15
  assert step(gate, -1.15, leads, 45) > -1.15


@pytest.mark.parametrize('case', ['invalid', 'stale', 'fault', 'low_probability', 'vision', 'nan', 'missing_id'])
def test_untrusted_radar_cannot_mature_a_track(case):
  gate = FarLeadApproach()
  for tick in range(25):
    lead = car_ahead()
    sm = frame([lead], tick)
    if case == 'invalid':
      sm.valid = dict(sm.valid, radarState=False)
    elif case == 'stale':
      sm.logMonoTime['radarState'] -= 300_000_000
    elif case == 'fault':
      sm['radarState'].radarErrors.to_dict = lambda: {'canError': True}
    elif case == 'low_probability':
      lead.modelProb = .49
    elif case == 'vision':
      lead.radar = False
    elif case == 'nan':
      lead.dRel = math.nan
    else:
      lead.radarTrackId = -1
    assert gate.limit(sm, -1.15, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=1_000_000_000 + tick * DT_NS,
                      drive_id=1, blocked=False) == -1.15
  assert run(gate, -1.15, [car_ahead()], 20, start=25) == -1.15
  assert step(gate, -1.15, [car_ahead()], 45) > -1.15


def test_repeated_or_backward_sample_cannot_grow_easing():
  gate = FarLeadApproach()
  run(gate, 0., [car_ahead()], 20)
  for tick, source in ((20, 19), (21, 18)):
    sm = frame([car_ahead()], tick)
    sm.logMonoTime['radarState'] = 1_000_000_000 + source * DT_NS
    assert gate.limit(sm, -1.15, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=1_000_000_000 + tick * DT_NS,
                      drive_id=1, blocked=False) == -1.15
  assert step(gate, -1.15, [car_ahead()], 22) == -1.15


def test_missing_observations_cannot_confirm_an_unsettled_track():
  gate = FarLeadApproach()
  run(gate, 0., [car_ahead()], 19)
  step(gate, 0., [car_ahead(track=9)], 19)
  assert step(gate, -1.15, [car_ahead()], 20) == -1.15


@pytest.mark.parametrize('reverse', [True, False])
def test_a_cut_in_bounds_the_easing_by_its_own_gap_and_cannot_grow_it_for_a_second(reverse):
  gate = FarLeadApproach()
  run(gate, 0., [car_ahead()], 60)
  for distance, held in ((56., False), (35., True)):     # at the following gap, and inside the smaller one
    leads = [car_ahead(), car_ahead(distance, SPEED - 1., track=9)]
    if reverse:
      leads.reverse()
    first = [step(gate, -1.15, leads, tick) for tick in range(60, 60 + NEW_TRACK_NS // DT_NS)]
    assert first == [-1.15] * len(first)
    later = run(gate, -1.15, leads, 60, start=60 + len(first))
    assert (later == -1.15) if held else (later == pytest.approx(steady()))
    gate = FarLeadApproach()
    run(gate, 0., [car_ahead()], 60)
