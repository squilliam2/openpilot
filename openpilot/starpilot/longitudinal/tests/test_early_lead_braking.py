"""Sonata Hybrid: begin early and lightly for a car ahead that is stopping, stands or is much slower (route 00000045, Dec 22)."""
import math
from collections import deque
from itertools import pairwise
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.starpilot.longitudinal.early_lead_braking import (BUILD_RATE, FULL, HIGHWAY_SPEED, HOLD_NS, LET_GO_CLOSING, MAX_BRAKING, RELEASE_RATE,
                                                                 MAX_COAST, MIN_COAST, START, STOP_DISTANCE, TOWN_SPEED, WALKING_SPEED,
                                                                 EarlyLeadBraking, coast_decel, early_braking, eligible, steady_need)
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import road, sonata

DT_NS = 50_000_000
FOLLOW = 1.45
SPEED = 21.5  # 48 mph
COAST = coast_decel(SPEED, 0.)
STOPPING = {'distance': 100., 'speed': 17., 'accel': -1.5}  # needs 1.2 m/s^2


def car_ahead(distance, speed, accel=0., *, radar=True, prob=.9):
  return SimpleNamespace(present=True, dRel=distance, vLead=speed, aLeadK=accel, modelProb=prob, radar=radar)


class Samples(dict):
  pass


def radar(*leads, now, pitch=0.):
  leads = [*leads, *[SimpleNamespace(present=False)] * (2 - len(leads))]
  sm = Samples(radarState=SimpleNamespace(leadOne=leads[0], leadTwo=leads[1]), carControl=SimpleNamespace(orientationNED=[0., pitch, 0.]))
  sm.valid = sm.alive = sm.seen = dict.fromkeys(sm, True)
  sm.logMonoTime, sm.recv_time = dict.fromkeys(sm, now), dict.fromkeys(sm, now / 1e9)
  return sm


def step(law, request, leads, tick, *, previous=0., speed=SPEED, blocked=False, now=None):
  now = 1_000_000_000 + tick * DT_NS if now is None else now
  return law.limit(radar(*leads, now=now), request, previous=previous, v_ego=speed, follow_seconds=FOLLOW, now_ns=now, drive_id=1, blocked=blocked)


def run(law, request, leads, ticks, *, start=0, previous=0., **kw):
  out = []
  for tick in range(start, start + ticks):
    previous = step(law, request, leads, tick, previous=previous, **kw)
    out.append(previous)
  return out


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


@pytest.mark.parametrize(('speed', 'flat'), [(4., .35), (11., .42), (15.6, .53), (20., .6), (40., .6)])
def test_coasting_follows_speed_and_grade(speed, flat):
  assert coast_decel(speed, 0.) == pytest.approx(flat)
  assert coast_decel(speed, .02) == pytest.approx(min(flat + 9.81 * math.sin(.02), MAX_COAST)) or speed == 4.
  assert coast_decel(speed, .1) == MAX_COAST       # climbing slows the car more by itself
  assert coast_decel(speed, -.1) == MIN_COAST      # downhill it hardly slows


@pytest.mark.parametrize(('pitch', 'coast'), [(0., COAST), (-.1, MIN_COAST), (.1, MAX_COAST), (math.nan, COAST)])
def test_the_grade_reaches_the_limit(pitch, coast):
  law, out = EarlyLeadBraking(), 0.
  for tick in range(60):
    now = 1_000_000_000 + tick * DT_NS
    out = law.limit(radar(car_ahead(40., SPEED, -1.), now=now, pitch=pitch), 0., previous=out, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now,
                    drive_id=1, blocked=False)
  assert out == pytest.approx(-coast)


def test_planner_owns_one_only_for_the_sonata_hybrid():
  assert LongitudinalPlanner(sonata(), init_v=20.).early_lead_braking is not None
  cp = sonata()
  cp.carFingerprint = CAR.HYUNDAI_SONATA
  assert LongitudinalPlanner(cp, init_v=20.).early_lead_braking is None


def test_the_steady_need_ends_behind_the_car_ahead():
  # standing (measured a little below zero, as the radar does), stopping, and slower at a steady speed
  for measured in (0., -.4):
    assert steady_need(car_ahead(86., measured), 16., FOLLOW) == pytest.approx(16. ** 2 / (2. * 80.))
  assert steady_need(car_ahead(56., 10., -2.), 16., FOLLOW) == pytest.approx(16. ** 2 / (2. * (50. + 25.)))
  assert steady_need(car_ahead(70., 10., 0.), 16., FOLLOW) == pytest.approx(6. ** 2 / (2. * (70. - STOP_DISTANCE - FOLLOW * 10.)))
  assert steady_need(car_ahead(40., 17., 0.), 16., FOLLOW) == 0.


@pytest.mark.parametrize('room', [.2, 1., 3., 6.])
def test_the_need_stays_small_close_to_the_following_distance(room):
  # Route 3d 58:58: 44 mph, the car ahead 6 mph slower and speeding up again. StarPilot's plan asked for -0.58 m/s^2, this for -1.46.
  assert steady_need(car_ahead(STOP_DISTANCE + FOLLOW * 16.5 + room, 16.5, .1), 19.5, FOLLOW) <= .75


def test_a_stopping_car_far_ahead_is_braked_for_lightly_and_evenly():
  need = steady_need(car_ahead(**STOPPING), SPEED, FOLLOW)
  assert 1.1 < need < 1.3
  out = run(EarlyLeadBraking(), .3, [car_ahead(**STOPPING)], 60)
  assert out[-1] == pytest.approx(-need)
  assert all(0. <= a - b <= BUILD_RATE * .05 + 1e-9 for a, b in pairwise(out))


@pytest.mark.parametrize('previous', [.6, 0., -.4])
def test_it_goes_on_from_what_the_car_does_already(previous):
  first = step(EarlyLeadBraking(), 1.2, [car_ahead(**STOPPING)], 1, previous=previous)
  assert first == pytest.approx(previous)       # the first frame only sets the clock ...
  law = EarlyLeadBraking()
  step(law, 1.2, [], 0, previous=previous)
  assert step(law, 1.2, [car_ahead(**STOPPING)], 1, previous=previous) == pytest.approx(previous - BUILD_RATE * .05)


@pytest.mark.parametrize('request_accel', [-2.5, -1.3])
def test_a_plan_that_brakes_harder_is_left_alone(request_accel):
  assert run(EarlyLeadBraking(), request_accel, [car_ahead(**STOPPING)], 40) == [request_accel] * 40


def test_never_harder_than_its_limit():
  assert min(run(EarlyLeadBraking(), 0., [car_ahead(45., 8., -3.)], 60)) == -MAX_BRAKING


@pytest.mark.parametrize('case', ['no_lead', 'camera_only', 'unsure', 'not_finite', 'faster', 'little_need', 'highway', 'walking', 'blocked'])
def test_the_plan_is_left_alone(case):
  lead, speed, blocked = dict(STOPPING), SPEED, False
  if case in ('camera_only', 'unsure'):
    lead |= {'radar': False} if case == 'camera_only' else {'prob': .4}
  elif case == 'not_finite':
    lead['accel'] = math.nan
  elif case == 'faster':
    lead |= {'speed': SPEED + 1., 'accel': .2}
  elif case == 'little_need':
    lead |= {'speed': SPEED - 3., 'accel': 0.}
    assert 0. < steady_need(car_ahead(**lead), SPEED, FOLLOW) < START
  elif case == 'highway':
    speed = HIGHWAY_SPEED
  elif case == 'walking':
    speed, lead = WALKING_SPEED, {'distance': 9., 'speed': 0.}
  elif case == 'blocked':
    blocked = True
  law = EarlyLeadBraking()
  for tick in range(40):
    leads = [] if case == 'no_lead' else [car_ahead(**lead)]
    assert step(law, .3, leads, tick, previous=.3, speed=speed, blocked=blocked) == .3


def test_old_radar_counts_as_no_car_ahead():
  law = EarlyLeadBraking()
  before = run(law, .3, [car_ahead(**STOPPING)], 60)[-1]
  old = radar(car_ahead(**STOPPING), now=1_000_000_000 + 59 * DT_NS)
  out = []
  for tick in range(60, 110):
    now = 1_000_000_000 + tick * DT_NS
    out.append(law.limit(old, .3, previous=before, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now, drive_id=1, blocked=False))
  assert out[0] == before and out[-1] == .3


def test_it_fades_in_with_the_need_and_out_towards_highway_speed():
  def braking(distance, speed=TOWN_SPEED):
    return early_braking(car_ahead(distance, 0.), speed, FOLLOW, COAST)
  def distance(need, speed=TOWN_SPEED):
    return speed ** 2 / (2. * need) + STOP_DISTANCE
  assert braking(distance(START)) == pytest.approx(0., abs=1e-9)
  assert braking(distance((START + FULL) / 2.)) == pytest.approx((START + FULL) / 4.)
  assert braking(distance(FULL)) == pytest.approx(FULL) and braking(distance(1.)) == pytest.approx(1.)
  middle = (TOWN_SPEED + HIGHWAY_SPEED) / 2.
  assert braking(distance(1., middle), middle) == pytest.approx(.5)


@pytest.mark.parametrize('closing', [0., .8, LET_GO_CLOSING])
def test_in_steady_following_it_only_lets_go_of_the_gas(closing):
  # 40 m behind a car that slows at 1 m/s^2, no faster than it yet: most of these do not stop (route 3d 50:36, 52:45, 54:58)
  lead = car_ahead(40., SPEED - closing, -1.)
  assert steady_need(lead, SPEED, FOLLOW) > COAST + .2
  assert min(run(EarlyLeadBraking(), 0., [lead], 60)) == pytest.approx(-COAST)
  assert min(run(EarlyLeadBraking(), 0., [car_ahead(40., SPEED - 3., -1.)], 60)) < -COAST - .2


def test_a_short_dropout_of_the_camera_match_does_not_let_the_brakes_go():
  # Route 45 51:29.6-51:30.6: no car ahead for a second, although the radar point was there all the time.
  law = EarlyLeadBraking()
  before = run(law, .3, [car_ahead(**STOPPING)], 60)[-1]
  hold = HOLD_NS // DT_NS
  assert run(law, .8, [], hold, start=60, previous=before) == [before] * hold
  after = run(law, .8, [], 60, start=60 + hold, previous=before)
  assert after[0] == pytest.approx(before + RELEASE_RATE * .05) and after[-1] == .8


def test_it_does_not_build_up_for_a_car_that_is_gone():
  # Route 43 21:07: the car ahead moved out while the braking was still building up; it went on to 1.4 m/s^2 with nothing ahead.
  law = EarlyLeadBraking()
  before = run(law, 0., [car_ahead(**STOPPING)], 12)[-1]
  assert -.5 < before < -.3
  out = run(law, 0., [], 40, start=12, previous=before)
  assert min(out) == before and out[-1] == 0.
  assert sum(a < 0. for a in out) * .05 < 1.1


@pytest.mark.parametrize('plan', [.4, 0., -.9])
@pytest.mark.parametrize('every', [4, 15, 19])
def test_an_echo_of_one_frame_now_and_then_never_brakes(every, plan):
  # `plan`: what the plan itself asks for in the frame of the echo; that is over with the echo.
  law, free = EarlyLeadBraking(), max(plan, 0.)
  previous = free
  for tick in range(400):
    echo = tick % every == 0
    previous = step(law, plan if echo else free, [car_ahead(30., 0.)] if echo else [], tick, previous=previous)
    assert previous == plan if echo and plan < 0. else previous > free - .05


def test_it_lets_go_at_its_rate_when_the_car_ahead_drives_off():
  law = EarlyLeadBraking()
  before = run(law, .3, [car_ahead(**STOPPING)], 60)[-1]
  out = run(law, .5, [car_ahead(60., SPEED + 1., 1.)], 40, start=60, previous=before)
  assert out[0] == pytest.approx(before + RELEASE_RATE * .05) and out[-1] == .5
  assert law.ceiling == math.inf


@pytest.mark.parametrize('ticks', [1, 2, 60])
def test_it_never_keeps_the_gas_from_a_car_that_may_go(ticks):
  # Route 38 120:08, simulated: a car ahead that needed braking for a few frames while this car was on the gas. The request then stayed
  # at exactly 0 for 20 s, until the driver stepped in.
  law, free = EarlyLeadBraking(), [car_ahead(90., SPEED + 1., 0.)]
  before = run(law, .8, free, 10, previous=.8)[-1]
  before = run(law, .8, [car_ahead(**STOPPING)], ticks, start=10, previous=before)[-1]
  out = run(law, .8, free, 60, start=10 + ticks, previous=before)
  assert out[-1] == .8 and law.ceiling == math.inf
  assert all(b >= a for a, b in pairwise(out))


def test_the_request_never_steps_when_the_need_comes_and_goes():
  law, previous, out = EarlyLeadBraking(), .6, []
  for tick in range(400):
    leads = [car_ahead(**STOPPING)] if tick % 70 < 40 else [car_ahead(90., SPEED + 1., 0.)]
    previous = step(law, .6, leads, tick, previous=previous)
    out.append(previous)
  assert min(out) < -.7 and max(out) == .6
  assert all(-BUILD_RATE * .05 - 1e-9 <= b - a <= RELEASE_RATE * .05 + 1e-9 for a, b in pairwise(out))


def test_the_driver_and_a_gap_in_time_start_it_anew():
  law = EarlyLeadBraking()
  run(law, .3, [car_ahead(**STOPPING)], 60)
  assert step(law, .3, [car_ahead(**STOPPING)], 60, blocked=True) == .3 and law.ceiling == math.inf
  run(law, .3, [car_ahead(**STOPPING)], 60, start=61)
  assert step(law, .3, [car_ahead(**STOPPING)], 200, previous=.3) == pytest.approx(.3)
  assert law.limit(SimpleNamespace(), math.nan, previous=0., v_ego=SPEED, follow_seconds=FOLLOW, now_ns=1, drive_id=1, blocked=False) != 0.
  assert law.ceiling == math.inf


def approach(lead_speed, distance, speed, *, early, seconds=30.):
  """Closed loop with radard's own lead filter. Returns (time, speed, request, gap, speed of the car ahead) per frame."""
  planner, track = LongitudinalPlanner(sonata(), init_v=speed), Track(7, lead_speed(0.), KalmanParams(.05))
  if not early:
    planner.early_lead_braking.limit = lambda sm, request, **_: request
  v, a, gap, pending, rows = speed, 0., distance, deque([0., 0.]), []
  for i in range(round(seconds / .05)):
    sm, now = road(i)
    CS, model, ahead = sm['carState'], sm['modelV2'], lead_speed(i * .05)
    CS.vCruise, CS.vEgo, CS.aEgo, CS.standstill = speed * 3.6, v, a, v < .01
    model.velocity.x, model.action.desiredAcceleration = [v] * 33, .05
    sm['carControl'].orientationNED = [0., 0., 0.]
    track.update(gap, 0., ahead - v, ahead)
    for name, value in track.get_RadarState(.99).items():
      setattr(sm['radarState'].leadOne, name, value)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=False)
    pending.append(float(planner.output_a_target))
    a += (pending.popleft() - a) * (1. - math.exp(-.05 / .3))
    after = max(0., v + a * .05)
    gap += (ahead - (v + after) / 2.) * .05
    rows.append((i * .05, v, float(planner.output_a_target), gap, ahead))
    v = after
    if gap <= 0. or v < .05 and ahead < .05:
      break
  return rows


@pytest.mark.parametrize(('speed', 'distance', 'decel'), [(21.5, 110., 1.5), (18., 80., 1.2), (13.5, 60., 1.)])
def test_an_approach_to_a_stopping_car_begins_earlier_and_ends_softer(speed, distance, decel):
  def lead_speed(t):
    return max(speed - 1.5 - decel * max(t - 1., 0.), 0.)
  with_it, without = (approach(lead_speed, distance, speed, early=early) for early in (True, False))
  hardest, plain = min(row[2] for row in with_it), min(row[2] for row in without)
  assert hardest > plain + .15
  def begin(rows):
    return next(row[0] for row in rows if row[2] < -.4)
  assert begin(with_it) < begin(without) - .5
  assert min(row[3] for row in with_it) > min(row[3] for row in without) - .3 > 2.


@pytest.mark.parametrize('room', [6., 12., 25.])
def test_a_slower_car_seen_late_is_not_braked_for_harder_than_the_plan_does(room):
  with_it, without = (approach(lambda t: SPEED - 4., STOP_DISTANCE + FOLLOW * (SPEED - 4.) + room, SPEED, early=early, seconds=12.) for early in (True, False))
  assert min(row[2] for row in with_it) > min(row[2] for row in without) - .1


def test_no_harder_braking_just_before_the_car_ahead_drives_off_again():
  # The light turns green: braking to 1.5 m/s, then off at 1.2 m/s^2.
  def lead_speed(t):
    return max(20. - 1.6 * max(t - 1., 0.), 1.5) if t < 14. else 1.5 + 1.2 * (t - 14.)
  with_it, without = (approach(lead_speed, 110., 21.5, early=early, seconds=22.) for early in (True, False))
  assert min(row[2] for row in with_it) > min(row[2] for row in without) + .2
  late = [[row[2] for row in rows if 11. < row[0] < 16.] for rows in (with_it, without)]
  assert min(late[0]) > min(late[1]) + .2


def cut_in_on_the_approach(personality, seconds, *, early, places=None):
  """48 mph, a car 20 mph slower 95 m ahead. After `seconds` another one, 9 mph slower still, moves in 24 m ahead and brakes at 5 m/s^2.
  Returns the speed of the contact and where this car was in every frame; `places` of an earlier run puts the second car at the same spot."""
  planner, first, second = LongitudinalPlanner(sonata(), init_v=SPEED), Track(7, 12.5, KalmanParams(.05)), Track(9, 8.5, KalmanParams(.05))
  if not early:
    planner.early_lead_braking.limit = lambda sm, request, **_: request
  v, a, x, been, pending, begin = SPEED, 0., 0., [], deque([0., 0.]), round(seconds / .05)
  for i in range(520):
    been.append(x)
    sm, now = road(i)
    CS, model = sm['carState'], sm['modelV2']
    CS.vCruise, CS.vEgo, CS.aEgo = SPEED * 3.6, v, a
    model.velocity.x, model.action.desiredAcceleration = [v] * 33, .05
    sm['selfdriveState'].personality = personality
    sm['carControl'].orientationNED = [0., 0., 0.]
    if i < begin:
      track, ahead, at = first, 12.5, 95. + 12.5 * .05 * i
    else:
      track, ahead = second, max(0., 8.5 - 5. * max(0., (i - begin) * .05 - .5))
      at = (at + ahead * .05) if i > begin else (places or been)[begin] + 24.
    track.update(at - x, 0., ahead - v, ahead)
    for name, value in track.get_RadarState(.99).items():
      setattr(sm['radarState'].leadOne, name, value)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=False)
    pending.append(float(planner.output_a_target))
    a += (pending.popleft() - a) * (1. - math.exp(-.05 / .3))
    after = max(0., v + a * .05)
    x, v = x + (v + after) / 2. * .05, after
    if at - x <= 0. or v < .05:
      return max(0., v - ahead), been
  raise AssertionError('neither a contact nor a stop')


@pytest.mark.parametrize('seconds', [3., 4.5])
@pytest.mark.parametrize('personality', ['standard', 'aggressive'])
def test_another_car_that_cuts_in_is_never_hit_faster(personality, seconds):
  plain, places = cut_in_on_the_approach(personality, seconds, early=False)
  assert cut_in_on_the_approach(personality, seconds, early=True, places=places)[0] <= plain + .05


def test_steady_cruising_does_not_extend_a_one_frame_braking_echo():
  law = EarlyLeadBraking()
  previous = run(law, 0., [car_ahead(85., SPEED)], 40)[-1]
  echo = step(law, 0., [car_ahead(30., 0.)], 40, previous=previous)
  assert echo < 0.
  assert step(law, 0., [], 41, previous=echo) == echo
  assert step(law, 0., [], 42, previous=echo) == 0.


def test_unmatched_time_cannot_overdraw_the_hold_or_hide_new_lead_evidence():
  law = EarlyLeadBraking()
  step(law, 0., [], 0)
  previous = step(law, 0., [car_ahead(**STOPPING)], 1)
  after = step(law, 0., [], 3, previous=previous)
  assert after == 0.
  assert law.seen_ns == 0
  next_brake = step(law, 0., [car_ahead(**STOPPING)], 4, previous=after)
  assert step(law, 0., [], 5, previous=next_brake) == next_brake


@pytest.mark.parametrize('frames, held', [(1, 1), (2, 2), (3, 13), (8, 13)])
def test_a_car_that_only_began_to_brake_keeps_the_hold_through_a_dropout(frames, held):
  law = EarlyLeadBraking()
  previous = run(law, .5, [car_ahead(85., SPEED)], 40)[-1]
  for tick in range(40, 40 + frames):
    previous = step(law, .5, [car_ahead(**STOPPING)], tick, previous=previous)
  braking, kept = previous, 0
  for tick in range(40 + frames, 70 + frames):
    previous = step(law, .5, [], tick, previous=previous)
    kept += previous <= braking + 1e-9
  assert abs(kept - held) <= 1


def test_one_frame_without_a_need_does_not_wipe_the_hold():
  law = EarlyLeadBraking()
  previous = run(law, 0., [car_ahead(**STOPPING)], 20)[-1]
  previous = step(law, 0., [car_ahead(85., SPEED)], 20, previous=previous)
  braking = step(law, 0., [car_ahead(**STOPPING)], 21, previous=previous)
  previous = braking
  for tick in range(22, 32):
    previous = step(law, 0., [], tick, previous=previous)
  assert previous <= braking


@pytest.mark.parametrize("older", [False, True])
def test_one_cached_or_reordered_radar_packet_cannot_build_or_extend_braking(older):
  law = EarlyLeadBraking()
  run(law, 0., [car_ahead(85., SPEED)], 40)
  now = 1_000_000_000 + 40 * DT_NS
  first = step(law, 0., [car_ahead(**STOPPING)], 40)
  sample = radar(car_ahead(**STOPPING), now=now - (DT_NS if older else 0))
  previous = first
  for tick in (1, 2):
    previous = law.limit(sample, 0., previous=previous, v_ego=SPEED, follow_seconds=FOLLOW,
                         now_ns=now + tick * DT_NS, drive_id=1, blocked=False)
    assert previous == (first if tick == 1 else 0.)


def test_one_delayed_radar_update_does_not_count_as_three_confirmations():
  law = EarlyLeadBraking()
  run(law, 0., [car_ahead(85., SPEED)], 40)
  before = step(law, 0., [car_ahead(**STOPPING)], 43)
  assert before < 0.
  assert step(law, 0., [], 44, previous=before) == before
  assert step(law, 0., [], 45, previous=before) > before


def test_three_fresh_braking_frames_keep_the_hold_despite_clock_jitter():
  law = EarlyLeadBraking()
  previous = run(law, 0., [car_ahead(85., SPEED)], 40)[-1]
  now = 1_000_000_000 + 39 * DT_NS
  for ms in (45, 46, 47):
    now += ms * 1_000_000
    previous = step(law, 0., [car_ahead(**STOPPING)], 0, previous=previous, now=now)
  eased = step(law, 0., [car_ahead(85., SPEED)], 0, previous=previous, now=now + 52_000_000)
  assert eased > previous
  braking = step(law, 0., [car_ahead(**STOPPING)], 0, previous=eased, now=now + 100_000_000)
  for tick in range(1, 15):
    assert step(law, 0., [], 0, previous=braking, now=now + 100_000_000 + tick * DT_NS) == braking


def test_braking_credit_does_not_cross_a_drive_boundary():
  law = EarlyLeadBraking()
  previous = run(law, 0., [car_ahead(**STOPPING)], 40)[-1]
  now = 1_000_000_000 + 40 * DT_NS
  assert law.limit(radar(now=now), .5, previous=previous, v_ego=SPEED, follow_seconds=FOLLOW,
                   now_ns=now, drive_id=now - 1, blocked=False) == .5


@pytest.mark.parametrize('track, continues', [(7, True), (9, False), (-1, False)])
def test_only_a_previously_tracked_lead_can_keep_ramping_on_its_first_reused_braking_packet(track, continues):
  law = EarlyLeadBraking()
  ahead = car_ahead(85., SPEED)
  ahead.radarTrackId = 7
  run(law, 0., [ahead], 40)
  braking = car_ahead(**STOPPING)
  braking.radarTrackId = track
  first = step(law, 0., [braking], 40)
  now = 1_000_000_000 + 40 * DT_NS
  sm = radar(braking, now=now)
  again = law.limit(sm, 0., previous=first, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now + DT_NS, drive_id=1, blocked=False)
  assert again == pytest.approx(first - BUILD_RATE * .05 if continues else first)
  assert law.limit(sm, 0., previous=again, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now + 2 * DT_NS, drive_id=1, blocked=False) > again


def test_reusing_the_second_braking_packet_is_not_a_third_confirmation():
  law = EarlyLeadBraking()
  run(law, 0., [car_ahead(85., SPEED)], 40)
  before = run(law, 0., [car_ahead(**STOPPING)], 2, start=40)[-1]
  now = 1_000_000_000 + 41 * DT_NS
  sm = radar(car_ahead(**STOPPING), now=now)
  ramp = law.limit(sm, 0., previous=before, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now + DT_NS, drive_id=1, blocked=False)
  assert ramp < before
  assert step(law, 0., [], 43, previous=ramp) == ramp
  assert step(law, 0., [], 44, previous=ramp) > ramp


def test_only_one_cached_cycle_before_the_confirmed_hold_starts():
  law = EarlyLeadBraking()
  run(law, 0., [car_ahead(85., SPEED)], 40)
  previous = run(law, 0., [car_ahead(**STOPPING)], 3, start=40)[-1]
  now = 1_000_000_000 + 42 * DT_NS
  sm = radar(car_ahead(**STOPPING), now=now)
  ramp = law.limit(sm, 0., previous=previous, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now + DT_NS, drive_id=1, blocked=False)
  assert ramp == pytest.approx(previous - .05 * BUILD_RATE)
  for tick in range(2, 2 + HOLD_NS // DT_NS):
    value = law.limit(sm, 0., previous=ramp, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=now + tick * DT_NS, drive_id=1, blocked=False)
    assert value == ramp
  assert step(law, 0., [], 44 + HOLD_NS // DT_NS, previous=ramp) > ramp


def late_step(law, sample, tick, previous, *, request=0.):
  """A planner step that still has the radar message `sample`: no new reading arrived."""
  return law.limit(sample, request, previous=previous, v_ego=SPEED, follow_seconds=FOLLOW, now_ns=1_000_000_000 + tick * DT_NS, drive_id=1, blocked=False)


def held_after_dropout(law, previous, start, *, request=.5, ticks=30):
  """For how many steps the braking stays when new radar messages come without a car."""
  braking, kept = previous, 0
  for tick in range(start, start + ticks):
    previous = step(law, request, [], tick, previous=previous)
    kept += previous <= braking + 1e-9
  return kept


@pytest.mark.parametrize('late', [0, 1, 2, 3])
def test_a_late_radar_message_does_not_forget_how_long_the_car_was_watched(late):
  # 2 s behind a car that needs nothing, then the next reading comes up to three steps late. The car brakes on the next three readings
  # and drops out: the braking has to stay as long as without the late reading.
  law, ahead = EarlyLeadBraking(), car_ahead(85., SPEED)
  previous = run(law, .5, [ahead], 40)[-1]
  sample = radar(ahead, now=1_000_000_000 + 39 * DT_NS)
  for tick in range(40, 40 + late):
    previous = late_step(law, sample, tick, previous, request=.5)
  assert law.seen_ns == HOLD_NS
  previous = run(law, .5, [car_ahead(**STOPPING)], 3, start=40 + late, previous=previous)[-1]
  assert abs(held_after_dropout(law, previous, 43 + late) - HOLD_NS // DT_NS) <= 1


def test_a_new_radar_message_without_the_car_still_forgets_it():
  law = EarlyLeadBraking()
  run(law, .5, [car_ahead(85., SPEED)], 40)
  step(law, .5, [], 40)
  assert law.seen_ns == law.need_frames == law.hold_ns == 0 and law.last_tracks == ()


def test_the_hold_is_spent_while_no_radar_message_comes():
  # Late readings keep the memory of the car, never the brakes: these are let go after the hold even if nothing new arrives.
  law = EarlyLeadBraking()
  run(law, 0., [car_ahead(85., SPEED)], 38)
  previous = run(law, 0., [car_ahead(**STOPPING)], 2, start=38)[-1]
  assert law.need_frames == 2
  sample = radar(car_ahead(**STOPPING), now=1_000_000_000 + 39 * DT_NS)
  braking = late_step(law, sample, 40, previous)              # one step may go on with the same message
  assert late_step(law, sample, 41, braking) == braking       # what is left of the hold
  assert late_step(law, sample, 42, braking) > braking
  assert law.hold_ns == 0 and law.braking == 0. and law.need_frames == 2


def test_late_radar_messages_never_count_as_confirmations():
  law = EarlyLeadBraking()
  run(law, 0., [car_ahead(85., SPEED)], 40)
  previous = step(law, 0., [car_ahead(**STOPPING)], 40)
  sample = radar(car_ahead(**STOPPING), now=1_000_000_000 + 40 * DT_NS)
  for tick in (41, 42, 43, 44):
    previous = late_step(law, sample, tick, previous)
    assert law.need_frames == 1
  assert previous == 0.  # one confirmation holds for one step


def test_a_late_radar_message_between_confirmations_does_not_start_the_count_again():
  law = EarlyLeadBraking()
  run(law, .5, [car_ahead(85., SPEED)], 40)
  previous = .5
  for start in (40, 43, 46):
    previous = step(law, .5, [car_ahead(**STOPPING)], start, previous=previous)
    sample = radar(car_ahead(**STOPPING), now=1_000_000_000 + start * DT_NS)
    for tick in (start + 1, start + 2):
      previous = late_step(law, sample, tick, previous, request=.5)
  assert law.need_frames == 3


def test_a_silent_radar_is_forgotten():
  # Past MAX_AGE_NS there is no radar any more, not a late message.
  law = EarlyLeadBraking()
  previous = run(law, 0., [car_ahead(**STOPPING)], 40)[-1]
  sample = radar(car_ahead(**STOPPING), now=1_000_000_000 + 39 * DT_NS)
  for tick in range(40, 40 + HOLD_NS // DT_NS + 20):  # the hold, then letting go
    previous = late_step(law, sample, tick, previous)
  assert previous == 0. and law.seen_ns == law.need_frames == law.hold_ns == 0


def test_echoes_with_late_radar_messages_between_them_do_not_brake():
  # An echo, two late steps, a reading without a car: the braking never lasts longer than the echo's own share of the hold.
  law, previous, out = EarlyLeadBraking(), .4, []
  run(law, .4, [car_ahead(85., SPEED)], 40, previous=.4)
  for start in range(40, 240, 4):
    previous = step(law, .4, [car_ahead(30., 0.)], start, previous=previous)
    sample = radar(car_ahead(30., 0.), now=1_000_000_000 + start * DT_NS)
    for tick in (start + 1, start + 2):
      previous = late_step(law, sample, tick, previous, request=.4)
    previous = step(law, .4, [], start + 3, previous=previous)
    out.append(previous)
  assert min(out) > .4 - .05
