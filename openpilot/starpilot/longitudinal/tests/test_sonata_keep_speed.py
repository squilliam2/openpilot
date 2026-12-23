"""Sonata Hybrid: the set speed is kept on a climb while the model forecasts no slowdown (Encouragement._keep_speed)."""

import math

import pytest

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal import encouragement as encouragement_module
from openpilot.starpilot.longitudinal.encouragement import (Encouragement, HELP_RELEASE_RATE, KEEP_GAIN, KEEP_MAX_ACCEL, KEEP_RISE_RATE,
                                                           MAX_BOOST, MIN_CLEAR_ROAD_COAST_ACCEL)
from openpilot.starpilot.longitudinal.tests.test_encouragement import cp, frame, sonata

MPH = .44704
DT = .05


def climb(monkeypatch, *, keep=True, grade=4., model_accel=-.05, set_speed=48 * MPH, experimental=True, seconds=50., change=None):
  """Closed loop through the native planner: 5 s flat, a 3 s ramp to `grade` %, 25 s of climb, a 3 s crest. The car follows the
  request after 0.1 s + a 0.3 s lag; its own controller takes about 2 s to find the gas for a new grade (loss 0.6 of the pull),
  as measured on routes 00000026-00000045. Returns (time, mph above the set speed, request) per cycle."""
  if not keep:
    monkeypatch.setattr(encouragement_module, 'KEEP_MAX_ACCEL', -10.)
  planner = LongitudinalPlanner(sonata(), init_v=set_speed)
  planner.dash_speed = None
  speed, applied, accel, known, queue, rows = set_speed, 0., 0., 0., [0., 0.], []
  for tick in range(round(seconds / DT)):
    sm, now = frame(tick)
    t = tick * DT
    percent = grade * min(1., max(0., (t - 5.) / 3.), max(0., (36. - t) / 3.))
    sm['carState'].vEgo, sm['carState'].aEgo, sm['carState'].vCruise = speed, accel, set_speed * 3.6
    sm['selfdriveState'].experimentalMode = experimental
    sm['selfdriveState'].personality = 'standard'
    sm['modelV2'].velocity.x, sm['modelV2'].orientationRate.z = [speed] * 33, [0.] * 33
    sm['modelV2'].action.desiredAcceleration = model_accel - .2 * (speed - set_speed)
    if change is not None:
      change(t, sm)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True, faster_lead_takeoff=True)
    assert planner.mpc.solution_status == 0
    request = float(planner.output_a_target)
    rows.append((t, (speed - set_speed) / MPH, request, planner.encouragement.keep_extra))
    queue.append(request)
    command = queue.pop(0)
    for _ in range(5):
      pull = 9.81 * math.sin(math.atan(percent / 100.))
      known += (pull - known) * .01 / 2.
      applied += (command - applied) * .01 / .3
      accel = applied - .6 * (pull - known)
      speed += accel * .01
  return rows


def lowest(rows):
  return min(row[1] for row in rows)


@pytest.mark.parametrize('model_accel', [0., -.05, -.1])
@pytest.mark.parametrize('grade', [4., 6.])
def test_sonata_stays_within_one_mph_on_a_climb_and_does_not_run_over_the_crest(monkeypatch, grade, model_accel):
  kept = climb(monkeypatch, grade=grade, model_accel=model_accel)
  usual = climb(monkeypatch, grade=grade, model_accel=model_accel, experimental=False)  # the plain cruise law
  assert lowest(kept) > -1.
  assert lowest(kept) > lowest(usual) - .05
  assert max(row[1] for row in kept) < min(1., max(row[1] for row in usual) + .05)
  assert max(row[2] for row in kept) <= KEEP_MAX_ACCEL + 1e-6
  # back at the set speed on the climb, not hanging under it, and no hunting: one rise and one fall per change of grade
  assert all(abs(row[1]) < .35 for row in kept if 20. < row[0] < 33.)
  if model_accel < 0.:
    assert lowest(climb(monkeypatch, keep=False, grade=grade, model_accel=model_accel)) < lowest(kept) - .3


@pytest.mark.parametrize('ahead', [2., 4., 8.])
def test_a_forecast_slowdown_anywhere_in_ten_seconds_ends_it(ahead):
  """A stop, a curve or a slow car that the model sees `ahead` seconds away shows in its speed forecast before it asks to brake."""
  def slowing(tick, sm, args):
    if tick >= 100:
      times = [10. * (i / 32.) ** 2 for i in range(33)]
      speed = sm['carState'].vEgo
      sm['modelV2'].velocity.x = [speed - 1.5 * max(0., t - ahead) for t in times]
  owner_rows = run(slowing)
  assert owner_rows[99][1] > .05
  for before, after in zip(owner_rows[99:], owner_rows[100:], strict=False):
    assert after[1] <= max(0., before[1] - HELP_RELEASE_RATE * DT) + 1e-9
  assert owner_rows[-1][1] == 0.


def run(change=None, *, params=None, gap=.4, ticks=200, model_accel=-.05, speed=21.):
  """Open loop at a constant speed `gap` m/s under the set speed: (request, what is added to keep the speed) per cycle."""
  owner, rows = Encouragement(), []
  for tick in range(ticks):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = speed, 0.
    sm['modelV2'].velocity.x, sm['modelV2'].orientationRate.z = [speed] * 33, [0.] * 33
    args = {'now_ns': now, 'drive_id': 1, 'dt': DT, 'target_speed': speed + gap, 'model_accel': model_accel, 'mpc_accel': .8,
            'cruise_accel': .8, 'lateral_accel': 0., 'blocked': False, 'converge': True, 'uncapped': True, 'follow_seconds': 1.45}
    if change is not None:
      change(tick, sm, args)
    rows.append((owner.update(sm, params or sonata(), **args), owner.keep_extra))
  return rows


def lead(sm, distance, speed_difference, accel=0.):
  car = sm['radarState'].leadOne
  car.present, car.dRel, car.vRel, car.aLeadK = True, distance, speed_difference, accel
  car.vLead = car.vLeadK = sm['carState'].vEgo + speed_difference


URGENT = {
  'model brakes': lambda sm, args: args.update(model_accel=MIN_CLEAR_ROAD_COAST_ACCEL),
  'blocked (stop, red light, curve, no throttle)': lambda sm, args: args.update(blocked=True),
  'model stops': lambda sm, args: setattr(sm['modelV2'].action, 'shouldStop', True),
  'gas': lambda sm, args: setattr(sm['carState'], 'gasPressed', True),
  'brake': lambda sm, args: setattr(sm['carState'], 'brakePressed', True),
  'not engaged': lambda sm, args: setattr(sm['carControl'], 'longActive', False),
  'sharp turn': lambda sm, args: args.update(lateral_accel=2.1),
  'near car': lambda sm, args: lead(sm, 25., -.5),
  'braking car': lambda sm, args: lead(sm, 60., -1., -1.),
  'closing fast': lambda sm, args: lead(sm, 60., -8.),
  'old model': lambda sm, args: sm.logMonoTime.update(modelV2=args['now_ns'] - 300_000_000),
}


@pytest.mark.parametrize('reason', URGENT)
def test_every_reason_to_slow_down_ends_it_in_one_frame(reason):
  def change(tick, sm, args):
    if tick == 100:
      URGENT[reason](sm, args)
  rows = run(change)
  assert rows[99][1] > .05
  assert rows[100][1] == 0.
  expected = MIN_CLEAR_ROAD_COAST_ACCEL if reason == 'model brakes' else -.05
  assert rows[100][0] == pytest.approx(expected)


@pytest.mark.parametrize('road', ['bend now', 'bend ahead', 'car at the following gap', 'car a little slower'])
def test_it_never_starts_on_a_bend_or_behind_a_car(road):
  def change(tick, sm, args):
    if road == 'bend now':
      args['lateral_accel'] = .9
    elif road == 'bend ahead':
      sm['modelV2'].orientationRate.z = [0.] * 25 + [.05] * 8
    else:
      lead(sm, *((45., 0.) if road == 'car at the following gap' else (75., -4.)))
  assert all(row[1] == 0. for row in run(change))


def test_it_stays_under_the_plan_and_its_own_limit_and_never_adds_to_the_boost():
  for gap in (.1, .4, 1., 2., 6.):
    rows = run(gap=gap, ticks=60)
    assert max(row[1] for row in rows) <= KEEP_MAX_ACCEL + .05 + 1e-9
    assert rows[19][0] == pytest.approx(min(KEEP_GAIN * gap, KEEP_MAX_ACCEL, -.05 + 19 * KEEP_RISE_RATE * DT))  # not in the first frame
    assert all(b[1] - a[1] <= KEEP_RISE_RATE * DT + 1e-9 for a, b in zip(rows, rows[1:], strict=False))
  # never above a binding cruise or MPC plan, nothing well above the set speed; the largest request is still the boost's
  assert max(row[0] for row in run(lambda tick, sm, args: args.update(cruise_accel=.04))) <= .04 + 1e-9
  assert max(row[0] for row in run(lambda tick, sm, args: args.update(mpc_accel=-.3), model_accel=-.02)) == pytest.approx(-.02)
  assert run(gap=0.)[-1] == pytest.approx((0., .05))  # at the set speed a light coast is no reason to lose it
  assert all(row == (-.05, 0.) for row in run(gap=-.5))
  assert all(row == (KEEP_MAX_ACCEL, 0.) for row in run(gap=1., model_accel=KEEP_MAX_ACCEL, ticks=20))
  assert max(row[0] for row in run(gap=2., ticks=400)) <= MAX_BOOST + 1e-9


def test_a_model_request_that_wavers_around_a_light_coast_does_not_make_the_request_jump():
  noise = (0., -.03, -.06, -.04, .02, .05, .03, -.02)
  rows = run(lambda tick, sm, args: args.update(model_accel=-.12 + noise[tick // 4 % 8]), ticks=400)
  added = [row[1] for row in rows[60:]]
  assert min(added) > .05
  assert max(abs(b - a) for a, b in zip(added, added[1:], strict=False)) <= HELP_RELEASE_RATE * DT + 1e-9


def test_a_ceiling_that_clipped_it_does_not_hand_it_back_at_once():
  rows = run(lambda tick, sm, args: args.update(cruise_accel=0. if 100 <= tick < 110 else .8), gap=.3)
  assert rows[99][0] == pytest.approx(.18)
  assert all(row[0] == pytest.approx(0.) for row in rows[100:110])
  assert rows[110][0] == pytest.approx(KEEP_RISE_RATE * DT)


def test_it_scales_with_a_boost_strength_below_every_cars_and_never_grows_with_a_higher_one():
  for scale, limit in ((0., 0.), (.5, KEEP_MAX_ACCEL / 2.), (1., KEEP_MAX_ACCEL), (2., KEEP_MAX_ACCEL)):
    rows = run(lambda tick, sm, args, value=scale: args.update(scale=value), gap=.35, ticks=60)
    assert max(row[0] for row in rows) == pytest.approx(min(limit, KEEP_GAIN * .35))


def test_other_cars_and_the_switch_off_are_unchanged():
  for params, converge in ((cp(), True), (sonata(), False)):
    rows = run(lambda tick, sm, args, on=converge: args.update(converge=on), params=params)
    assert all(row == (-.05, 0.) for row in rows)
  ioniq = HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
  assert all(row[1] == 0. for row in run(params=ioniq))
