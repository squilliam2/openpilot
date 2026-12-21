"""Sonata Hybrid: a slower car far ahead gets no harder braking than the approach needs (route 0000003d, Dec 21)."""
import math
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.far_lead_approach import (APPLY_RATE, HARD_BRAKING_NS, MARGIN, RELEASE_RATE,
                                                                STOP_DISTANCE, FarLeadApproach, eligible, lead_easing)
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import sonata

DT_NS = 50_000_000
FOLLOW = 1.45
SPEED = 33.5  # 75 mph


def car_ahead(distance=104., speed=26.8, accel=0., *, radar=True, prob=.9, present=True):
  return SimpleNamespace(present=present, dRel=distance, vLead=speed, vLeadK=speed, aLeadK=accel, modelProb=prob, radar=radar)


def radar(*leads):
  leads = list(leads) + [car_ahead(present=False)] * (2 - len(leads))
  return {'radarState': SimpleNamespace(leadOne=leads[0], leadTwo=leads[1])}


def run(gate, request, leads, ticks=1, *, start=0, speed=SPEED, blocked=False, drive_id=1):
  out = None
  for tick in range(start, start + ticks):
    out = gate.limit(radar(*leads), request, v_ego=speed, follow_seconds=FOLLOW, now_ns=1_000_000_000 + tick * DT_NS,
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


def test_route_3d_77_08_approach_is_eased_to_what_it_needs():
  # a car 104 m ahead and 15 mph slower at 75 mph: the plan asked for -1.15 m/s^2 where about -0.38 reaches the gap
  floor, weight, urgent = lead_easing(car_ahead(), SPEED, FOLLOW)
  assert floor == pytest.approx(steady()) and -.55 < floor < -.4
  assert weight == 1. and not urgent
  gate = FarLeadApproach()
  outputs = [run(gate, -1.15, [car_ahead()], start=tick) for tick in range(40)]
  # comes in at APPLY_RATE, then holds the floor
  assert all(b - a <= APPLY_RATE * DT_NS * 1e-9 + 1e-9 for a, b in zip(outputs, outputs[1:], strict=False))
  assert outputs[-1] == pytest.approx(steady())


@pytest.mark.parametrize('request_accel', [-.3, 0., .4])
def test_plan_that_already_brakes_less_passes_as_it_is(request_accel):
  gate = FarLeadApproach()
  assert run(gate, request_accel, [car_ahead()], 40) == request_accel


@pytest.mark.parametrize('case', ['vision_only', 'unsure', 'inside_gap', 'little_room', 'closing_fast', 'braking',
                                  'slow', 'blocked', 'second_lead_close', 'not_finite', 'no_lead'])
def test_plan_answer_kept_when_the_approach_is_not_unhurried(case):
  leads = [car_ahead()]
  speed, blocked, request = SPEED, False, -1.15
  if case == 'vision_only':
    leads = [car_ahead(radar=False)]
  elif case == 'unsure':
    leads = [car_ahead(prob=.3)]
  elif case == 'inside_gap':
    leads = [car_ahead(distance=40.)]
  elif case == 'little_room':
    leads = [car_ahead(distance=52.)]   # 7 m beyond the gap
  elif case == 'closing_fast':
    leads, request = [car_ahead(distance=70., speed=20.)], -4.   # 5.2 s away
  elif case == 'braking':
    leads = [car_ahead(accel=-1.2)]
  elif case == 'slow':
    speed = 12.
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


def test_a_car_that_slows_a_little_counts_at_the_speed_it_is_heading_for():
  steady_floor = lead_easing(car_ahead(), SPEED, FOLLOW)[0]
  slowing_floor, weight, _ = lead_easing(car_ahead(accel=-.6), SPEED, FOLLOW)
  assert slowing_floor < steady_floor
  assert 0. < weight < 1.


def test_no_easing_for_three_seconds_after_a_car_ahead_brakes_hard():
  # route 0000003d 57:14: a car ahead dropping from 45 to 30 mph keeps the plan's full answer
  gate = FarLeadApproach()
  assert run(gate, -1.15, [car_ahead()], 40) > -.6
  assert run(gate, -1.6, [car_ahead(accel=-1.5)], start=40) == -1.6   # at once, not at RELEASE_RATE
  hold_ticks = HARD_BRAKING_NS // DT_NS
  assert run(gate, -1.15, [car_ahead()], hold_ticks - 1, start=41) == -1.15
  after = run(gate, -1.15, [car_ahead()], 1, start=40 + hold_ticks)
  assert -1.15 < after <= -1.15 + APPLY_RATE * DT_NS * 1e-9 + 1e-9
  assert run(gate, -1.15, [car_ahead()], 40, start=41 + hold_ticks) == pytest.approx(steady())


def test_easing_goes_gradually_when_not_urgent_and_at_once_when_urgent():
  gate = FarLeadApproach()
  eased = run(gate, -1.15, [car_ahead()], 40)
  # the car ahead starts to slow (weight falls): the easing goes at RELEASE_RATE
  next_out = run(gate, -1.15, [car_ahead(accel=-.95)], start=40)
  assert eased - RELEASE_RATE * DT_NS * 1e-9 - 1e-9 <= next_out < eased
  # a car that is reached in 4 s or less: at once
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  assert run(gate, -3., [car_ahead(distance=50., speed=20.)], start=40) == -3.


def test_easing_that_is_let_go_never_adds_acceleration():
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  assert gate.easing > .5
  assert run(gate, .3, [car_ahead()], start=40) == .3      # the plan no longer brakes
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  # no longer allowed (7 m beyond the gap) but not urgent: let go gradually, and never past zero
  assert run(gate, -.1, [car_ahead(distance=52.)], start=40) == 0.
  assert run(gate, -.1, [car_ahead(distance=52.)], 20, start=41) == -.1


def test_new_drive_and_stale_frames_start_from_nothing():
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  assert run(gate, -1.15, [car_ahead()], start=40, drive_id=2) == -1.15
  gate = FarLeadApproach()
  run(gate, -1.15, [car_ahead()], 40)
  # a frame a second late adds no easing: the plan braking harder is passed on in full
  before = gate.easing
  assert run(gate, -1.3, [car_ahead()], start=60) == pytest.approx(-1.3 + before)
  assert gate.easing == pytest.approx(before)
