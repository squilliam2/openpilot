"""SET on the Sonata Hybrid with openpilot longitudinal: the planner holds a dash speed, so SET stores the number on the dash."""
import math

import pytest

from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, V_CRUISE_INITIAL, V_CRUISE_MAX, V_CRUISE_MIN, VCruiseHelper
from openpilot.starpilot.car.tesla.dash_speed import MPH_TO_MS, DashSpeed

ButtonType = car.CarState.ButtonEvent.Type
SONATA = HYUNDAI.HYUNDAI_SONATA_HYBRID


def dash_mph(true_mph):
  """The number this car shows: whole km/h from the cluster (fitted to its messages), in mph as its dash turns them (carstate.py)."""
  return math.floor((math.floor(1.0246 * true_mph * CV.MPH_TO_KPH - .25) + 1) * CV.KPH_TO_MPH)


def state(true_mph, dash=None, *, buttons=(), gas=False):
  dash = dash_mph(true_mph) if dash is None else dash
  cs = car.CarState(vEgo=true_mph * MPH_TO_MS, vEgoCluster=dash * MPH_TO_MS, gasPressed=gas, cruiseState={"available": True})
  cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=pressed) for button, pressed in buttons]
  return cs


def helper(fingerprint=SONATA, *, long=True, pcm=False):
  return VCruiseHelper(car.CarParams(carFingerprint=fingerprint, openpilotLongitudinalControl=long, pcmCruise=pcm))


def press_set(cruise, cs, **kwargs):
  cruise.v_cruise_kph_last = cruise.v_cruise_kph
  cruise.initialize_v_cruise(cs, True, resume=False, **kwargs)
  return cruise.v_cruise_kph


def tap(cruise, button, cs_args, *, is_metric=False, gas=False):
  for pressed in (True, False):
    cruise.update_v_cruise(state(*cs_args, buttons=[(button, pressed)], gas=gas), enabled=True, is_metric=is_metric)
  return cruise.v_cruise_kph


def shown(kph):
  return round(kph * CV.KPH_TO_MPH)


@pytest.fixture
def table(tmp_path):
  return DashSpeed(SONATA, tmp_path / 'dash.json')


def test_set_stores_the_dash_number_and_the_car_keeps_its_speed(table):
  worst = total = count = 0
  for tenth in range(260, 860):
    true = tenth / 10
    cruise = helper()
    press_set(cruise, state(true))
    assert shown(cruise.v_cruise_kph) == dash_mph(true), true
    assert cruise.v_cruise_kph == cruise.v_cruise_cluster_kph
    held = table.planner_target(cruise.v_cruise_kph * CV.KPH_TO_MS) / MPH_TO_MS
    change = held - true
    worst, total, count = max(worst, abs(change)), total + change, count + 1
  assert worst < 1.  # a whole number of km/h, then of mph: nothing more
  assert abs(total / count) < .15


def test_true_speed_would_slow_the_car(table):
  # Route 42 13:00: 75.4 mph, the dash above it. Storing 75 made the car hold 73.5.
  assert table.planner_target(75. * MPH_TO_MS) / MPH_TO_MS < 73.8
  cruise = helper()
  press_set(cruise, state(75.4))
  assert abs(table.planner_target(cruise.v_cruise_kph * CV.KPH_TO_MS) / MPH_TO_MS - 75.4) < .3


def test_plus_minus_and_resume_step_whole_dash_numbers():
  cruise = helper()
  press_set(cruise, state(75.4))
  assert shown(cruise.v_cruise_kph) == 77
  for expected in (78, 79, 80):
    assert shown(tap(cruise, ButtonType.accelCruise, (75.4,))) == expected
  for expected in (79, 78, 77, 76, 75):
    assert shown(tap(cruise, ButtonType.decelCruise, (75.4,))) == expected
  # Cancelled, then RESUME far below: the same number again, not the dash's
  before = cruise.v_cruise_kph
  cruise.update_v_cruise(state(50.), enabled=False, is_metric=False)
  cruise.initialize_v_cruise(state(50.), True, resume=True)
  assert cruise.v_cruise_kph == before
  # and SET there takes the dash
  assert shown(press_set(cruise, state(50.))) == dash_mph(50.)


def test_set_on_the_gas_takes_the_dash_number(table):
  cruise = helper()
  press_set(cruise, state(65.))
  kph = tap(cruise, ButtonType.decelCruise, (75.4,), gas=True)
  assert shown(kph) == dash_mph(75.4) == 77
  assert abs(table.planner_target(kph * CV.KPH_TO_MS) / MPH_TO_MS - 75.4) < .3
  # On the gas but still under the set speed, SET is an ordinary step down
  cruise = helper()
  start = press_set(cruise, state(75.4))
  assert tap(cruise, ButtonType.decelCruise, (60.,), gas=True) == pytest.approx(start - IMPERIAL_INCREMENT)
  # and + on the gas never jumps to the dash number
  cruise = helper()
  start = press_set(cruise, state(65.))
  assert tap(cruise, ButtonType.accelCruise, (75.4,), gas=True) == pytest.approx(start + IMPERIAL_INCREMENT)


def test_kilometres():
  cruise = helper()
  cs = state(75.4)
  cs.vEgoCluster = 124 / 3.6
  assert press_set(cruise, cs, is_metric=True) == 124.
  assert cruise.adjust_v_cruise(ButtonType.accelCruise, cs, True) and cruise.v_cruise_kph == 125.
  assert cruise.adjust_v_cruise(ButtonType.decelCruise, cs, True) and cruise.v_cruise_kph == 124.
  cs.gasPressed, cs.vEgoCluster = True, 126 / 3.6
  assert cruise.adjust_v_cruise(ButtonType.decelCruise, cs, True) and cruise.v_cruise_kph == 126.


@pytest.mark.parametrize('dash', [0., -1., math.nan, math.inf, 60., 80., 200.])
def test_a_missing_or_stuck_dash_speed_falls_back_to_the_true_speed(dash):
  # exactly what SET stored before, and what another car stores
  true = 75.4
  assert press_set(helper(), state(true, dash)) == press_set(helper('HYUNDAI_SONATA'), state(true, dash)) == round(true * MPH_TO_MS * 3.6)
  ours, other = helper(), helper('HYUNDAI_SONATA')
  for cruise in (ours, other):
    press_set(cruise, state(65., 0.))
  assert tap(ours, ButtonType.decelCruise, (true, dash), gas=True) == tap(other, ButtonType.decelCruise, (true, dash), gas=True)


def test_limits_and_the_minimum_speed():
  for true in (0., 3., 12., 22., 24.):
    assert press_set(helper(), state(true)) == V_CRUISE_INITIAL
  assert press_set(helper(), state(30.), initial_speed=80) == 80
  assert press_set(helper(), state(95., 97.)) == V_CRUISE_MAX
  low = helper()
  low.low_speed_on_set = True
  assert shown(press_set(low, state(15., 15.))) == 15
  assert press_set(low, state(0., 0.)) == V_CRUISE_MIN


@pytest.mark.parametrize('fingerprint,long,pcm', [('HYUNDAI_SONATA', True, False), ('HYUNDAI_ELANTRA_2021', True, False),
                                                  ('TESLA_MODEL_3', True, True), ('TESLA_MODEL_Y', True, False),
                                                  ('HONDA_CIVIC', True, False), (SONATA, False, True), (SONATA, True, True), ('', True, False)])
def test_every_other_car_and_stock_cruise_are_unchanged(fingerprint, long, pcm):
  cruise = helper(fingerprint, long=long, pcm=pcm)
  assert not cruise.set_from_dash
  cs = state(75.4, gas=True)
  assert cruise.dash_set_kph(cs, False) is None
  before = cruise.v_cruise_kph
  cruise.initialize_v_cruise(cs, True, resume=False)
  assert cruise.v_cruise_kph == (before if pcm else 121)
  assert type(cruise.v_cruise_kph) is int
  if not pcm:
    cruise.v_cruise_kph = 100.
    assert cruise.adjust_v_cruise(ButtonType.decelCruise, cs, False)
    assert cruise.v_cruise_kph == round(75.4 * MPH_TO_MS * CV.MS_TO_KPH, 1)


def test_speed_limit_adoption_is_unchanged():
  cruise = helper()
  assert cruise.initialize_v_cruise(state(75.4), True, resume=False, slc_target_mps=65 * MPH_TO_MS)
  assert shown(cruise.v_cruise_kph) == 65


def test_closed_loop_with_the_planner(tmp_path, monkeypatch):
  """SET at a true 75.4 mph on a clear road: the car holds its speed, with the file the car itself uses."""
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import road, sonata

  monkeypatch.setenv('STARPILOT_DASH_SPEED_PATH', str(tmp_path / 'dash.json'))
  changes = {}
  for name in ('dash', 'true'):
    cruise = helper()
    press_set(cruise, state(75.4, None if name == 'dash' else 0.))
    speed, accel = 75.4 * MPH_TO_MS, 0.
    planner = LongitudinalPlanner(sonata(), init_v=speed)
    assert planner.dash_speed.learned()
    low = speed
    for i in range(200):
      sm, now = road(i)
      cs, model = sm['carState'], sm['modelV2']
      cs.vEgo, cs.aEgo, cs.vCruise = speed, accel, float(cruise.v_cruise_kph)
      cs.vEgoCluster = dash_mph(speed / MPH_TO_MS) * MPH_TO_MS
      model.velocity.x = [speed] * 33
      model.position.x = [k * speed * .3 for k in range(33)]
      model.action.desiredAcceleration = .5
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      accel += (float(planner.output_a_target) - accel) * .2
      speed += accel * .05
      low = min(low, speed)
    changes[name] = (speed / MPH_TO_MS - 75.4, low / MPH_TO_MS - 75.4)
  assert abs(changes['dash'][0]) < .4 and changes['dash'][1] > -.4
  assert changes['true'][0] < -1.3  # what every SET did before
