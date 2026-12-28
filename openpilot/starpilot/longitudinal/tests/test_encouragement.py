import json
from types import SimpleNamespace
from pathlib import Path
from typing import TypedDict
from unittest.mock import patch, Mock

import pytest

from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.toyota.interface import CarInterface as ToyotaInterface
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.cruise_ceiling import CruiseCeiling, CurveCeiling
from openpilot.starpilot.longitudinal.encouragement import (BOOST_RATE, DEFAULT_TUNE, Encouragement, MAX_BOOST,
                                                           FAST_RECOVERY_EXTRA_ACCEL, FAST_RECOVERY_EXTRA_RATE,
                                                           HELP_RELEASE_RATE, MIN_STEADY_HESITATION_GAP, SOURCES,
                                                           SONATA_HYBRID_TUNE, STEADY_TAPER_RANGE,
                                                           NudgePreferences, SETTLE_SECONDS, converge_tune, lead_recovery_speed,
                                                           receding_lead, stock_tune)
import openpilot.starpilot.longitudinal.encouragement as encouragement_module
from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import Frame, NOW
from openpilot.starpilot.longitudinal.tests.test_cruise_ceiling import ACTIVE


class PlannerOptions(TypedDict, total=False):
  curve_ceiling: CurveCeiling
  cruise_ceiling: CruiseCeiling
  traffic_mode: bool | None


def configure_sonata_dash(monkeypatch, tmp_path, seeded):
  # An unset test path starts with empty bands. A fresh file path exercises the production seed.
  if seeded:
    monkeypatch.setenv('STARPILOT_DASH_SPEED_PATH', str(tmp_path / 'dash.json'))
  else:
    monkeypatch.delenv('STARPILOT_DASH_SPEED_PATH', raising=False)


def sonata_selection(target_mps):
  # Independently evaluate the 2022 Hybrid's initial cluster calibration in its linear range.
  # The intercept is in mph. The result is the dash selection in m/s before conversion to vCruise.
  return 1.0263 * target_mps - .407 * .44704


def frame(tick):
  sm = Frame()
  now = NOW + tick * 50_000_000
  sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
  sm['selfdriveState'].experimentalMode = True
  sm['selfdriveState'].personality = "relaxed"
  sm.freq_ok = dict.fromkeys(sm, True)
  sm['modelV2'].action.desiredAcceleration = 0.
  sm['modelV2'].action.shouldStop = False
  sm['radarState'].leadOne.present = sm['radarState'].leadTwo.present = False
  return sm, now


def cp():
  return HondaInterface.get_non_essential_params(HONDA.HONDA_CIVIC)


def step(owner, tick, *, observed_accel=None, **changes):
  sm, now = frame(tick)
  if observed_accel is not None:
    sm['carState'].aEgo = observed_accel
  args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 27., 'model_accel': 0.,
              'mpc_accel': .8, 'cruise_accel': .8, 'lateral_accel': 0., 'blocked': False}
  args.update(changes)
  return owner.update(sm, cp(), **args)


@pytest.mark.parametrize('model_accel,observed_accel', [(0., .35), (.4, .4), (.7, .7)])
def test_normal_recovery_receives_no_extra_acceleration(model_accel, observed_accel):
  owner = Encouragement()
  for tick in range(240):
    assert step(owner, tick, model_accel=model_accel, observed_accel=observed_accel) == model_accel
    assert owner.boost == 0.


def test_minor_deficit_and_short_hesitation_do_not_trigger():
  owner = Encouragement()
  for tick in range(120):
    assert step(owner, tick, target_speed=20.8) == 0.
  for tick in range(120, 140):
    assert step(owner, tick) == 0.
  assert step(owner, 140, observed_accel=.7) == 0.
  assert owner.clear_seconds == owner.boost == 0.
  for tick in range(141, 161):
    assert step(owner, tick) == 0.


def test_persistent_weak_recovery_gets_help_within_four_seconds():
  owner = Encouragement()
  values = [step(owner, tick, observed_accel=.2, model_accel=.2) for tick in range(80)]
  assert values[:20] == [.2] * 20
  assert values[-1] == pytest.approx(MAX_BOOST)
  assert max(b - a for a, b in zip(values, values[1:], strict=False)) <= BOOST_RATE * .05 + 1e-9


@pytest.mark.parametrize('factory,car', [(HondaInterface, HONDA.HONDA_CIVIC),
                                       (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                       (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_native_planner_helps_weak_clear_road_recovery_toward_set_speed(factory, car):
  params = factory.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(params, init_v=20.)
  outputs = []
  for tick in range(80):
    sm, now = frame(tick)
    sm['carState'].aEgo = .2
    sm['carState'].vCruise = 22.24 * 3.6
    sm['modelV2'].action.desiredAcceleration = .2
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    assert planner.output_a_target <= planner.a_cruise + 1e-6
    assert not planner.output_should_stop
    outputs.append(planner.output_a_target)
  assert outputs[-1] >= .5
  for tick in range(80, 82):
    sm, now = frame(tick)
    sm['carState'].aEgo = .2
    sm['carState'].vCruise = 22.24 * 3.6
    sm['modelV2'].action.desiredAcceleration = .2
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
  assert planner.encouragement.boost == pytest.approx(MAX_BOOST)


def test_extra_boost_telemetry_counts_only_the_acceleration_left_after_arbitration():
  params = cp()
  params.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(params, init_v=20.)
  for tick in range(80):
    sm, now = frame(tick)
    sm['carState'].vCruise = 27. * 3.6
    sm['modelV2'].action.desiredAcceleration = .2
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
  assert planner.extra_boost_mps2 == pytest.approx(planner.output_a_target - .2)
  assert planner.extra_boost_mps2 > .1
  planner.max_accel_override = .2
  sm, now = frame(81)
  sm['carState'].vCruise = 27. * 3.6
  sm['modelV2'].action.desiredAcceleration = .2
  planner.update(sm, now_ns=now, experimental_speed_nudge=True)
  assert planner.encouragement.boost > 0.
  assert planner.extra_boost_mps2 == 0.
  assert planner.output_a_target == pytest.approx(.2)


def test_relaxed_scale_respects_planner_ceilings():
  owner = Encouragement()
  for tick in range(120):
    step(owner, tick)
  assert step(owner, 120, scale=2.0, mpc_accel=.8, cruise_accel=1.) == pytest.approx(.8)
  assert step(owner, 121, scale=2.0, mpc_accel=2., cruise_accel=1.5) == pytest.approx(2 * MAX_BOOST)
  assert step(owner, 122, scale=0.0, model_accel=.2) == pytest.approx(.2)


def test_started_recovery_keeps_building_assistance_past_weak_acceleration():
  owner = Encouragement()
  for tick in range(60):
    step(owner, tick, model_accel=.2, observed_accel=.2)
  assert .2 < owner.boost < MAX_BOOST
  for tick in range(60, 100):
    step(owner, tick, model_accel=.2, observed_accel=.4)
  assert owner.boost == pytest.approx(MAX_BOOST)


def test_recovery_floor_does_not_stack_on_model_acceleration():
  owner = Encouragement()
  for tick in range(250):
    step(owner, tick)
  assert owner.boost == pytest.approx(MAX_BOOST)
  assert step(owner, 250, model_accel=.2) == pytest.approx(MAX_BOOST)
  assert step(owner, 251, model_accel=.7, observed_accel=.4) == pytest.approx(.7)
  assert step(owner, 252, mpc_accel=.25) == pytest.approx(.25)
  assert step(owner, 253, cruise_accel=.2) == pytest.approx(.2)


@pytest.mark.parametrize('factory,car', [(HondaInterface, HONDA.HONDA_CIVIC),
                                       (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                       (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_native_planner_normal_acceleration_is_unchanged(factory, car):
  params = factory.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  original, current = (LongitudinalPlanner(params, init_v=20.) for _ in range(2))
  for tick in range(160):
    sm, now = frame(tick)
    sm['carState'].aEgo = .4
    sm['modelV2'].action.desiredAcceleration = .4
    with patch.object(original.encouragement, 'update', side_effect=lambda *a, **kw: kw['model_accel']):
      original.update(sm, now_ns=now, experimental_speed_nudge=True)
    current.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert current.output_a_target == original.output_a_target
    assert current.output_should_stop == original.output_should_stop
    assert current.encouragement.boost == 0.


def test_ramp_settling_bound_and_near_target_taper():
  owner = Encouragement()
  values = [step(owner, tick) for tick in range(250)]
  settling_ticks = int(SETTLE_SECONDS / .05) - 1
  assert values[:settling_ticks] == [0.] * settling_ticks
  assert values[-1] == pytest.approx(MAX_BOOST)
  assert all(0 <= b - a <= BOOST_RATE * .05 + 1e-9 for a, b in zip(values, values[1:], strict=False))
  assert step(owner, 250, target_speed=20.3) == pytest.approx(MAX_BOOST / 18.)
  assert step(owner, 251, target_speed=20.) == 0.
  assert owner.boost == 0.


@pytest.mark.parametrize('field', ['blocked', 'negative', 'curve', 'stale', 'future', 'invalid', 'dead', 'frequency',
                                  'missing', 'radar_fault', 'lead1', 'lead2', 'stop', 'brake', 'gas', 'force', 'off', 'standard',
                                  'standstill', 'nan', 'duplicate', 'drive'])
def test_immediate_withdrawal_and_fresh_ramp(field):
  owner = Encouragement()
  for tick in range(90):
    step(owner, tick)
  assert owner.boost > 0
  sm, now = frame(90)
  args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 27., 'model_accel': 0.,
              'mpc_accel': .8, 'cruise_accel': .8, 'lateral_accel': 0., 'blocked': False}
  if field == 'blocked':
    args['blocked'] = True
  if field == 'negative':
    args['model_accel'] = -.001
  if field == 'curve':
    args['lateral_accel'] = .5
  if field == 'stale':
    sm.logMonoTime['modelV2'] = now - 250_000_001
  if field == 'future':
    sm.logMonoTime['radarState'] = now + 1
  if field == 'invalid':
    sm.valid['carState'] = False
  if field == 'dead':
    sm.alive['radarState'] = False
  if field == 'frequency':
    sm.freq_ok = {'modelV2': False}
  if field == 'missing':
    del sm.logMonoTime['carState']
  if field == 'radar_fault':
    sm['radarState'].radarErrors.radarFault = True
  if field == 'lead1':
    sm['radarState'].leadOne.present = True
  if field == 'lead2':
    sm['radarState'].leadTwo.present = True
  if field == 'stop':
    sm['modelV2'].action.shouldStop = True
  if field == 'brake':
    sm['carState'].brakePressed = True
  if field == 'gas':
    sm['carState'].gasPressed = True
  if field == 'force':
    sm['controlsState'].forceDecel = True
  if field == 'off':
    sm['carControl'].longActive = False
  if field == 'standard':
    sm['selfdriveState'].experimentalMode = False
  if field == 'standstill':
    sm['carState'].standstill = True
  if field == 'nan':
    args['target_speed'] = float('nan')
  if field == 'duplicate':
    sm.logMonoTime['modelV2'] = owner.last_model_ns
  if field == 'drive':
    args['drive_id'] = 2
  assert owner.update(sm, cp(), **args) == args['model_accel']
  assert owner.boost == 0.
  assert step(owner, 91) == 0.


@pytest.mark.parametrize('source', SOURCES)
def test_each_input_must_be_fresh(source):
  owner = Encouragement()
  for tick in range(90):
    step(owner, tick)
  sm, now = frame(90)
  sm.logMonoTime[source] = now - 250_000_001
  assert owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=27., model_accel=0.,
                      mpc_accel=.8, cruise_accel=.8, lateral_accel=0., blocked=False) == 0.


@pytest.mark.parametrize('factory,car', [(HondaInterface, HONDA.HONDA_CIVIC),
                                       (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                       (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_real_native_planner_clear_road_across_families(factory, car):
  params = factory.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  original, current = (LongitudinalPlanner(params, init_v=20.) for _ in range(2))
  for tick in range(120):
    sm, now = frame(tick)
    with patch.object(original.encouragement, 'update', side_effect=lambda *a, **kw: kw['model_accel']):
      original.update(sm, now_ns=now, experimental_speed_nudge=True)
    current.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert current.mpc.solution_status == original.mpc.solution_status == 0
    assert current.output_a_target >= original.output_a_target
    assert current.output_a_target <= current.a_cruise + 1e-6
    assert current.output_a_target - original.output_a_target <= MAX_BOOST + 1e-6
  assert current.output_a_target > original.output_a_target + .05


@pytest.mark.parametrize('case', ['model_brake', 'stop', 'lead1', 'lead2', 'curve', 'slc', 'turn', 'force',
                                 'throttle', 'standard', 'brake', 'gas', 'stale', 'traffic'])
def test_native_planner_limits_and_immediate_withdrawal(case):
  original, current = (LongitudinalPlanner(cp(), init_v=20.) for _ in range(2))
  for tick in range(100):
    sm, now = frame(tick)
    options: PlannerOptions = {}
    if tick == 90:
      original.output_a_target = current.output_a_target
      original.a_cruise = current.a_cruise
    if tick >= 90:
      if case == 'model_brake':
        sm['modelV2'].action.desiredAcceleration = -.01
      if case == 'stop':
        sm['modelV2'].action.shouldStop = True
      if case in ('lead1', 'lead2'):
        lead = sm['radarState'].leadOne if case == 'lead1' else sm['radarState'].leadTwo
        lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 35., 15., 15., -5.
      if case == 'curve':
        options['curve_ceiling'] = CurveCeiling(19., sm.logMonoTime['modelV2'])
      if case == 'slc':
        options['cruise_ceiling'] = CruiseCeiling(19., ACTIVE)
      if case == 'turn':
        sm['carState'].steeringAngleDeg = 20.
      if case == 'force':
        sm['controlsState'].forceDecel = True
      if case == 'throttle':
        sm['modelV2'].meta.disengagePredictions.gasPressProbs = [0.] * 6
      if case == 'standard':
        sm['selfdriveState'].experimentalMode = False
      if case == 'brake':
        sm['carState'].brakePressed = True
      if case == 'gas':
        sm['carState'].gasPressed = True
      if case == 'stale':
        sm.logMonoTime['modelV2'] = now - 250_000_001
      if case == 'traffic':
        options['traffic_mode'] = None
    with patch.object(original.encouragement, 'update', side_effect=lambda *a, **kw: kw['model_accel']):
      original.update(sm, now_ns=now, experimental_speed_nudge=True, **options)
    current.update(sm, now_ns=now, experimental_speed_nudge=True, **options)
    assert current.mpc.solution_status == original.mpc.solution_status == 0
    if tick >= 90:
      assert current.output_a_target <= original.output_a_target + 1e-6
      assert current.encouragement.boost == 0.
      assert current.output_should_stop == original.output_should_stop


@pytest.mark.parametrize('factory,car', [(HondaInterface, HONDA.HONDA_CIVIC),
                                       (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                       (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_native_planner_override_release_uses_higher_request_without_stacking(factory, car):
  params = factory.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(params, init_v=20.)
  for tick in range(220):
    sm, now = frame(tick)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
  assert planner.encouragement.boost == pytest.approx(MAX_BOOST)
  for tick in range(220, 260):
    sm, now = frame(tick)
    sm['carState'].gasPressed = True
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.encouragement.boost == 0.
  assert planner.accel_boost.total_boost == pytest.approx(.05)
  for tick in range(260, 480):
    sm, now = frame(tick)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    assert planner.accel_boost.total_boost == pytest.approx(.05)
    assert planner.output_a_target <= max(.05, planner.encouragement.boost) + 1e-6
    assert planner.output_a_target <= planner.a_cruise + 1e-6
  assert planner.encouragement.boost == pytest.approx(MAX_BOOST)
  assert planner.output_a_target == pytest.approx(MAX_BOOST, abs=.01)
  sm, now = frame(480)
  sm['selfdriveState'].enabled = False
  planner.update(sm, now_ns=now, experimental_speed_nudge=True)
  assert planner.accel_boost.total_boost == planner.encouragement.boost == 0.


def test_traffic_boost_uses_clear_road_gates_with_relaxed_nudge_off():
  planner = LongitudinalPlanner(cp(), init_v=20.)
  planner.personality_boost_scale = 2.
  for tick in range(200):
    sm, now = frame(tick)
    planner.update(sm, now_ns=now, traffic_mode=True, experimental_speed_nudge=False)
    assert planner.output_a_target <= planner.a_cruise + 1e-6
  assert planner.mpc.solution_status == 0
  assert .6 < planner.output_a_target <= 2 * MAX_BOOST + 1e-6
  sm, now = frame(200)
  lead = sm['radarState'].leadOne
  lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 35., 15., 15., -5.
  planner.update(sm, now_ns=now, traffic_mode=True, experimental_speed_nudge=False)
  assert planner.encouragement.boost == 0.


def test_native_planner_preserves_manual_override_input_and_boost():
  planner = LongitudinalPlanner(cp(), init_v=20.)
  for tick in range(120):
    sm, now = frame(tick)
    with patch.object(planner.accel_boost, 'update', wraps=planner.accel_boost.update) as manual:
      planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert manual.call_args.args[1] == 0.
  assert planner.encouragement.boost > 0.
  assert planner.accel_boost.boost_eligible
  for tick in range(120, 160):
    sm, now = frame(tick)
    sm['carState'].gasPressed = True
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.encouragement.boost == 0.
  assert planner.accel_boost.total_boost == pytest.approx(.05)


@pytest.mark.parametrize('factory,car', [(HondaInterface, HONDA.HONDA_CIVIC),
                                       (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                       (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_native_planner_reaches_clear_road_boost_plateau(factory, car):
  params = factory.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(params, init_v=20.)
  for tick in range(220):
    sm, now = frame(tick)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    assert planner.output_a_target <= planner.a_cruise + 1e-6
  assert planner.encouragement.boost == pytest.approx(MAX_BOOST)
  assert planner.output_a_target == pytest.approx(MAX_BOOST, abs=.01)


@pytest.mark.parametrize('factory,car', [(HondaInterface, HONDA.HONDA_CIVIC),
                                       (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                       (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_native_planner_recovers_despite_recorded_acceleration_noise(factory, car):
  tape = json.loads((Path(__file__).parent / 'fixtures' / 'encouragement_clear_road_noise.json').read_text())
  params = factory.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(params, init_v=tape['rows'][0][0])
  maximum_boost = maximum_extra = 0.
  for tick in range(40):
    sm, now = frame(tick)
    sm['carState'].vEgo = tape['rows'][0][0]
    sm['modelV2'].action.desiredAcceleration = -.1
    planner.update(sm, now_ns=now, curve_ceiling=CurveCeiling(20., sm.logMonoTime['modelV2']))
    assert planner.encouragement.boost == 0.
    assert planner.output_a_target <= planner.a_cruise + 1e-6
  for offset, (speed, accel, model_accel, set_kph, experimental) in enumerate(tape['rows']):
    sm, now = frame(offset + 40)
    sm['carState'].vEgo, sm['carState'].aEgo, sm['carState'].vCruise = speed, accel, set_kph
    sm['selfdriveState'].experimentalMode = experimental
    sm['modelV2'].action.desiredAcceleration = model_accel
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    assert planner.output_a_target <= planner.a_cruise + 1e-6
    assert not planner.output_should_stop
    maximum_boost = max(maximum_boost, planner.encouragement.boost)
    maximum_extra = max(maximum_extra, planner.output_a_target - model_accel)
  assert maximum_boost > .1
  assert maximum_extra > .05


@pytest.mark.parametrize('raw,readable,enabled', [(None, True, False), (b'1', True, True), (b'0', True, False),
                                               (b'true', True, False), (None, False, False)])
def test_speed_nudge_preference_defaults_off_and_rejects_invalid_sources(raw, readable, enabled):
  with patch('openpilot.starpilot.longitudinal.encouragement.read_saved', return_value=(raw, readable)) as read:
    preferences = NudgePreferences(Mock(get_default_value=lambda _: 100.))
    assert preferences.sample(1_000_000_000) is enabled
    assert preferences.sample(1_500_000_000) is enabled
    assert read.call_count == 9
    assert preferences.gentle_curve_slowdown is (readable and raw in (None, b"1"))
    read.return_value = (b'0', True)
    assert not preferences.sample(2_000_000_000)
    assert read.call_count == 18
    assert not preferences.gentle_curve_slowdown
    read.return_value = (b'1', True)
    assert preferences.sample(500_000_000)
    assert read.call_count == 27
    assert preferences.gentle_curve_slowdown


@pytest.mark.parametrize('factory,car', [(HondaInterface, HONDA.HONDA_CIVIC),
                                       (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                       (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_native_planner_speed_nudge_off_removes_entire_automatic_floor(factory, car):
  params = factory.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(params, init_v=20.)
  for tick in range(220):
    sm, now = frame(tick)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
  assert planner.encouragement.boost > 0.
  for tick in range(220, 300):
    sm, now = frame(tick)
    planner.update(sm, now_ns=now, experimental_speed_nudge=False)
    assert planner.encouragement.boost == 0.
    assert planner.output_a_target == 0.
  for tick in range(300, 520):
    sm, now = frame(tick)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
  assert planner.encouragement.boost == pytest.approx(MAX_BOOST)


@pytest.mark.parametrize('host', [None, object()])
def test_plannerd_forwards_speed_nudge_choice_through_both_curve_paths(host):
  from openpilot.selfdrive.controls.plannerd import update_curve_frame
  planner = Mock()
  sm, now = frame(1)
  with patch('openpilot.selfdrive.controls.plannerd.confirm_curve_frame'):
    update_curve_frame(planner, sm, cp(), now, host=host, experimental_speed_nudge=False)
  assert planner.update.call_args.kwargs['experimental_speed_nudge'] is False


@pytest.mark.parametrize('personality,traffic', [('relaxed', False), ('standard', False), ('aggressive', False), ('relaxed', True)])
@pytest.mark.parametrize('scale', [0.0, .5, 1.0])
def test_opt_in_convergence_uses_each_profile_strength(personality, traffic, scale):
  current, off = (LongitudinalPlanner(cp(), init_v=20.) for _ in range(2))
  current.personality_boost_scale = off.personality_boost_scale = scale
  for tick in range(120):
    sm, now = frame(tick)
    sm['selfdriveState'].personality = personality
    sm['carState'].steeringAngleDeg = 6.0
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 85., 28., 28., 8.
    current.update(sm, now_ns=now, traffic_mode=traffic, experimental_speed_nudge=True)
    off.update(sm, now_ns=now, traffic_mode=traffic, experimental_speed_nudge=False)
  assert current.mpc.solution_status == off.mpc.solution_status == 0
  assert current.output_a_target <= current.a_cruise + 1e-6
  if scale:
    assert current.output_a_target > off.output_a_target + .05
    assert current.output_a_target <= MAX_BOOST * scale + 1e-6
  else:
    assert current.output_a_target == off.output_a_target
    assert current.encouragement.boost == 0.


@pytest.mark.parametrize('personality,default_strength', [('relaxed', 0.0), ('standard', 0.5), ('aggressive', 1.0)])
def test_normalized_boost_preserves_default_and_shares_aggressive_reference(personality, default_strength):
  from openpilot.selfdrive.controls.lib.personality_accel_boost import PersonalityAccelBoost

  legacy, normalized, shared, aggressive = (PersonalityAccelBoost() for _ in range(4))
  for tick in range(100):
    sm, _ = frame(tick)
    sm['selfdriveState'].personality = personality
    sm['carState'].vEgo = 20.0
    sm['modelV2'].position.x = [0.0, 220.0]
    sm['modelV2'].position.t = [0.0, 10.0]
    assert normalized.update(sm, .2, 0.0, strength=default_strength) == pytest.approx(legacy.update(sm, .2, 0.0))
    result = shared.update(sm, .2, 0.0, strength=1.0)
    sm['selfdriveState'].personality = 'aggressive'
    assert result == pytest.approx(aggressive.update(sm, .2, 0.0))
    assert result > .2


@pytest.mark.parametrize('field,value', [('vRel', -.01), ('vLead', 26.0), ('aLeadK', -.4), ('dRel', 20.)])
def test_convergence_withdraws_immediately_when_either_lead_binds(field, value):
  owner = Encouragement()
  for tick in range(100):
    step(owner, tick, converge=True, follow_seconds=1.5, lateral_accel=1.6)
  assert owner.boost > 0.
  sm, now = frame(100)
  lead = sm['radarState'].leadTwo
  lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 80., 29., 29., 9.
  setattr(lead, field, value)
  assert owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=27., model_accel=0.,
                      mpc_accel=.8, cruise_accel=.8, lateral_accel=1.6, blocked=False,
                      converge=True, follow_seconds=1.5) == 0.
  assert owner.boost == 0.


@pytest.mark.parametrize('model_accel,pause_ticks,converge,retain', [
  (-.01, 4, True, True),
  (-.01, 10, True, True),
  (-.01, 11, True, False),
  (-.03, 1, True, False),
  (-.01, 4, False, False),
])
def test_extra_boost_respects_deceleration_and_recovers_after_a_brief_model_dip(model_accel, pause_ticks, converge, retain):
  owner = Encouragement()
  for tick in range(85):
    step(owner, tick, converge=converge, model_accel=.03)
  assert owner.boost > 0.

  for tick in range(85, 85 + pause_ticks):
    assert step(owner, tick, converge=converge, model_accel=model_accel) == model_accel
    assert owner.boost == 0.

  first = 85 + pause_ticks
  values = [step(owner, tick, converge=converge, model_accel=.03) for tick in range(first, first + 8)]
  assert values[0] == .03
  assert (values[-1] > .03) is retain
  assert all(b - a <= BOOST_RATE * .05 + 1e-9 for a, b in zip(values, values[1:], strict=False))


@pytest.mark.parametrize('condition', ['steady', 'slowing', 'curve', 'lead', 'stop', 'strong_braking', 'speed_cap',
                                       'speed_cap_lead', 'speed_cap_near', 'speed_cap_coast', 'speed_cap_slowing',
                                       'speed_cap_braking', 'speed_cap_gentle_curve', 'speed_cap_tight_curve', 'speed_cap_off', 'off'])
def test_extra_boost_qualifies_model_coasting_against_the_road_forecast(condition):
  params = HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
  params.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(params, init_v=20.)
  for tick in range(100):
    sm, now = frame(tick)
    sm['carState'].vCruise = 27. * 3.6
    sm['carState'].aEgo = .08
    model = sm['modelV2']
    model.velocity.x = [20. - i * .08 for i in range(33)] if condition in ('slowing', 'speed_cap_slowing') else [20.] * 33
    yaw_rate = {'curve': .05, 'speed_cap_gentle_curve': .0525, 'speed_cap_tight_curve': .065}.get(condition, .001)
    model.orientationRate.z = [yaw_rate] * 33
    if condition in ('strong_braking', 'speed_cap_braking'):
      model.action.desiredAcceleration = -.25
    elif condition in ('speed_cap_coast', 'speed_cap_slowing', 'speed_cap_off'):
      model.action.desiredAcceleration = -.21
    else:
      model.action.desiredAcceleration = -.04
    model.action.shouldStop = condition == 'stop'
    if condition in ('lead', 'speed_cap_lead'):
      lead = sm['radarState'].leadOne
      lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 20., 17., 17., -3.
    ceiling = CruiseCeiling(20.1 if condition == 'speed_cap_near' else 23., ACTIVE) if condition.startswith('speed_cap') else None
    planner.update(sm, now_ns=now, cruise_ceiling=ceiling, experimental_speed_nudge=condition not in ('off', 'speed_cap_off'))
    assert planner.output_a_target <= planner.a_cruise + 1e-6
  if condition in ('steady', 'speed_cap', 'speed_cap_coast', 'speed_cap_gentle_curve'):
    assert planner.output_a_target >= .5
  else:
    assert planner.encouragement.boost == 0.
    assert planner.output_a_target <= 0.
  if condition == 'stop':
    assert planner.output_should_stop


@pytest.mark.parametrize('gap,recovers_early', [(1.7, False), (1.9, True), (2.5, True)])
def test_extra_boost_shortens_steady_road_coast_at_moderate_speed_gap(gap, recovers_early):
  owner = Encouragement()
  params = cp()
  for tick in range(25):
    sm, now = frame(tick)
    sm['carState'].aEgo = 0.
    model = sm['modelV2']
    model.velocity.x = [20.] * 33
    model.orientationRate.z = [.001] * 33
    output = owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=20. + gap,
                          model_accel=-.08, mpc_accel=.8, cruise_accel=.8, lateral_accel=0.,
                          blocked=False, converge=True, uncapped=True)
    assert output <= .8
  assert (output > 0.) is recovers_early


@pytest.mark.parametrize("delta", [-.4, 0., 5.])
def test_fast_recovery_requires_leads_pulling_away(delta):
  owner = Encouragement()
  previous = .05
  for tick in range(80):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = 17., .08
    sm['modelV2'].velocity.x = [17.] * 33
    sm['modelV2'].orientationRate.z = [.001] * 33
    for lead, relative in ((sm['radarState'].leadOne, 5.), (sm['radarState'].leadTwo, delta)):
      lead.present, lead.dRel, lead.vRel, lead.aLeadK = True, 96., relative, 0.
      lead.vLead = lead.vLeadK = 17. + relative
    output = owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=34.,
                          model_accel=.05, mpc_accel=1.2, cruise_accel=1.2, lateral_accel=0.,
                          blocked=False, converge=True, uncapped=True, follow_seconds=1.5)
    if delta <= 0.:
      assert output - previous <= BOOST_RATE * .05 + 1e-9
    previous = output
  assert output == pytest.approx(MAX_BOOST if delta <= 0. else 1.)


def test_extra_boost_recovers_large_clear_road_gaps_faster():
  owner = Encouragement()
  for tick in range(125):
    sm, now = frame(tick)
    sm['carState'].aEgo = .5 if tick > 65 else .08
    model = sm['modelV2']
    model.velocity.x = [20.] * 33
    model.orientationRate.z = [.001] * 33
    output = owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=24.,
                          model_accel=.05, mpc_accel=1.2, cruise_accel=1.2, lateral_accel=0.,
                          blocked=False, converge=True, uncapped=True)
  assert .9 <= output <= 1.0

  lead = sm['radarState'].leadOne
  lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 90., 17., 17., -3.
  for service in sm.logMonoTime:
    sm.logMonoTime[service] += 50_000_000
  output = owner.update(sm, cp(), now_ns=now + 50_000_000, drive_id=1, dt=.05, target_speed=24.,
                        model_accel=.05, mpc_accel=1.2, cruise_accel=1.2, lateral_accel=0.,
                        blocked=False, converge=True, uncapped=True)
  assert output == .05


@pytest.mark.parametrize('distance, lead_speed, lead_accel, secondary_close, eligible', [
  (125., 16., 0., False, True),
  (55., 16., 0., False, False),
  (75., 12., 0., False, False),
  (125., 0., 0., False, False),
  (125., 16., -.4, False, False),
  (125., 16., 0., True, False),
])
@pytest.mark.parametrize('slc_limited', [False, True])
def test_distant_lead_does_not_cancel_speed_recovery(distance, lead_speed, lead_accel, secondary_close, eligible, slc_limited):
  owner = Encouragement()
  for tick in range(100):
    sm, now = frame(tick)
    sm['carState'].aEgo = .08
    model = sm['modelV2']
    model.velocity.x = [20.] * 33
    model.orientationRate.z = [.001] * 33
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel = True, distance
    lead.vLead, lead.vLeadK, lead.vRel, lead.aLeadK = lead_speed, lead_speed, lead_speed - 20., lead_accel
    if secondary_close:
      other = sm['radarState'].leadTwo
      other.present, other.dRel, other.vLead, other.vLeadK, other.vRel = True, 18., 18., 18., -2.
    output = owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=22.3,
                          model_accel=-.06, mpc_accel=.45, cruise_accel=.5, lateral_accel=0.,
                          blocked=False, converge=True, follow_seconds=1.5, uncapped=not slc_limited, slc_limited=slc_limited)
  assert output == pytest.approx(.45 if eligible else -.06)

@pytest.mark.parametrize('gap, pitch, forecast_drop, clear_road, expect_boost', [
  (.84, 0., 0., True, True),
  (.6, 0., 0., True, False),
  (4., .055, .7, True, True),
  (4., 0., .7, True, False),
  (4., .055, .7, False, False),
])
def test_extra_boost_recovers_small_speed_gaps_and_gentle_grade_coasting(gap, pitch, forecast_drop, clear_road, expect_boost):
  owner = Encouragement()
  for tick in range(100):
    sm, now = frame(tick)
    sm['carControl'].orientationNED = [0., pitch, 0.]
    model = sm['modelV2']
    model.velocity.x = [20. - min(i / 20, 1.) * forecast_drop for i in range(33)]
    model.orientationRate.z = [.002 if clear_road else .05] * 33
    target = owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=20. + gap, model_accel=-.07,
                          mpc_accel=.5, cruise_accel=.9, lateral_accel=.2, blocked=False, converge=True, uncapped=True)
    assert target <= .5
  assert (target > .08) is expect_boost


@pytest.mark.parametrize('interrupt', ['set_speed', 'lead', 'curve', 'braking', 'pedal', 'capped'])
def test_active_extra_boost_tapers_below_its_start_gap(interrupt):
  owner = Encouragement()
  params = cp()
  def at_gap(tick, gap, block=None):
    sm, now = frame(tick)
    sm['carState'].vEgo = 20.
    sm['modelV2'].velocity.x = [20.] * 33
    sm['modelV2'].orientationRate.z = [.05 if block == 'curve' else .001] * 33
    sm['carState'].gasPressed = block == 'pedal'
    lead = sm['radarState'].leadOne
    if block == 'lead':
      lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 20., 17., 17., -3.
    decel = -.25 if block == 'braking' else -.04
    return owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=20. + gap,
                        model_accel=decel, mpc_accel=.8, cruise_accel=.8, lateral_accel=0.,
                        blocked=False, converge=True, uncapped=block != 'capped')

  for tick in range(90):
    far = at_gap(tick, .9)
  stored = owner.boost
  near = at_gap(90, .65)
  closer = at_gap(91, .35)
  assert far > near > closer > 0.
  assert owner.boost == stored
  assert at_gap(92, .1 if interrupt == 'set_speed' else .35, interrupt) <= 0.
  assert owner.boost == 0.


@pytest.mark.parametrize('distance, lead_speed, expect_boost', [(70., 32.9, True), (59., 32.9, False), (70., 29., False)])
def test_extra_boost_can_partially_recover_behind_a_distant_lead(distance, lead_speed, expect_boost):
  owner = Encouragement()
  for tick in range(100):
    sm, now = frame(tick)
    sm['carState'].vEgo = 33.
    model = sm['modelV2']
    model.velocity.x = [33.] * 33
    model.orientationRate.z = [.002] * 33
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel, lead.vLead, lead.vLeadK = True, distance, lead_speed, lead_speed
    lead.vRel, lead.aLeadK = lead_speed - 33., 0.
    output = owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=35.5, model_accel=.02,
                          mpc_accel=.4, cruise_accel=.9, lateral_accel=.2, blocked=False, converge=True,
                          follow_seconds=1.25, uncapped=True)
    assert output <= .4
  assert (output > .08) is expect_boost


@pytest.mark.parametrize('restriction', [None, 'close_second', 'closing', 'braking', 'off'])
def test_slc_coasting_recovers_toward_opening_lead_speed(restriction):
  owner, params = Encouragement(), cp()
  for tick in range(80):
    sm, now = frame(tick)
    sm['carState'].vEgo = 16.9
    sm['carState'].aEgo = .02
    sm['modelV2'].velocity.x = [16.9] * 33
    sm['modelV2'].orientationRate.z = [.01] * 33
    radar = sm['radarState']
    lead = radar.leadOne
    lead.present, lead.dRel = True, 47.
    lead.vLead, lead.vLeadK, lead.vRel, lead.aLeadK = 18.9, 18.6, 2., 0.
    assert lead_recovery_speed(lead, 16.9, 19.2, 1.25) == pytest.approx(18.6)
    if restriction == 'close_second':
      radar.leadTwo.present, radar.leadTwo.dRel = True, 22.
      radar.leadTwo.vLead = radar.leadTwo.vLeadK = 15.9
      radar.leadTwo.vRel = -1.
    if restriction == 'closing':
      lead.vRel = -.15
    if restriction == 'braking':
      lead.aLeadK = -.5
    target = owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=19.2,
                          model_accel=-.06, mpc_accel=.35, cruise_accel=.5, lateral_accel=.1,
                          blocked=False, converge=restriction != 'off', follow_seconds=1.25, slc_limited=True)
    assert target <= .35
  assert target == pytest.approx(.35 if restriction is None else -.06)


@pytest.mark.parametrize('restriction', [None, 'no_pedal', 'sharp_bend', 'model_stop', 'off'])
def test_bolt_manual_set_speed_recovers_through_a_gentle_bend(restriction):
  from opendbc.car.gm.tests.test_bolt_pedal import params as bolt_params
  from opendbc.car.gm.values import CAR

  owner = Encouragement()
  params = bolt_params(CAR.CHEVROLET_BOLT_CC_2018_2021, pedal=restriction != 'no_pedal', camera=True)
  for tick in range(90):
    sm, now = frame(tick)
    sm['carState'].vEgo = 11.1
    sm['carState'].aEgo = .02
    model = sm['modelV2']
    model.velocity.x = [11.1] * 33
    model.orientationRate.z = [.12 if restriction == 'sharp_bend' else .09] * 33
    model.action.shouldStop = restriction == 'model_stop'
    target = owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=15.6,
                          model_accel=-.06, mpc_accel=.5, cruise_accel=.6, lateral_accel=1.02,
                          blocked=False, converge=restriction != 'off', uncapped=True)
    assert target <= .5
  assert target == pytest.approx(.5 if restriction is None else -.06)


@pytest.mark.parametrize('restriction', [None, 'off', 'sharp_bend', 'steering', 'slowing', 'stop', 'lead'])
@pytest.mark.parametrize('target_source', ['manual', 'slc', 'navigation'])
@pytest.mark.parametrize('interface, car', [(HondaInterface, HONDA.HONDA_CIVIC), (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                                           (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)])
def test_extra_boost_recovers_mild_coast_on_a_gentle_bend(interface, car, target_source, restriction):
  params = interface.get_non_essential_params(car)
  params.openpilotLongitudinalControl = True
  owner = Encouragement()
  for tick in range(80):
    sm, now = frame(tick)
    speed = 14.2
    sm['carState'].vEgo = speed
    sm['carState'].aEgo = -.1
    model = sm['modelV2']
    model.velocity.x = [speed - (i * .05 if restriction == 'slowing' else 0.) for i in range(33)]
    model.orientationRate.z = [.075 if restriction != 'sharp_bend' else .09] * 33
    model.action.shouldStop = restriction == 'stop'
    if restriction == 'lead':
      lead = sm['radarState'].leadOne
      lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 17., 12., 12., -2.2
    target = owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=17.,
                          model_accel=-.21, mpc_accel=.35, cruise_accel=.5, lateral_accel=1.16 if restriction == 'steering' else 1.1,
                          blocked=False, converge=restriction != 'off', uncapped=target_source == 'manual',
                          slc_limited=target_source == 'slc')
    assert target <= .35
  assert target == pytest.approx(.35 if restriction is None and target_source != 'navigation' else -.21)


def test_uncapped_clear_road_keeps_the_timer_but_yields_braking_through_a_short_forecast_dip():
  owner = Encouragement()
  for tick in range(88):
    sm, now = frame(tick)
    dipping = 80 <= tick < 85
    model = sm['modelV2']
    model.velocity.x = [20. - (i * .08 if dipping else 0.) for i in range(33)]
    model.orientationRate.z = [.002] * 33
    target = owner.update(sm, cp(), now_ns=now, drive_id=1, dt=.05, target_speed=22.,
                          model_accel=-.08, mpc_accel=.7, cruise_accel=.8, lateral_accel=.2,
                          blocked=False, converge=True, uncapped=True)
    if dipping:
      assert target == -.08
      assert owner.boost == 0.
  assert owner.clear_seconds > 3.


@pytest.mark.parametrize('restriction', [None, 'off', 'closing', 'braking', 'close_second'])
def test_manual_boost_recovers_before_distant_lead_cutoff(restriction):
  owner, params = Encouragement(), cp()
  speed = 11.9
  for tick in range(90):
    sm, now = frame(tick)
    sm['carState'].vEgo = speed
    sm['carState'].aEgo = .08
    sm['modelV2'].velocity.x = [speed] * 33
    sm['modelV2'].orientationRate.z = [0.] * 33
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel = True, 47.
    lead.vRel = -.2 if restriction == 'closing' else (.46 if tick % 2 else .54)
    lead.vLead, lead.vLeadK = speed + lead.vRel, speed + lead.vRel
    lead.aLeadK = -.3 if restriction == 'braking' else 0.
    if restriction == 'close_second':
      second = sm['radarState'].leadTwo
      second.present, second.dRel = True, 19.
      second.vLead, second.vLeadK, second.vRel = 10., 10., -1.9
    output = owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=15.6,
                          model_accel=.10, mpc_accel=.35, cruise_accel=.5, lateral_accel=0.,
                          blocked=False, converge=restriction != 'off', follow_seconds=1.4, uncapped=True)
    assert output <= .35
  assert output == pytest.approx(.35 if restriction is None else .10)


def test_distant_opening_threshold_does_not_switch_recovery_target():
  sm, _ = frame(0)
  lead = sm['radarState'].leadOne
  lead.present, lead.dRel, lead.aLeadK = True, 80., 0.
  for relative_speed in (.49, .51):
    lead.vRel, lead.vLead, lead.vLeadK = relative_speed, 13.2 + relative_speed, 13.2 + relative_speed
    assert lead_recovery_speed(lead, 13.2, 15.6, 1.4) == pytest.approx(15.6)


@pytest.mark.parametrize('restriction', [None, 'lead', 'forecast', 'braking', 'navigation', 'off'])
def test_extra_boost_recovers_verified_clear_road_drift(restriction):
  owner, params = Encouragement(), cp()
  coast = -.30 if restriction == 'braking' else -.20
  for tick in range(100):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = 20., -.12
    model = sm['modelV2']
    model.velocity.x = [20. - (min(i, 20) * .02 if restriction == 'forecast' else 0.) for i in range(33)]
    model.orientationRate.z = [0.] * 33
    if restriction == 'lead':
      lead = sm['radarState'].leadOne
      lead.present, lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK = True, 100., 0., 20., 20., 0.
    output = owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=21.1,
                          model_accel=coast, mpc_accel=.18, cruise_accel=.3, lateral_accel=.1,
                          blocked=False, converge=restriction != 'off', uncapped=restriction != 'navigation')
    assert output <= .18
  assert output == pytest.approx(.18 if restriction is None else coast)


def sonata():
  params = HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_SONATA_HYBRID)
  params.openpilotLongitudinalControl = True  # the owner's car runs openpilot longitudinal (alpha)
  params.dashcamOnly = False
  return params


def hold_speed(params, start_gap, *, seconds=60., interruptions=False, model_accel=-.03, set_speed=14.75, change=None,
               yaw_rate=0.):
  """Closed loop on a clear road: the car follows the plan with a 0.4 s lag while the model is content to coast
  slightly under the set speed, as on routes 00000022-00000029. Returns (gap under set, plan, boost) per cycle."""
  owner, speed, accel, rows = Encouragement(), set_speed - start_gap, 0., []
  for tick in range(round(seconds / .05)):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = speed, accel
    sm['modelV2'].velocity.x = [speed] * 33
    sm['modelV2'].orientationRate.z = [yaw_rate] * 33
    args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': set_speed, 'model_accel': model_accel, 'mpc_accel': .8,
                'cruise_accel': .8, 'lateral_accel': yaw_rate * speed, 'blocked': interruptions and tick % 120 == 119,
                'converge': True, 'uncapped': True}
    if change is not None:
      change(tick, sm, args)
    plan = owner.update(sm, params, **args)
    rows.append((set_speed - speed, plan, owner.boost))
    accel += .05 / .4 * (plan - accel)
    speed += accel * .05
  return rows


def test_sonata_tune_is_scoped_to_the_sonata_hybrid_with_convergence_on():
  assert DEFAULT_TUNE == (MIN_STEADY_HESITATION_GAP, SETTLE_SECONDS, STEADY_TAPER_RANGE, BOOST_RATE,
                         MAX_BOOST, FAST_RECOVERY_EXTRA_ACCEL, FAST_RECOVERY_EXTRA_RATE)
  assert stock_tune(DEFAULT_TUNE) == DEFAULT_TUNE
  assert converge_tune(sonata(), True) is SONATA_HYBRID_TUNE
  assert converge_tune(sonata(), False) is DEFAULT_TUNE
  for factory, car in ((HondaInterface, HONDA.HONDA_CIVIC), (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
                       (HyundaiInterface, HYUNDAI.HYUNDAI_SONATA), (ToyotaInterface, TOYOTA.TOYOTA_RAV4_TSS2)):
    assert converge_tune(factory.get_non_essential_params(car), True) is DEFAULT_TUNE
  assert converge_tune(object(), True) is DEFAULT_TUNE
  # earlier and firmer onset, never a larger boost: the ceilings are every car's (route 38; Dec 20 put back the Dec 18
  # 0.40 + 0.20), MAX_BOOST (+ the fast-recovery extra far under the set speed) times the owner's Boost Strength
  assert all(new < old for new, old in zip(SONATA_HYBRID_TUNE[:3], DEFAULT_TUNE[:3], strict=True))
  assert SONATA_HYBRID_TUNE.rate > DEFAULT_TUNE.rate
  assert SONATA_HYBRID_TUNE.steady_gap > .2
  assert SONATA_HYBRID_TUNE[4:] == DEFAULT_TUNE[4:] == (MAX_BOOST, FAST_RECOVERY_EXTRA_ACCEL, FAST_RECOVERY_EXTRA_RATE)
  assert stock_tune(SONATA_HYBRID_TUNE) == DEFAULT_TUNE


# 18, 33, 60, 75 and 90 mph; a straight and a gentle curve (0.5 m/s^2). Under 10 mph no car is helped (existing rule).
@pytest.mark.parametrize('set_speed', [8., 14.75, 26.8, 33.5, 40.2])
@pytest.mark.parametrize('lateral', [0., .5])
@pytest.mark.parametrize('start_gap', [.6, .9, 1.3, 1.8])
@pytest.mark.parametrize('interruptions', [False, True])
def test_sonata_holds_closer_to_the_set_speed_without_overshoot(start_gap, interruptions, lateral, set_speed):
  yaw = lateral / set_speed
  other = hold_speed(cp(), start_gap, interruptions=interruptions, set_speed=set_speed, yaw_rate=yaw)
  tuned = hold_speed(sonata(), start_gap, interruptions=interruptions, set_speed=set_speed, yaw_rate=yaw)

  def mean(rows):
    return sum(row[0] for row in rows) / len(rows)

  def late(rows):
    return sum(row[0] for row in rows[-400:]) / 400

  # brief interruptions (one cycle every 6 s, as the logs show) cost every other car 1.4 mph; the Sonata about 0.7
  assert mean(tuned) < mean(other) - (.2 if interruptions else .03)
  assert late(tuned) < .45  # within 1 mph of the set speed
  assert late(tuned) < late(other)
  if interruptions:
    assert late(other) > .55
  assert min(row[0] for row in tuned) > -1e-3  # never above the set speed
  # never more help than the Sonata ceiling (these gaps are all under the fast-recovery gap)
  assert max(row[1] for row in tuned) <= SONATA_HYBRID_TUNE.max_boost + 1e-9
  assert max(row[2] for row in tuned) <= SONATA_HYBRID_TUNE.max_boost + 1e-9
  # no hunting: once inside 1 mph it stays there until an interruption withdraws the help
  if not interruptions:
    inside = next(index for index, row in enumerate(tuned) if row[0] < .45)
    assert all(row[0] < .45 for row in tuned[inside:])
    assert all(abs(b[1] - a[1]) <= SONATA_HYBRID_TUNE.rate * .05 + 1e-9 for a, b in zip(tuned, tuned[1:], strict=False) if b[1] > a[1])


# tight curve, sharp curve, the edge of the turning limit, and a forecast slowdown ahead: stock behavior exactly
@pytest.mark.parametrize('set_speed', [8., 14.75, 26.8, 40.2])
@pytest.mark.parametrize('road', ['tight', 'sharp', 'limit', 'turn', 'slowing'])
@pytest.mark.parametrize('start_gap', [.6, 1.3, 2.5])
def test_sonata_in_tight_curves_turns_and_slowdowns_matches_every_other_car_exactly(start_gap, road, set_speed):
  lateral = {'tight': 1.3, 'sharp': 1.9, 'limit': 1.99, 'turn': 2.6, 'slowing': 0.}[road]
  def change(tick, sm, args):
    speed = sm['carState'].vEgo
    if road == 'slowing':
      sm['modelV2'].velocity.x = [speed - min(i / 20, 1.) * 1.5 for i in range(33)]
    # the curve keeps its lateral acceleration whatever the car's speed
    sm['modelV2'].orientationRate.z = [lateral / speed] * 33
    args['lateral_accel'] = lateral
  runs = [hold_speed(params, start_gap, seconds=30., set_speed=set_speed, change=change) for params in (sonata(), cp())]
  assert runs[0] == runs[1]
  if road == 'turn':
    assert all(row[2] == 0. for row in runs[0])


@pytest.mark.parametrize('release', [0., HELP_RELEASE_RATE])
@pytest.mark.parametrize('road', ['tight', 'slowing'])
@pytest.mark.parametrize('gap', [.5, .6, .9, 1.5])
def test_help_built_on_a_straight_is_not_carried_into_a_curve_or_slowdown(monkeypatch, gap, road, release):
  # Both cars get identical inputs: ten seconds on a straight, where the Sonata helps sooner, then a tight
  # curve or a forecast slowdown. From there on the Sonata's answer is the stock calculation with the Sonata's
  # lower ceiling (stock_tune), cycle for cycle, and never more than every other car gets. Since Dec 20 the
  # Sonata lets the straight-road help go at HELP_RELEASE_RATE instead of in one frame: only for that ramp
  # (never rising, never below the stock answer, no longer than the excess takes to fall at that rate), then
  # the same answers cycle for cycle. With the release off (0) it is exactly the answer of before.
  monkeypatch.setattr(encouragement_module, 'HELP_RELEASE_RATE', release)

  def run(params, tune=None):
    owner, rows, speed = Encouragement(), [], 14.75 - gap
    for tick in range(400):
      sm, now = frame(tick)
      changed = tick >= 200
      lateral = 1.3 if changed and road == 'tight' else 0.
      sm['carState'].vEgo, sm['carState'].aEgo = speed, 0.
      sm['modelV2'].velocity.x = [speed - (min(i / 20, 1.) * 1.5 if changed and road == 'slowing' else 0.) for i in range(33)]
      sm['modelV2'].orientationRate.z = [lateral / speed] * 33
      inputs = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 14.75, 'model_accel': .02, 'mpc_accel': .8, 'cruise_accel': .8,
                'lateral_accel': lateral, 'blocked': False, 'converge': True, 'uncapped': True}
      rows.append(owner.update(sm, params, **inputs) if tune is None else owner._update(sm, params, tune, **inputs)[0])
    return rows
  tuned, other, capped = run(sonata()), run(cp()), run(sonata(), stock_tune(SONATA_HYBRID_TUNE))
  assert sum(tuned[:200]) > sum(capped[:200]) + 5.  # the Sonata was helping more (sooner) on the straight
  ramp = 0
  if release:
    step = release * .05
    ramp = int((tuned[199] - capped[200]) / step) + 1
    assert all(capped[i] - 1e-9 <= tuned[i] <= tuned[i - 1] + 1e-9 for i in range(200, 200 + ramp))
    assert all(tuned[i - 1] - tuned[i] <= step + 1e-9 for i in range(200, 200 + ramp))
  assert tuned[200 + ramp:] == capped[200 + ramp:]
  assert max(tuned[200 + ramp:]) <= max(other[200:])


def test_sonata_without_convergence_matches_every_other_car_exactly():
  def off(tick, sm, args):
    args['converge'] = False
    args['model_accel'] = 0.
  for gap in (.6, 1.3, 2.5):
    assert hold_speed(sonata(), gap, change=off) == hold_speed(cp(), gap, change=off)


@pytest.mark.parametrize('field', ['blocked', 'lead', 'stop', 'brake', 'gas', 'force', 'off', 'standard', 'standstill',
                                   'braking', 'curve', 'stale', 'radar_fault', 'ceiling'])
def test_sonata_help_withdraws_at_once_for_every_existing_reason(field, monkeypatch):
  # the boost alone: with the help that keeps the set speed (test_sonata_keep_speed.py) the car is back before it builds
  monkeypatch.setattr(encouragement_module, 'KEEP_MAX_ACCEL', -10.)
  def change(tick, sm, args):
    if tick < 200:
      return
    if field == 'blocked':
      args['blocked'] = True
    if field == 'lead':
      lead = sm['radarState'].leadOne
      lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, 20., 11., 11., -3.
    if field == 'stop':
      sm['modelV2'].action.shouldStop = True
    if field == 'brake':
      sm['carState'].brakePressed = True
    if field == 'gas':
      sm['carState'].gasPressed = True
    if field == 'force':
      sm['controlsState'].forceDecel = True
    if field == 'off':
      sm['carControl'].longActive = False
    if field == 'standard':
      sm['selfdriveState'].experimentalMode = False
    if field == 'standstill':
      sm['carState'].standstill = True
    if field == 'braking':
      args['model_accel'] = -.4
    if field == 'curve':
      args['lateral_accel'] = 2.1
    if field == 'stale':
      sm.logMonoTime['modelV2'] = args['now_ns'] - 250_000_001
    if field == 'radar_fault':
      sm['radarState'].radarErrors.radarFault = True
    if field == 'ceiling':
      args['mpc_accel'] = -.2
  rows = hold_speed(sonata(), 1.3, seconds=10.5, model_accel=0., change=change)
  assert rows[199][2] > 0. and rows[199][1] > 0.
  expected = -.4 if field == 'braking' else 0.
  assert all(row[1] == expected and row[2] == 0. for row in rows[200:]) if field != 'ceiling' else all(row[1] <= 0. for row in rows[200:])


@pytest.mark.parametrize('scale', [0., .5, 1., 2.])
def test_sonata_help_still_scales_with_the_owners_boost_strength_and_plan_ceilings(scale):
  def change(tick, sm, args):
    args['scale'] = scale
    args['model_accel'] = 0.
    args['mpc_accel'], args['cruise_accel'] = .45, .5
  rows = hold_speed(sonata(), 1.8, seconds=12., change=change)
  peak = max(row[1] for row in rows)
  assert peak <= min(.45, scale * MAX_BOOST) + 1e-9
  assert (peak > 0.) is (scale > 0.)


@pytest.mark.parametrize('personality', ['relaxed', 'standard'])
@pytest.mark.parametrize('seeded', [False, True])
def test_native_planner_sonata_recovers_a_small_gap_sooner_and_stays_under_every_ceiling(monkeypatch, tmp_path, personality, seeded):
  configure_sonata_dash(monkeypatch, tmp_path, seeded)

  def run(car, selected_mps):
    params = HyundaiInterface.get_non_essential_params(car)
    params.openpilotLongitudinalControl = True
    planner = LongitudinalPlanner(params, init_v=20.)
    target = planner.dash_speed.planner_target(selected_mps) if planner.dash_speed is not None else selected_mps
    outputs = []
    for tick in range(120):
      sm, now = frame(tick)
      sm['selfdriveState'].personality = personality
      sm['carState'].vEgo, sm['carState'].aEgo = 20., 0.
      sm['carState'].vCruise = selected_mps * 3.6
      sm['modelV2'].velocity.x = [20.] * 33
      sm['modelV2'].orientationRate.z = [0.] * 33
      planner.update(sm, now_ns=now, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
      assert planner.output_a_target <= planner.a_cruise + 1e-6
      assert planner.encouragement.boost <= MAX_BOOST + 1e-9
      assert not planner.output_should_stop
      outputs.append(planner.output_a_target)
    return target, outputs, planner.a_cruise

  # The Hybrid starts with a calibrated cluster. Compare the same planner gap on both cars.
  selected = sonata_selection(20.6) if seeded else 20.6
  effective, tuned, _ = run(HYUNDAI.HYUNDAI_SONATA_HYBRID, selected)
  reference, other, _ = run(HYUNDAI.HYUNDAI_IONIQ_6, 20.6)
  assert effective == pytest.approx(20.6, abs=1e-5)
  assert reference == pytest.approx(effective, abs=1e-5)
  assert max(other) == pytest.approx(0., abs=.02)
  assert tuned[-1] > .1

  if not seeded:
    return

  # At the original dash selection, less than half of that speed gap remains.
  # Recovery should reach the cruise ceiling without exceeding it.
  target, original, ceiling = run(HYUNDAI.HYUNDAI_SONATA_HYBRID, 20.6)
  assert target == pytest.approx((20.6 + .407 * .44704) / 1.0263, abs=1e-5)
  assert 0. < ceiling < .1
  assert original[-1] == pytest.approx(ceiling, abs=1e-6)


def released(params, change, *, ticks=320, gap=4., model_accel=.02):
  """Help built on a clear, straight road 4 m/s (9 mph) under the set speed (speed held, so the help stays at its ceiling), then
  `change(tick, sm, args)` from tick 200 on. Returns (request, boost) per cycle."""
  owner, rows, speed = Encouragement(), [], 26.8 - gap
  for tick in range(ticks):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = speed, 0.
    sm['modelV2'].velocity.x = [speed] * 33
    sm['modelV2'].orientationRate.z = [0.] * 33
    args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 26.8, 'model_accel': model_accel, 'mpc_accel': 1.5,
            'cruise_accel': 1.5, 'lateral_accel': 0., 'blocked': False, 'converge': True, 'uncapped': True, 'follow_seconds': 1.5}
    if tick >= 200:
      change(tick, sm, args)
    rows.append((owner.update(sm, params, **args), owner.boost))
  return rows


def far_lead(sm, distance=80., closing=-.5):
  lead = sm['radarState'].leadOne
  speed = sm['carState'].vEgo
  lead.present, lead.dRel, lead.vRel, lead.aLeadK = True, distance, closing, 0.
  lead.vLead = lead.vLeadK = speed + closing


def letting_go(sm):
  """A far lead pulling away that has begun to ease off: it ends the help for a reason that is not urgent."""
  far_lead(sm, 80., .5)
  sm['radarState'].leadOne.aLeadK = -.4


@pytest.mark.parametrize('reason', ['bend', 'far_lead', 'far_closing_lead'])
def test_sonata_lets_help_go_gradually_when_it_goes_for_a_reason_that_is_not_urgent(reason):
  """Dec 20 (owner: "smoother inputs"): help that goes because of the end of the steady road, a far lead pulling away
  (or closing in only slowly) falls at HELP_RELEASE_RATE, not in one frame
  (route 38: 0.4-0.9 m/s^2 dropped in a single 50 ms frame by these). The help's own bookkeeping is unchanged."""
  assert HELP_RELEASE_RATE > 0.

  def change(tick, sm, args):
    if reason == 'bend':
      sm['modelV2'].orientationRate.z = [1.2 / sm['carState'].vEgo] * 33  # a tight curve forecast: not a steady road
      args['lateral_accel'] = .6
    elif reason == 'far_lead':
      far_lead(sm, 80., .5)
      sm['radarState'].leadOne.aLeadK = -.4  # no longer an opening lead, so it ends the recovery
    elif reason == 'far_closing_lead':
      far_lead(sm, 75., -2.)  # 37 s to reach it (route 38 at 7559 s: 71 m ahead, 0.9 m/s slower)
  rows = released(sonata(), change)
  before = rows[199][0]
  assert before == pytest.approx(SONATA_HYBRID_TUNE.max_boost + SONATA_HYBRID_TUNE.recovery_extra)  # the Sonata ceiling
  requests = [row[0] for row in rows[199:]]
  step = HELP_RELEASE_RATE * .05
  model = .02
  # never falls faster than the release rate...
  assert all(a - b <= step + 1e-9 for a, b in zip(requests, requests[1:], strict=False))
  # ...never rises while it is being let go, and is gone (or down to what is still allowed) within the ramp
  assert all(b <= a + 1e-9 for a, b in zip(requests[1:41], requests[2:41], strict=False))
  settled = rows[200 + int((before - model) / step) + 2][0]
  if reason == 'bend':
    assert settled == pytest.approx(SONATA_HYBRID_TUNE.max_boost, abs=1e-6)  # no fast-recovery extra off a steady road
  else:
    assert settled == pytest.approx(model, abs=1e-6)


@pytest.mark.parametrize('field', ['lead', 'close_lead', 'closing_lead', 'braking_lead', 'braking', 'brake', 'blocked', 'stop'])
def test_sonata_help_still_goes_at_once_while_it_is_being_let_go(field):
  """An urgent reason arriving while help is being let go ends it in the same frame: a near lead (a cut-in), a lead
  closing in fast or braking, the model braking, the driver, a block or a stop."""
  def change(tick, sm, args):
    letting_go(sm)  # help is being let go from tick 200...
    if tick < 204:
      return
    if field == 'lead':  # ...and a car cuts in 25 m ahead (route 38 58:03: 26 m)
      far_lead(sm, 25., -2.)
    elif field == 'close_lead':
      far_lead(sm, 40., 0.)  # under RELEASE_LEAD_SECONDS ahead
    elif field == 'closing_lead':
      far_lead(sm, 70., -8.)  # under RELEASE_LEAD_TTC to reach it
    elif field == 'braking_lead':
      far_lead(sm, 80., .5)
      sm['radarState'].leadOne.aLeadK = -1.
    elif field == 'braking':
      args['model_accel'] = -.4
    elif field == 'brake':
      sm['carState'].brakePressed = True
    elif field == 'blocked':
      args['blocked'] = True
    elif field == 'stop':
      sm['modelV2'].action.shouldStop = True
  rows = released(sonata(), change)
  assert rows[203][0] > .5  # still being let go
  expected = -.4 if field == 'braking' else .02
  assert all(row[0] == pytest.approx(expected) and row[1] == 0. for row in rows[204:])


def test_letting_help_go_never_raises_the_request_or_passes_a_ceiling():
  def change(tick, sm, args):
    letting_go(sm)
    if tick >= 203:
      args['mpc_accel'] = .3  # a plan ceiling falls below what is being let go: it clips at once
    if tick >= 206:
      args['model_accel'] = .25  # the model asks for more itself: nothing is added on top of it
  rows = released(sonata(), change)
  assert all(row[0] <= .3 + 1e-9 for row in rows[203:])
  assert all(b[0] <= a[0] + 1e-9 for a, b in zip(rows[199:], rows[200:], strict=False))
  assert all(row[0] >= .25 - 1e-9 for row in rows[206:])
  assert rows[-1][0] == pytest.approx(.25)  # the rest of the help is let go down to the model's own request


def test_every_other_car_still_drops_help_at_once():
  def change(tick, sm, args):
    letting_go(sm)
  rows = released(cp(), change)
  assert rows[199][0] > .5
  assert rows[200][0] == pytest.approx(.02)


@pytest.mark.parametrize('distance,closing,accel,speed,receding', [
  (80., .5, 0., 30., True),     # pulling away, 2.7 s ahead
  (75., -.9, 0., 30., True),    # closing in at 0.9 m/s: 83 s to reach it
  (59., .5, 0., 30., False),    # under two seconds ahead
  (70., -8., 0., 30., False),   # 8.75 s to reach it
  (80., .5, -.6, 30., False),   # braking
  (float('nan'), .5, 0., 30., False),
])
def test_only_a_far_lead_that_is_not_closing_in_fast_counts_as_receding(distance, closing, accel, speed, receding):
  lead = SimpleNamespace(dRel=distance, vRel=closing, aLeadK=accel)
  assert receding_lead(lead, speed) is receding


def bend_behind_a_far_car(seconds, *, distance=80., lead_speed=29.5, lead_accel=0., lateral=.95, params=None, change=None):
  """Route 00000042 13:43-14:03: 66 mph with the set speed at 77, a car 65-88 m ahead on a long gentle bend, the model
  holding the speed while the plan allows +0.5 m/s^2. Open loop (the speed stays). Returns the request per cycle."""
  owner, speed, rows = Encouragement(), 29.5, []
  for tick in range(round(seconds / .05)):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = speed, 0.
    sm['modelV2'].velocity.x = [speed] * 33
    sm['modelV2'].orientationRate.z = [lateral / speed] * 33
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel, lead.vLead, lead.vLeadK = True, distance, lead_speed, lead_speed
    lead.vRel, lead.aLeadK = lead_speed - speed, lead_accel
    args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 34.4, 'model_accel': -.05, 'mpc_accel': .5,
            'cruise_accel': .9, 'lateral_accel': lateral, 'blocked': False, 'converge': True, 'follow_seconds': 1.45,
            'uncapped': True}
    if change is not None:
      change(tick, sm, args)
    rows.append(owner.update(sm, params or sonata(), **args))
  return rows


def first_help(rows, model=-.05):
  return next((i for i, row in enumerate(rows) if row > model + 1e-6), None)


def test_sonata_helps_after_the_model_holds_it_under_the_set_speed_for_five_seconds_on_a_gentle_bend():
  rows = bend_behind_a_far_car(10.)
  start = first_help(rows)
  assert start is not None and start >= round(encouragement_module.HOLD_SECONDS / .05) - 1
  assert max(rows) > .1
  assert max(rows) <= .5 + 1e-9   # never past the plan


@pytest.mark.parametrize('case', ['near_car', 'closing_fast', 'car_braking', 'tight_bend', 'near_set_speed',
                                  'model_braking', 'plan_allows_no_more', 'convergence_off', 'other_car'])
def test_no_hold_help_unless_every_part_of_the_hold_is_true(case):
  options = {}
  def change(tick, sm, args):
    if case == 'near_set_speed':
      args['target_speed'] = 31.
    elif case == 'model_braking':
      args['model_accel'] = -.3
    elif case == 'plan_allows_no_more':
      args['mpc_accel'] = .1
    elif case == 'convergence_off':
      args['converge'] = False
  if case == 'near_car':
    options['distance'] = 50.
  elif case == 'closing_fast':
    options['lead_speed'] = 23.5    # 13 s from reaching it
  elif case == 'car_braking':
    options['lead_accel'] = -.4
  elif case == 'tight_bend':
    options['lateral'] = 1.3
  elif case == 'other_car':
    options['params'] = cp()
  rows = bend_behind_a_far_car(12., change=change, **options)
  model = -.3 if case == 'model_braking' else -.05
  assert first_help(rows, model) is None


def test_hold_starts_over_after_an_interruption():
  def change(tick, sm, args):
    args['blocked'] = tick == 60
  start = first_help(bend_behind_a_far_car(12., change=change))
  assert start is not None and start >= 61 + round(encouragement_module.HOLD_SECONDS / .05) - 1


def test_hold_changes_nothing_on_a_straight(monkeypatch):
  with_hold = bend_behind_a_far_car(10., lateral=0.)
  monkeypatch.setattr(encouragement_module, 'HOLD_SECONDS', float('inf'))
  assert bend_behind_a_far_car(10., lateral=0.) == with_hold


@pytest.mark.parametrize('interrupt', ['brake', 'stop', 'radar', 'lead', 'curve', 'slowing', 'override', 'mpc'])
def test_active_grade_recovery_tapers_and_yields(interrupt):
  owner = Encouragement()
  params = cp()

  def update(tick, bend=.1, accel=0., drop=.1, block=None):
    sm, now = frame(tick)
    sm['carControl'].orientationNED = [0., .06, 0.]
    sm['carControl'].longActive = block != 'override'
    sm['carState'].brakePressed = block == 'brake'
    sm.valid['radarState'] = block != 'radar'
    sm['radarState'].leadOne.present = block == 'lead'
    model = sm['modelV2']
    model.action.shouldStop = block == 'stop'
    model.velocity.x = [20.] + [20. - (1. if block == 'slowing' else drop)] * 32
    model.orientationRate.z = [(.07 if block == 'curve' else bend / 20.)] * 33
    return owner.update(sm, params, now_ns=now, drive_id=1, dt=.05, target_speed=26., model_accel=accel,
                        mpc_accel=0. if block == 'mpc' else 1.5, cruise_accel=1.5, lateral_accel=.1,
                        blocked=False, converge=True, uncapped=True)

  for tick in range(80):
    full = update(tick)
  before = update(80, .79, -.03)
  after = update(81, .81, -.03)
  uphill = update(82, .1, -.16, .5)
  assert full > before > after > uphill > 0.
  assert before - after < .05
  assert update(83, .81, -.08, block=interrupt) == -.08
  assert owner.boost == 0.
