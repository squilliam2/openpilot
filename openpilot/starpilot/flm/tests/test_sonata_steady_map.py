"""The Sonata's saved Auto Tune map stays on when the motor limiter marks a frame. Actual controller hooks, no road claim."""
import math
import time
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory, _run, capture_snapshot, final_command, frame_input, restore_snapshot
from openpilot.starpilot.flm.fullrate_collector import ControlEvidence
from openpilot.starpilot.flm.offroad_controller_checks import check_candidate
from openpilot.starpilot.flm.offroad_runtime import RouteEffects
from openpilot.starpilot.flm.offroad_store import RouteScope
from openpilot.starpilot.flm.offroad_surface import REVISION, ROUTE_NAMES, replay_source
from openpilot.starpilot.flm.runtime_adapter_registry import baseline_values
from openpilot.starpilot.flm.torque_adapter import Objective
from openpilot.starpilot.flm.torque_observation import TorqueObservation

OBJECTIVE = Objective('feedforward', 'high', 'steady')
PARAMS = SimpleNamespace(angleOffsetDeg=0., roll=0.)
MAP = dict.fromkeys(ROUTE_NAMES, 0.) | {
  'ff_gain_left': .05, 'ff_gain_right': .09, 'turn_in_boost_left': .1, 'unwind_taper_right': .06, 'friction_threshold_fast': .008,
  'center_deadband_fast_deg': .024, 'low_speed_angle_assist_max_torque': .072,
}


def controller(mode='sonata'):
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  return SelectedControllerFactory(cp, mode).create()


def with_map(lac, mode, values=MAP):
  scope = RouteScope('a' * 64, 'declared-unit-controller', 'b' * 64, 'c' * 64, '0', mode, 'torque')
  lac.route_flm_effects = RouteEffects(scope, tuple((name, values[name]) for name in ROUTE_NAMES), baseline_values(lac))
  return lac.route_flm_effects


def bend(tick):
  return .0012 * min(max(tick - 20, 0) / 100, 1.)


def drive(lac, vm, marks, *, speed=22., curvature_marks=()):
  """Commands and hook calls of one bend entry; the wheel follows the request without a car model."""
  commands, calls, integral = [], [], []
  for tick in range(160):
    curve = bend(tick)
    cs = structs.CarState.new_message(vEgo=speed, steeringAngleDeg=-math.degrees(vm.get_steer_from_curvature(curve * .9, speed, 0.)))
    owner = getattr(lac, 'route_flm_effects', None)
    if owner is not None:
      owner.admitted_ns = time.monotonic_ns()
    before = lac.pid.i
    commands.append(lac.update(True, cs, vm, PARAMS, tick in marks, curve, tick in curvature_marks, .3)[0])
    integral.append(lac.pid.i - before)
    if owner is not None:
      source = owner.source
      calls.append((source.stage_calls, source.friction_calls, source.deadzone_calls, source.output_calls))
  return commands, calls, integral


@pytest.mark.parametrize('kind', ['motor', 'request'])
def test_marked_frames_keep_the_map_and_still_freeze_the_integral(kind):
  marks = frozenset(t for t in range(30, 160) if t % 3)
  arguments = {'marks': marks} if kind == 'motor' else {'marks': (), 'curvature_marks': marks}
  lac, vm = controller()
  with_map(lac, 'sonata')
  commands, calls, integral = drive(lac, vm, **arguments)
  assert set(calls) == {(1, 1, 1, 1)}
  assert all(integral[t] == 0. for t in marks), 'the integral must stay frozen on a marked frame'
  assert any(integral[t] != 0. for t in range(160) if t not in marks)
  # No on/off steps: frame-to-frame changes stay as small as without any map.
  plain, plain_vm = controller()
  reference = drive(plain, plain_vm, **arguments)[0]
  step = max(abs(b - a) for a, b in zip(commands[30:], commands[31:], strict=False))
  assert step < 1.25 * max(abs(b - a) for a, b in zip(reference[30:], reference[31:], strict=False))
  assert max(abs(a - b) for a, b in zip(commands, reference, strict=True)) > .01, 'the map must act'


def test_other_controllers_keep_starpilots_rule():
  lac, vm = controller('starpilot')
  with_map(lac, 'starpilot', dict.fromkeys(ROUTE_NAMES, 0.) | {'ff_gain_left': .05, 'ff_gain_right': .09})
  calls = drive(lac, vm, frozenset(range(30, 160, 2)))[1]
  assert set(calls[30:160:2]) == {(0, 0, 0, 0)} and set(calls[31:160:2]) == {(1, 1, 1, 1)}


def test_driver_and_inactive_frames_still_drop_the_map():
  for active, pressed in ((False, False), (True, True)):
    lac, vm = controller()
    owner = with_map(lac, 'sonata')
    owner.admitted_ns = time.monotonic_ns()
    lac.update(active, structs.CarState.new_message(vEgo=22., steeringPressed=pressed), vm, PARAMS, True, .001, False, .3)
    assert (owner.source.stage_calls, owner.source.friction_calls, owner.source.deadzone_calls, owner.source.output_calls) == (0,) * 4


def recording(marks, applied):
  """A drive as Auto Tune's parked check sees it. applied(tick): the map that acted on that frame."""
  lac, vm = controller()
  observation = TorqueObservation()
  lac.automatic_flm_observation = observation
  rows = []
  for tick in range(160):
    curve = bend(tick)
    marked = tick in marks
    cs = structs.CarState.new_message(vEgo=22., steeringAngleDeg=-math.degrees(vm.get_steer_from_curvature(curve * .9, 22., 0.)), gearShifter='drive')
    before = capture_snapshot(lac, vm)
    inputs = frame_input(cs, vm, PARAMS, active=True, safety_limited=marked, desired_curvature=curve, curvature_limited=False, lat_delay=.3)
    inputs += (('control_frame', float(tick + 1)),)
    observation.begin_frame()
    values = applied(tick)
    trial = replay_source(values, 'c' * 64, controller_mode='sonata') if any(values.values()) else None
    output, state = _run(lac, vm, inputs, OBJECTIVE, (0., 0.), effect_trial=trial)
    schema, stage, _ = observation.finish_frame(lac, state, selected_command=output)
    stamp = 1_000_000_000 + tick * 10_000_000
    rows.append(ControlEvidence(
      identity='a' * 64, generation=1, control_ns=stamp, state_ns=stamp, domain='normalized_torque', stage_revision='declared-selected-controller',
      response_revision='declared-no-plant', requested=final_command(output), features=(0., 0.), baseline_prediction=final_command(output), enabled=True,
      manual=False, active=True, valid=True, override=False, fault=False, saturated=bool(state.saturated), limited=False, model_wobble=False,
      controller_chatter=False, stage_schema_revision=schema + '@' + REVISION + '+configured-v1',
      stage_values=stage + (('actual_delta_ff', 0.), ('actual_delta_threshold', 0.)),
      applied_coordinates=(0., 0.), source_epoch='b' * 64, source_receipt_ns=stamp, controller_mode='sonata', baseline_revision='c' * 64,
      controller_revision='declared-component-controller', replay_inputs=inputs, replay_snapshot=before.values, snapshot_sequence=tick + 1,
      route_applied_coordinates=tuple(values.items()), route_configured_coordinates=tuple(MAP.items()), route_effect_revision=REVISION,
      route_configuration_scope='d' * 64))
  return tuple(rows)


@pytest.mark.parametrize('build', ['this build', 'an older build that dropped the map'])
def test_parked_check_replays_the_same_law_on_marked_frames(build):
  marks = frozenset(range(40, 160, 5))
  zero = dict.fromkeys(ROUTE_NAMES, 0.)
  rows = recording(marks, (lambda tick: MAP) if build == 'this build' else (lambda tick: zero if tick in marks else MAP))
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  same = check_candidate(cp, rows, dict(MAP), require_change=False)
  assert same['qualified'] and same['verified_frames'] == 160 and same['verified_inhibited_frames'] == 0, same
  changed = {stamp for stamp, before, after in same['commands'] if before != after}
  marked = {1_000_000_000 + tick * 10_000_000 for tick in marks}
  assert not changed if build == 'this build' else changed == marked
  trial = check_candidate(cp, rows, MAP | {'ff_gain_left': .06, 'ff_gain_right': .1}, require_change=True)
  assert trial['qualified']
  assert marked & {stamp for stamp, before, after in trial['commands'] if before != after}


def test_replay_requires_the_hooks_on_marked_frames():
  lac, vm = controller()
  snapshot = capture_snapshot(lac, vm)
  cs = structs.CarState.new_message(vEgo=22., gearShifter='drive')
  outputs = []
  for marked in (False, True):
    inputs = frame_input(cs, vm, PARAMS, active=True, safety_limited=marked, desired_curvature=.001, curvature_limited=False, lat_delay=.3)
    restore_snapshot(lac, vm, snapshot)
    source = replay_source(MAP, 'c' * 64, controller_mode='sonata')
    outputs.append(_run(lac, vm, inputs + (('control_frame', 1.),), OBJECTIVE, (0., 0.), effect_trial=source)[1].f)
    assert (source.stage_calls, source.friction_calls) == (1, 1)
  assert outputs[0] == outputs[1]


@pytest.mark.parametrize('mode', ['sonata', 'starpilot'])
@pytest.mark.parametrize('names', ['route', 'canonical'])
def test_values_saved_in_galaxy_follow_the_same_rule(mode, names):
  """The owner's accepted values are saved as manual coordinates: the same rule holds for that owner and for the older format."""
  from openpilot.starpilot.flm.canonical_surface_adapter import NAMES as CANONICAL
  from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, ManualEffects, context
  from openpilot.starpilot.flm.selected_effects import apply_selected_stage
  from openpilot.starpilot.flm.torque_stages import StageFrame
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  known = ROUTE_NAMES if names == 'route' else CANONICAL
  values = dict.fromkeys(known, 0.) | {'ff_gain_left': .05, 'ff_gain_right': .05}
  automatic = {'automatic': ('ff_gain_left', 'ff_gain_right')} if names == 'route' else {}
  profile = ManualCoordinates(context(cp, mode, recovered=names == 'route'), tuple(values.items()), **automatic).validate()
  source = ManualEffects(profile)
  parent = SimpleNamespace(manual_flm_effects=source, flm_surface=None, starpilot_extension=None, automatic_flm_effects=None)
  for request in (False, True):
    source.begin_frame()
    marked = apply_selected_stage(parent, StageFrame(22., .8, 0., .8, .3, True, False, True, request))
    source.begin_frame()
    free = apply_selected_stage(parent, StageFrame(22., .8, 0., .8, .3, True, False, False, False))
    assert free[0] > .8
    assert marked == (free if mode == 'sonata' else (.8, .3))
