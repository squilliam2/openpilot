"""An invalid replay checkpoint must not be able to rearrange the Sonata Hybrid's gains."""
import struct
from dataclasses import replace
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory, _run, capture_snapshot, frame_input, restore_snapshot, snapshot_from_values
from openpilot.starpilot.flm.native_baseline import static_values
from openpilot.starpilot.flm.runtime_adapter_registry import baseline_values
from openpilot.starpilot.flm.torque_adapter import Objective


def _controller(*, turn_assist=False):
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  return SelectedControllerFactory(cp, 'sonata', turn_assist=turn_assist).create()


def test_redistributing_gains_without_changing_the_flat_baseline_is_rejected():
  controller, vm = _controller()
  other, other_vm = _controller()
  p, i = other.pid._k_p, other.pid._k_i
  # Move one breakpoint and one gain across table boundaries, preserving
  # the flattened sequence and two equal-length rows in each table.
  assert len(p[0]) > 1
  n = len(p[0]) - 1
  row = [*p[0], *p[1], *i[0], *i[1]]
  split = n + len(row) // 2
  other.pid._k_p = [row[:n], row[n:2 * n]]
  other.pid._k_i = [row[2 * n:split], row[split:]]
  assert baseline_values(controller) == baseline_values(other)
  assert static_values(controller) == static_values(other)
  assert controller.pid.k_p != other.pid.k_p
  with pytest.raises(ValueError, match='fixed gains or timing'):
    restore_snapshot(controller, vm, capture_snapshot(other, other_vm))


@pytest.mark.parametrize('field', (
  'pid._k_p.1.0', 'pid._k_i.0.1', 'pid._k_d.1.0', 'pid._k_i.0.kind', 'pid._k_p.1.length', 'pid.i_dt',
  'controller.dt', 'controller.sat_limit', 'controller.sat_check_min_speed', 'controller.steer_max',
  'controller.steering_angle_deadzone_deg', 'tune.steeringAngleDeadzoneDeg', 'controller.hkg_canfd_torque',
  'controller.lookahead_frames', 'controller.lat_accel_request_buffer_len',
))
def test_fixed_fields_are_checked_against_the_selected_constructor(field):
  controller, vm = _controller()
  original = capture_snapshot(controller, vm)
  values = dict(original.values)
  values[field] += .01
  with pytest.raises(ValueError, match='fixed gains or timing'):
    restore_snapshot(controller, vm, snapshot_from_values(values.items()))
  assert capture_snapshot(controller, vm) == original


@pytest.mark.parametrize('case', ('missing', 'tail', 'none', 'duplicate'))
def test_malformed_gain_shapes_are_rejected(case):
  controller, vm = _controller()
  original = capture_snapshot(controller, vm)
  if case == 'missing':
    values = tuple(row for row in original.values if row[0] != 'pid._k_i.1.1')
  else:
    key = {'tail': 'pid._k_p.0.99', 'none': 'controller.dt.none', 'duplicate': 'pid._k_p.0.0'}[case]
    values = (*original.values, (key, 0.))
  with pytest.raises(ValueError, match='fixed gains or timing'):
    restore_snapshot(controller, vm, replace(original, values=values))


def test_original_torque_updates_and_live_pid_state_still_round_trip():
  a, vm = _controller()
  b, other_vm = _controller()
  a.update_torque_parameters(2.8, .01, .1)
  a.pid.i = -.0125
  a.pid.speed = 22.
  a.sat_time = .03
  real = capture_snapshot(a, vm)
  assert baseline_values(a) != baseline_values(b)
  assert a.pid.pos_limit != b.pid.pos_limit
  restore_snapshot(b, other_vm, snapshot_from_values(real.values))
  assert capture_snapshot(b, other_vm) == real


@pytest.mark.parametrize('initially_engaged', [True, False])
@pytest.mark.parametrize('bad', ['gain', 'missing_filter', 'history', 'valid'])
def test_restore_across_filter_lifetime_is_transactional(initially_engaged, bad):
  current, vm = _controller()
  destination, other_vm = _controller()
  engaged = current if initially_engaged else destination
  policy = engaged.starpilot_extension.policy
  policy.expected_filter = type(policy.jerk_filter)(.1, .05, policy.dt)
  policy.expected_filter.alpha = policy.jerk_filter.alpha
  destination.pid.i = .123
  original = capture_snapshot(current, vm)
  complete = capture_snapshot(destination, other_vm)
  if bad == 'valid':
    restore_snapshot(current, vm, complete)
    assert capture_snapshot(current, vm) == complete
    return

  rows = dict(complete.values)
  if bad == 'gain':
    rows['pid._k_d.1.0'] += .1
  elif bad == 'missing_filter':
    del rows[next(key for key in rows if key.startswith('policy.expected_filter.'))]
  else:
    del rows['policy.predictor.history.0']
  with pytest.raises(ValueError):
    restore_snapshot(current, vm, snapshot_from_values(rows.items()))
  assert capture_snapshot(current, vm) == original


@pytest.mark.parametrize('field, bad_value', [
  ('policy.predictor.history.64', 0.), ('policy.predictor.history.01', 0.), ('policy.predictor.dt', .05), ('policy.dt', .02),
  ('policy.reversals.dt', .03), ('policy.measurement_filter.alpha', .75), ('controller.jerk_filter.alpha', .2),
  ('controller.lat_accel_request_buffer.maxlen', 3.), ('policy.wheel.maxlen', 2.), ('policy.wheel.length', 1.5),
  ('controller.native_learning_provenance.length', 1.), ('policy.previous_pressed', .9), ('policy.buffer_len', 1.),
  ('tune.latAccelFactor', 1.e40), ('tune.latAccelOffset', .10000000001), ('tune.friction', float('nan')),
  ('policy.curvature_buffer.length', 0.), ('policy.output_filter.none', 2.), ('policy.expected_filter.none', 0.),
  ('pid.i.none', 1.),
])
def test_noncanonical_sonata_state_does_not_change_the_controller(field, bad_value):
  controller, vm = _controller()
  original = capture_snapshot(controller, vm)
  values = dict(original.values)
  values['controller.sat_time'] = .2
  values[field] = bad_value
  with pytest.raises(ValueError):
    restore_snapshot(controller, vm, replace(original, values=tuple(values.items())))
  assert capture_snapshot(controller, vm) == original


@pytest.mark.parametrize('field', ['tune.latAccelFactor', 'tune.latAccelOffset', 'tune.friction', 'pid.i', 'policy.dt'])
def test_none_cannot_replace_a_required_value(field):
  controller, vm = _controller()
  original = capture_snapshot(controller, vm)
  values = dict(original.values)
  del values[field]
  values[field + '.none'] = 1.
  values['pid.i' if field != 'pid.i' else 'pid.p'] = .1
  with pytest.raises(ValueError):
    restore_snapshot(controller, vm, snapshot_from_values(values.items()))
  assert capture_snapshot(controller, vm) == original


@pytest.mark.parametrize('field', [
  'turn_assist.minimum_speed', 'turn_assist.toyota', 'vm.m', 'vm.j', 'vm.l', 'vm.aF', 'vm.aR', 'vm.chi', 'vm.cF_orig', 'vm.cR_orig',
])
def test_sonata_turn_and_vehicle_constants_cannot_change_in_replay(field):
  controller, vm = _controller(turn_assist=True)
  original = capture_snapshot(controller, vm)
  values = dict(original.values)
  values[field] += 1.
  with pytest.raises(ValueError, match='fixed gains or timing'):
    restore_snapshot(controller, vm, snapshot_from_values(values.items()))
  assert capture_snapshot(controller, vm) == original
  controller.turn_assist.last_angle = -2.
  vm.sR += .03
  vm.cF *= 1.05
  vm.cR *= 1.05
  live = capture_snapshot(controller, vm)
  restore_snapshot(controller, vm, original)
  assert capture_snapshot(controller, vm) == original
  restore_snapshot(controller, vm, live)
  assert capture_snapshot(controller, vm) == live


@pytest.mark.parametrize('manual', [False, True])
def test_replay_cannot_replace_the_independent_sonata_baseline(manual):
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  tune = cp.lateralTuning.torque
  source = {}
  if manual:
    source = {'manual_source_epoch': 'c' * 64,
              'manual_baseline': (tune.latAccelFactor + .015625, tune.latAccelOffset, tune.friction)}
  factory = SelectedControllerFactory(cp, 'sonata', turn_assist=True, **source)
  controller, vm = factory.create()
  original = capture_snapshot(controller, vm)
  other, other_vm = factory.create()
  restore_snapshot(other, other_vm, original)
  assert capture_snapshot(other, other_vm) == original
  baseline = controller.native_learning_baseline
  if manual:
    assert controller.torque_params.latAccelFactor != baseline[1]
  for i in range(len(baseline)):
    values = dict(original.values)
    values[f'controller.native_learning_baseline.{i}'] += .03125
    with pytest.raises(ValueError, match='fixed gains or timing'):
      restore_snapshot(other, other_vm, snapshot_from_values(values.items()))
    assert capture_snapshot(other, other_vm) == original

  # The effective torque and its baseline can agree with each other while
  # contradicting the selected controller. Reject this pair before assignment.
  values = dict(original.values)
  edited = struct.unpack('!f', struct.pack('!f', values['tune.latAccelFactor'] + .03125))[0]
  values['tune.latAccelFactor'] = values['controller.native_learning_baseline.1'] = edited
  with pytest.raises(ValueError, match='fixed gains or timing'):
    restore_snapshot(other, other_vm, snapshot_from_values(values.items()))
  assert capture_snapshot(other, other_vm) == original


def _frame(vm):
  cs = structs.CarState(vEgo=20., steeringAngleDeg=.6, steeringRateDeg=.1, steeringPressed=False, gearShifter='drive', canValid=True)
  inputs = frame_input(cs, vm, SimpleNamespace(angleOffsetDeg=.01, roll=.0001), active=True, safety_limited=False,
                       desired_curvature=.0006, curvature_limited=False, lat_delay=.34)
  return dict(inputs, control_frame=1.)


@pytest.mark.parametrize('name', ('m', 'j', 'l', 'aF', 'aR', 'chi', 'cF_orig', 'cR_orig'))
def test_sonata_replay_frame_rejects_changed_vehicle_before_torque_assignment(name):
  controller, vm = _controller(turn_assist=True)
  checkpoint = capture_snapshot(controller, vm)
  values = _frame(vm)
  values['vm.' + name] += .125
  torque = (('effective_factor', 2.7), ('offset', .01), ('friction', .13), ('pid_pos_limit', .90), ('pid_neg_limit', -.90))
  with pytest.raises(ValueError, match='fixed vehicle parameters'):
    _run(controller, vm, tuple(values.items()), Objective('feedforward', 'low', 'steady'), (), torque,
         actual_stage_residual=(0., 0.))
  assert capture_snapshot(controller, vm) == checkpoint
  restore_snapshot(controller, vm, checkpoint)


def test_sonata_replay_frame_still_accepts_dynamic_ratio_and_stiffness():
  controller, vm = _controller(turn_assist=True)
  checkpoint = capture_snapshot(controller, vm)
  values = _frame(vm)
  values['vm.sR'] += .03
  values['vm.cF'] *= 1.05
  values['vm.cR'] *= 1.05
  _run(controller, vm, tuple(values.items()), Objective('feedforward', 'low', 'steady'), (), actual_stage_residual=(0., 0.))
  assert (vm.sR, vm.cF, vm.cR) == (values['vm.sR'], values['vm.cF'], values['vm.cR'])
  restore_snapshot(controller, vm, checkpoint)
  assert capture_snapshot(controller, vm) == checkpoint


@pytest.mark.parametrize('field', ['vm.sR', 'vm.cF', 'vm.cR'])
@pytest.mark.parametrize('value', [0., -1.])
def test_sonata_replay_rejects_nonpositive_live_vehicle_values(field, value):
  controller, vm = _controller(turn_assist=True)
  checkpoint = capture_snapshot(controller, vm)
  invalid = dict(checkpoint.values)
  invalid[field] = value
  with pytest.raises(ValueError, match='vehicle parameters'):
    restore_snapshot(controller, vm, snapshot_from_values(invalid.items()))
  assert capture_snapshot(controller, vm) == checkpoint

  inputs = _frame(vm)
  inputs[field] = value
  with pytest.raises(ValueError, match='vehicle parameters'):
    _run(controller, vm, tuple(inputs.items()), Objective('feedforward', 'low', 'steady'), (), actual_stage_residual=(0., 0.))
  assert capture_snapshot(controller, vm) == checkpoint


@pytest.mark.parametrize('front,rear,ratio', [
  (1.01, 1., 15.), (1., .99, 15.), (.099, .099, 15.), (1., 1., .099), (1., 1., .01526),
  (1., 1., 1e100), (1e100, 1e100, 15.),
])
def test_vehicle_calibration_must_be_possible_before_restoring_or_replaying(front, rear, ratio):
  controller, vm = _controller(turn_assist=True)
  original = capture_snapshot(controller, vm)
  broken = {'vm.cF': vm.cF_orig * front, 'vm.cR': vm.cR_orig * rear, 'vm.sR': ratio}
  with pytest.raises(ValueError, match='vehicle parameters'):
    restore_snapshot(controller, vm, snapshot_from_values((dict(original.values) | broken).items()))
  assert capture_snapshot(controller, vm) == original
  with pytest.raises(ValueError, match='vehicle parameters'):
    _run(controller, vm, tuple((_frame(vm) | broken).items()), Objective('feedforward', 'low', 'steady'), (), actual_stage_residual=(0., 0.))
  assert capture_snapshot(controller, vm) == original


@pytest.mark.parametrize('multiplier,ratio', [
  (.1, .1), (1.000031, 15.033), (1.2, 17.), (float.fromhex('0x1.fffffep+127'), float.fromhex('0x1.fffffep+127')),
])
def test_consistent_sonata_vehicle_update_is_replayable(multiplier, ratio):
  controller, vm = _controller()
  vm.update_params(multiplier, ratio)
  other, other_vm = _controller()
  restore_snapshot(other, other_vm, capture_snapshot(controller, vm))
  assert (vm.cF, vm.cR, vm.sR) == (other_vm.cF, other_vm.cR, other_vm.sR)
