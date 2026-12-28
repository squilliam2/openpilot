"""A turn has to replay with the same driver-unlocked gate, including the release frame."""
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from openpilot.cereal import custom
from openpilot.starpilot.flm import controller_replay as replay
from openpilot.starpilot.flm.fullrate_collector import ControlEvidence
from openpilot.starpilot.flm.route_recording import with_actual_route
from openpilot.starpilot.flm.learning_wire import _named_values, _read_original_inputs
from openpilot.starpilot.flm.native_refinement_wire import valid_inputs
from openpilot.starpilot.flm.tests.test_native_metadata_proof import packet
from openpilot.starpilot.flm.tests.test_sonata_checkpoint_gains import _controller
from openpilot.starpilot.flm.torque_adapter import Objective


def _inputs(vm, direction):
  cs = structs.CarState(vEgo=6.1, steeringAngleDeg=-direction * 19., steeringRateDeg=0., steeringPressed=False,
                        gearShifter='drive', canValid=True, leftBlinker=direction < 0, rightBlinker=direction > 0)
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  values = replay.frame_input(cs, vm, params, active=True, safety_limited=False, desired_curvature=direction * .023,
                              curvature_limited=False, lat_delay=.34)
  extra = (('control_frame', 1.), ('raw_model_curvature', direction * .02), ('model_source_ns.high', 4.),
           ('model_source_ns.low', 1.), ('sonata_reported_torque', 0.), packet()[1])
  return cs, params, values + extra


def _evidence(inputs, **kwargs):
  return ControlEvidence('test', 1, 101, 100, 'normalized_torque', 'stage', 'response', 0., (), 0., True, False,
                         True, True, False, False, False, False, False, False, controller_mode='sonata',
                         turn_assist=True, replay_inputs=inputs, **kwargs)


def _run(ctrl, vm, inputs):
  return replay._run(ctrl, vm, inputs, Objective('feedforward', 'low', 'steady'), (), actual_stage_residual=(0., 0.))[0]


@pytest.mark.parametrize('direction', (-1, 1))
def test_admitted_turn_round_trips_and_releases_with_same_signal(direction):
  caller, live_vm = _controller(turn_assist=True)
  reader, vm = _controller(turn_assist=True)
  old_reader, old_vm = _controller(turn_assist=True)
  cs, params, original = _inputs(live_vm, direction)
  observed = []
  for admitted in (False, True, True, False, False):
    # As in controlsd, the current admission is not known until after frame_input.
    caller.turn_assist_maneuver = admitted
    caller.reported_steering_torque = 0.
    desired = dict(original)['desired_curvature']
    expected = caller.update(True, cs, live_vm, params, False, desired, False, .34)[0]
    values = with_actual_route(_evidence(original), caller).replay_inputs
    assert valid_inputs(values)
    if admitted:
      assert len(values) == 33 and values[-1] == (replay.SONATA_TURN_INPUT, float(direction))
    else:
      assert values is original
    wire = custom.LearningControlEvidence.new_message(replayInputs=_named_values(values))
    decoded = _read_original_inputs(wire.as_reader().replayInputs)
    assert decoded == values
    assert _run(reader, vm, decoded) == expected
    assert reader.turn_assist_maneuver is admitted
    observed.append(_run(old_reader, old_vm, original) != expected)
  assert observed[0] is False and observed[1] is True


@pytest.mark.parametrize('bad', (0., 2., -1., True, '1', float('nan'), float('inf'), 'duplicate', 'brake', 'pressed',
                                 'inactive', 'fault', 'foreign', 'absent', 'other_mode', 'signal', 'reverse', 'zero'))
def test_inconsistent_marker_cannot_mutate_replay(bad):
  ctrl, vm = _controller(turn_assist=bad != 'absent')
  _, _, rows = _inputs(vm, 1)
  fields = dict(rows)
  marker = replay.SONATA_TURN_INPUT
  fields[marker] = 1.
  if bad == 'foreign':
    ctrl.controller_policy = 'other'
  elif bad == 'other_mode':
    ctrl.controller_mode = 'starpilot'
  elif bad == 'brake':
    fields['brakePressed'] = 1.
  elif bad == 'pressed':
    fields['steeringPressed'] = 1.
  elif bad == 'inactive':
    fields['active'] = 0.
  elif bad == 'fault':
    fields['steerFaultPermanent'] = 1.
  elif bad == 'reverse':
    fields['gearShifter'] = float(structs.CarState.GearShifter.reverse)
  elif bad == 'zero':
    fields['desired_curvature'] = 0.
  elif bad == 'signal':
    fields['leftBlinker'] = 1.
  elif bad not in ('duplicate', 'absent'):
    fields[marker] = bad
  values = tuple(fields.items())
  if bad == 'duplicate':
    values += ((marker, 1.),)
  state = replay.capture_snapshot(ctrl, vm)
  with pytest.raises(ValueError, match='turn admission'):
    _run(ctrl, vm, values)
  assert replay.capture_snapshot(ctrl, vm) == state


@pytest.mark.parametrize('field,value', [('desired_curvature', 0.), ('desired_curvature', float('nan')),
                                         ('brakePressed', 1.), ('steeringPressed', 1.), ('active', 0.),
                                         (replay.SONATA_TURN_INPUT, 1.)])
def test_no_marker_on_contradictory_current_input(field, value):
  ctrl, vm = _controller(turn_assist=True)
  _, _, original = _inputs(vm, 1)
  ctrl.turn_assist_maneuver = True
  bad = {**dict(original), field: value}
  with pytest.raises(ValueError, match='turn admission'):
    with_actual_route(_evidence(tuple(bad.items())), ctrl)


def test_no_marker_without_an_installed_assist():
  ctrl, vm = _controller(turn_assist=False)
  _, _, original = _inputs(vm, 1)
  ctrl.turn_assist_maneuver = True
  evidence = _evidence(original)
  assert with_actual_route(evidence, ctrl) is evidence
