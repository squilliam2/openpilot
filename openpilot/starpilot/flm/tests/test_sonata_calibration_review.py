"""Review of the Sonata calibration on chat (Dec 10): five problems, one test group each."""
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from openpilot.starpilot.flm.combined_limit import limit_issue, refusal_message, within_combined_limit
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, ManualEffects
from openpilot.starpilot.flm.offroad_surface import (
  HIGHWAY_MIDPOINT, HIGHWAY_WIDTH, LANE_BIAS, ROUTE_MANIFEST_SHA256, ROUTE_NAMES, SONATA_CALIBRATION, sonata_taper_ff_range,
)
from openpilot.starpilot.flm.sonata_calibration_fit import lane_target, original_observations
from openpilot.starpilot.flm.tests.test_combined_limit import OWNER_TUNE, PHASE_ERROR, ZERO
from openpilot.starpilot.flm.tests.test_sonata_calibration import simulated_eps
from openpilot.starpilot.lateral.tests.test_sonata_predictor import controller

ROOT = Path(__file__).resolve().parents[4]


# 1. The fit runs on the device, which has no scipy (a developer extra in uv.lock).
def test_the_calibration_fit_loads_without_scipy():
  code = """import sys
class Block:
  def find_spec(self, name, *args):
    if name == 'scipy' or name.startswith('scipy.'):
      raise ModuleNotFoundError(name)
sys.meta_path.insert(0, Block())
import openpilot.starpilot.flm.sonata_calibration_fit
import openpilot.starpilot.flm.offroad_stable_bridge
"""
  subprocess.run([sys.executable, '-c', code], check=True, env=os.environ, cwd=ROOT)


# 2. The highway centering calibration scales FF outside the route effects; the 25% check must see it.
def test_highway_centering_at_its_limits_raised_ff_by_39_percent_and_is_now_refused():
  low, high = sonata_taper_ff_range(8.0, -3.0)
  assert high > 1.39  # measured with the real shaping code
  extreme = ZERO | {HIGHWAY_MIDPOINT: .25, HIGHWAY_WIDTH: -.25}
  assert limit_issue(extreme, controller_mode='sonata') == PHASE_ERROR
  assert 'highway centering' in refusal_message(PHASE_ERROR, HIGHWAY_MIDPOINT)


def test_highway_centering_counts_against_the_room_the_owner_tune_leaves():
  assert limit_issue(OWNER_TUNE, controller_mode='sonata') is None
  offered = within_combined_limit(OWNER_TUNE, HIGHWAY_MIDPOINT, .25, controller_mode='sonata')
  assert offered is None or offered < .25
  assert limit_issue(OWNER_TUNE | {HIGHWAY_MIDPOINT: .25}, controller_mode='sonata') == PHASE_ERROR


def test_without_the_calibration_the_check_is_unchanged():
  assert sonata_taper_ff_range(0.0, 0.0) == (1.0, 1.0)
  assert limit_issue(ZERO | {HIGHWAY_MIDPOINT: .02}, controller_mode='sonata') is None


# 3. Manual authority can fade on driver input. An actuator limit inhibits
# calibration immediately and the controller ramps back in on release.
def run(values, pressed_at, frames=260, speed=23.0):
  lac, vm = controller()
  lac.manual_flm_effects = ManualEffects(ManualCoordinates(('f' * 64, 'sonata', ROUTE_MANIFEST_SHA256), tuple(values.items()), '', ()))
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  outputs = []
  for frame in range(frames):
    cs = structs.CarState.new_message()
    cs.vEgo = speed
    cs.steeringAngleDeg = 0.2 * math.sin(frame * 0.05)
    cs.steeringPressed = frame == pressed_at  # one frame: a bump jolting the column
    lac.reported_steering_torque = outputs[-1] if outputs else None
    output, _, _ = lac.update(True, cs, vm, params, False, 0.0001 * math.sin(frame * 0.03), False, 0.3)
    outputs.append(output)
  return outputs


def test_a_one_frame_press_does_not_step_the_calibrated_output():
  calibrated = ZERO | {HIGHWAY_MIDPOINT: .10}
  assert limit_issue(calibrated, controller_mode='sonata') is None
  press = 200
  with_cal, without = run(calibrated, press), run(ZERO, press)
  before = with_cal[press - 1] - without[press - 1]
  at = with_cal[press] - without[press]
  assert abs(before) > 1e-3  # the calibration is doing something here
  # Instant switching removed the whole difference in that frame; the fade removes at most 2% (10 ms of 500 ms).
  assert abs(at - before) <= .03 * abs(before) + 1e-4


def test_a_limit_inhibits_the_calibration_and_it_fades_back_in():
  lac, vm = controller()
  lac.manual_flm_effects = ManualEffects(ManualCoordinates(('f' * 64, 'sonata', ROUTE_MANIFEST_SHA256),
                                                           tuple((ZERO | {HIGHWAY_MIDPOINT: .10}).items()), '', ()))
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  policy = lac.starpilot_extension.policy
  weights = []
  for frame in range(160):
    cs = structs.CarState.new_message()
    cs.vEgo = 23.0
    limited = 60 <= frame < 120
    lac.update(True, cs, vm, params, limited, 0.0, False, 0.3)
    weights.append(policy.calibration_weight)
  assert weights[0] == pytest.approx(.02) and weights[49] == pytest.approx(1.0)
  assert all(weight == 0.0 for weight in weights[60:120])
  assert weights[120] == pytest.approx(.02) and weights[159] == pytest.approx(.8)
  assert max(b - a for a, b in zip(weights, weights[1:], strict=False)) <= .02 + 1e-12
  lac.update(False, structs.CarState.new_message(), vm, params, False, 0.0, False, 0.3)
  assert policy.calibration_weight == 0.0


def test_replay_restores_a_checkpoint_from_before_the_fade():
  from openpilot.starpilot.flm.controller_replay import Snapshot, capture_snapshot, restore_snapshot
  lac, vm = controller()
  snapshot = capture_snapshot(lac, vm)
  old = Snapshot(snapshot.revision, tuple((key, value) for key, value in snapshot.values if key != 'policy.calibration_weight'))
  assert len(old.values) == len(snapshot.values) - 1
  replay, replay_vm = controller()
  replay.starpilot_extension.policy.calibration_weight = .7
  restore_snapshot(replay, replay_vm, old)
  assert replay.starpilot_extension.policy.calibration_weight == 0.0


# 4. A StarPilot change to a file outside the steering identity must not change the Sonata identity.
def identity_tree(tmp_path):
  from opendbc.car.hyundai.interface import CarInterface
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  from openpilot.starpilot.flm.steering_compatibility import SONATA_REVIEWED, source_paths

  controller_file = ROOT / 'openpilot/selfdrive/controls/lib/latcontrol_torque.py'
  brand_file = ROOT / 'opendbc_repo/opendbc/car/hyundai/interface.py'
  names = (LatControlTorque.__module__ + '.LatControlTorque', CarInterface.__module__ + '.CarInterface')
  extra = {'openpilot/starpilot/flm/sonata_neutral_transition.json', 'openpilot/selfdrive/controls/controlsd.py',
           'openpilot/starpilot/flm/controller_replay.py', 'openpilot/starpilot/flm/route_recording.py'}
  for path in {*source_paths(ROOT, controller_file, brand_file), *(ROOT / name for name in (*SONATA_REVIEWED, *extra))}:
    if path.is_file():
      target = tmp_path / path.relative_to(ROOT)
      target.parent.mkdir(parents=True, exist_ok=True)
      shutil.copyfile(path, target)
  return (tmp_path / controller_file.relative_to(ROOT), tmp_path / brand_file.relative_to(ROOT), names, 'fixture')


@pytest.mark.parametrize('upstream_file', ['openpilot/selfdrive/controls/controlsd.py', 'openpilot/starpilot/flm/controller_replay.py',
                                           'openpilot/starpilot/flm/route_recording.py'])
def test_a_starpilot_change_outside_steering_keeps_the_sonata_identity(tmp_path, upstream_file):
  from openpilot.starpilot.flm.steering_compatibility import sonata_neutral_revision
  args = identity_tree(tmp_path)
  published = sonata_neutral_revision(tmp_path, *args)
  assert published is not None
  with open(tmp_path / upstream_file, 'a') as f:
    f.write('\n# a StarPilot change that does not touch steering\n')
  assert sonata_neutral_revision(tmp_path, *args) == published


def test_a_change_to_the_sonata_controller_still_needs_review(tmp_path):
  from openpilot.starpilot.flm.steering_compatibility import sonata_neutral_revision
  args = identity_tree(tmp_path)
  with open(tmp_path / 'openpilot/starpilot/lateral/sonata_policy.py', 'a') as f:
    f.write('\n# changed\n')
  assert sonata_neutral_revision(tmp_path, *args) is None


# 5. Lane bias is fitted from what is left over with the bias applied; that must not wear the bias away.
def lane_samples(offset):
  return simulated_eps(0, lane_offset=offset)


def test_a_partly_corrected_drive_does_not_vote_the_lane_bias_down():
  assert lane_target(lane_samples(.15)) == pytest.approx(4.5)  # no bias yet: 30 x the offset
  assert lane_target(lane_samples(.15), 10.0) is None  # still off center the same way: the bias is not too strong
  previous = dict.fromkeys(ROUTE_NAMES, 0.0) | {LANE_BIAS: 10.0 / SONATA_CALIBRATION[LANE_BIAS][0]}
  windows = {'w': lane_samples(.15)}
  assert not [row for _, row in original_observations(windows, windows, previous) if row['bucket'] == LANE_BIAS]


def test_lane_bias_still_grows_when_needed_and_reverses_when_the_offset_does():
  assert lane_target(lane_samples(.40), 5.0) == pytest.approx(10.0)
  assert lane_target(lane_samples(-.20), 6.0) == pytest.approx(-6.0)


def test_auto_tune_qualifies_through_the_first_limited_tick_and_ramp_in():
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory, _run, capture_snapshot, final_command, frame_input
  from openpilot.starpilot.flm.fullrate_collector import ControlEvidence
  from openpilot.starpilot.flm.offroad_controller_checks import check_candidate
  from openpilot.starpilot.flm.torque_adapter import Objective
  from openpilot.starpilot.flm.torque_observation import TorqueObservation
  from openpilot.starpilot.lateral.sonata_replay_inputs import pack
  from openpilot.starpilot.lateral.tests.test_sonata_auto_priority import sonata_cp

  cp = sonata_cp().as_reader()
  actual, vm = SelectedControllerFactory(cp, 'sonata').create()
  objective = Objective('feedforward', 'high', 'steady')
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  cs = structs.CarState.new_message(vEgo=23.0, steeringAngleDeg=.04, gearShifter='drive')
  observation = TorqueObservation()
  actual.automatic_flm_observation = observation
  captured = []
  for tick in range(72):
    stamp = 1_000_000_000 + tick * 10_000_000
    limited = 56 <= tick < 59
    snapshot = capture_snapshot(actual, vm) if tick == 0 else None
    inputs = frame_input(cs, vm, params, active=True, safety_limited=limited,
                         desired_curvature=.0001, curvature_limited=False, lat_delay=.3)
    inputs += (('control_frame', float(tick + 1)), ('sonata_inputs_v1', pack(0.0, None, None, False, False, False)))
    observation.begin_frame()
    command, log = _run(actual, vm, inputs, objective, (0.0, 0.0))
    schema, stages, coordinates = observation.finish_frame(actual, log, selected_command=command)
    captured.append(ControlEvidence(
      identity='a' * 64, generation=1, control_ns=stamp, state_ns=stamp, domain='normalized_torque',
      stage_revision='declared-selected-controller', response_revision='declared-no-plant',
      requested=final_command(command), features=(0.0, 0.0), baseline_prediction=final_command(command),
      enabled=True, manual=False, active=True, valid=True, override=False, fault=False, saturated=False, limited=limited,
      model_wobble=False, controller_chatter=False, stage_schema_revision=schema,
      stage_values=stages + (('actual_delta_ff', 0.0), ('actual_delta_threshold', 0.0)), applied_coordinates=coordinates,
      source_epoch='b' * 64, source_receipt_ns=stamp, controller_mode='sonata', baseline_revision='c' * 64,
      controller_revision='declared-component-controller', replay_inputs=inputs,
      replay_snapshot=() if snapshot is None else snapshot.values, snapshot_sequence=1,
    ))
  result = check_candidate(cp, tuple(captured), ZERO | {HIGHWAY_MIDPOINT: .02})
  assert result['qualified'], result
  assert result['verified_inhibited_frames'] == 3
  deltas = [abs(candidate - before) for _, before, candidate in result['commands']]
  assert deltas[55] > 0
  assert deltas[56:59] == [0.] * 3
  assert 0 < deltas[59] < deltas[65] < deltas[55]


def test_older_highway_settings_keep_their_history_and_continued_learning(tmp_path):
  from dataclasses import replace
  import json

  from openpilot.common.params import Params
  from openpilot.starpilot.flm.learned_lifecycle import decode
  from openpilot.starpilot.flm.offroad_saved_history import SavedHistory
  from openpilot.starpilot.flm.offroad_store import BOUNDED_HIGHWAY, KEY, NAMESPACE, RouteScope, RouteStorage, startup_row, validate_row
  from openpilot.starpilot.flm.tests.test_offroad_coordinate_policy import TestSavedSetupCapacity

  params = Params(str(tmp_path / 'params'))
  legacy = TestSavedSetupCapacity.row(1)
  scope = replace(RouteScope(**legacy['scope']), controller_mode='sonata')
  values = ZERO | {HIGHWAY_MIDPOINT: .23, HIGHWAY_WIDTH: -.25, LANE_BIAS: .025, 'ff_gain_left': .02}
  legacy.update(scope=scope.document(), values=values, previous=values, state='accepted_after_drive')
  unrelated = TestSavedSetupCapacity.row(2)
  other_scope = RouteScope(**unrelated['scope'])
  rows = {scope.key(): legacy, other_scope.key(): unrelated}
  raw = json.dumps({'version': 3, 'profiles': {}, 'fullSurfaces': {}, 'routeSurfaces': rows}).encode()
  params.put(KEY, raw, block=True)

  assert decode(raw)[NAMESPACE] == rows
  with pytest.raises(ValueError, match=PHASE_ERROR):
    validate_row(legacy)
  bounded, status = startup_row(params, scope)
  assert status == BOUNDED_HIGHWAY and limit_issue(bounded['values'], controller_mode='sonata') is None
  assert params.get(KEY) == raw
  assert startup_row(params, other_scope) == (unrelated, 'route_tune_loaded')
  assert 0 < bounded['values'][HIGHWAY_MIDPOINT] < values[HIGHWAY_MIDPOINT]
  assert values[HIGHWAY_WIDTH] < bounded['values'][HIGHWAY_WIDTH] < 0
  assert all(bounded['values'][key] == val for key, val in values.items() if key not in (HIGHWAY_MIDPOINT, HIGHWAY_WIDTH))
  assert {key: bounded[key] for key in bounded if key not in ('values', 'previous')} == {
    key: legacy[key] for key in legacy if key not in ('values', 'previous')
  }

  storage = RouteStorage(params)
  new_trial = dict(bounded, state='ready_for_next_drive', sequence=2, route_sha256s=['c' * 64], completed_wall_ns=3,
                   previous=bounded['values'], values=bounded['values'] | {LANE_BIAS: .03})
  assert storage.save(new_trial, expected=raw, authorized=lambda: True)
  assert startup_row(params, scope) == (new_trial, 'route_tune_loaded')
  assert startup_row(params, other_scope) == (unrelated, 'route_tune_loaded')
  assert raw.decode() in SavedHistory(params).read().values()

  # A previously qualified target whose highway settings are now outside the
  # limit cannot claim a new on-road trial under changed steering math.
  prior = bounded['values']
  target = prior | {HIGHWAY_MIDPOINT: prior[HIGHWAY_MIDPOINT] + .02}
  assert limit_issue(target, controller_mode='sonata') == PHASE_ERROR
  pending = dict(legacy, state='ready_for_next_drive', values=target, previous=prior)
  old_pending = json.dumps({'version': 3, 'profiles': {}, 'fullSurfaces': {}, 'routeSurfaces': {scope.key(): pending}}).encode()
  params.put(KEY, old_pending, block=True)
  effective, status = startup_row(params, scope)
  assert status == BOUNDED_HIGHWAY
  assert effective['state'] == 'rolled_back' and effective['values'] == prior
  assert decode(params.get(KEY))[NAMESPACE][scope.key()] == pending


def test_old_manual_highway_adjustment_keeps_its_original_document():
  values = OWNER_TUNE | {HIGHWAY_MIDPOINT: .23, HIGHWAY_WIDTH: -.25, LANE_BIAS: .025}
  document = {'context': ['f' * 64, 'sonata', ROUTE_MANIFEST_SHA256], 'values': values, 'automatic': []}
  profile = ManualCoordinates.from_document(document)
  assert profile.document() == document
  with pytest.raises(ValueError, match=PHASE_ERROR):
    profile.validate()
  bounded = profile.active_values()
  assert limit_issue(bounded, controller_mode='sonata') is None
  assert bounded == ManualEffects(profile).source.route_values
  assert all(bounded[key] == val for key, val in values.items() if key not in (HIGHWAY_MIDPOINT, HIGHWAY_WIDTH))


def test_diagnostics_still_list_saved_history_that_predates_the_highway_check(tmp_path):
  from dataclasses import replace
  import json

  from openpilot.common.params import Params
  from openpilot.starpilot.flm.offroad_store import KEY, RouteScope, RouteStorage, startup_row
  from openpilot.starpilot.flm.tests.test_offroad_coordinate_policy import TestSavedSetupCapacity
  from openpilot.starpilot.galaxy.flm_diagnostics import diagnostics

  params = Params(str(tmp_path / 'params'))
  legacy = TestSavedSetupCapacity.row(1)
  scope = replace(RouteScope(**legacy['scope']), controller_mode='sonata')
  values = ZERO | {HIGHWAY_MIDPOINT: .23, HIGHWAY_WIDTH: -.25, LANE_BIAS: .025, 'ff_gain_left': .02}
  legacy.update(scope=scope.document(), values=values, previous=values, state='accepted_after_drive')
  raw = json.dumps({'version': 3, 'profiles': {}, 'fullSurfaces': {}, 'routeSurfaces': {scope.key(): legacy}}).encode()
  params.put(KEY, raw, block=True)
  bounded, _ = startup_row(params, scope)
  trial = dict(bounded, state='ready_for_next_drive', sequence=2, route_sha256s=['c' * 64], completed_wall_ns=3,
               previous=bounded['values'], values=bounded['values'] | {LANE_BIAS: .03})
  assert RouteStorage(params).save(trial, expected=raw, authorized=lambda: True)

  history = diagnostics({}, params)['saved_history']
  assert 'status' not in history, history
  assert history['snapshots'] == 1
  assert history['previous_setups'] == [{'controller_mode': 'sonata', 'state': 'accepted_after_drive', 'values': values}]
