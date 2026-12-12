import math
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from openpilot.starpilot.flm import offroad_coordinate_policy as policy
from openpilot.starpilot.flm.controller_replay import _run, capture_snapshot, frame_input, restore_snapshot
from openpilot.starpilot.flm.fast_tune import FAST, NORMAL
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, ManualEffects
from openpilot.starpilot.flm.offroad_stable_bridge import independent_profile_support
from openpilot.starpilot.flm.offroad_surface import (
  HIGHWAY_MIDPOINT, HIGHWAY_WIDTH, LANE_BIAS, PREDICTOR_DELAY, ROUTE_NAMES, ROUTE_MANIFEST_SHA256,
  SONATA_DELAY_NAMES, SONATA_DELAY_SPEEDS, replay_source,
)
from openpilot.starpilot.flm.sonata_calibration_fit import delay_target, lane_target, original_observations
from openpilot.starpilot.lateral.sonata_replay_inputs import pack, unpack
from openpilot.starpilot.flm.tests.test_combined_limit import OWNER_TUNE
from openpilot.starpilot.flm.torque_adapter import Objective
from openpilot.starpilot.lateral.sonata_lane_witness import lane_center
from openpilot.starpilot.lateral.sonata_shaping import plant_parameters
from openpilot.starpilot.lateral.tests.test_sonata_predictor import controller


def simulated_eps(dead_time_offset_ms, lane_offset=.24, *, speed=3.2):
  dt = .01
  fast, fast_tau, slow, slow_tau, base_delay = plant_parameters(speed)
  time = np.arange(750) * dt
  torque = .32 * np.sin(time * 5) + .12 * np.sin(time * 11)
  delayed = np.interp(time - round(base_delay / dt) * dt - dead_time_offset_ms / 1000, time, torque)
  quick = slow_response = 0.0
  samples = []
  for t, command, applied in zip(time, torque, delayed, strict=True):
    quick += dt / fast_tau * (fast * applied - quick)
    slow_response += dt / slow_tau * (slow * applied - slow_response)
    samples.append(SimpleNamespace(t=float(t), v_ego=speed, sonata_reported_torque=-command,
                                   actual_la=quick + slow_response, desired_la=.025, desired_jerk=.02,
                                   sonata_lane_center_m=lane_offset))
  return samples


@pytest.mark.parametrize('offset', [-35, 35])
def test_predictor_delay_identifies_lag_from_emitted_torque(offset):
  samples = simulated_eps(offset)
  assert delay_target(samples, 0) == pytest.approx(offset, abs=5)
  assert delay_target(samples, offset) is None
  samples[150].sonata_reported_torque = 2.0
  assert delay_target(samples, 0) is None


def test_lane_witness_rejects_single_line_and_split_and_fit_rejects_side_changes():
  left = SimpleNamespace(x=list(range(12)), y=[-1.35] * 12)
  right = SimpleNamespace(x=list(range(12)), y=[1.95] * 12)
  model = SimpleNamespace(laneLineProbs=[0, .96, .96, 0], laneLineStds=[0, .10, .10, 0], laneLines=[None, left, right, None])
  assert lane_center(model) == pytest.approx(.30)
  model.laneLineProbs[2] = .4
  assert lane_center(model) is None
  model.laneLineProbs[2] = .96
  right.y[8] = 2.55
  assert lane_center(model) is None
  samples = simulated_eps(0)
  assert lane_target(samples) == pytest.approx(7.2)
  for sample in samples[:350]:
    sample.sonata_lane_center_m *= -1
  assert lane_target(samples) is None


@pytest.mark.parametrize('tune_rate', [FAST, NORMAL])
def test_all_four_can_make_independent_automatic_candidates(monkeypatch, tune_rate):
  monkeypatch.setattr(policy, 'tune_rate', lambda: tune_rate)
  previous = dict.fromkeys(ROUTE_NAMES, 0.0)
  def candidates(prefix):
    windows = {prefix + str(index): simulated_eps(35, speed=speed) for index, speed in enumerate((3.2, *SONATA_DELAY_SPEEDS[:2]))}
    straight_votes = [(name, {'bucket': 'center_wander', 'direction': 'center', 'severity': 1.0, 'speed_mps': speed})
                      for name, speed in zip(windows, (20.0, 20.1, 24.0), strict=True)]
    width_votes = [(name, dict(row, bucket='center_chatter') if row['speed_mps'] < 22 else row) for name, row in straight_votes]
    original = original_observations(windows, windows, previous)
    main = policy.coordinate_candidates(original + straight_votes, previous, sonata=True)
    width = policy.coordinate_candidates(width_votes, previous, sonata=True)
    return {item['parameter'].removeprefix('stable:'): item for item in (*main, *width)}
  training, heldout = candidates('train'), candidates('heldout')
  # Dec 11: the lane bias by speed owns lane bias learning on the Sonata (test_sonata_extension).
  assert LANE_BIAS not in training and LANE_BIAS not in heldout
  for name in (PREDICTOR_DELAY, HIGHWAY_MIDPOINT, HIGHWAY_WIDTH):
    a, b = training[name], heldout[name]
    assert set(a['original_windows']).isdisjoint(b['original_windows'])
    assert a['policy'] == 'original_stable_recommended_bounded_route_v1'
    assert a['delta'] == pytest.approx(tune_rate.vote_strength)
    assert independent_profile_support(a, b, previous)
    assert not independent_profile_support(a, None, previous)


@pytest.mark.parametrize(('name', 'speed'), zip(SONATA_DELAY_NAMES, SONATA_DELAY_SPEEDS, strict=True))
@pytest.mark.parametrize('tune_rate', [FAST, NORMAL])
def test_predictor_learns_a_local_delay_from_independent_original_windows(monkeypatch, name, speed, tune_rate):
  monkeypatch.setattr(policy, 'tune_rate', lambda: tune_rate)
  previous = dict.fromkeys(ROUTE_NAMES, 0.0) | {PREDICTOR_DELAY: .05, name: .025}

  def candidates(prefix, target_ms):
    windows = {prefix + str(index): simulated_eps(target_ms, 0., speed=speed) for index in range(tune_rate.min_windows)}
    observations = original_observations(windows, windows, previous)
    return policy.coordinate_candidates(observations, previous, sonata=True)

  train, = candidates('train', 35)
  check, = candidates('check', 35)
  assert train['parameter'] == 'stable:' + name
  assert train['delta'] == pytest.approx(tune_rate.vote_strength)
  assert train['values'][PREDICTOR_DELAY] == previous[PREDICTOR_DELAY]
  assert independent_profile_support(train, check, previous)
  opposite, = candidates('opposite', -10)
  assert not independent_profile_support(train, opposite, previous)
  assert candidates('matched', 15) == []


def test_predictor_uses_interpolated_delay_and_separates_contradictory_speed_bands():
  previous = dict.fromkeys(ROUTE_NAMES, 0.) | {PREDICTOR_DELAY: .05, SONATA_DELAY_NAMES[1]: .1}
  midpoint = (SONATA_DELAY_SPEEDS[1] + SONATA_DELAY_SPEEDS[2]) / 2
  windows = {'matched': simulated_eps(20, 0., speed=midpoint), 'too_fast': simulated_eps(40, 0., speed=30.)}
  assert not original_observations(windows, windows, previous)
  windows = {'shorter': simulated_eps(-10, 0., speed=SONATA_DELAY_SPEEDS[1]),
             'longer': simulated_eps(30, 0., speed=SONATA_DELAY_SPEEDS[2])}
  observations = dict(original_observations(windows, windows, dict.fromkeys(ROUTE_NAMES, 0.)))
  assert observations['shorter']['bucket'] == SONATA_DELAY_NAMES[1]
  assert observations['shorter']['calibration_delta'] < 0
  assert observations['longer']['bucket'] == SONATA_DELAY_NAMES[2]
  assert observations['longer']['calibration_delta'] > 0


@pytest.mark.parametrize(('field', 'value'), [('sonata_lane_change', True), ('steering_pressed', True), ('lat_active', False), ('saturated', True)])
def test_predictor_rejects_contaminated_windows(field, value):
  rows = {'curve': simulated_eps(30, 0., speed=SONATA_DELAY_SPEEDS[2])}
  assert original_observations(rows, rows, dict.fromkeys(ROUTE_NAMES, 0.))
  setattr(rows['curve'][100], field, value)
  assert not original_observations(rows, rows, dict.fromkeys(ROUTE_NAMES, 0.))


def test_delay_training_does_not_stack_global_and_local_votes_from_overlapping_batches():
  previous = dict.fromkeys(ROUTE_NAMES, 0.)
  windows = {str(index): simulated_eps(30, 0., speed=speed) for index, speed in enumerate(
    (SONATA_DELAY_SPEEDS[1],) * 3 + (SONATA_DELAY_SPEEDS[2],) * 3
  )}
  local_only = original_observations(windows, windows, previous)
  assert {row['bucket'] for _, row in local_only} == set(SONATA_DELAY_NAMES[1:])
  windows['crawl'] = simulated_eps(30, 0., speed=3.2)
  assert not original_observations(['crawl'], windows, previous)
  broad = original_observations(windows, windows, previous)
  assert {row['bucket'] for _, row in broad} == {PREDICTOR_DELAY}
  local = original_observations(tuple(windows)[:3], windows, previous)
  candidate, = policy.coordinate_candidates(broad + local, previous, sonata=True)
  assert candidate['parameter'] == 'stable:' + SONATA_DELAY_NAMES[1]
  assert candidate['values'][PREDICTOR_DELAY] == 0.
  windows['matched'] = simulated_eps(0, 0., speed=SONATA_DELAY_SPEEDS[0])
  assert all(row['bucket'] != PREDICTOR_DELAY for _, row in original_observations(windows, windows, previous))


@pytest.mark.parametrize(('name', 'speed'), [(PREDICTOR_DELAY, 3.2), (LANE_BIAS, 13.0), (HIGHWAY_MIDPOINT, 22.0), (HIGHWAY_WIDTH, 24.0),
                                            (SONATA_DELAY_NAMES[1], SONATA_DELAY_SPEEDS[1])])
def test_selected_sonata_replay_matches_original_and_each_trial_changes_commands(name, speed):
  actual, vm = controller()
  replay, replay_vm = controller()
  params = SimpleNamespace(roll=0.0, angleOffsetDeg=0.0)
  cs = structs.CarState.new_message()
  cs.vEgo = speed
  objective = Objective('feedforward', 'high', 'steady')
  value_map = dict.fromkeys(ROUTE_NAMES, 0.0) | OWNER_TUNE
  previous = replay_source(value_map, 'a' * 64, controller_mode='sonata')
  proposal = replay_source(value_map | {name: .04}, 'a' * 64, controller_mode='sonata')
  actual.manual_flm_effects = ManualEffects(ManualCoordinates(('f' * 64, 'sonata', ROUTE_MANIFEST_SHA256), tuple(value_map.items()), '', ()))
  changes = []
  for tick in range(1, 151):
    curvature = (.06 + .025 * math.sin(tick * .038)) / speed ** 2
    cs.steeringAngleDeg = .3 * math.sin(tick * .071)
    cs.steeringTorque = .15 * math.sin(tick * .039)
    actual.reported_steering_torque = -.24 * math.sin(tick * .095)
    actual.sonata_lane_center = .24
    limited = 90 <= tick < 95
    values = frame_input(cs, vm, params, active=True, safety_limited=limited, desired_curvature=curvature,
                         curvature_limited=False, lat_delay=.30) + (
                           ('control_frame', float(tick)),
                           ('sonata_inputs_v1', pack(cs.steeringTorque, actual.reported_steering_torque, .24, False, False, False)),
                         )
    snapshot = capture_snapshot(actual, vm)
    expected, _, _ = actual.update(True, cs, vm, params, limited, curvature, False, .30)
    restore_snapshot(replay, replay_vm, snapshot)
    baseline, _ = _run(replay, replay_vm, values, objective, (0.0,) * len(objective.parameters), effect_trial=previous)
    assert baseline == expected
    restore_snapshot(replay, replay_vm, snapshot)
    command, _ = _run(replay, replay_vm, values, objective, (0.0,) * len(objective.parameters), effect_trial=proposal)
    assert abs(command) <= actual.steer_max
    if limited:
      assert command == baseline
    changes.append(abs(command - baseline))
  assert max(changes) > 1e-6
  assert unpack(pack(7.0, None, None, False, False, True)) == (7.0, None, None, False, False, True)


def test_galaxy_sliders_roundtrip_physical_values_and_preserve_prior_tune(tmp_path):
  from dataclasses import replace
  from pathlib import Path
  from openpilot.starpilot.flm.manual_coordinates import context
  from openpilot.starpilot.flm.offroad_surface import BASE_ROUTE_NAMES, SONATA_CALIBRATION
  from openpilot.starpilot.flm.tests.test_manual_coordinates import PrivateParams, feature, request, save, saved_profile
  from openpilot.starpilot.lateral.controller_selection import DOCUMENT_KEY, ControllerMode, replace_mode
  from openpilot.starpilot.lateral.tests.test_sonata_auto_priority import sonata_cp

  cp, params = sonata_cp(), PrivateParams(tmp_path)
  Path(params.get_param_path(DOCUMENT_KEY)).write_bytes(replace_mode(None, cp, ControllerMode.SONATA))
  old = tuple((n, OWNER_TUNE.get(n, 0.0)) for n in BASE_ROUTE_NAMES)
  save(params, cp, ManualCoordinates(context(cp, 'sonata', recovered=True), old, '', ()))
  editor, capability = feature(cp, params, {'parked': True})
  for name, (factor, unit) in SONATA_CALIBRATION.items():
    row = next(row for row in editor.manual_rows(capability, True) if row.key.endswith(':' + name))
    assert row.available and row.learning_eligible and row.unit == unit
    requested = round(factor * .05, 1)
    assert editor.apply(request(replace(row, vehicle_fingerprint=str(cp.carFingerprint)), requested))
    saved = saved_profile(params, cp).manual_coordinates
    assert all(dict(saved.values)[key] == value for key, value in old)
    assert dict(saved.values)[name] == pytest.approx(requested / factor)
    assert not saved.locked
    current = next(row for row in editor.manual_rows(capability, True) if row.key.endswith(':' + name))
    assert float(current.value) == pytest.approx(requested)


def test_neutral_identity_transition_checks_reviewed_bytes(tmp_path):
  from pathlib import Path
  from opendbc.car.hyundai.interface import CarInterface
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  from openpilot.starpilot.flm.runtime_adapter_registry import implementation_revision
  from openpilot.starpilot.flm.steering_compatibility import SONATA_REVIEWED, sonata_neutral_revision

  # Without the compiled native-identity input, a fixture cannot accidentally
  # match a different device. The release comparison additionally uses the real native descriptor.
  root = Path(__file__).resolve().parents[4]
  controller_file = root / 'openpilot/selfdrive/controls/lib/latcontrol_torque.py'
  brand_file = root / 'opendbc_repo/opendbc/car/hyundai/interface.py'
  names = (LatControlTorque.__module__ + '.LatControlTorque', CarInterface.__module__ + '.CarInterface')
  old = sonata_neutral_revision(root, controller_file, brand_file, names, 'fixture')
  assert old is not None
  assert implementation_revision(LatControlTorque, CarInterface, sonata_compatible=True) != implementation_revision(LatControlTorque, CarInterface)
  rel_receipt = 'openpilot/starpilot/flm/sonata_neutral_transition.json'
  for name in (*SONATA_REVIEWED, rel_receipt):
    target = tmp_path / name
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes((root / name).read_bytes())
  # A foreign install cannot pretend to be the published neutral transition.
  assert sonata_neutral_revision(tmp_path, tmp_path / controller_file.relative_to(root), tmp_path / brand_file.relative_to(root), names, 'fixture') is None


def test_original_lane_and_predictor_metadata_join_only_the_same_controls_tick():
  from openpilot.cereal import messaging
  from openpilot.starpilot.lateral.sonata_replay_inputs import align_original_inputs

  tick = messaging.new_message('controlsState')
  tick.logMonoTime = 10_002_000_000
  feedback = messaging.new_message('starpilotLateralState')
  feedback.valid = True
  feedback.logMonoTime = 10_004_000_000
  evidence = feedback.starpilotLateralState.init('learningEvidence')
  evidence.version, evidence.controllerMode = 1, 'sonata'
  evidence.controlMonoTime, evidence.valid, evidence.active = 10_000_000_000, True, True
  evidence.replayInputs = [{'name': 'sonata_inputs_v1', 'text': pack(0.0, -.35, .24, False, False, False)}]
  previous = messaging.new_message('controlsState')
  previous.logMonoTime = 9_992_000_000
  assert align_original_inputs([previous, tick, feedback], lambda: True) == {tick.logMonoTime: (.24, -.35)}
  assert align_original_inputs([previous, feedback], lambda: True) == {}
  assert align_original_inputs([tick, tick, feedback], lambda: True) == {}
  for field, raw, expected in (
    ('sonata_inputs_v1', pack(0., -.35, .24, False, True, False), None),
    ('sonata_inputs_v2', pack(0., -.35, .24, False, True, False, -1.7, True), -1.7),
  ):
    evidence.replayInputs = [{'name': 'vEgo', 'number': 22.}, {'name': field, 'text': raw}]
    assert align_original_inputs([tick, feedback], lambda: True, extended=True) == {tick.logMonoTime: (.24, -.35, 2., True, expected)}
