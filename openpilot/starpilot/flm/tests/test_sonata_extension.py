"""The seven Sonata extension tuners (owner, Dec 11): registration, exact-zero runtime, replay, learning and ownership."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.starpilot.flm import offroad_coordinate_policy as policy
from openpilot.starpilot.flm import sonata_extension_fit as fit
from openpilot.starpilot.flm.controller_replay import _run, capture_snapshot, frame_input, restore_snapshot
from openpilot.starpilot.flm.fast_tune import NORMAL
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, ManualEffects
from openpilot.starpilot.flm.offroad_surface import (
  ACCEL_COUPLING, LANE_BIAS, LANE_CHANGE_GAIN, ROLL_GAIN, ROUTE_FIELD_SETS, ROUTE_MANIFEST_SHA256, ROUTE_NAMES, SONATA_EXTENSION,
  SONATA_EXTENSION_NAMES, SONATA_EXTENSION_REVISION, SONATA_INTEGRAL_NAMES, SONATA_LANE_BIAS_NAMES, SONATA_LEAD_NAMES,
  SONATA_TURN_ROUTE_NAMES, SONATA_EXTENSION_ROUTE_NAMES, SONATA_UNITS, SonataExtension, UNWIND_RELEASE, compact_route_values, replay_source, route_bounds,
)
from openpilot.starpilot.flm.offroad_stable_policy import FLMSample, classify_current_stable, lane_change_mask
from openpilot.starpilot.flm.tests.test_combined_limit import OWNER_TUNE
from openpilot.starpilot.flm.torque_adapter import Objective
from openpilot.starpilot.lateral import sonata_policy
from openpilot.starpilot.lateral.sonata_replay_inputs import FIELD, pack, unpack, unpack_all
from openpilot.starpilot.lateral.tests.test_sonata_predictor import controller

ZERO = dict.fromkeys(ROUTE_NAMES, 0.0)


def test_eighteen_new_coordinates_extend_the_route_profile_last():
  assert len(SONATA_EXTENSION_NAMES) == 18
  assert SONATA_EXTENSION_ROUTE_NAMES[-18:] == SONATA_EXTENSION_NAMES and ROUTE_FIELD_SETS[-3] == SONATA_TURN_ROUTE_NAMES
  assert all(route_bounds(name) == (-.25, .25) for name in SONATA_EXTENSION_NAMES)
  assert SONATA_UNITS[SONATA_LEAD_NAMES[0]] == (200.0, 'ms') and SONATA_UNITS[SONATA_LANE_BIAS_NAMES[0]] == (40.0, 'cm')
  # A tune with every new value at zero still saves in the older, shorter form.
  assert tuple(compact_route_values(dict(ZERO, sonata_entry_left_20_mph=.01))) == SONATA_TURN_ROUTE_NAMES
  assert tuple(compact_route_values(dict(ZERO, **{ROLL_GAIN: .01}))) == SONATA_EXTENSION_ROUTE_NAMES


def test_zero_extension_keeps_revision_and_profile_identity_and_needs_the_sonata():
  turn = dict(ZERO, sonata_entry_left_20_mph=.01)
  plain = replay_source(turn, 'a' * 64, controller_mode='sonata').source
  assert plain.sonata_extension is None and plain.revision != SONATA_EXTENSION_REVISION
  tuned = replay_source(dict(turn, **{ROLL_GAIN: .05}), 'a' * 64, controller_mode='sonata').source
  assert tuned.revision == SONATA_EXTENSION_REVISION and tuned.full_profile_sha256 != plain.full_profile_sha256
  assert tuned.sonata_extension.roll_gain == pytest.approx(.05)
  with pytest.raises(ValueError, match='Sonata controller'):
    replay_source(dict(ZERO, **{ROLL_GAIN: .05}), 'a' * 64, controller_mode='')


def test_physical_units_and_speed_blending():
  values = dict(ZERO, **{ROLL_GAIN: .10, LANE_CHANGE_GAIN: -.10, UNWIND_RELEASE: .10, ACCEL_COUPLING: .25,
                         SONATA_LEAD_NAMES[1]: .10, SONATA_LANE_BIAS_NAMES[0]: .25, SONATA_INTEGRAL_NAMES[2]: .10})
  ext = SonataExtension.from_values(values)
  assert (ext.roll_gain, ext.lane_change_gain, ext.unwind_release, ext.accel_coupling) == pytest.approx((.10, -.10, .20, .10))
  assert ext.curve_lead[1] == pytest.approx(.020) and ext.lane_bias[0] == pytest.approx(10.0) and ext.integral[2] == pytest.approx(.20)
  at_35 = ext.at(35 * .44704, 1.0)
  assert at_35[4] == pytest.approx(.020) and at_35[5] == pytest.approx(5.0)  # 35 mph is halfway between lane-bias points
  assert ext.at(35 * .44704, .5)[4] == pytest.approx(.010)


def drive_scenario(name, speed, ticks, effect=None, monkeypatch=None, zero_extension=False):
  actual, vm = controller()
  params = SimpleNamespace(roll=.03, angleOffsetDeg=0.0)
  value_map = dict(ZERO) | OWNER_TUNE | ({} if name is None else {name: .10})
  actual.manual_flm_effects = ManualEffects(ManualCoordinates(('f' * 64, 'sonata', ROUTE_MANIFEST_SHA256), tuple(value_map.items()), '', ()))
  if zero_extension:
    monkeypatch.setattr(sonata_policy, 'sonata_extension', lambda parent: SonataExtension(0.0, 0.0, 0.0, 0.0, (0.0,) * 5, (0.0,) * 4, (0.0,) * 5))
  cs = structs.CarState.new_message()
  cs.vEgo, cs.aEgo = speed, -1.2
  outputs = []
  for tick in range(1, ticks + 1):
    curvature = 1.6 * math.sin(tick * .02) / speed ** 2
    cs.steeringAngleDeg = .3 * math.sin(tick * .071)
    actual.reported_steering_torque = -.24 * math.sin(tick * .095)
    actual.sonata_lane_center = .24
    actual.sonata_lane_change = True
    output, _, _ = actual.update(True, cs, vm, params, False, curvature, False, .30)
    outputs.append(output)
  return outputs


SCENARIOS = [(ROLL_GAIN, 20.0), (LANE_CHANGE_GAIN, 20.0), (UNWIND_RELEASE, 20.0), (ACCEL_COUPLING, 20.0),
             (SONATA_LEAD_NAMES[1], 15.6), (SONATA_LANE_BIAS_NAMES[0], 13.0), (SONATA_INTEGRAL_NAMES[2], 20.1)]


def test_an_all_zero_extension_record_runs_the_original_arithmetic(monkeypatch):
  # Every term is guarded by its own value: a record of zeros must equal no record at all, frame for frame.
  base = drive_scenario(None, 20.0, 400)
  assert drive_scenario(None, 20.0, 400, monkeypatch=monkeypatch, zero_extension=True) == base


@pytest.mark.parametrize(('name', 'speed'), SCENARIOS)
def test_each_tuner_changes_the_command_and_stays_within_steer_max(name, speed):
  base, tuned = drive_scenario(None, speed, 400), drive_scenario(name, speed, 400)
  assert max(abs(a - b) for a, b in zip(base, tuned, strict=True)) > 1e-6
  assert max(abs(v) for v in tuned) <= 1.0


@pytest.mark.parametrize(('name', 'speed'), SCENARIOS)
def test_selected_replay_matches_original_with_v2_inputs_and_each_trial_changes_commands(name, speed):
  actual, vm = controller()
  replay, replay_vm = controller()
  params = SimpleNamespace(roll=.03, angleOffsetDeg=0.0)
  cs = structs.CarState.new_message()
  cs.vEgo, cs.aEgo = speed, -1.2
  objective = Objective('feedforward', 'high', 'steady')
  value_map = dict(ZERO) | OWNER_TUNE
  previous = replay_source(value_map, 'a' * 64, controller_mode='sonata')
  proposal = replay_source(value_map | {name: .10}, 'a' * 64, controller_mode='sonata')
  actual.manual_flm_effects = ManualEffects(ManualCoordinates(('f' * 64, 'sonata', ROUTE_MANIFEST_SHA256), tuple(value_map.items()), '', ()))
  changes = []
  for tick in range(1, 401):
    curvature = 1.6 * math.sin(tick * .02) / speed ** 2
    cs.steeringAngleDeg = .3 * math.sin(tick * .071)
    cs.steeringTorque = .15 * math.sin(tick * .039)
    actual.reported_steering_torque = -.24 * math.sin(tick * .095)
    actual.sonata_lane_center = .24
    actual.sonata_lane_change = True
    values = frame_input(cs, vm, params, active=True, safety_limited=False, desired_curvature=curvature,
                         curvature_limited=False, lat_delay=.30) + (
                           ('control_frame', float(tick)),
                           (FIELD, pack(cs.steeringTorque, actual.reported_steering_torque, .24, False, False, False, a_ego=cs.aEgo, lane_change=True)),
                         )
    snapshot = capture_snapshot(actual, vm)
    expected, _, _ = actual.update(True, cs, vm, params, False, curvature, False, .30)
    restore_snapshot(replay, replay_vm, snapshot)
    baseline, _ = _run(replay, replay_vm, values, objective, (0.0,) * len(objective.parameters), effect_trial=previous)
    assert baseline == expected
    restore_snapshot(replay, replay_vm, snapshot)
    command, _ = _run(replay, replay_vm, values, objective, (0.0,) * len(objective.parameters), effect_trial=proposal)
    assert abs(command) <= actual.steer_max
    changes.append(abs(command - baseline))
  assert max(changes) > 1e-6


def test_v2_inputs_round_trip_and_v1_recordings_still_read():
  v2 = pack(7.0, -.3, .2, True, False, True, a_ego=-1.5, lane_change=True)
  assert len(v2) == 44 and unpack_all(v2) == (7.0, -.3, .2, True, False, True, -1.5, True)
  assert unpack(v2) == (7.0, -.3, .2, True, False, True)
  v1 = pack(7.0, None, None, False, True, False)
  assert len(v1) == 36 and unpack_all(v1) == (7.0, None, None, False, True, False, 0.0, False)
  assert unpack_all(pack(0.0, None, None, False, False, False, a_ego=99.0, lane_change=False))[6] == 10.0
  import base64
  import struct
  with pytest.raises(ValueError):
    unpack_all(base64.b64encode(struct.pack('!dddB', 0.0, 2.0, 2.0, 8)).decode())  # v1 has no lane-change bit
  from openpilot.starpilot.flm.native_refinement_wire import valid_inputs
  assert valid_inputs((('vEgo', 1.0), (FIELD, v2)))
  assert not valid_inputs((('vEgo', 1.0), (FIELD, v2 + 'AAAA')))


def sample(t, **kw):
  base = {'route': 'r', 'segment': 0, 't': t, 'v_ego': 20.0, 'lat_active': True, 'steering_pressed': False, 'saturated': False,
          'actual_la': 0.0, 'desired_la': 0.0, 'desired_jerk': 0.0, 'error': 0.0, 'error_rate': 0.0, 'p': 0.0, 'i': 0.0, 'd': 0.0,
          'f': 0.0, 'output': 0.0, 'steering_angle_deg': 0.0, 'steering_torque': 0.0, 'cmd_torque': 0.0, 'out_torque': 0.0, 'roll_deg': 0.0}
  base['sonata_inputs_v2'] = True
  base.update(kw)
  return FLMSample(**base)


def test_lane_changes_leave_the_sonata_learning_data_only():
  samples = [sample(i * .01, sonata_lane_change=200 <= i < 300) for i in range(600)]
  mask = lane_change_mask(samples)
  assert not any(mask[:148]) and all(mask[152:448]) and not any(mask[452:])
  _, sonata_stats = classify_current_stable(samples, sonata=True)
  _, other_stats = classify_current_stable(samples, sonata=False)
  assert other_stats['sampleCount'] - sonata_stats['sampleCount'] >= 290
  # Lane changes are not driver overrides.
  assert sonata_stats['excludedDriverOverrideSamples'] == other_stats['excludedDriverOverrideSamples']


def straight_roll(missing):
  rows = []
  for i in range(600):
    roll = .02 * math.sin(i * .02)
    rows.append(sample(i * .01, sonata_roll=roll, i=-missing * roll * ACCELERATION_DUE_TO_GRAVITY + .05))
  return rows


def test_roll_fit_measures_the_tilt_the_integral_still_holds_and_ignores_a_constant_offset():
  assert fit.roll_target(straight_roll(.2)) == pytest.approx(.2, abs=.01)
  assert fit.roll_target(straight_roll(0.0)) is None
  rows = straight_roll(.2)
  for row in rows:
    row.sonata_roll = 2.0  # not recorded
  assert fit.roll_target(rows) is None


def test_lane_change_fit_uses_lane_change_frames_only():
  rows = [sample(i * .01, desired_la=.5 * math.sin(i * .03), actual_la=.8 * .5 * math.sin(i * .03), sonata_lane_change=True) for i in range(300)]
  assert fit.lane_change_target(rows, 0.0) == pytest.approx((1 / .8 - 1) * .5, abs=.01)
  for row in rows:
    row.sonata_lane_change = False
  assert fit.lane_change_target(rows, 0.0) is None


def curve(lag_s, gain=1.0, speed=20.0):
  rows = []
  for i in range(400):
    t = i * .01
    desired = .8 * math.sin(t * 2.0)
    rows.append(sample(t, v_ego=speed, desired_la=desired, desired_jerk=1.6 * math.cos(t * 2.0),
                       actual_la=gain * .8 * math.sin((t - lag_s) * 2.0)))
  return rows


def test_lead_fit_votes_timing_only_when_the_size_is_right():
  assert fit.lead_target(curve(.10)) == pytest.approx(.10, abs=.011)
  assert fit.lead_target(curve(-.08)) == pytest.approx(-.08, abs=.011)
  assert fit.lead_target(curve(.10, gain=.7)) is None  # a size error is the entry/exit points' to fix
  assert fit.lead_target(curve(.0)) is None
  assert fit.lead_target(curve(.10, speed=3.0)) is None  # the low-speed predictor owns timing there


def exits(over, held):
  rows = []
  for i in range(60):
    desired = .8 - i * .01
    rows.append(sample(i * .01, desired_la=desired, desired_jerk=-.5, actual_la=desired + over, i=held))
  return rows


def test_release_fit_needs_the_integral_to_explain_the_exit_overshoot():
  assert fit.release_target(exits(.2, .2)) == .10
  assert fit.release_target(exits(.2, 0.0)) is None  # feedforward overshoot is the exit points' to fix
  assert fit.release_target(exits(-.2, 0.0)) == -.10


def test_accel_fit_uses_the_slope_not_the_mean():
  rows = [sample(i * .01, desired_la=.8, a_ego=math.sin(i * .05), actual_la=.8 * (1 + .05 * math.sin(i * .05))) for i in range(300)]
  assert fit.accel_target(rows) == pytest.approx(-.05, abs=.002)
  for row in rows:
    row.sonata_inputs_v2 = False
  assert fit.accel_target(rows) is None
  for row in rows:
    row.sonata_lane_change = True
    row.actual_la = .6
  assert fit.lane_change_target(rows, 0.) is None
  rows = [sample(i * .01, desired_la=.8, a_ego=math.sin(i * .05), actual_la=.8 * .9) for i in range(300)]
  assert fit.accel_target(rows) is None


def hold(errors):
  return [sample(i * .01, desired_la=.6, actual_la=.6 - e) for i, e in enumerate(errors)]


def test_integral_fit_separates_slow_decay_from_a_constant_error_and_overshoot():
  t = np.arange(250) * .01
  assert fit.integral_target(hold(.2 * np.exp(-.4 * t))) == .10
  assert fit.integral_target(hold(np.full(250, .2))) is None  # constant: the curve gain's
  assert fit.integral_target(hold(np.where(t < 1.0, .2 - .3 * t, -.1))) == -.10


def test_timing_and_integral_votes_take_the_window_from_the_turn_settings(monkeypatch):
  monkeypatch.setattr(policy, 'tune_rate', lambda: NORMAL)
  windows = {f'w{i}': curve(.10) for i in range(3)}
  extension, explained = fit.original_observations(windows, windows, ZERO)
  assert {row['bucket'] for _, row in extension} == {SONATA_LEAD_NAMES[2]}
  turn_votes = [(w, {'bucket': 'late_turn_in', 'direction': 'left', 'severity': 1.0, 'speed_mps': 20.0}) for w in windows]
  assert fit.without_explained(turn_votes, explained) == []
  names = {c['parameter'].removeprefix('stable:') for c in policy.coordinate_candidates(fit.without_explained(turn_votes, explained) + extension,
                                                                                      ZERO, sonata=True)}
  assert names == {SONATA_LEAD_NAMES[2]}
  assert policy.coordinate_candidates(extension, ZERO, sonata=False) == []


def test_lane_bias_by_speed_owns_the_single_lane_bias(monkeypatch):
  monkeypatch.setattr(policy, 'tune_rate', lambda: NORMAL)
  row = {'bucket': LANE_BIAS, 'direction': 'increase', 'calibration_delta': .1, 'severity': 1.0, 'speed_mps': 13.0}
  assert LANE_BIAS not in policy._symptom_steps(row, ZERO, sonata=True)
  straight = [sample(i * .01, v_ego=13.0, sonata_lane_center_m=.24) for i in range(100)]
  windows = {f'w{i}': straight for i in range(3)}
  extension, _ = fit.original_observations(windows, windows, ZERO)
  assert {row['bucket'] for _, row in extension} == {SONATA_LANE_BIAS_NAMES[0]}
  assert all(row['calibration_delta'] == pytest.approx(7.2 / SONATA_EXTENSION[SONATA_LANE_BIAS_NAMES[0]][0]) for _, row in extension)
  # The calibration fit still measures the single lane bias, but only the by-speed point becomes a candidate.
  from openpilot.starpilot.flm.sonata_calibration_fit import original_observations as calibration_observations
  observed = calibration_observations(windows, windows, ZERO) + extension
  assert LANE_BIAS in {row['bucket'] for _, row in observed}
  candidates = policy.coordinate_candidates(observed, ZERO, sonata=True)
  assert [c['parameter'] for c in candidates] == ['stable:' + SONATA_LANE_BIAS_NAMES[0]]
  assert candidates[0]['delta'] == pytest.approx(NORMAL.vote_strength)
  assert candidates[0]['policy'] == 'original_stable_recommended_bounded_route_v1'


def test_extension_names_are_pooled_and_shown_with_units():
  from openpilot.starpilot.flm.offroad_worker import SONATA_POOLED_NAMES
  from openpilot.starpilot.galaxy.flm_acceptance import _shown
  assert set(SONATA_EXTENSION_NAMES) <= SONATA_POOLED_NAMES
  assert _shown(SONATA_LEAD_NAMES[0], .1) == '20.0 ms'
  assert _shown(ROLL_GAIN, .1) == '10.00%'


def test_galaxy_hides_the_same_replaced_settings_the_device_stops_learning():
  import re
  from pathlib import Path
  from openpilot.starpilot.flm.offroad_coordinate_policy import SONATA_SPEED_OWNED
  source = (Path(__file__).resolve().parents[2] / 'galaxy/web/js/flm-training-results.js').read_text()
  block = re.search(r'export const SONATA_SPEED_OWNED = Object\.freeze\(\[(.*?)\]\)', source, re.S).group(1)
  assert set(re.findall(r"'([a-z0-9_]+)'", block)) == set(SONATA_SPEED_OWNED)
