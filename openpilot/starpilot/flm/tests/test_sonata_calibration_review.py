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
  code = ("import sys\n"
          "class Block:\n"
          "  def find_spec(self, name, *args):\n"
          "    if name == 'scipy' or name.startswith('scipy.'):\n"
          "      raise ModuleNotFoundError(name)\n"
          "sys.meta_path.insert(0, Block())\n"
          "import openpilot.starpilot.flm.sonata_calibration_fit\n"
          "import openpilot.starpilot.flm.offroad_stable_bridge\n")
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


# 3. The calibration must not switch in one frame when the wheel is touched or a limit flags.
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


def test_the_calibration_fades_out_over_half_a_second_and_back_in():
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
  assert max(abs(b - a) for a, b in zip(weights, weights[1:], strict=False)) <= .02 + 1e-12
  assert weights[109] == 0.0 and weights[159] == pytest.approx(.8)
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
