"""Dec 5 fixes, from the owner's Dec 4 drives (SONATA.md, "Dec 5"). The owner's ask: lane changes and turns start
exactly as with the StarPilot controller; the Sonata controller only steers them.

1. Lane changes never started with the Sonata controller. modeld (20 Hz) gated them on SubMaster.all_checks() for
   carState/carControl, whose frequency check expects 100 Hz and can never pass there; and the near-field free-lane
   check it also required passed on 0-5 % of frames. modeld, DesireHelper and the free-lane check are StarPilot's again.
2. The controller fought the driver in turns, asking for up to full torque against them. It now yields torque that
   pushes against a pressing driver below 20 mph (none from 30 mph).
3. Turns: the Sonata-only start rules (model forecast or a driver-started turn, Dec 2-4; a driver-started left turn,
   Dec 16; remembered corners, Dec 17) are gone. With Automatic Turn Initiation on, a signal starts nothing by itself: the
   turn is passed to the model once the model forecasts it (StarPilot's rule, navigation/tests/test_sonata_signal_turns.py).
4. A 0.16 s EPS dropout while the driver was turning the car chimed (StarPilot's Always On Lateral raises the alert on
   Hyundai even while the driver steers). The banner stays; the chime only sounds when the driver is not steering.
"""
import ast
from pathlib import Path
import math
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR, CarControllerParams
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.cereal.messaging import FrequencyTracker
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.controller_selection import ControllerMode
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy

MPH = 0.44704


# 1. Lane changes ------------------------------------------------------------------------------------------------

def test_a_100_hz_service_read_once_per_20_hz_model_frame_never_passes_the_frequency_check():
  """Why every Sonata lane change was refused: modeld's SubMaster expects carState and carControl at 100 Hz, but
  conflated sockets read once per model frame arrive at 20 Hz, so all_checks() is always false there."""
  update_freq = max(SERVICE_LIST[s].frequency for s in ("deviceState", "carState", "narrowRoadCameraState", "carControl"))
  for service in ("carState", "carControl"):
    tracker = FrequencyTracker(SERVICE_LIST[service].frequency, update_freq, False)
    for frame in range(400):
      tracker.record_recv_time(frame * 0.05)
    assert not tracker.valid


def _main_source():
  """modeld's main() as text: importing modeld needs the camera stack, which these tests don't build."""
  path = Path(__file__).parents[3] / "selfdrive" / "modeld" / "modeld.py"
  source = path.read_text()
  main = next(node for node in ast.parse(source).body if isinstance(node, ast.FunctionDef) and node.name == "main")
  return ast.get_source_segment(source, main)


def test_modeld_no_longer_gates_lane_changes_on_frequency_checks_or_the_near_field_lane_check():
  tree = ast.parse(_main_source())  # code only: the comment explaining the removal names what was removed
  names = {node.attr for node in ast.walk(tree) if isinstance(node, ast.Attribute)}
  names |= {node.id for node in ast.walk(tree) if isinstance(node, ast.Name)}
  names |= {node.arg for node in ast.walk(tree) if isinstance(node, ast.keyword) and node.arg is not None}
  assert not names & {"require_verified_adjacent_lane", "near_field", "lane_inputs_current"}
  # The only frequency check left in main() is StarPilot's creeping-turn gate (Dec 7, eac2a780b) on carState and
  # carControl; nothing gates lane changes on one.
  checks = [node for node in ast.walk(tree) if isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "all_checks"]
  assert all(len(call.args) == 1 and ast.literal_eval(call.args[0]) == ["carState", "carControl"] for call in checks)
  constructed = [node for node in ast.walk(tree)
                 if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "DesireHelper"]
  # The only option modeld passes is the Sonata Hybrid's nudge-below-20-mph switch (no lane check returns with it).
  assert len(constructed) == 1 and [k.arg for k in constructed[0].keywords] in ([], ["nudge_below_guidance"])


def carstate(speed_mph, *, left=False, right=False, torque=0.0, pressed=False):
  cs = structs.CarState.new_message()
  cs.vEgo = speed_mph * MPH
  cs.leftBlinker, cs.rightBlinker = left, right
  cs.steeringTorque, cs.steeringPressed = torque, pressed
  cs.canValid = True
  return cs.as_reader()


@pytest.mark.parametrize("left", [True, False])
def test_signal_at_speed_shows_the_prompt_and_a_nudge_changes_lanes_with_faint_lane_lines(left):
  """The Dec 4 Sonata drive: 12 signals at 27-53 mph, lateral active, lane lines faint in the rain (no free-lane
  evidence). StarPilot's path prompts on the signal and changes lanes when the driver nudges."""
  dh = DesireHelper(LaneChangePolicy())
  for _ in range(5):
    dh.update(carstate(40, left=left, right=not left), True, 0.0, auto_evidence=False)
  assert dh.lane_change_state == log.LaneChangeState.preLaneChange
  nudge = 200.0 if left else -200.0
  dh.update(carstate(40, left=left, right=not left, torque=nudge, pressed=True), True, 0.0, auto_evidence=False)
  assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert dh.desire == (log.Desire.laneChangeLeft if left else log.Desire.laneChangeRight)


def test_blind_spot_still_blocks_a_nudged_lane_change():
  dh = DesireHelper(LaneChangePolicy())
  for _ in range(5):
    dh.update(carstate(40, left=True), True, 0.0)
  cs = structs.CarState.new_message(vEgo=40 * MPH, leftBlinker=True, steeringTorque=200.0, steeringPressed=True,
                                    leftBlindspot=True, canValid=True)
  dh.update(cs.as_reader(), True, 0.0)
  assert dh.lane_change_state == log.LaneChangeState.preLaneChange


# 2. Yielding to the driver --------------------------------------------------------------------------------------

def controller():
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  ci = interfaces[CAR.HYUNDAI_SONATA_HYBRID](cp)
  return LatControlTorque(cp.as_reader(), ci, DT_CTRL, controller_mode=ControllerMode.SONATA), VehicleModel(cp)


def run(speed, angle, schedule, *, model_curvature=0.0):
  """schedule: list of (frames, driver_torque, pressed). Positive angle and torque are to the left."""
  lac, vm = controller()
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  out = []
  for frames, torque, pressed in schedule:
    for _ in range(frames):
      cs = structs.CarState.new_message(vEgo=speed, steeringAngleDeg=angle, steeringTorque=torque, steeringPressed=pressed)
      lac.reported_steering_torque = out[-1] if out else None
      command, _, _ = lac.update(True, cs, vm, params, False, model_curvature, False, 0.3)
      out.append(command)
  return out


def test_the_10_mph_left_turn_that_faulted_the_eps_no_longer_gets_a_full_torque_fight():
  """Dec 4, segment 3: driver turning left (wheel 140-260 degrees, pushing left, no signal) at 10 mph while the model
  wanted to go straight; the controller asked for full right torque for 1.2 s (the driver-override limit cut what was
  sent), then the EPS dropped out for 0.16 s (chime)."""
  speed, angle = 10 * MPH, 200.0
  free = run(speed, angle, [(100, 0.0, False)])
  assert free[-1] < -0.9  # without the driver the controller pulls toward the model's path at full torque
  fight = run(speed, angle, [(100, 0.0, False), (50, 300.0, True)])
  assert fight[100] < -0.5  # first frame of the push: no jump
  assert all(abs(c) < 0.05 for c in fight[100 + 25:])  # against the driver: gone within 0.25 s
  assert all(b >= a - 1e-9 for a, b in zip(fight[100:126], fight[101:127], strict=True))  # fades monotonically


def test_torque_comes_back_smoothly_after_the_driver_lets_go():
  out = run(10 * MPH, 200.0, [(100, 0.0, False), (50, 300.0, True), (100, 0.0, False)])
  released = out[150:]
  assert abs(released[0]) < 0.1
  assert max(abs(b - a) for a, b in zip(released, released[1:], strict=False)) < 0.05  # no jump
  assert released[60] < -0.9  # back to full strength 0.5 s after release


def test_torque_in_the_drivers_direction_is_untouched():
  helping = run(10 * MPH, 200.0, [(100, 0.0, False), (50, -300.0, True)])  # driver pushes right, like the controller
  alone = run(10 * MPH, 200.0, [(150, 0.0, False)])
  assert helping[-1] == pytest.approx(alone[-1], abs=0.05)


@pytest.mark.parametrize("mph,kept", [(20, 0.0), (25, 0.5), (30, 1.0), (50, 1.0)])
def test_yield_is_full_to_20_mph_and_gone_from_30_mph(mph, kept):
  assert 1.0 - shaping.driver_yield(mph * MPH) == pytest.approx(kept, abs=1e-6)


def test_highway_lane_keeping_is_unchanged_by_a_press():
  angle = 8.0
  pressed = run(60 * MPH, angle, [(100, 0.0, False), (50, 300.0, True)])
  alone = run(60 * MPH, angle, [(100, 0.0, False), (50, 0.0, True)])
  assert pressed == pytest.approx(alone)


def test_a_steering_pressed_bit_without_torque_changes_nothing():
  pressed = run(10 * MPH, 200.0, [(100, 0.0, False), (50, 0.0, True)])
  alone = run(10 * MPH, 200.0, [(100, 0.0, False), (50, 0.0, True)])
  assert pressed == alone


@pytest.mark.parametrize("sign", [-1., 1.])
def test_held_push_when_lateral_reactivates(sign):
  lac, vm = controller()
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  out = []
  for frame in range(140):
    pressing = frame < 70
    cs = structs.CarState.new_message(vEgo=10 * MPH, steeringAngleDeg=sign * 200., steeringTorque=sign * 300. if pressing else 0.,
                                      steeringPressed=pressing, brakePressed=pressing, leftBlinker=sign > 0., rightBlinker=sign < 0.)
    lac.reported_steering_torque = out[-1] if out else 0.
    command, _, _ = lac.update(frame >= 50, cs, vm, params, False, 0., False, 0.3)
    out.append(command)
  assert all(c == 0. for c in out[:70])
  assert max(abs(b - a) for a, b in zip(out[69:], out[70:], strict=False)) < 0.05
  assert sign * out[-1] < -0.9


@pytest.mark.parametrize("mph,kept", [(10, 0.), (20, 0.), (25, 0.5), (30, 1.), (50, 1.)])
def test_held_push_on_entry_preserves_the_speed_blend_and_help(mph, kept):
  lac, _ = controller()
  policy = lac.starpilot_extension.policy
  cs = SimpleNamespace(vEgo=mph * MPH, steeringTorque=200., steeringPressed=True)
  policy.pressed_time = shaping.SONATA_YIELD_ENGAGE_S
  lac.reported_steering_torque = 0.
  assert policy._yield_to_driver(-0.8, cs, starting=True) == pytest.approx(-0.8 * kept)
  assert policy._yield_to_driver(0.4, cs, starting=False) == 0.4


@pytest.mark.parametrize("starting,report,age", [
  (False, 0., 1.), (True, 0., DT_CTRL), (True, -0.01, 1.), (True, 0.1, 1.), (True, None, 1.), (True, float('nan'), 1.),
])
def test_new_push_or_unconfirmed_neutral_keeps_the_yield_ramp(starting, report, age):
  lac, _ = controller()
  policy = lac.starpilot_extension.policy
  cs = SimpleNamespace(vEgo=10 * MPH, steeringTorque=200., steeringPressed=True)
  lac.reported_steering_torque = report
  policy.pressed_time = age
  command = policy._yield_to_driver(-0.8, cs, starting=starting)
  assert command == pytest.approx(-0.8 * (1. - DT_CTRL / shaping.SONATA_YIELD_ENGAGE_S))


@pytest.mark.parametrize("sign", [-1., 1.])
def test_entry_credit_requires_current_driver_effort(sign):
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  threshold = CarControllerParams(cp).STEER_THRESHOLD
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  step = DT_CTRL / shaping.SONATA_YIELD_ENGAGE_S

  def first_active(torque):
    lac, vm = controller()
    policy = lac.starpilot_extension.policy
    cs = structs.CarState.new_message(vEgo=10 * MPH, steeringAngleDeg=sign * 200., steeringTorque=sign * 200., steeringPressed=True)
    lac.reported_steering_torque = 0.
    for _ in range(30):
      lac.update(False, cs, vm, params, False, 0., False, 0.3)
    # The filtered press bit can stay high after the current effort drops below the threshold.
    cs.steeringTorque = sign * torque
    command, _, _ = lac.update(True, cs, vm, params, False, 0., False, 0.3)
    return lac, vm, cs, policy, command

  _, _, _, _, baseline = first_active(0.)
  assert sign * baseline < 0.
  for torque in (0., 1., threshold - 1., threshold, float('nan'), float('inf')):
    lac, vm, cs, policy, command = first_active(torque)
    expected = step if math.isfinite(torque) and torque else 0.
    assert policy.yield_level == pytest.approx(expected)
    assert command == pytest.approx(baseline * (1. - expected))
    # Crossing the threshold after engagement must keep the ordinary in-motion ramp.
    cs.steeringTorque = sign * (threshold + 1.)
    lac.update(True, cs, vm, params, False, 0., False, 0.3)
    assert policy.yield_level == pytest.approx(expected + step)
  _, _, _, policy, command = first_active(threshold + 1.)
  assert command == 0. and policy.yield_level == 1.


def test_entry_credit_is_continuous_through_the_first_transmitted_count():
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  limit = CarControllerParams(cp).STEER_MAX
  midpoint = np.float32(0.5 / limit)
  assert [round(float(value) * limit) for value in (np.nextafter(midpoint, np.float32(0.)), midpoint)] == [0, 1]
  ordinary = DT_CTRL / shaping.SONATA_YIELD_ENGAGE_S
  for value in (np.nextafter(midpoint, np.float32(0.)), midpoint, np.float32(1. / limit)):
    lac, _ = controller()
    policy = lac.starpilot_extension.policy
    policy.pressed_time = 1.
    lac.reported_steering_torque = 0.
    cs = SimpleNamespace(vEgo=10 * MPH, steeringTorque=200., steeringPressed=True)
    command = policy._yield_to_driver(-float(value) / (1. - ordinary), cs, starting=True)
    assert round(float(np.float32(command)) * limit) == -round(float(value) * limit)
    assert ordinary <= policy.yield_level < 2. * ordinary
    cs.steeringTorque, cs.steeringPressed = 0., False
    assert policy._yield_to_driver(-0.1, cs, starting=False) <= -0.09


def test_driver_reversal_after_entry_keeps_help_in_the_new_direction():
  lac, _ = controller()
  policy = lac.starpilot_extension.policy
  policy.pressed_time = 1.
  lac.reported_steering_torque = 0.
  cs = SimpleNamespace(vEgo=10 * MPH, steeringTorque=200., steeringPressed=True)
  assert policy._yield_to_driver(-0.2, cs, starting=True) == 0.
  cs.steeringTorque = -200.
  assert policy._yield_to_driver(-0.2, cs, starting=False) == -0.2


# 3. Turns start as StarPilot starts them ------------------------------------------------------------------------

REPO = Path(__file__).parents[3]


def test_no_sonata_specific_turn_or_lane_change_start_is_left():
  assert not (REPO / "starpilot" / "lateral" / "sonata_turn_start.py").exists()
  for path in ("starpilot/navigation/intent.py", "selfdrive/modeld/modeld.py", "selfdrive/controls/lib/desire_helper.py",
               "starpilot/lateral/auto_lane_change.py", "starpilot/lateral/adjacent_lane_evidence.py",
               "starpilot/lateral/signal_turn.py", "selfdrive/controls/controlsd.py"):
    source = (REPO / path).read_text()
    for name in ("sonata_turn_start", "location_gated", "turn_override_ends", "require_verified_adjacent_lane", "near_field"):
      assert name not in source, (path, name)


def test_no_driver_start_rule_for_left_turns_is_left():
  intent = (REPO / "starpilot/navigation/intent.py").read_text()
  controls = (REPO / "selfdrive/controls/controlsd.py").read_text()
  for name in ("driver_left", "left_spent", "_select("):
    assert name not in intent, name
  assert "automatic_left_blocked" not in controls
  assert "automatic=automatic_turn," in controls


# 4. The steering-unavailable chime ------------------------------------------------------------------------------

@pytest.mark.parametrize("fingerprint,pressed,chimes", [
  (CAR.HYUNDAI_SONATA_HYBRID, True, False),   # Dec 4 segment 3: the driver turning the car, a 0.16 s EPS dropout
  (CAR.HYUNDAI_SONATA_HYBRID, False, True),   # nobody steering: the driver must hear that steering is gone
  (TOYOTA.TOYOTA_COROLLA_TSS2, True, True),   # other cars keep StarPilot's alert
])
def test_steering_unavailable_chimes_only_when_the_driver_is_not_already_steering(fingerprint, pressed, chimes):
  from openpilot.selfdrive.selfdrived.events import AudibleAlert, VisualAlert, temporary_steering_advisory
  cp = interfaces[fingerprint].get_non_essential_params(fingerprint)
  cs = structs.CarState.new_message(steeringPressed=pressed, steerFaultTemporary=True)
  alert = temporary_steering_advisory(cp, cs, None, True, 0, None)
  assert alert.alert_text_1 == "Steering Assist Temporarily Unavailable"
  assert alert.visual_alert == VisualAlert.steerRequired  # the banner always shows
  assert (alert.audible_alert == AudibleAlert.prompt) == chimes


def test_sonata_recorded_predictor_replays_the_actual_command_and_center_trial():
  from openpilot.starpilot.flm.controller_replay import _run, restore_snapshot, snapshot_from_values
  from openpilot.starpilot.flm.global_runtime import GlobalRuntime
  from openpilot.starpilot.flm.native_refinement_wire import valid_inputs
  from openpilot.starpilot.flm.offroad_surface import replay_source, ROUTE_NAMES
  from openpilot.starpilot.flm.torque_adapter import Objective

  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  ci = interfaces[CAR.HYUNDAI_SONATA_HYBRID](cp)
  live, vm = controller()
  runtime = GlobalRuntime(cp.as_reader(), ci, live)
  runtime.identity = 'c' * 64
  runtime.eligible = True
  replay, replay_vm = controller()
  probe, probe_vm = controller()
  objective = Objective('feedforward', 'high', 'steady')
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  cs = structs.CarState.new_message(vEgo=15.)
  change = dict.fromkeys(ROUTE_NAMES, 0.)
  change['friction_threshold_fast'] = -.005
  different = checkpoints = 0
  for tick in range(151):
    runtime.now_ns = 1_000_000_000 + tick * 10_000_000
    live.reported_steering_torque = None if tick == 91 else .02 * math.sin(tick * .04)
    curve = .00027 * math.sin(tick * .05)
    runtime.begin_frame(cs, vm, params, active=True, safety_limited=False, desired_curvature=curve, curvature_limited=False,
                        lat_delay=.3, raw_model_curvature=curve, model_source_ns=runtime.now_ns)
    assert runtime.replay_inputs and valid_inputs(runtime.replay_inputs), runtime.reason
    if runtime.snapshot:
      snapshot = snapshot_from_values(runtime.snapshot)
      restore_snapshot(replay, replay_vm, snapshot)
      restore_snapshot(probe, probe_vm, snapshot)
      checkpoints += 1
    expected = live.update(True, cs, vm, params, False, curve, False, .3)[0]
    actual, _ = _run(replay, replay_vm, runtime.replay_inputs, objective, (0., 0.))
    assert actual == expected
    trial = replay_source(change, runtime.baseline_revision, controller_mode='sonata')
    candidate, _ = _run(probe, probe_vm, runtime.replay_inputs, objective, (0., 0.), effect_trial=trial)
    different += candidate != actual
    runtime.last_capture_frame = runtime.frame_sequence
  assert checkpoints == 4 and different > 0
