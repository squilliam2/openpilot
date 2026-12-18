"""Dec 5 fixes, from the owner's Dec 4 drives (SONATA.md, "Dec 5"). The owner's ask: lane changes and turns start
exactly as with the StarPilot controller; the Sonata controller only steers them.

1. Lane changes never started with the Sonata controller. modeld (20 Hz) gated them on SubMaster.all_checks() for
   carState/carControl, whose frequency check expects 100 Hz and can never pass there; and the near-field free-lane
   check it also required passed on 0-5 % of frames. modeld, DesireHelper and the free-lane check are StarPilot's again.
2. The controller fought the driver in turns, asking for up to full torque against them. It now yields torque that
   pushes against a pressing driver below 20 mph (none from 30 mph).
3. Turns: the Sonata-only start rules (model forecast or a driver-started turn, Dec 2-4; a driver-started left turn,
   Dec 16) are gone; with Automatic Turn Initiation on, the signal starts the turn below 20 mph exactly as StarPilot
   does on every other car. Only where the car has learned the corner of a left turn does that turn's pulse wait
   until the corner is near (Dec 17, starpilot/navigation/turn_corners.py and its tests).
4. A 0.16 s EPS dropout while the driver was turning the car chimed (StarPilot's Always On Lateral raises the alert on
   Hyundai even while the driver steers). The banner stays; the chime only sounds when the driver is not steering.
"""
import ast
from pathlib import Path
import math
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.cereal.messaging import FrequencyTracker
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.controller_selection import ControllerMode
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.lateral.turn_initiation_preferences import KEY as TURN_KEY
from openpilot.starpilot.navigation.intent import TurnIntent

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


# 3. Turns start as StarPilot starts them ------------------------------------------------------------------------

REPO = Path(__file__).parents[3]
SERVICES = ("carState", "carControl", "deviceState", "longitudinalPlan")


def test_no_sonata_specific_turn_or_lane_change_start_is_left():
  assert not (REPO / "starpilot" / "lateral" / "sonata_turn_start.py").exists()
  for path in ("starpilot/navigation/intent.py", "selfdrive/modeld/modeld.py", "selfdrive/controls/lib/desire_helper.py",
               "starpilot/lateral/auto_lane_change.py", "starpilot/lateral/adjacent_lane_evidence.py",
               "starpilot/lateral/signal_turn.py", "selfdrive/controls/controlsd.py"):
    source = (REPO / path).read_text()
    for name in ("sonata_turn_start", "location_gated", "turn_override_ends", "require_verified_adjacent_lane", "near_field"):
      assert name not in source, (path, name)


def _intent(tmp_path, cp):
  params = Params(str(tmp_path))
  params.put_bool(TURN_KEY, True, block=True)
  return TurnIntent(params, cp)


def _drive(intent, schedule):
  """schedule: (seconds, mph, left, right, steering torque). Returns the desire on every model frame."""
  now, out = 20_000_000_000, []
  sm = SimpleNamespace()
  for seconds, mph, left, right, torque in schedule:
    for _ in range(round(seconds / .05)):
      now += 50_000_000
      cs = SimpleNamespace(canValid=True, canTimeout=False, gearShifter="drive", vEgo=mph * MPH, standstill=mph == 0,
                           brakePressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
                           leftBlinker=left, rightBlinker=right, leftBlindspot=False, rightBlindspot=False,
                           steeringPressed=abs(torque) >= 150, steeringTorque=torque, steeringAngleDeg=0.)
      data = {"carState": cs, "carControl": SimpleNamespace(latActive=True, currentCurvature=-.01 if torque > 0 else 0.),
                  "deviceState": SimpleNamespace(started=True, startedMonoTime=1),
                  "longitudinalPlan": SimpleNamespace(shouldStop=False, modelMonoTime=now)}
      sm = type("SM", (dict,), {})(data)
      sm.valid = dict.fromkeys(SERVICES, True)
      sm.alive = dict.fromkeys(SERVICES, True)
      sm.logMonoTime = dict.fromkeys(SERVICES, now)
      out.append(intent.select(sm, now, log.Desire.none, supported=True, model_stop=False))
  return out


DRIVES = {
  "left turn at 12 mph": [(1, 15, False, False, 0), (3, 12, True, False, 0), (2, 10, True, False, 200)],
  "right turn at 8 mph, driver helping": [(1, 10, False, False, 0), (2, 8, False, True, -200), (1, 8, False, False, 0)],
  "signal at 25 mph": [(3, 25, True, False, 0)],
  "signal flicker": [(.2, 10, True, False, 0), (.2, 10, False, False, 0), (.2, 10, False, True, 0)],
}


@pytest.mark.parametrize("drive", DRIVES)
def test_sonata_turns_start_exactly_as_on_any_starpilot_car(tmp_path, drive):
  sonata = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  other = interfaces[TOYOTA.TOYOTA_COROLLA_TSS2].get_non_essential_params(TOYOTA.TOYOTA_COROLLA_TSS2)
  assert _drive(_intent(tmp_path / "s", sonata), DRIVES[drive]) == _drive(_intent(tmp_path / "o", other), DRIVES[drive])


def test_the_signal_starts_a_slow_turn_at_once(tmp_path):
  sonata = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  out = _drive(_intent(tmp_path, sonata), [(1, 12, False, False, 0), (2, 12, True, False, 0)])
  assert set(out[:20]) == {log.Desire.none}
  assert set(out[22:]) == {log.Desire.turnLeft}  # within 0.1 s of the signal, no wheel input needed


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
