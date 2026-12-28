import numpy as np
import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.sonata_longitudinal import (CRAWL_SPEED, ENTRY_HOLD_SPEED, ENTRY_MIN_BRAKE, LASH_EXIT_RISE, LASH_HIGH, LASH_LOW, LASH_RISE,
                                                     LAUNCH_ACCEL, LAUNCH_CREEP_END, LAUNCH_RISE, LAUNCH_SPEED, LAUNCH_STALL_ACCEL,
                                                     LAUNCH_STALL_MIN_ACCEL, LAUNCH_STALL_SECONDS, LAUNCH_STEEP_PITCH, LAUNCH_STEP, SonataLaunch,
                                                     ROLLING_HOLD_MIN,
                                                     STOP_REQUEST_CRAWL_FRAMES, STOP_REQUEST_DELAY_FRAMES,
                                                     SonataSoftStop, SonataStopEntry, LongCtrlState)
from opendbc.car.hyundai.values import CAR, DBC

# Route 00000020 at 1215.5 s, 10 Hz: (vEgo, planner stopping request, standstill). The request reached
# -2.0 while the car still rolled, and the stop ended with a jolt.
ROUTE_20_STOP = [[1.061, -0.758, 0], [0.994, -0.878, 0], [0.928, -0.958, 0], [0.871, -1.058, 0], [0.809, -1.158, 0],
                 [0.741, -1.258, 0], [0.663, -1.358, 0], [0.581, -1.448, 0], [0.481, -1.568, 0], [0.388, -1.648, 0],
                 [0.305, -1.758, 0], [0.224, -1.858, 0], [0.152, -1.958, 0], [0.106, -2.008, 0], [0.078, -2.008, 1],
                 [0.071, -2.008, 1], [0.067, -2.008, 1], [0.057, -2.008, 1], [0.047, -2.008, 1], [0.042, -2.008, 1],
                 [0.038, -2.008, 1], [0.036, -2.008, 1], [0.032, -2.008, 1], [0.031, -2.008, 1], [0.029, -2.008, 1],
                 [0.027, -2.008, 1], [0.025, -2.008, 1], [0.021, -2.008, 1], [0.018, -2.008, 1], [0.019, -2.008, 1],
                 [0.019, -2.008, 1], [0.018, -2.008, 1], [0.017, -2.008, 1], [0.017, -2.008, 1]]

# Route 00000023 at 1481.9 s, 10 Hz: (vEgo, planner stopping request, standstill). StopReq went out at
# 0.93 m/s and the car braked at -0.8 to -0.9 m/s^2 until the wheels stopped, against a request easing to -0.15.
ROUTE_23_STOP = [[0.93, -0.88, 0], [0.85, -0.98, 0], [0.77, -1.10, 0], [0.69, -1.18, 0], [0.60, -1.28, 0], [0.51, -1.41, 0],
                 [0.43, -1.49, 0], [0.34, -1.59, 0], [0.25, -1.69, 0], [0.18, -1.79, 0], [0.12, -1.89, 0], [0.09, -1.99, 1],
                 [0.07, -2.00, 1], [0.06, -2.00, 1], [0.05, -2.00, 1], [0.05, -2.00, 1], [0.04, -2.00, 1], [0.04, -2.00, 1],
                 [0.04, -2.00, 1], [0.03, -2.00, 1], [0.03, -2.00, 1], [0.03, -2.00, 1], [0.02, -2.00, 1]]


def params(car=CAR.HYUNDAI_SONATA_HYBRID, alpha=True, release=False):
  return CarInterface.get_params(car, gen_empty_fingerprint(), [], alpha, release, False)


def replay(rows, steps=10):
  policy = SonataSoftStop()
  policy.update(rows[0][1], rows[0][0], False, LongCtrlState.pid, True)
  out = []
  for (v0, a0, ss), (v1, a1, _) in zip(rows, rows[1:] + rows[-1:], strict=True):
    for step in range(steps):
      w = step / steps
      speed, accel = v0 + (v1 - v0) * w, a0 + (a1 - a0) * w
      out.append((speed, bool(ss), accel, policy.update(accel, speed, bool(ss), LongCtrlState.stopping, True)))
  return policy, out


def test_route_20_stop_ends_softly_then_restores_full_hold():
  policy, out = replay(ROUTE_20_STOP)
  rolling_slow = [(planner, sent) for speed, ss, planner, sent in out if not ss and speed < 0.5]
  assert min(planner for planner, _ in rolling_slow) < -1.9
  assert min(sent for _, sent in rolling_slow) >= -0.51
  # Never brakes harder than the planner, and the request never jumps while rolling.
  assert all(sent >= planner - 1e-9 for _, _, planner, sent in out)
  rolling = [sent for _, ss, _, sent in out if not ss]
  assert max(abs(b - a) for a, b in zip(rolling, rolling[1:], strict=False)) <= 0.1 + 1e-9
  # Stopped: back to the planner's full hold at 1 m/s^3 and never weaker on the way.
  held = [sent for _, ss, _, sent in out if ss]
  assert all(b <= a + 1e-9 for a, b in zip(held, held[1:], strict=False))
  assert max(a - b for a, b in zip(held, held[1:], strict=False)) <= 0.01 + 1e-9
  for _ in range(300):
    policy.update(-2.008, 0.0, True, LongCtrlState.stopping, True)
  assert policy.output == pytest.approx(-2.008)


@pytest.mark.parametrize('standstill', [False, True])
def test_braking_beyond_normal_hold_ramp_is_never_softened(standstill):
  policy = SonataSoftStop(stop_accel=-2.0)
  policy.update(-1.5, .3, False, LongCtrlState.stopping, True)
  for request in (-2.05, -2.7, -3.4, -3.5):
    assert policy.update(request, .1, standstill, LongCtrlState.stopping, True) == request
  if standstill:
    assert policy.update(-2., .05, False, LongCtrlState.stopping, True) == -2.


def test_lighter_controller_request_immediately_bounds_the_stop_ramp():
  policy = SonataSoftStop()
  assert policy.update(-2.6, .7, False, LongCtrlState.stopping, True) == -2.6
  assert policy.update(-.4, .6, False, LongCtrlState.stopping, True) == -.4
  assert policy.update(0., .4, False, LongCtrlState.stopping, True) == 0.


@pytest.mark.parametrize('speed, entry, peak', [
  (1.101, -.782, -.892),  # route 23, segment 10
  (1.003, -.756, -.845),  # segment 13
  (1.002, -.813, -.854),  # segment 24
])
def test_the_stopping_ramp_adds_little_braking_before_the_hold_table_takes_over(speed, entry, peak):
  policy = SonataSoftStop()
  policy.update(entry, speed, False, LongCtrlState.pid, True)
  out = []
  for i in range(1, 351):
    v = max(0., speed - .0075 * (i - 1))
    out.append(policy.update(max(-2., entry - .01 * i), v, v < .09, LongCtrlState.stopping, True))
  assert min(out[:40]) == pytest.approx(peak, abs=.03)
  assert min(out[:40]) > entry - .12
  assert out[-1] == -2.


@pytest.mark.parametrize('warning', ['none', 'fcw', 'invalid', 'override', 'pedal', 'aeb', 'timeout', 'gas'])
def test_start_of_a_stop_on_classic_scc_is_the_same_with_and_without_warnings(warning):
  cp = params()
  ci = CarInterface(cp)
  ci.update([])
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [("SCC12", 0)], 0)
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.hudControl.setSpeed = 20
  cc.hudControl.visualAlert = 'fcw' if warning == 'fcw' else 'none'
  cc.cruiseControl.override = warning == 'override'
  cs = ci.CS.out
  cs.canValid = warning != 'invalid'
  cs.canTimeout = warning == 'timeout'
  cs.stockAeb = warning == 'aeb'
  cs.gasPressed = warning == 'gas'
  cs.brakePressed = warning == 'pedal'
  cs.standstill = False
  cs.aEgo = -.67
  for i in range(16):
    cc.actuators.longControlState = LongCtrlState.stopping if i >= 2 else LongCtrlState.pid
    cc.actuators.accel = -.782 - .01 * max(0, i - 1)
    cs.vEgo = 1.101 - .0067 * max(0, i - 2)
    applied, messages = ci.CC.update(cc.as_reader(), ci.CS, i * 10_000_000)
    if i % 2 == 0:
      parser.update((1_000_000_000 + i * 10_000_000, messages))
      # Still rolling at about 1 m/s: the factory stop waits for standstill unless the driver overrides.
      assert parser.vl["SCC12"]["StopReq"] == int(i >= 2 and warning == 'override')
      if i == 10:
        assert applied.accel == pytest.approx(-.782 - .09, abs=.012)


@pytest.mark.parametrize('speed', [.4, -.4])
def test_rolling_again_during_hold_restore_gets_full_requested_braking(speed):
  policy = SonataSoftStop()
  policy.update(-1.8, .15, False, LongCtrlState.stopping, True)
  policy.update(-2., 0., True, LongCtrlState.stopping, True)
  assert policy.update(-2., speed, False, LongCtrlState.stopping, True) == -2.


def test_stopped_hold_never_relaxes_when_standstill_flickers():
  policy = SonataSoftStop()
  policy.update(-1.0, 0.2, False, LongCtrlState.stopping, True)
  for _ in range(200):
    policy.update(-2.0, 0.0, True, LongCtrlState.stopping, True)
  held = policy.output
  for speed in (0.02, 0.05, 0.12):
    assert policy.update(-2.0, speed, False, LongCtrlState.stopping, True) <= held + 1e-9
    held = policy.output


@pytest.mark.parametrize('state', [LongCtrlState.pid, LongCtrlState.starting, LongCtrlState.off])
def test_outside_stopping_the_request_is_unchanged(state):
  policy = SonataSoftStop()
  for accel, speed in ((-2.5, 0.3), (-1.0, 5.0), (0.8, 0.0), (-3.5, 0.1)):
    assert policy.update(accel, speed, False, state, True) == accel


def test_inactive_override_saturated_and_fast_requests_are_unchanged():
  policy = SonataSoftStop()
  assert policy.update(-2.0, 0.3, False, LongCtrlState.stopping, False) == -2.0
  assert policy.update(-3.5, 0.3, False, LongCtrlState.stopping, True) == -3.5
  assert policy.update(-2.0, 3.5, False, LongCtrlState.stopping, True) == -2.0
  # The rolling cap never asks for positive acceleration and never weakens below the table.
  policy = SonataSoftStop()
  for speed in np.linspace(3.0, 0.05, 60):
    sent = policy.update(-2.0, float(speed), False, LongCtrlState.stopping, True)
    assert -2.0 <= sent <= 0.0


@pytest.mark.parametrize('car', [CAR.HYUNDAI_SONATA_HYBRID, CAR.HYUNDAI_SONATA, CAR.GENESIS_G90])
@pytest.mark.parametrize('alpha', [False, True])
def test_only_the_sonata_hybrid_with_openpilot_longitudinal_uses_it(car, alpha):
  cp = params(car, alpha)
  ci = CarInterface(cp)
  assert (ci.CC.sonata_soft_stop is not None) == (car == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl)


@pytest.mark.parametrize("phase", [0, 1])
def test_sonata_hold_never_pairs_stop_request_with_positive_accel(phase):
  ci = CarInterface(params())
  ci.update([])
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [("SCC12", 0)], 0)
  cc = structs.CarControl(enabled=True, longActive=True)
  ci.CS.out.standstill = True
  # A positive request can arrive two control ticks before the state catches up.
  # Exercise both alignments to the 50 Hz SCC packet, including the first PID release.
  for frame in range(8 + phase):
    tick = frame - phase
    cc.actuators.longControlState = LongCtrlState.stopping if 2 <= tick < 6 else LongCtrlState.pid
    cc.actuators.accel = -2.0 if tick < 4 else 0.0732357
    output, messages = ci.CC.update(cc.as_reader(), ci.CS, frame * 10_000_000)
    expected = -2.0 if tick < 4 else 0.0 if tick < 6 else 0.0732357
    assert output.accel == pytest.approx(expected)
    parser.update((1_000_000_000 + frame * 10_000_000, messages))
    if frame % 2 == 0:
      assert parser.vl["SCC12"]["StopReq"] == int(2 <= tick < 6)
      for field in ("aReqValue", "aReqRaw"):
        assert parser.vl["SCC12"][field] == pytest.approx(round(expected, 2))


@pytest.mark.parametrize("speed,release", [(0.0, 0.07), (3.01, 0.8), (5.0, 0.8), (20.0, 0.8)])
def test_sonata_rolling_stop_release_without_hold(speed, release):
  ci = CarInterface(params())
  ci.update([])
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [("SCC12", 0)], 0)
  cc = structs.CarControl(enabled=True, longActive=True)
  # The old stopping enum alone does not imply an active hold. A rolling stop
  # can end before StopReq becomes due, even immediately after reaching rest.
  for frame in range(6):
    ci.CS.out.standstill = speed == 0.0 and frame >= 2
    ci.CS.out.vEgo = speed if frame >= 2 else max(speed, 0.1)
    cc.actuators.longControlState = LongCtrlState.stopping if frame < 4 else LongCtrlState.pid
    cc.actuators.accel = -0.5 if frame < 2 else release
    output, messages = ci.CC.update(cc.as_reader(), ci.CS, frame * 10_000_000)
    parser.update((1_000_000_000 + frame * 10_000_000, messages))
    if frame >= 2:
      assert output.accel == pytest.approx(release)
      assert parser.vl["SCC12"]["StopReq"] == 0
      for field in ("aReqValue", "aReqRaw"):
        assert parser.vl["SCC12"][field] == pytest.approx(release)


def test_classic_can_sends_the_soft_request_and_panda_accepts_every_frame():
  from opendbc.safety.tests.libsafety import libsafety_py
  from opendbc.safety.tests.libsafety.libsafety_py import make_CANPacket

  cp = params()
  assert cp.openpilotLongitudinalControl
  native = libsafety_py.libsafety
  assert native.set_safety_hooks(cp.safetyConfigs[-1].safetyModel.raw, cp.safetyConfigs[-1].safetyParam) == 0
  native.init_tests()
  native.set_controls_allowed(True)
  ci = CarInterface(cp)
  ci.update([])
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [("SCC12", 0)], 0)
  command = structs.CarControl(enabled=True, longActive=True)
  command.hudControl.setSpeed = 20
  sent = []
  for frame in range(200):
    command.actuators.longControlState = LongCtrlState.stopping if frame < 160 else LongCtrlState.pid
    command.actuators.accel = -2.0 if frame < 160 else 0.5
    ci.CS.out.vEgo = max(0.0, 0.5 - frame * 0.005)
    ci.CS.out.standstill = ci.CS.out.vEgo == 0.0
    native.set_timer(frame * 10_000)
    actuators, messages = ci.CC.update(command.as_reader(), ci.CS, frame * 10_000_000)
    for address, data, bus in messages:
      assert native.safety_tx_hook(make_CANPacket(address, bus, data)), (frame, address, data)
    if frame % 2 == 0:
      parser.update((1_000_000_000 + frame * 10_000_000, messages))
      assert parser.vl["SCC12"]["aReqRaw"] == pytest.approx(actuators.accel, abs=0.011)
      assert parser.vl["SCC12"]["aReqValue"] == pytest.approx(actuators.accel, abs=0.011)
      # The wheels stop at frame 100; the factory stop only takes over the hold 0.3 s later.
      assert parser.vl["SCC12"]["StopReq"] == (1 if 100 + STOP_REQUEST_DELAY_FRAMES <= frame < 160 else 0), frame
    sent.append((ci.CS.out.vEgo, actuators.accel))
  assert min(accel for speed, accel in sent if 0.0 < speed < 0.5) >= -0.51
  # a positive request at rest is bounded by the launch ceiling until the car has had time to move, then released
  assert 0.0 < sent[-1][1] <= 0.5


def stop_requests(rows, steps=10):
  policy = SonataSoftStop()
  policy.update(rows[0][1], rows[0][0], False, LongCtrlState.pid, True)
  assert policy.stop_request(False) is False
  out = []
  for (v0, a0, ss), (v1, a1, _) in zip(rows, rows[1:] + rows[-1:], strict=True):
    for step in range(steps):
      w = step / steps
      speed, accel = v0 + (v1 - v0) * w, a0 + (a1 - a0) * w
      sent = policy.update(accel, speed, bool(ss), LongCtrlState.stopping, True)
      out.append((speed, bool(ss), accel, sent, policy.stop_request(True)))
  return policy, out


@pytest.mark.parametrize('rows', [ROUTE_20_STOP, ROUTE_23_STOP], ids=['route20', 'route23'])
def test_rolling_soft_stop_withholds_stop_request_until_the_wheels_have_stopped(rows):
  _, out = stop_requests(rows)
  first_still = next(i for i, row in enumerate(out) if row[1])
  assert first_still > 0
  # Rolling: the factory stop never takes over, so only the softened request brakes the car.
  handover = first_still + STOP_REQUEST_DELAY_FRAMES - 1  # the 30th standstill frame
  assert not any(req for _, _, _, _, req in out[:handover])
  assert min(sent for speed, ss, _, sent, _ in out if not ss and speed < 0.5) >= -0.51
  # Stopped for 0.3 s: StopReq comes on and stays on for the hold.
  assert all(req for _, _, _, _, req in out[handover:])


def test_stop_that_begins_at_standstill_requests_the_hold_at_once():
  policy = SonataSoftStop()
  policy.update(0.3, 0.0, True, LongCtrlState.pid, True)
  policy.update(-0.5, 0.0, True, LongCtrlState.stopping, True)
  assert policy.stop_request(True)


@pytest.mark.parametrize('firm', [-2.05, -2.7, -3.5])
def test_firm_braking_keeps_the_factory_stop_for_the_rest_of_the_stop(firm):
  policy = SonataSoftStop(stop_accel=-2.0)
  policy.update(-1.0, 0.9, False, LongCtrlState.stopping, True)
  assert not policy.stop_request(True)
  assert policy.update(firm, 0.8, False, LongCtrlState.stopping, True) == firm
  assert policy.stop_request(True)
  policy.update(-0.5, 0.6, False, LongCtrlState.stopping, True)
  assert policy.stop_request(True)


def test_rolling_again_after_stopping_requests_the_factory_stop():
  policy = SonataSoftStop()
  policy.update(-0.8, 0.5, False, LongCtrlState.stopping, True)
  policy.update(-0.1, 0.0, True, LongCtrlState.stopping, True)
  assert not policy.stop_request(True)
  assert policy.update(-0.2, 0.4, False, LongCtrlState.stopping, True) == -0.2
  assert policy.stop_request(True)


def test_crawling_without_standstill_still_gets_the_stop_request():
  policy = SonataSoftStop()
  policy.update(-0.8, 0.9, False, LongCtrlState.stopping, True)
  for frame in range(STOP_REQUEST_CRAWL_FRAMES):
    policy.update(-0.1, CRAWL_SPEED - 0.05, False, LongCtrlState.stopping, True)
    assert policy.stop_request(True) == (frame + 1 >= STOP_REQUEST_CRAWL_FRAMES)


@pytest.mark.parametrize('state', [LongCtrlState.pid, LongCtrlState.starting, LongCtrlState.off])
def test_stop_request_outside_a_soft_stop_is_unchanged(state):
  policy = SonataSoftStop()
  policy.update(-0.8, 0.5, False, LongCtrlState.stopping, True)
  policy.update(-0.8, 0.5, False, state, True)
  assert policy.stop_request(False) is False
  assert policy.stop_request(True) is True


def test_override_or_inactive_stopping_keeps_the_stop_request():
  policy = SonataSoftStop()
  policy.update(-0.8, 0.5, False, LongCtrlState.stopping, True)
  assert not policy.stop_request(True)
  policy.update(-0.8, 0.5, False, LongCtrlState.stopping, False)
  assert policy.stop_request(True)
  # A new soft stop starts from scratch.
  policy.update(-0.8, 0.5, False, LongCtrlState.stopping, True)
  assert not policy.stop_request(True)


@pytest.mark.parametrize('pitch,delay', [(0.06, 1), (-0.06, 1), (0.03, 1), (0.02, STOP_REQUEST_DELAY_FRAMES),
                                         (None, STOP_REQUEST_DELAY_FRAMES), (float('nan'), STOP_REQUEST_DELAY_FRAMES)])
def test_on_a_grade_the_hold_is_requested_as_soon_as_the_wheels_stop(pitch, delay):
  policy = SonataSoftStop()
  policy.update(-0.8, 0.5, False, LongCtrlState.stopping, True, pitch=pitch)
  assert not policy.stop_request(True)
  for frame in range(STOP_REQUEST_DELAY_FRAMES + 1):
    policy.update(-0.3, 0.0, True, LongCtrlState.stopping, True, pitch=pitch)
    assert policy.stop_request(True) == (frame + 1 >= delay), frame


def test_a_grade_never_sends_the_stop_request_while_still_rolling():
  policy = SonataSoftStop()
  for speed in np.linspace(0.9, 0.1, 50):
    policy.update(-0.8, float(speed), False, LongCtrlState.stopping, True, pitch=0.08)
    assert not policy.stop_request(True)


@pytest.mark.parametrize('pitch', [0.0, 0.06])
def test_classic_can_passes_the_road_pitch_to_the_hold(pitch):
  cp = params()
  ci = CarInterface(cp)
  ci.update([])
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [("SCC12", 0)], 0)
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.hudControl.setSpeed = 20
  cc.orientationNED = [0.0, pitch, 0.0]
  cc.actuators.longControlState = LongCtrlState.stopping
  cc.actuators.accel = -0.8
  ci.CS.out.vEgo, ci.CS.out.standstill = 0.4, False
  ci.CC.update(cc.as_reader(), ci.CS, 0)
  ci.CS.out.vEgo, ci.CS.out.standstill = 0.0, True
  # SCC12 goes out every other frame; frame 2 is the first one after the wheels stop.
  for frame in (1, 2):
    _, messages = ci.CC.update(cc.as_reader(), ci.CS, frame * 10_000_000)
    parser.update((1_000_000_000 + frame * 10_000_000, messages))
  assert parser.vl["SCC12"]["StopReq"] == int(pitch != 0.0)


def stop_from(speed0, entry, has_lead, plan=0.0, frames=400):
  """PID braking at `entry` down to speed0, then the stop: LongControl's ramp toward -2.0 at 1 m/s^3 under SonataStopEntry, and SonataSoftStop.
  plan: the planner's request in every frame of the stop, or a function of the frame."""
  hold, policy = SonataStopEntry(), SonataSoftStop()
  policy.update(entry, speed0 + 0.05, False, LongCtrlState.pid, True)
  hold.begin(entry, speed0, False)
  previous, ramp, speed, out = entry, min(entry, 0.0), speed0, []
  for i in range(frames):
    ramp = max(-2.0, ramp - 0.01)
    own = previous - 0.01 if previous > -2.0 else previous
    previous = hold.update(min(own, -0.01), plan(i) if callable(plan) else plan, False, has_lead)
    sent = policy.update(previous, speed, False, LongCtrlState.stopping, True)
    out.append((speed, ramp, sent))
    speed = max(0.05, speed + sent * 0.01)
  return out


def test_route_26_stop_without_a_lead_keeps_its_entry_braking():
  # Route 00000026 segment 4: Enhanced Stops entered the stopping state at 3.05 m/s while braking at -0.85.
  out = stop_from(3.05, -0.85, False)
  assert all(sent >= -0.85 - 1e-6 for speed, _, sent in out if speed > ENTRY_HOLD_SPEED)
  assert all(sent >= ramp for _, ramp, sent in out)
  assert min(ramp for *_, ramp, _ in out) <= -1.9  # LongControl's ramp would have deepened the stop


def distance(out):
  return sum(speed * 0.01 for speed, _, _ in out if speed > 0.1)


@pytest.mark.parametrize('plan', [-1.5, -2.0, -3.0])
def test_a_plan_that_asks_for_more_during_the_stop_gets_it_at_once(plan):
  # From 8.7 mph the hold needed 8.9 m whatever the plan asked for, LongControl's own ramp 5.0 m.
  out = stop_from(3.89, -0.85, False, lambda i: -0.85 if i < 30 else plan)
  assert out[29][2] == -0.85
  assert out[30][2] == plan
  assert distance(stop_from(3.89, -0.85, False, -0.85)) > 8.5
  assert distance(out) < {-1.5: 7.0, -2.0: 6.0, -3.0: 4.0}[plan]


@pytest.mark.parametrize('has_lead', [True, None])
def test_a_lead_or_unknown_lead_state_keeps_the_full_stopping_ramp(has_lead):
  out = stop_from(3.05, -0.85, has_lead)
  # Above the hold table the full ramp passes through untouched.
  assert all(sent == pytest.approx(ramp) for speed, ramp, sent in out if speed > 3.0)
  assert min(sent for _, _, sent in out) < -1.0


def test_a_lead_appearing_during_the_stop_restores_the_ramp_at_once():
  hold = SonataStopEntry()
  hold.begin(-0.85, 3.4, False)
  for _ in range(55):
    assert hold.update(-0.86, -0.85, False, False) == -0.85
  assert hold.update(-0.86, -0.85, False, True) == pytest.approx(-1.41)
  # ... for the rest of the stop: LongControl's ramp goes on from there.
  assert hold.update(-1.42, -0.85, False, False) == -1.42


@pytest.mark.parametrize('plan', [float('nan'), -float('inf')])
def test_a_plan_that_is_not_a_number_ends_the_hold(plan):
  hold = SonataStopEntry()
  hold.begin(-0.85, 3.4, False)
  assert hold.update(-0.86, plan, False, False) == pytest.approx(-0.86)
  assert hold.hold is None


@pytest.mark.parametrize('entry', [-0.3, 0.2])
def test_entry_hold_never_brakes_less_than_the_minimum(entry):
  hold = SonataStopEntry()
  hold.begin(entry, 3.4, False)
  assert hold.update(min(entry, 0.0) - 0.01, 0.5, False, False) == ENTRY_MIN_BRAKE


@pytest.mark.parametrize('previous, speed, standstill', [(-0.8, ENTRY_HOLD_SPEED - 0.1, False), (-0.8, 3.4, True), (None, 3.4, False)])
def test_slow_stop_entries_and_other_starts_are_unchanged_by_the_entry_hold(previous, speed, standstill):
  hold = SonataStopEntry()
  hold.begin(-1.1, 3.4, False)  # an earlier stop leaves nothing behind
  hold.begin(previous, speed, standstill)
  accel = -0.8
  for _ in range(200):
    accel = max(-2.0, accel - 0.01)
    assert hold.update(accel, -0.3, standstill, False) == accel


def test_standing_still_ends_the_hold_and_the_ramp_goes_on():
  hold = SonataStopEntry()
  hold.begin(-0.85, 3.4, False)
  for _ in range(21):
    assert hold.update(-0.86, -0.3, False, False) == -0.85
  assert hold.update(-0.86, -0.3, True, False) == pytest.approx(-1.07)
  assert hold.update(-1.08, -0.3, True, False) == -1.08


def test_rising_request_crosses_the_lash_band_slowly_while_moving():
  policy = SonataSoftStop()
  policy.update(-0.6, 8.0, False, LongCtrlState.pid, True)
  sent = []
  for accel in np.linspace(-0.6, 0.6, 61):  # 2 m/s^3; route 26 crossings were 1.2-1.9 m/s^3
    sent.append(policy.update(float(accel), 8.0, False, LongCtrlState.pid, True))
  in_band = [(a, b) for a, b in zip(sent, sent[1:], strict=False) if LASH_LOW <= a < LASH_HIGH]
  assert in_band and all(b - a <= LASH_RISE * 0.01 + 1e-9 for a, b in in_band)
  assert all(s <= a + 1e-9 for s, a in zip(sent, np.linspace(-0.6, 0.6, 61), strict=True))
  # Below the band the release is not slowed.
  assert sent[1] == pytest.approx(-0.58)
  # The request is reached once it is above the band.
  for _ in range(200):
    last = policy.update(0.6, 8.0, False, LongCtrlState.pid, True)
  assert last == pytest.approx(0.6)


@pytest.mark.parametrize('speed, state, active', [(0.5, LongCtrlState.pid, True), (8.0, LongCtrlState.starting, True),
                                                  (8.0, LongCtrlState.pid, False)])
def test_lash_band_leaves_takeoffs_and_inactive_requests_alone(speed, state, active):
  policy = SonataSoftStop()
  policy.update(-0.4, speed, False, LongCtrlState.pid, True)
  assert policy.update(0.5, speed, False, state, active) == 0.5


def test_braking_is_never_delayed_by_the_lash_band():
  policy = SonataSoftStop()
  policy.update(0.5, 8.0, False, LongCtrlState.pid, True)
  assert policy.update(-0.1, 8.0, False, LongCtrlState.pid, True) == -0.1
  assert policy.update(-1.5, 8.0, False, LongCtrlState.pid, True) == -1.5


# Route 00000029 at 394.5 s, 10 Hz: (vEgo, planner stopping request, standstill). The soft stop eased to
# -0.18 at 0.16 m/s, the hybrid's creep torque won and the car surged from 0.16 to 0.43 m/s
# (device accelerometer: -0.4 to +0.7 m/s^2) before it stopped.
ROUTE_29_STOP = [[0.987, -0.529, 0], [0.939, -0.503, 0], [0.894, -0.487, 0], [0.849, -0.469, 0], [0.799, -0.445, 0],
                 [0.760, -0.535, 0], [0.710, -0.635, 0], [0.656, -0.735, 0], [0.588, -0.835, 0], [0.530, -0.935, 0],
                 [0.465, -1.035, 0], [0.423, -1.125, 0], [0.373, -1.235, 0], [0.330, -1.335, 0], [0.291, -1.435, 0],
                 [0.253, -1.535, 0], [0.215, -1.635, 0], [0.187, -1.735, 0], [0.168, -1.835, 0], [0.164, -1.935, 0],
                 [0.185, -2.005, 0], [0.266, -2.005, 0], [0.361, -2.005, 0], [0.417, -2.005, 0], [0.425, -2.005, 0],
                 [0.407, -2.005, 0], [0.389, -2.005, 0], [0.300, -2.005, 0], [0.242, -2.005, 0], [0.184, -2.005, 0],
                 [0.131, -2.005, 0], [0.091, -2.005, 1], [0.071, -2.005, 1], [0.060, -2.005, 1], [0.054, -2.005, 1],
                 [0.047, -2.005, 1], [0.041, -2.005, 1], [0.039, -2.005, 1], [0.037, -2.005, 1], [0.033, -2.005, 1],
                 [0.029, -2.005, 1], [0.026, -2.005, 1]]


@pytest.mark.parametrize('rows', [ROUTE_20_STOP, ROUTE_23_STOP, ROUTE_29_STOP])
def test_rolling_soft_stop_never_eases_to_where_creep_wins(rows):
  _, out = replay(rows)
  rolling = [(planner, sent) for _, ss, planner, sent in out if not ss]
  # The planner asked for more than the floor throughout; the request never eased past it while rolling.
  assert all(sent <= ROLLING_HOLD_MIN + 1e-9 for planner, sent in rolling if planner <= ROLLING_HOLD_MIN)
  # Still softer than the planner's ramp toward stopAccel, and never harder than the planner.
  assert any(sent > planner + 0.5 for planner, sent in rolling)
  assert all(sent >= planner - 1e-9 for _, _, planner, sent in out)


@pytest.mark.parametrize('speed', [0.05, 0.16, 0.3, 0.5])
def test_lighter_planner_request_at_the_end_of_a_stop_is_never_strengthened(speed):
  policy = SonataSoftStop()
  policy.update(-0.3, 1.0, False, LongCtrlState.pid, True)
  for _ in range(50):
    sent = policy.update(-0.2, speed, False, LongCtrlState.stopping, True)
  assert sent == pytest.approx(-0.2)


def test_rolling_floor_does_not_change_the_hold_after_the_wheels_stop():
  policy, out = replay(ROUTE_29_STOP)
  held = [sent for _, ss, _, sent in out if ss]
  # Once stopped the request goes back toward the planner's full hold at 1 m/s^3, as before.
  assert all(b <= a + 1e-9 for a, b in zip(held, held[1:], strict=False))
  assert max(a - b for a, b in zip(held, held[1:], strict=False)) <= 0.01 + 1e-9
  for _ in range(300):
    policy.update(-2.005, 0.0, True, LongCtrlState.stopping, True)
  assert policy.output == pytest.approx(-2.005)


# Route 00000029 at 557 s, every 0.5 s from 0.5 s before the wheels moved: the planner's request on a takeoff
# behind a lead (set speed 43 mph). The car followed it: 11.8 mph three seconds after moving off.
ROUTE_29_LAUNCH = [0.37, 0.71, 1.32, 1.58, 1.78, 1.83, 1.80, 1.71, 1.65, 1.61, 1.57, 1.46, 1.32, 1.24]


def hybrid_accel(request, speed, moving_s):
  """What the car does with a positive request: measured on 13 no-pedal takeoffs, routes 00000021-00000029.
  Electric creep adds to the request below 3 m/s; the car needs about 0.5 s before the wheels turn."""
  if speed <= 0.0 and moving_s < 0.5:
    return 0.0
  # measured band centres: +0.81 at 0.3 m/s, +0.51 at 1.05, +0.09 at 2.25, none from 3
  return request + float(np.interp(speed, (0.3, 1.05, 2.25, 3.0), (0.81, 0.51, 0.09, 0.0)))


def launch(requests, speed0=0.0, state=LongCtrlState.pid, frames_per_row=50, limited=True, grade_accel=0.0):
  """The limiter on a request profile driving the measured hybrid. Rows are (speed, request sent, actual accel)."""
  policy, speed, sent, waited, actual = SonataLaunch(), speed0, [], 0.0, 0.0
  for a0, a1 in zip(requests, requests[1:] + requests[-1:], strict=True):
    for frame in range(frames_per_row):
      request = a0 + (a1 - a0) * frame / frames_per_row
      out = policy.update(request, speed, True, state, actual) if limited else request
      waited += 0.01 if out > 0.0 else 0.0
      actual = hybrid_accel(out, speed, waited) + (grade_accel if speed > 0.0 or waited >= 0.5 else 0.0)
      if speed <= 0.0:
        actual = max(actual, 0.0)  # held by the brake or the kerb: it does not roll back in this model
      sent.append((speed, out, actual))
      speed = max(0.0, speed + actual * 0.01)
  return sent


def test_route_29_launch_builds_gradually_and_stays_under_the_ceiling():
  sent = launch(ROUTE_29_LAUNCH)
  accels = [accel for _, accel, _ in sent]
  for speed, accel, _ in sent:
    assert accel <= np.interp(speed, LAUNCH_SPEED, LAUNCH_ACCEL) + 1e-9
  # no step into the launch: after the first frame the request rises by at most LAUNCH_RISE
  assert max(b - a for a, b in zip(accels, accels[1:], strict=False)) <= LAUNCH_RISE * 0.01 + 1e-9
  assert accels[0] <= LAUNCH_STEP + LAUNCH_RISE * 0.01 + 1e-9
  assert max(accels) < 1.45


def moved(sent):
  return next(index for index, row in enumerate(sent) if row[0] > 0.0)


def test_hybrid_model_reproduces_the_recorded_hard_launch():
  # Unlimited, the measured car model gives what route 29 recorded: 1.4-2.7 m/s^2 in the first half second of
  # motion and 9.5-12 mph three seconds after moving off.
  sent = launch(ROUTE_29_LAUNCH, limited=False)
  start = moved(sent)
  assert 1.4 < max(actual for _, _, actual in sent[start:start + 50]) < 2.7
  assert 9.5 < sent[start + 300][0] * 2.237 < 12.5


def test_launch_cancels_the_electric_creep_surplus():
  sent = launch(ROUTE_29_LAUNCH)
  start = moved(sent)
  actual = [row[2] for row in sent[start:start + 300]]
  # what the car really does: no more than 1.3 m/s^2 anywhere in the launch (was 1.4-2.7 in the first half second)
  assert max(actual) < 1.3
  assert max(actual[:100]) < 1.3
  assert min(actual[:100]) > 0.9  # and it does not bog: still a prompt takeoff
  # about 8 mph three seconds after moving off (was 9.5-12)
  assert 7.0 < sent[start + 300][0] * 2.237 < 9.0
  # the car moves off no later than it did: the wait never depended on the size of the request
  assert start == moved(launch(ROUTE_29_LAUNCH, limited=False))


@pytest.mark.parametrize('grade_accel', [-0.5, -1.0, -1.6, -2.2])
def test_a_car_that_is_not_pulling_away_gets_the_ceiling_back(grade_accel):
  # A steep hill or a kerb eats the creep surplus: the low-speed ceiling must not hold the car back.
  sent = launch([1.8] * 16, grade_accel=grade_accel)
  unlimited = launch([1.8] * 16, grade_accel=grade_accel, limited=False)
  assert sent[-1][0] > min(LAUNCH_CREEP_END, 0.5 * unlimited[-1][0]) and sent[-1][0] > 1.0
  # from LAUNCH_STALL_SECONDS + 2 s on, the car pulls at the lesser of what an unlimited request would give
  # and LAUNCH_STALL_MIN_ACCEL, until it leaves the creep range
  for index in range(round((LAUNCH_STALL_SECONDS + 2.5) * 100), len(sent)):
    speed, request, actual = sent[index]
    if speed < LAUNCH_CREEP_END:
      assert actual >= min(LAUNCH_STALL_MIN_ACCEL, unlimited[index][2]) - 0.05, (index, sent[index])
    assert request <= LAUNCH_STALL_ACCEL + 1e-9 and request <= 1.8


def test_the_stall_allowance_never_acts_on_a_normal_launch():
  for requests in (ROUTE_29_LAUNCH, [1.8] * 16, [0.6] * 16):
    policy_rows = launch(requests)
    for speed, request, _ in policy_rows:
      assert request <= np.interp(speed, LAUNCH_SPEED, LAUNCH_ACCEL) + 1e-9
  # with no measurement at all the ceiling can only rise, never fall below the table
  policy = SonataLaunch()
  outs = [policy.update(1.8, 0.0, True, LongCtrlState.pid, float('nan')) for _ in range(500)]
  assert outs[100] == pytest.approx(LAUNCH_ACCEL[0])
  assert outs[-1] == pytest.approx(1.8)
  assert all(b >= a for a, b in zip(outs, outs[1:], strict=False))


def test_creeping_behind_a_lead_does_not_arm_the_stall_allowance():
  # Five seconds at 2 m/s on a small request the table is not limiting, delivered exactly, then the lead pulls
  # away and the planner asks for 1.8: the table still applies in full.
  table = float(np.interp(2.0, LAUNCH_SPEED, LAUNCH_ACCEL))
  policy = SonataLaunch()
  for _ in range(500):
    assert policy.update(0.3, 2.0, True, LongCtrlState.pid, 0.3) == pytest.approx(0.3)
  assert policy.stalled == 0.0 and policy.stall_extra == 0.0
  outs = [policy.update(1.8, 2.0, True, LongCtrlState.pid, 1.0) for _ in range(300)]
  assert max(outs) == pytest.approx(table)
  # the same in closed loop on the measured car, from a crawl: 4 s of a gentle request, then 1.8
  for speed0 in (0.3, 1.0, 2.0):
    for speed, request, _ in launch([0.25] * 8 + [1.8] * 8, speed0=speed0):
      assert request <= np.interp(speed, LAUNCH_SPEED, LAUNCH_ACCEL) + 1e-9


def test_stall_allowance_is_withdrawn_when_the_table_stops_limiting():
  policy = SonataLaunch()
  for _ in range(400):
    policy.update(1.8, 0.5, True, LongCtrlState.pid, 0.0)  # held back and not moving off
  assert policy.stall_extra > 1.0
  for _ in range(200):
    assert policy.update(0.2, 0.5, True, LongCtrlState.pid, 0.0) == pytest.approx(0.2)
  assert policy.stalled == 0.0 and policy.stall_extra == 0.0
  # and a new firm request starts from the table again
  table = float(np.interp(0.5, LAUNCH_SPEED, LAUNCH_ACCEL))
  assert max(policy.update(1.8, 0.5, True, LongCtrlState.pid, 1.0) for _ in range(300)) == pytest.approx(table)


def test_steep_climb_counts_as_not_pulling_away_whatever_wheel_speed_says():
  # rolling back shows up as positive wheel-speed acceleration: on a steep climb the measurement is not trusted
  table = float(np.interp(0.5, LAUNCH_SPEED, LAUNCH_ACCEL))
  for pitch, expected in ((None, table), (float('nan'), table), (0.05, table), (-0.3, table),
                          (LAUNCH_STEEP_PITCH + 0.01, 1.8), (0.3, 1.8)):
    policy = SonataLaunch()
    outs = [policy.update(1.8, 0.5, True, LongCtrlState.pid, 1.0, pitch) for _ in range(600)]
    assert outs[-1] == pytest.approx(expected), pitch
    assert max(outs[:round(LAUNCH_STALL_SECONDS * 100) - 1]) == pytest.approx(table), pitch


def test_launch_never_raises_a_request_and_leaves_gentle_ones_alone():
  policy = SonataLaunch()
  for frame in range(300):
    request = 0.3 + 0.2 * np.sin(frame / 30)
    assert policy.update(request, 4.0, True, LongCtrlState.pid) == pytest.approx(request)
  for speed in np.linspace(0.0, 14.9, 60):
    for request in np.linspace(0.01, 2.0, 40):
      out = SonataLaunch().update(float(request), float(speed), True, LongCtrlState.pid)
      assert 0.0 < out <= request


@pytest.mark.parametrize('speed', [0.0, 0.4, 3.0, 9.0, 14.9, 25.0])
@pytest.mark.parametrize('state', [LongCtrlState.pid, LongCtrlState.stopping, LongCtrlState.starting, LongCtrlState.off])
def test_launch_never_changes_or_delays_braking(speed, state):
  policy = SonataLaunch()
  for _ in range(100):
    policy.update(2.0, speed, True, LongCtrlState.pid)
  # straight from a limited launch into braking: every braking and zero request passes through at once
  for request in (-0.01, -0.5, -2.0, -3.5, 0.0, -1.2):
    assert policy.update(request, speed, True, state) == request


def test_launch_ceiling_ends_at_the_top_speed_and_inactive_requests_pass():
  policy = SonataLaunch()
  assert policy.update(2.0, LAUNCH_SPEED[-1], True, LongCtrlState.pid) == 2.0
  assert policy.update(2.0, 30.0, True, LongCtrlState.pid) == 2.0
  # coming back under the top speed continues from what was being sent instead of dropping to the step
  assert policy.update(2.0, LAUNCH_SPEED[-1] - 0.01, True, LongCtrlState.pid) == pytest.approx(
    np.interp(LAUNCH_SPEED[-1] - 0.01, LAUNCH_SPEED, LAUNCH_ACCEL))
  for request in (1.8, -1.0, float('nan')):
    out = SonataLaunch().update(request, 2.0, False, LongCtrlState.pid)
    assert out == request or (np.isnan(out) and np.isnan(request))
  assert SonataLaunch().update(1.8, float('nan'), True, LongCtrlState.pid) == 1.8


def test_after_the_drivers_brake_or_gas_the_request_builds_again_from_the_step():
  policy = SonataLaunch()
  for _ in range(200):
    policy.update(1.4, 8.0, True, LongCtrlState.pid)
  assert policy.output == pytest.approx(1.4)
  policy.update(1.4, 8.0, False, LongCtrlState.pid)  # driver braking or pressing the accelerator
  first = policy.update(1.4, 8.0, True, LongCtrlState.pid)
  assert first == pytest.approx(LAUNCH_STEP + LAUNCH_RISE * 0.01)
  values = [policy.update(1.4, 8.0, True, LongCtrlState.pid) for frame in range(100)]
  assert values[-1] == pytest.approx(1.4)
  assert max(b - a for a, b in zip([first] + values, values, strict=False)) <= LAUNCH_RISE * 0.01 + 1e-9


@pytest.mark.parametrize('car', [CAR.HYUNDAI_SONATA_HYBRID, CAR.HYUNDAI_SONATA, CAR.GENESIS_G90])
@pytest.mark.parametrize('alpha', [False, True])
def test_only_the_sonata_hybrid_with_openpilot_longitudinal_limits_launches(car, alpha):
  cp = params(car, alpha)
  ci = CarInterface(cp)
  assert (ci.CC.sonata_launch is not None) == (car == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl)


def test_classic_can_sends_the_limited_launch_and_panda_accepts_every_frame():
  from opendbc.safety.tests.libsafety import libsafety_py
  from opendbc.safety.tests.libsafety.libsafety_py import make_CANPacket

  cp = params()
  native = libsafety_py.libsafety
  assert native.set_safety_hooks(cp.safetyConfigs[-1].safetyModel.raw, cp.safetyConfigs[-1].safetyParam) == 0
  native.init_tests()
  native.set_controls_allowed(True)
  ci = CarInterface(cp)
  ci.update([])
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [("SCC12", 0)], 0)
  command = structs.CarControl(enabled=True, longActive=True)
  command.hudControl.setSpeed = 20
  command.actuators.longControlState = LongCtrlState.pid
  command.actuators.accel = 1.8
  sent, actual, waited = [], 0.0, 0.0
  for frame in range(300):
    # braking request for the last second: it must go out unchanged on the very next frame
    if frame == 200:
      command.actuators.accel = -1.5
    # the measured car: creep surplus below 3 m/s, and the acceleration the limiter is shown is what the car did
    ci.CS.out.vEgo = 0.0 if not sent else max(0.0, sent[-1][0] + actual * 0.01)
    ci.CS.out.aEgo = actual
    ci.CS.out.standstill = ci.CS.out.vEgo == 0.0
    native.set_timer(frame * 10_000)
    actuators, messages = ci.CC.update(command.as_reader(), ci.CS, frame * 10_000_000)
    for address, data, bus in messages:
      assert native.safety_tx_hook(make_CANPacket(address, bus, data)), (frame, address, data)
    if frame % 2 == 0:
      parser.update((1_000_000_000 + frame * 10_000_000, messages))
      assert parser.vl["SCC12"]["aReqRaw"] == pytest.approx(actuators.accel, abs=0.011)
    sent.append((ci.CS.out.vEgo, actuators.accel))
    waited += 0.01 if actuators.accel > 0.0 else 0.0
    actual = hybrid_accel(actuators.accel, ci.CS.out.vEgo, waited) if actuators.accel > 0.0 else actuators.accel
  for speed, accel in sent[:200]:
    assert 0.0 < accel <= min(1.8, np.interp(speed, LAUNCH_SPEED, LAUNCH_ACCEL)) + 1e-6
  # the table is what was sent once the rise limit has caught up, and the car was moving by then
  assert sent[199][0] > 1.0
  assert sent[199][1] == pytest.approx(np.interp(sent[199][0], LAUNCH_SPEED, LAUNCH_ACCEL), abs=1e-6)
  assert sent[0][1] == pytest.approx(min(LAUNCH_ACCEL[0], LAUNCH_STEP + LAUNCH_RISE * 0.01), abs=1e-6)
  assert all(accel == pytest.approx(-1.5) for _, accel in sent[200:])


@pytest.mark.parametrize('speed', [8., 15., 21.7, 30.9])
@pytest.mark.parametrize('demand', [.31, .55, .56, .85])
def test_lash_exit_keeps_a_bounded_rise_until_the_demand_is_reached(speed, demand):
  policy = SonataSoftStop()
  history = [policy.update(demand, speed, False, LongCtrlState.pid, True) for _ in range(125)]
  assert history[-1] == pytest.approx(demand)
  for parity in (0, 1):
    sent = [round(x, 2) for x in history[parity::2]]
    assert max(np.diff(sent)) <= .02 + 1e-9
  assert all(0. <= b - a <= LASH_EXIT_RISE * .01 + 1e-9 for a, b in zip(history, history[1:], strict=False))
  assert all(b - a <= LASH_EXIT_RISE * .02 + 1e-9 for a, b in zip(history, history[2:], strict=False))
  assert policy.update(demand + .22, speed, False, LongCtrlState.pid, True) == pytest.approx(demand + .22)


@pytest.mark.parametrize('target', [-3.5, -2., -.5, -.01, 0., .12])
def test_lash_exit_yields_to_reduction_in_the_same_frame(target):
  for ticks in (60, 61, 70, 80):
    policy = SonataSoftStop()
    for _ in range(ticks):
      policy.update(.63, 25., False, LongCtrlState.pid, True)
    assert policy.catching_up
    assert policy.update(target, 25., False, LongCtrlState.pid, True) == target
    assert not policy.catching_up


@pytest.mark.parametrize('state, active', [(LongCtrlState.starting, True), (LongCtrlState.pid, False)])
def test_lash_exit_resets_outside_moving_pid(state, active):
  policy = SonataSoftStop()
  for _ in range(62):
    policy.update(.62, 22., False, LongCtrlState.pid, True)
  assert policy.catching_up
  assert policy.update(.75, 22., False, state, active) == .75
  assert policy.update(.92, 22., False, LongCtrlState.pid, True) == .92
