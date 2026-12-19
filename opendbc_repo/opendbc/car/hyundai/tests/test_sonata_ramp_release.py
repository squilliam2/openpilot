"""Sonata Hybrid. Positive recovery after the rolling or launch ramp."""
import math

import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.sonata_longitudinal import LAUNCH_SPEED, LongCtrlState, SonataLaunch
from opendbc.car.hyundai.values import CAR, DBC


def at_exit():
  launch = SonataLaunch()
  assert launch.update(.30, 28., True, LongCtrlState.pid, lash_limited=True, clear=True) == .30
  return launch


@pytest.mark.parametrize('demand', [.31, .35, .60, .9, 1.6])
def test_ordinary_rise_or_strong_request_passes_through(demand):
  assert at_exit().update(demand, 28., True, LongCtrlState.pid, clear=True) == demand
  assert SonataLaunch().update(.48, 28., True, LongCtrlState.pid, clear=True) == .48


def test_positive_release_spans_one_transmitted_sample_only():
  launch = at_exit()
  values = [launch.update(.48, 28., True, LongCtrlState.pid, clear=True) for _ in range(4)]
  assert values == pytest.approx([.42, .42, .48, .48])
  assert launch.update(.57, 28., True, LongCtrlState.pid, clear=True) == .57


@pytest.mark.parametrize('interrupt', [-3.5, -1.55, -.01, 0., .25, .6])
@pytest.mark.parametrize('ticks', [0, 1, 2])
def test_braking_withdrawal_and_new_strong_demand_have_priority(interrupt, ticks):
  launch = at_exit()
  for _ in range(ticks):
    launch.update(.48, 28., True, LongCtrlState.pid, clear=True)
  assert launch.update(interrupt, 28., True, LongCtrlState.pid, clear=True) == interrupt
  assert launch.update(.48, 28., True, LongCtrlState.pid, clear=True) == .48


@pytest.mark.parametrize('state, active, clear, speed', [
  (LongCtrlState.pid, True, False, 28.), (LongCtrlState.pid, False, True, 28.), (LongCtrlState.pid, True, True, math.nan),
  (LongCtrlState.off, True, True, 28.), (LongCtrlState.stopping, True, True, 28.), (LongCtrlState.starting, True, True, 28.),
])
def test_invalid_or_interrupted_release_clears_pending_state(state, active, clear, speed):
  launch = at_exit()
  assert launch.update(.48, speed, active, state, clear=clear) == .48
  assert launch.update(.58, 28., True, LongCtrlState.pid, clear=True) == .58


def test_entering_cruise_after_limited_launch():
  launch = SonataLaunch()
  top = LAUNCH_SPEED[-1]
  first = launch.update(.52, top - .01, True, LongCtrlState.pid, clear=True)
  start = launch.update(.52, top, True, LongCtrlState.pid, clear=True)
  assert first < start < .52
  assert launch.update(.52, top, True, LongCtrlState.pid, clear=True) == start
  assert launch.update(.52, top, True, LongCtrlState.pid, clear=True) == .52


@pytest.mark.parametrize('phase', [0, 1])
@pytest.mark.parametrize('condition', ['clear', 'lead', 'pedal', 'can', 'fcw', 'aeb'])
def test_wire_command_after_lash_and_brake(phase, condition):
  cp = CarInterface.get_params(CAR.HYUNDAI_SONATA_HYBRID, gen_empty_fingerprint(), [], True, False, False)
  ci = CarInterface(cp)
  ci.update([])
  cs = ci.CS.out
  cs.vEgo, cs.standstill = 27., False
  cs.canValid, cs.canTimeout = True, condition == 'can'
  cs.gasPressed, cs.stockAeb, cs.stockFcw = condition == 'pedal', condition == 'aeb', condition == 'fcw'
  command = structs.CarControl(enabled=True, longActive=True)
  command.hudControl.setSpeed = 30.
  command.hudControl.leadVisible = condition == 'lead'
  command.actuators.longControlState = LongCtrlState.pid
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [('SCC12', 0)], 0)
  sent = []
  for i in range(116 + phase):
    tick = i - phase
    command.actuators.accel = -.2 if tick < 10 else .48 if tick < 114 else -1.5
    _, messages = ci.CC.update(command.as_reader(), ci.CS, i * 10_000_000)
    if i % 2 == 0:
      parser.update((1_000_000_000 + i * 10_000_000, messages))
      raw = parser.vl['SCC12']['aReqRaw']
      assert raw == parser.vl['SCC12']['aReqValue']
      if tick >= 110:
        sent.append(raw)
  assert sent == pytest.approx([.42 if condition == 'clear' else .48, .48, -1.5])
