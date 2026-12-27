"""Sonata Hybrid. What goes out after the lash ramp or a limited launch lets go."""
import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.sonata_longitudinal import LAUNCH_SPEED, LongCtrlState, SonataLaunch
from opendbc.car.hyundai.values import CAR, DBC


@pytest.mark.parametrize('demand', [.05, .31, .48, .9, 1.6])
def test_above_the_launch_speeds_the_request_passes_unchanged(demand):
  launch = SonataLaunch()
  assert launch.update(.30, LAUNCH_SPEED[-1], True, LongCtrlState.pid) == .30
  assert launch.update(demand, LAUNCH_SPEED[-1], True, LongCtrlState.pid) == demand


@pytest.mark.parametrize('phase', [0, 1])
@pytest.mark.parametrize('lead', [False, True])
@pytest.mark.parametrize('brake_tick', [114, 132])
def test_wire_command_after_the_lash_ramp(phase, lead, brake_tick):
  # SCC12 catches up by 0.02 m/s² per 50 Hz send above the 0.30 lash band.
  # Braking must take the next send both during recovery and after reaching demand.
  cp = CarInterface.get_params(CAR.HYUNDAI_SONATA_HYBRID, gen_empty_fingerprint(), [], True, False, False)
  ci = CarInterface(cp)
  ci.update([])
  cs = ci.CS.out
  cs.vEgo, cs.standstill, cs.canValid = 27., False, True
  command = structs.CarControl(enabled=True, longActive=True)
  command.hudControl.setSpeed = 30.
  command.hudControl.leadVisible = lead
  command.actuators.longControlState = LongCtrlState.pid
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [('SCC12', 0)], 0)
  sent = []
  for i in range(brake_tick + 2 + phase):
    tick = i - phase
    command.actuators.accel = -.2 if tick < 10 else .48 if tick < brake_tick else -1.5
    _, messages = ci.CC.update(command.as_reader(), ci.CS, i * 10_000_000)
    if i % 2 == 0:
      parser.update((1_000_000_000 + i * 10_000_000, messages))
      if tick >= 110:
        sent.append(parser.vl['SCC12']['aReqRaw'])
  # Phase selects which 100 Hz controller tick supplies the first wire sample.
  first = .31 if phase == 0 else .32
  rising = [min(.48, first + .02 * frame) for frame in range((brake_tick - 110) // 2)]
  assert sent == pytest.approx([*rising, -1.5])


def test_override_sends_the_request_unlimited():
  # Gas override turns off the lash ramp and the launch limit alike.
  cp = CarInterface.get_params(CAR.HYUNDAI_SONATA_HYBRID, gen_empty_fingerprint(), [], True, False, False)
  ci = CarInterface(cp)
  ci.update([])
  cs = ci.CS.out
  cs.vEgo, cs.standstill, cs.canValid = 8., False, True
  command = structs.CarControl(enabled=True, longActive=True)
  command.cruiseControl.override = True
  command.actuators.longControlState = LongCtrlState.pid
  for i, accel in enumerate([-.2] * 4 + [.9] * 4):
    command.actuators.accel = accel
    actuators, _ = ci.CC.update(command.as_reader(), ci.CS, i * 10_000_000)
    assert actuators.accel == pytest.approx(accel)
