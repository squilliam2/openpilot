import math

import pytest

from opendbc.car.hyundai.sonata_longitudinal import LongCtrlState, SonataSoftStop


def command(policy, value, *, speed=6., state=LongCtrlState.pid, pitch=-.02, active=True, standstill=False, measured=.2):
  return policy.update(value, speed, standstill, state, active, measured_accel=measured, pitch=pitch)


def test_pedal_handoff_and_exit_from_lash_band_are_continuous():
  policy = SonataSoftStop()
  assert command(policy, .51, state=LongCtrlState.off) == 0.
  output = [command(policy, 1.1) for _ in range(200)]
  assert 0 < output[0] <= .01
  assert max(b - a for a, b in zip(output, output[1:], strict=False)) <= .010001
  assert output[-1] == 1.1
  assert command(policy, .04) == .04
  assert command(policy, -.9) == -.9
  assert command(policy, -2.7) == -2.7


def test_launch_only_after_wheels_roll():
  policy = SonataSoftStop()
  assert command(policy, .52, speed=0., standstill=True) == .52
  assert .52 < command(policy, 1.3, speed=.2) < .527
  assert command(policy, -.4, speed=.5) == -.4
  assert command(policy, -2., state=LongCtrlState.off) == -2.


@pytest.mark.parametrize('args', [dict(active=False), dict(speed=0.), dict(pitch=.05), dict(pitch=math.nan),
                                  dict(measured=None), dict(pitch=None), dict(state=LongCtrlState.starting)])
def test_exceptions_preserve_original_response(args):
  policy = SonataSoftStop()
  command(policy, .4, speed=0., standstill=True)
  assert command(policy, 1.3, **args) == 1.3
