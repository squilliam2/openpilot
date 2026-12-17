from opendbc.car.hyundai.sonata_longitudinal import LAUNCH_RISE, LAUNCH_STEP, LongCtrlState, SonataLaunch, SonataSoftStop


def test_rolling_pedal_handoff_does_not_seed_the_launch_limiter_with_an_off_request():
  stop, launch = SonataSoftStop(), SonataLaunch()

  def command(target, state):
    value = stop.update(target, 6., False, state, True, measured_accel=.2, pitch=-.02)
    return launch.update(value, 6., True, state, .2, -.02)

  assert command(.51, LongCtrlState.off) == 0.
  output = [command(1.1, LongCtrlState.pid) for _ in range(200)]
  assert 0 < output[0] <= LAUNCH_STEP + LAUNCH_RISE * .01
  assert max(b - a for a, b in zip(output, output[1:], strict=False)) <= LAUNCH_RISE * .01 + 1e-9
  assert command(-.9, LongCtrlState.pid) == -.9
  assert command(-2., LongCtrlState.off) == -2.
