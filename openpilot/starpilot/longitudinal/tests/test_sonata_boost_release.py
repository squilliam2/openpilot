"""Exercise warning timing through vehicle feedback after a brief, conflicting forecast."""
import math
from collections import deque

import numpy as np
import pytest

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.sonata_longitudinal import SonataLaunch, SonataSoftStop
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import cut_in, road, sonata


def warning_frame(warmup, delay, lag, phase, brake_forecast):
  """Return the first FCW frame after a cut-in. Only the pre-cut-in brake forecast differs between arms."""
  speed, accel, position, command = 20., .1, 0., 0.
  cp = sonata()
  planner = LongitudinalPlanner(cp, init_v=speed)
  controller = LongControl(cp)
  controller.long_control_state = LongCtrlState.pid
  controller.last_output_accel = 0.
  soft = SonataSoftStop(cp.stopAccel)
  launch = SonataLaunch()
  pending = deque([0.] * delay)
  dt = .01
  response = 1. - math.exp(-dt / lag)
  times = np.asarray(ModelConstants.T_IDXS)

  for frame in range(-warmup, 60):
    if frame == 0:
      approach_speed, position = speed, 0.
    sm, now = road(frame + 40)
    car, model = sm['carState'], sm['modelV2']
    car.vCruise = 90.
    car.vEgo = car.vEgoRaw = car.vEgoCluster = speed
    car.aEgo = accel
    sm['selfdriveState'].personality = 'aggressive'
    sm['carControl'].orientationNED = [0., 0., 0.]
    sm['carControl'].actuators.accel = float(controller.last_output_accel)

    # A deliberately conflicting 300 ms forecast. The position plan permits
    # acceleration but the velocity forecast slows. Radar has not yet seen the cut-in.
    coast = 0 <= frame < 6
    model.position.t = times.tolist()
    model.position.x = ((speed + 4. / 3.) * times).tolist()
    model.velocity.x = [speed] * 20 + [speed - (.6 if coast else 0.)] * 13
    model.action.desiredAcceleration = -.13 if coast else .1
    model.meta.disengagePredictions.gasPressProbs = [1., 1.]
    model.meta.disengagePredictions.brakePressProbs = [0., brake_forecast if coast else 0.]
    if frame >= 6:
      # One common world trajectory. Recompute range and closing speed from
      # each simulated ego so a changed SCC command feeds back into the MPC.
      t = (frame - 6) * .05
      lead_speed = approach_speed - 6. - 4. * t
      distance = .3 * approach_speed + 32. + (approach_speed - 6.) * t - 2. * t ** 2 - position
      cut_in(sm, distance, lead_speed - speed, 7)
      lead = sm['radarState'].leadOne
      lead.vLead = lead.vLeadK = lead_speed
      lead.aLeadK = -4.
      model.action.desiredAcceleration = -.8
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    if planner.fcw:
      assert frame >= 6
      return frame

    # 100 Hz controller, 50 Hz quantized Hyundai SCC, delayed first-order
    # acceleration response integrated exactly over each control interval.
    for tick in range(frame * 5, frame * 5 + 5):
      car.vEgo = car.vEgoRaw = speed
      car.aEgo = accel
      limits = CarInterface.get_pid_accel_limits(cp, speed, car.vCruise / 3.6)
      request = controller.update(True, car, planner.output_a_target, planner.output_should_stop, limits)
      assert controller.long_control_state == LongCtrlState.pid
      shaped = soft.update(request, speed, False, controller.long_control_state, True, pitch=None)
      applied = launch.update(shaped, speed, True, controller.long_control_state, accel, None)
      if tick % 2 == phase:
        command = float(round(max(-3.5, min(2., applied)), 2))
      pending.append(command)
      demand = pending.popleft()
      residual = accel - demand
      position += speed * dt + .5 * demand * dt ** 2 + residual * lag * (dt - lag * response)
      speed += demand * dt + residual * lag * response
      accel -= residual * response
  pytest.fail("No planner warning during the severe cut-in")


@pytest.mark.parametrize("warmup,delay,lag,phase", [(28, 30, .55, 1), (30, 15, .30, 0)])
def test_brief_brake_forecast_does_not_delay_cut_in_warning(warmup, delay, lag, phase):
  baseline = warning_frame(warmup, delay, lag, phase, 0.)
  with_forecast = warning_frame(warmup, delay, lag, phase, .52)
  assert with_forecast <= baseline
