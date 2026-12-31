"""Protect warning and braking during the transition from a rolling takeoff to a stopped lead."""
import math
from collections import deque

import numpy as np
import pytest

from opendbc.car.hyundai.sonata_longitudinal import SonataLaunch, SonataSoftStop
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.longitudinal.enhanced_stop import StopPlan
from openpilot.starpilot.longitudinal.extension import LongitudinalContext
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import cut_in, sonata
from openpilot.starpilot.longitudinal.tests.test_sonata_repeated_coast import scene


def rolling_scene(i, speed, accel, distance, lead_speed, hazard):
  sm, now = scene(i + 50)
  cs, model, radar = sm['carState'], sm['modelV2'], sm['radarState']
  cs.vEgo = cs.vEgoRaw = cs.vEgoCluster = float(speed)
  cs.standstill, cs.aEgo, cs.vCruise = False, float(accel), 59.2
  sm['selfdriveState'].personality = 'standard'
  sm['carControl'].orientationNED = [0., 0., 0.]
  track = 9 if hazard else 7
  cut_in(sm, float(distance), float(lead_speed - speed), track)
  radar.leadOne.vLead = radar.leadOne.vLeadK = float(lead_speed)
  radar.leadOne.aLeadK = 0. if hazard else 1.26
  radar.leadTwo = radar.leadOne
  radar.mdMonoTime = sm.logMonoTime['modelV2'] - 50_000_000
  point = sm['radarTracks'].points[0]
  point.trackId, point.dRel, point.vRel = track, float(distance), float(lead_speed - speed)
  lead = model.leadsV3[0]
  lead.x, lead.v, lead.prob = [float(distance + RADAR_TO_CAMERA)], [float(lead_speed)], .99
  demand = -2. if hazard else min(1.5, .70 + .05 * i)
  model.action.desiredAcceleration = demand
  model.meta.disengagePredictions.brakePressProbs = [.65, .9] if hazard else [.05, .04]
  model.meta.disengagePredictions.gasPressProbs = [.06, .06] if hazard else [.7, .7]
  horizon = np.array(ModelConstants.T_IDXS)
  model.position.t = horizon.tolist()
  model.orientationRate.z = [0.] * len(horizon)
  model.velocity.x = np.maximum(0., speed + demand * horizon).tolist()
  dt = np.minimum(horizon, -speed / demand) if hazard else horizon
  model.position.x = (speed * dt + .5 * demand * dt ** 2).tolist()
  return sm, now


@pytest.mark.parametrize('delay,lag,creep,phase,fixed', [(15, .28, .8, 0, False), (15, .28, .8, 1, False), (12, .24, .6, 0, True)])
def test_rolling_takeoff_warning(monkeypatch, delay, lag, creep, phase, fixed):
  """Synthetic cut-in after 750 ms. Keep both SCC phases and a fixed-world obstacle.

  Feedback includes command delay, first-order response and low-speed creep. These
  are sensitivity cases for the first three planner samples, not stopping guarantees.
  """
  monkeypatch.setattr('openpilot.starpilot.longitudinal.sonata_approach.clock_pair_ns', lambda: (1, 1))
  cp = sonata()
  speed, accel, x, sent = .83, .18, 0., -.10
  planner = LongitudinalPlanner(cp, init_v=speed, init_a=sent)
  control, soft, launch = LongControl(cp), SonataSoftStop(), SonataLaunch()
  control.long_control_state = LongCtrlState.pid
  control.last_output_accel = soft.output = sent
  pending = deque([sent] * delay)
  obstacle = None
  for i in range(18):
    t = .05 * i
    if i == 15:
      obstacle = (.83 * t if fixed else x) + .8
    position = 5.16 + 1.74 * t + .63 * t ** 2 if obstacle is None else obstacle
    ahead = 1.74 + 1.26 * t if obstacle is None else 0.
    sm, now = rolling_scene(i, speed, accel, position - x, ahead, obstacle is not None)
    sm['carControl'].actuators.accel = float(control.last_output_accel)
    sm['controlsState'].longControlState = control.long_control_state
    plan = StopPlan(model_ns=sm.logMonoTime['modelV2'], takeoff_light_observed=True)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True, faster_lead_takeoff=True,
                   takeoff_drive_id=1, force_stop_provider=lambda _, p=plan: p, traffic_mode=False)
    assert planner.mpc.failed_solve is None
    if obstacle is None:
      assert not planner.fcw
    else:
      assert planner.output_a_target < -1.8
      assert 0. < position - x <= .81
    cs = sm['carState']
    for k in range(5):
      cs.vEgo, cs.aEgo = float(speed), float(accel)
      cmd = control.update(True, cs, float(planner.output_a_target), bool(planner.output_should_stop), (-3.5, 3.5),
                           context=LongitudinalContext(has_lead=True))
      state = control.long_control_state
      value = soft.update(cmd, speed, False, state, True, pitch=-.019)
      stop = soft.stop_request(state == LongCtrlState.stopping)
      value = launch.update(value, speed, True, state, accel, -.019)
      if (5 * i + k) % 2 == phase:
        sent = round(float(min(value, 0.) if stop else value), 2)
        if obstacle is not None:
          assert sent < -1.8
      pending.append(sent)
      desired = pending.popleft() + creep * max(0., 1. - speed / 1.5)
      accel += (desired - accel) * (1. - math.exp(-.01 / lag))
      previous, speed = speed, speed + accel * .01
      assert speed > 0.
      x += (previous + speed) * .005
  # A planner that assumes the unexecuted braking has already happened can
  # lose its third consecutive prediction while the car is still accelerating.
  assert planner.fcw
