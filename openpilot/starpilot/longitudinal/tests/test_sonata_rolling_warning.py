"""Protect warning and braking during the transition from a rolling takeoff to a stopped lead."""
import math
from collections import deque

import numpy as np
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR
from opendbc.car.hyundai.sonata_longitudinal import SonataLaunch, SonataSoftStop
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.longitudinal.enhanced_stop import StopPlan
from openpilot.starpilot.longitudinal.extension import LongitudinalContext
from openpilot.starpilot.longitudinal.output_max import final_output
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import cut_in, sonata
from openpilot.starpilot.longitudinal.tests.test_sonata_repeated_coast import scene
from openpilot.starpilot.models.runner import action_from_outputs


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


def sonata_radar():
  """Use the Hyundai interface to select radar and openpilot longitudinal, including the stop forecast."""
  fingerprint = gen_empty_fingerprint()
  fingerprint[0] = {0x38d: 8, 0x391: 8}
  fingerprint[1] = {RADAR_START_ADDR: 8}
  fingerprint[2] = {0x485: 4}
  cp = CarInterface.get_params(CAR.HYUNDAI_SONATA_HYBRID, fingerprint, [], alpha_long=True, is_release=False, docs=False)
  assert cp.openpilotLongitudinalControl and not cp.pcmCruise and not cp.radarUnavailable
  return cp


def fuse(sm, i, cp, fusion, previous, distance, ahead):
  """Run the v16 action filter and RadarD on synthetic, quantized closing points."""
  sm.recv_frame = dict.fromkeys(sm, i + 1)
  sm.all_checks = lambda services=None: True
  sm['selfdriveState'].experimentalMode = True
  sm['carControl'].orientationNED = [0., -.019, 0.]
  speed = sm['carState'].vEgo
  model = sm['modelV2']
  raw = np.array([[0., model.action.desiredAcceleration]])
  model.action = action_from_outputs({'action': raw}, 'v16', previous, .2, cp.longitudinalActuatorDelay + .375, speed)
  horizon = np.asarray(ModelConstants.LEAD_T_IDXS)
  model.init('leadsV3', 2)
  for lead in model.leadsV3:
    lead.t = horizon.tolist()
    lead.x = (distance + RADAR_TO_CAMERA + ahead * horizon).tolist()
    lead.v = [float(ahead)] * len(horizon)
    lead.y = lead.a = [0.] * len(horizon)
    lead.xStd = lead.vStd = lead.yStd = [.3] * len(horizon)
  model.leadsV3[0].prob = .99
  tracks = car.RadarData.new_message()
  point = tracks.init('points', 1)[0]
  point.trackId = 9 if ahead == 0. else 7
  point.dRel = round(distance / .05) * .05
  point.vRel = round((ahead - speed) / .01) * .01
  sm['radarTracks'] = tracks
  fusion.update(sm, tracks)
  sm['radarState'] = fusion.radar_state
  return model.action


@pytest.mark.parametrize('delay,lag,creep,phase,fixed,fused,fast,gap', [
  *[(delay, lag, creep, phase, fixed, fused, fast, .8)
    for delay, lag, creep, phase, fixed in [(15, .28, .8, 0, False), (15, .28, .8, 1, False), (12, .24, .6, 0, True)]
    for fused, fast in [(False, False), (True, False), (True, True)]],
  (15, .28, .8, 0, False, True, True, 1.15),
  (15, .28, .8, 1, True, True, True, 1.15),
  (12, .24, .6, 1, True, True, True, 1.15),
])
def test_rolling_takeoff_warning(monkeypatch, delay, lag, creep, phase, fixed, fused, fast, gap):
  """Synthetic cut-in after 750 ms. Keep both SCC phases and a fixed-world obstacle.

  The abrupt case injects a step with a generic cruise profile. The fused cases
  use the Hyundai stop forecast and v16 filter with faster takeoffs off and on.

  Feedback includes command delay, first-order response and low-speed creep. These
  are sensitivity cases for the first 100 ms and the transition to stopping.
  In the longer-gap cases a delayed warning can arrive after the solver resets
  its consecutive collision counter, so check the third tick itself.
  """
  monkeypatch.setattr('openpilot.starpilot.longitudinal.sonata_approach.clock_pair_ns', lambda: (1, 1))
  cp = sonata_radar() if fused else sonata()
  fusion = RadarD(cp.radarDelay, radar_available=True, opposite_direction_guard=True) if fused else None
  prior_action = log.ModelDataV2.Action(desiredAcceleration=.35)
  speed, accel, x, sent = .83, .18, 0., -.10
  planner = LongitudinalPlanner(cp, init_v=speed, init_a=sent)
  control, soft, launch = LongControl(cp), SonataSoftStop(), SonataLaunch()
  control.long_control_state = LongCtrlState.pid
  control.last_output_accel = soft.output = sent
  pending = deque([sent] * delay)
  obstacle = None
  braking = []
  for i in range(19 if fused else 18):
    t = .05 * i
    if i == 15:
      obstacle = (.83 * t if fixed else x) + gap
    position = 5.16 + 1.74 * t + .63 * t ** 2 if obstacle is None else obstacle
    ahead = 1.74 + 1.26 * t if obstacle is None else 0.
    sm, now = rolling_scene(i, speed, accel, position - x, ahead, obstacle is not None)
    if fused:
      prior_action = fuse(sm, i, cp, fusion, prior_action, position - x, ahead)
    sm['carControl'].actuators.accel = float(control.last_output_accel)
    sm['controlsState'].longControlState = control.long_control_state
    plan = StopPlan(model_ns=sm.logMonoTime['modelV2'], takeoff_light_observed=True)
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True, faster_lead_takeoff=fast or not fused,
                   takeoff_drive_id=1, force_stop_provider=lambda _, p=plan: p, traffic_mode=False)
    assert planner.mpc.failed_solve is None
    if obstacle is None:
      assert not planner.fcw
    else:
      if fused:
        lead = sm['radarState'].leadOne
        assert lead.present and lead.radar and lead.radarTrackId == 9
        assert planner.output_a_target < -.3
      else:
        assert planner.output_a_target < -1.8
      # The third consecutive prediction is due 100 ms after entry while the car is still accelerating.
      if i == 17:
        assert planner.fcw
      if i == 18:
        assert planner.output_should_stop
        if gap == .8:
          assert planner.fcw
      assert 0. < position - x <= gap + .01
    cs = sm['carState']
    if obstacle is not None:
      braking.append([])
    for k in range(5):
      cs.vEgo, cs.aEgo = float(speed), float(accel)
      prior = control.long_control_state
      limits = CarInterface.get_pid_accel_limits(cp, speed, cs.vCruise / 3.6, faster_takeoffs=fast) if fused else (-3.5, 3.5)
      cmd = control.update(True, cs, float(planner.output_a_target), bool(planner.output_should_stop), limits,
                           context=LongitudinalContext(has_lead=True, faster_takeoffs=fast))
      if fused:
        cmd = final_output(cmd)
      # For the Hyundai profile without Faster Takeoffs, controlsd publishes the prior state.
      state = prior if fused and not fast else control.long_control_state
      value = soft.update(cmd, speed, False, state, True, pitch=-.019)
      stop = soft.stop_request(state == LongCtrlState.stopping)
      value = launch.update(value, speed, True, state, accel, -.019)
      if (5 * i + k) % 2 == phase:
        sent = round(float(min(value, 0.) if stop else value), 2)
        if obstacle is not None:
          braking[-1].append(sent)
      pending.append(sent)
      applied = pending.popleft()
      desired = applied + creep * max(0., 1. - speed / 1.5) * (max(0., min(1., 1. + applied / 1.5)) if fused else 1.)
      accel += (desired - accel) * (1. - math.exp(-.01 / lag))
      previous, speed = speed, speed + accel * .01
      assert speed > 0.
      x += (previous + speed) * .005

  if not fused:
    assert all(max(tick) < -1.8 for tick in braking)
  elif fast:
    # The filtered action eases for one frame before the warning.
    for tick, limit in zip(braking, (-.7, -.3, -.85, -.85), strict=True):
      assert max(tick) <= limit
  else:
    assert all(max(tick) <= -.5 for tick in braking)
