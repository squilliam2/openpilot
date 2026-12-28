"""Sonata Hybrid diagnostics are optional observations, never driving inputs."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.flm.controller_replay import capture_snapshot
from openpilot.starpilot.lateral.tests.test_sonata_lane_damping import Drive, picture
from openpilot.starpilot.lateral.tests.test_sonata_road_law import controller, drive
from openpilot.starpilot.longitudinal.enhanced_stop import StopPlan
from openpilot.starpilot.longitudinal.sonata_approach import SonataApproach
from openpilot.starpilot.longitudinal.tests.test_sonata_approach import sample, step
from openpilot.starpilot.longitudinal.tests.test_encouragement import configure_sonata_dash
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import override_frame, sonata
from openpilot.starpilot.longitudinal.tests.test_sonata_radar_clock import publish
from openpilot.starpilot.sonata_diagnostics import approach_snapshot, write_approach, write_steering


def observe(owner, sm, now, target, result):
  message = messaging.new_message('starpilotLongitudinalPlan')
  hold = message.starpilotLongitudinalPlan
  hold.sourcePlanMonoTime, hold.modelMonoTime = now + 1, sm.logMonoTime['modelV2']
  write_approach(hold, owner, approach_snapshot(sm, now, -.1, target, result, False, None))
  return messaging.log_from_bytes(message.to_bytes()).starpilotLongitudinalPlan.sonataApproach


def test_plan_records_inputs_at_solve_and_keeps_existing_clocks():
  planner = LongitudinalPlanner(sonata(), init_v=30.)
  sm, now = sample(0)
  planner.update(sm, now_ns=now, drive_id=1)
  cruise, follow = planner.a_cruise, planner.mpc.params[0, 4]
  planner.a_cruise = -17.
  planner.mpc.params[0, 4] = 42.
  planner.early_lead_braking.hold_ns = 123
  stamps = sm.logMonoTime.copy()
  for name in ('carState', 'radarTracks', 'radarState'):
    sm.logMonoTime[name] = now + 1
  plan, other = publish(planner, sm, now + 2)
  h = other.starpilotLongitudinalPlan
  a = h.sonataApproach
  assert a.version == h.version == 1
  assert a.sampleMonoTime == now and h.sourcePlanMonoTime == plan.logMonoTime
  assert a.radarStateMonoTime == plan.longitudinalPlan.deprecated.radarStateMonoTime == stamps['radarState']
  assert a.radarTracksMonoTime == stamps['radarTracks'] and a.carStateMonoTime == stamps['carState']
  assert h.modelMonoTime == stamps['modelV2']
  assert a.decisionVersion == 1 and a.modelActive and a.winner == 'model'
  assert a.cruiseTarget == pytest.approx(cruise) and a.followSeconds == pytest.approx(follow)
  assert a.modelCandidate == a.inputTarget and a.earlyHoldNanos != 123
  assert a.curveCeiling == a.stopObstacle == -1 and not a.stopTargetAvailable and not a.signTargetAvailable


@pytest.mark.parametrize('condition', ['other_model', 'future_sample', 'no_radar'])
def test_do_not_attribute_wrong_cycle_or_unsupported_planner(condition):
  cp = sonata()
  cp.radarUnavailable = condition == 'no_radar'
  planner = LongitudinalPlanner(cp, init_v=30.)
  sm, now = sample(0)
  planner.update(sm, now_ns=now, drive_id=1)
  if condition == 'other_model':
    sm.logMonoTime['modelV2'] += 1
  _, companion = publish(planner, sm, now - 1 if condition == 'future_sample' else now + 1)
  assert not companion.starpilotLongitudinalPlan._has('sonataApproach')


@pytest.mark.parametrize('lateral', [-3.4, 0., 3.4])
def test_closer_return_is_distinct_from_fused_braking(lateral):
  owner = SonataApproach()
  for i in range(20):
    sm, now = sample(i, y=lateral)
    result = step(owner, sm, now)
    a = observe(owner, sm, now, -.1, result)
    assert a.version == 1 and not a.fusedConfirmed and not a.previewAvailable
    assert a.inputTarget == pytest.approx(-.1) and a.outputTarget == pytest.approx(result)
    assert a.rawReinforced == (result < -.1)
  if lateral:
    assert not a.rawConfirmed and not a.rawReinforced and a.rawTrackId == -1 and a.rawSearch == 'outsidePath'
  else:
    assert a.rawConfirmed and a.rawReinforced and a.rawTrackId == 13 and a.rawSearch == 'matched'
    assert a.rawSamples >= 8 and a.cameraVotes >= 4 and a.rawStage == 'confirmed'
    assert a.rawSinceMonoTime < a.lastCameraVoteMonoTime <= a.radarTracksMonoTime
    assert not observe(owner, sm, now, -.1, step(owner, sm, now, active=False)).rawConfirmed


@pytest.mark.parametrize('lateral', [-3.4, 0., 3.4])
def test_fused_confirmation_and_rejection(lateral):
  owner = SonataApproach()
  for i in range(22):
    sm, now = sample(i, y=lateral, braking=i >= 16)
    result = step(owner, sm, now)
  a = observe(owner, sm, now, -.1, result)
  assert a.version == 1 and not a.rawReinforced
  if lateral:
    assert a.fusedStage == 'outsidePath' and not a.fusedConfirmed and a.primarySamples == 0
  else:
    assert a.fusedStage == 'limited' and a.fusedConfirmed and result < -.1
    assert a.primarySamples >= 4 and a.primarySinceMonoTime <= a.primaryFirstMonoTime < a.radarStateMonoTime


def test_replay_observer_does_not_change_torque_or_checkpoint():
  lac, vm = controller()
  other, vm2 = controller()
  lac.sonata_terms = None
  requests = .16 * np.sin(np.arange(240) * .22)
  a, _, _ = drive(requests, 28., state=(lac, vm))
  b, _, _ = drive(requests, 28., state=(other, vm2))
  assert np.array_equal(a, b)
  assert capture_snapshot(lac, vm) == capture_snapshot(other, vm2)
  assert lac.sonata_terms is not None
  lane = Drive()
  lane.settle(picture(heading=.002, plan_rate=np.linspace(0., .015, 33)))
  stamps = {'carState': 12, 'modelV2': 9, 'carOutput': 10, 'vehicleParameters': 8, 'lateralDelay': 7}
  stamps['longitudinalPlan'] = 11
  ctx = NS(LaC=lac, lane_damping=lane.damper, sm=NS(logMonoTime=stamps), sonata_inputs=(.001, .25, True, False, True),
           sonata_turn=(True, False, True, False, False, False, True, True))
  event = messaging.new_message('starpilotLateralState')
  write_steering(event.starpilotLateralState, ctx, 14, 15, True)
  r = messaging.log_from_bytes(event.to_bytes()).starpilotLateralState.sonataSteering
  assert r.version == 1 and r.termsAvailable and r.predictorUsed
  assert r.active and r.safetyLimited and not r.curvatureLimited
  assert r.controlsStateMonoTime == 14 and r.carControlMonoTime == 15
  assert r.outputCurrent and r.carOutputMonoTime == 10 and r.carStateMonoTime == 12
  assert r.laneWeight > 0 and r.planLead != 0.
  assert r.steeringDetailVersion == 1 and r.longitudinalPlanMonoTime == 11
  assert r.turnPreference and not r.automaticTurn and r.turnUnlocked and not r.turnAdmitted
  assert r.assistReady and r.rolling and not r.turnWanted and not r.turnReady
  assert r.planLeadBeforeGuard == pytest.approx(lane.damper.weight * lane.damper.lead)
  assert r.plannedLateralSpeed == pytest.approx(lane.damper.planned_speed)
  assert r.damping + r.planLead == pytest.approx(lane.damper.correction, abs=1e-7)
  assert r.predictedCorrection == pytest.approx(lac.sonata_terms[1] - lac.sonata_terms[2])
  assert r.friction + r.wheelDamping + r.reversalDamping == pytest.approx(lac.sonata_terms[8] - lac.sonata_terms[5], abs=1e-7)
  lane.step(active=False)
  stamps['carOutput'] = 16
  ctx.sonata_inputs = (.001, .25, False, False, False)
  event = messaging.new_message('starpilotLateralState')
  write_steering(event.starpilotLateralState, ctx, 14, 15, False)
  r = event.starpilotLateralState.sonataSteering
  assert r.version == 1 and not r.termsAvailable and not r.outputCurrent and not r.carOutputMonoTime
  assert r.damping == r.planLead == r.outwardSpeed == r.planLeadBeforeGuard == r.plannedLateralSpeed == 0.


def test_optional_failure_keeps_companion_and_uncommitted_version():
  sm, now = sample(0)
  h = messaging.new_message('starpilotLongitudinalPlan').starpilotLongitudinalPlan
  h.modelMonoTime, h.sourcePlanMonoTime, h.version, h.forceStopHolding = sm.logMonoTime['modelV2'], now + 1, 1, True
  write_approach(h, object(), approach_snapshot(sm, now, 1., 2., 3., False, .5))
  assert h.forceStopHolding and h.version == 1 and not h.sonataApproach.version
  s = messaging.new_message('starpilotLateralState').starpilotLateralState
  s.active = True
  write_steering(s, NS(sonata_inputs=(0., .2, False, False, False), sm=sm), now, now + 1, True)
  assert s.active and not s.sonataSteering.version


def test_raw_rejection_does_not_look_like_a_missing_or_reused_scan():
  owner = SonataApproach()
  for i, stage in enumerate(('matched', 'sceneUnavailable', 'noClosingReturn', 'skipped')):
    sm, now = sample(i)
    if i == 1:
      sm['modelV2'].laneLineProbs = [0.] * 4
    if i == 2:
      sm['radarTracks'].points[0].vRel = 0.
    out = observe(owner, sm, now, -.1, step(owner, sm, now, active=i < 3))
    assert out.version == 1 and out.rawSearch == stage and not out.decisionVersion
    if i in (1, 2):
      assert out.rawStage == 'noCandidate'


@pytest.mark.parametrize('seeded', [False, True])
def test_handoff_tracks_only_the_current_override_and_expires(monkeypatch, tmp_path, seeded):
  configure_sonata_dash(monkeypatch, tmp_path, seeded)
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  for i in range(14):
    sm, now = override_frame(i, gas=i == 0, seeded=seeded)
    if i == 0:
      press = now
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    plan, other = publish(planner, sm, now + 1)
    a = other.starpilotLongitudinalPlan.sonataApproach
    assert a.decisionVersion == 1 and a.effectiveCruise == pytest.approx(20.25)
    assert a.cruiseTarget == pytest.approx(planner.a_cruise)
    if i < 3:
      assert a.winner == 'cruise' and a.pedalHandoffMonoTime == press
      assert a.cruiseTarget < a.cruiseCandidate == plan.longitudinalPlan.aTarget
    if i >= 11:
      assert not a.pedalHandoffMonoTime and a.cruiseCandidate == a.cruiseTarget


@pytest.mark.parametrize(('obstacle', 'winner'), [(150., 'distanceStop'), (None, 'signStop')])
def test_sign_and_distance_candidates_are_distinct_from_cruise_and_model(obstacle, winner):
  planner = LongitudinalPlanner(sonata(), init_v=30.)
  planner.force_stop_distance_braking = True
  sm, now = sample(0)
  sm['selfdriveState'].experimentalMode = False
  stop = StopPlan(forcing=True, obstacle_m=obstacle, model_sign_accel=-3.3, model_ns=sm.logMonoTime['modelV2'])
  planner.update(sm, now_ns=now, drive_id=1, force_stop_provider=lambda _: stop)
  plan, other = publish(planner, sm, now + 1)
  a = other.starpilotLongitudinalPlan.sonataApproach
  assert a.decisionVersion == 1 and not a.modelActive
  assert a.stopTargetAvailable == (obstacle is not None) and a.signTargetAvailable
  assert a.stopObstacle == (obstacle if obstacle is not None else -1.)
  assert a.winner == winner and a.signTarget == pytest.approx(-3.3)
  assert plan.longitudinalPlan.longitudinalPlanSource == 'cruise'


def test_incomplete_optional_detail_keeps_existing_records():
  sm, now = sample(0)
  h = messaging.new_message('starpilotLongitudinalPlan').starpilotLongitudinalPlan
  h.modelMonoTime, h.sourcePlanMonoTime, h.version = sm.logMonoTime['modelV2'], now + 1, 1
  write_approach(h, SonataApproach(), approach_snapshot(sm, now, 1., 2., 3., False, .5, {'winner': 'missing'}))
  assert h.sonataApproach.version == 1 and h.sonataApproach.outputTarget == 3. and not h.sonataApproach.decisionVersion
  s = messaging.new_message('starpilotLateralState').starpilotLateralState
  ctx = NS(LaC=NS(sonata_terms=None), lane_damping=None, sm=sm, sonata_inputs=(.002, .25, True, False, False))
  write_steering(s, ctx, now, now + 1, False)
  assert s.sonataSteering.version == 1 and not s.sonataSteering.steeringDetailVersion


@pytest.mark.parametrize('side', [-1., 1.])
def test_observe_signed_plan_lead_removed_by_near_line_guard(side):
  lane = Drive()
  lane.settle(picture(place=side * .4, heading=side * .002, plan_rate=np.linspace(0., side * .015, 33)))
  ctx = NS(LaC=NS(sonata_terms=None), lane_damping=lane.damper, sm=NS(logMonoTime={}),
           sonata_inputs=(0., .25, True, False, False), sonata_turn=(False,) * 8)
  state = messaging.new_message('starpilotLateralState').starpilotLateralState
  write_steering(state, ctx, lane.now, lane.now + 1, True)
  out = state.sonataSteering
  assert out.steeringDetailVersion == 1
  assert 0. < side * out.planLead < side * out.planLeadBeforeGuard
  assert out.damping + out.planLead == pytest.approx(lane.damper.correction, abs=1e-7)


def test_solver_reset_preserves_only_current_failure_evidence():
  planner = LongitudinalPlanner(sonata(), init_v=30.)
  mpc = planner.mpc
  native = mpc.solver

  class Solver:
    def __getattr__(self, name):
      return getattr(native, name)

    def solve(self):
      self.follow_seconds = mpc.params[0, 4]
      assert native.solve() == 0
      return self.status

    def get_stats(self, field):
      return [self.duration] if field == 'time_tot' else native.get_stats(field)

  solver = Solver()
  mpc.solver = solver
  for i, status in enumerate((0, 4, 1, 0, 4, 0)):
    sm, now = sample(i)
    solver.status, solver.duration = status, .0005 * (i + 1)
    planner.update(sm, now_ns=now, drive_id=1)
    plan, other = publish(planner, sm, now + 1)
    detail = other.starpilotLongitudinalPlan.sonataApproach
    assert detail.decisionVersion == 1 and detail.solverStatus == status
    assert detail.followSeconds == pytest.approx(solver.follow_seconds)
    assert plan.longitudinalPlan.solverExecutionTime == pytest.approx(solver.duration)
    if status:
      assert not mpc.params.any() and not mpc.a_solution.any()
      assert not mpc.v_solution.any() and not mpc.j_solution.any()
  mpc.reset()
  assert mpc.failed_solve is None


@pytest.mark.parametrize('sample, expected', [(12, 12), (0, 0), (-1, 0), (True, 0), (None, 0), (13.5, 0), (15, 0)])
def test_sonata_authority_times_are_optional_observations(sample, expected):
  stamps = {'carState': 9, 'modelV2': 7, 'selfdriveState': 11, 'onroadEvents': 10, 'aolAxisState': 8, 'aolSafetyWire': 6}
  ctx = NS(LaC=NS(sonata_terms=None), lane_damping=None, sm=NS(logMonoTime=stamps),
           sonata_inputs=(0., .25, False, False, True), sonata_turn=(False,) * 8, sonata_axis_sample_ns=sample)
  event = messaging.new_message('starpilotLateralState')
  write_steering(event.starpilotLateralState, ctx, 14, 15, False)
  r = messaging.log_from_bytes(event.to_bytes()).starpilotLateralState.sonataSteering
  assert (r.version, r.steeringDetailVersion, r.authorityDetailVersion) == (1, 1, 1)
  assert not r.active and r.safetyLimited and not r.outputCurrent
  assert (r.controlsStateMonoTime, r.carControlMonoTime, r.carStateMonoTime, r.modelMonoTime) == (14, 15, 9, 7)
  assert (r.selfdriveStateMonoTime, r.onroadEventsMonoTime) == (11, 10)
  assert r.authoritySampleMonoTime == expected
  assert (r.aolAxisStateMonoTime, r.aolSafetyWireMonoTime) == ((8, 6) if expected else (0, 0))


def test_sonata_invalid_source_times_cannot_appear_current_or_erase_steering_evidence():
  class Partial(dict):
    def get(self, key, default=None):
      if key == 'aolSafetyWire':
        raise ValueError('unavailable')
      return super().get(key, default)

  stamps = {'carState': 12, 'modelV2': 9, 'onroadEvents': -1, 'selfdriveState': True, 'aolAxisState': 15}
  ctx = NS(LaC=NS(sonata_terms=None), lane_damping=None, sm=NS(logMonoTime=stamps),
           sonata_inputs=(0., .25, True, True, False), sonata_turn=(False,) * 8, sonata_axis_sample_ns=13)
  for source in (stamps, Partial(stamps)):
    ctx.sm.logMonoTime = source
    event = messaging.new_message('starpilotLateralState')
    write_steering(event.starpilotLateralState, ctx, 14, 15, True)
    r = messaging.log_from_bytes(event.to_bytes()).starpilotLateralState.sonataSteering
    assert r.version == r.steeringDetailVersion == 1 and r.curvatureLimited and r.active and r.outputCurrent
    assert r.authorityDetailVersion == (0 if isinstance(source, Partial) else 1)
    assert (r.carStateMonoTime, r.modelMonoTime) == (12, 9)
    assert not (r.onroadEventsMonoTime or r.selfdriveStateMonoTime or r.aolAxisStateMonoTime or r.aolSafetyWireMonoTime)
