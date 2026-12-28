"""Optional Sonata Hybrid drive evidence. No control path reads these fields.

Use only records with version == 1. The enclosing event's validity and the
source messages' own freshness/validity still apply. No sensor resampling,
new service, per-frame disk I/O or string formatting in either control loop.
"""


def _stamp(stamps, name, now):
  t = stamps.get(name, 0)
  return t if type(t) is int and 0 < t <= now else 0


def decision_snapshot(planner, candidates, winner, *, solver_target, stop_target, model_active, manual, encouraged,
                      boost_blocked, convergence_blocked, curve_offset, curve_ceiling, effective_cruise):
  """Freeze inputs to the actual minimum, including ties. Never re-solve or read live state at publish time."""
  try:
    stop = planner.force_stop_plan
    failure = getattr(planner.mpc, 'failed_solve', None)
    names = ['solver', 'cruise']
    if stop_target is not None:
      names.append('distanceStop')
    if stop.model_sign_accel is not None:
      names.append('signStop')
    if model_active:
      names.append('model')
    # Avoid conflating the solver, cruise and stop candidates, which can share both value and source.
    if len(names) != len(candidates):
      return None
    source = next(name for name, item in zip(names, candidates, strict=True) if item is winner)
    result = {
      'winner': source, 'solverSource': int(candidates[0][1]), 'solverTarget': float(solver_target),
      'mpcTarget': float(candidates[0][0]), 'mpcStop': bool(candidates[0][2]), 'cruiseTarget': float(planner.a_cruise),
      'cruiseCandidate': float(candidates[1][0]), 'cruiseStop': bool(candidates[1][2]),
      'pedalHandoffMonoTime': planner.sonata_override_ns or 0, 'modelActive': bool(model_active),
      'boostBlocked': bool(boost_blocked), 'convergenceBlocked': bool(convergence_blocked),
      'curveOffset': float(curve_offset), 'effectiveCruise': float(effective_cruise),
      'manualHold': bool(stop.manual_hold), 'resumeOverride': bool(stop.resume_override),
      'earlyHoldNanos': int(planner.early_lead_braking.hold_ns),
      'followSeconds': float(failure.follow_seconds if failure is not None else planner.mpc.params[0, 4]),
      'solverStatus': int(failure.status if failure is not None else planner.mpc.solution_status),
    }
    if model_active:
      result.update(modelCandidate=float(candidates[-1][0]), modelStop=bool(candidates[-1][2]),
                    manualModel=float(manual), encouragedModel=float(encouraged))
    if curve_ceiling is not None:
      result['curveCeiling'] = float(curve_ceiling)
    if stop.obstacle_m is not None:
      result['stopObstacle'] = float(stop.obstacle_m)
    if stop_target is not None:
      result.update(stopTarget=float(stop_target), stopTargetAvailable=True)
    if stop.model_sign_accel is not None:
      result.update(signTarget=float(stop.model_sign_accel), signTargetAvailable=True)
    return result
  except Exception:
    return None


def approach_snapshot(sm, now, previous, before, after, aligned, preview, decision=None):
  # Freeze the planner's clocks. Never look up the latest radar at publication.
  try:
    stamps = sm.logMonoTime
    return (now, _stamp(stamps, 'modelV2', now), _stamp(stamps, 'radarState', now), _stamp(stamps, 'radarTracks', now),
            _stamp(stamps, 'carState', now), _stamp(stamps, 'carControl', now), _stamp(stamps, 'controlsState', now),
            _stamp(stamps, 'selfdriveState', now), previous, before, after, aligned, preview, decision)
  except Exception:
    return None


def write_approach(hold, approach, snapshot):
  try:
    now, model, radar, raw, state, command, controls, engaged, previous, before, after, aligned, preview, decision = snapshot
    if not model or model != hold.modelMonoTime or now > hold.sourcePlanMonoTime:
      return
    out = hold.init('sonataApproach')
    out.sampleMonoTime, out.radarStateMonoTime, out.radarTracksMonoTime = now, radar, raw
    out.carStateMonoTime, out.carControlMonoTime = state, command
    out.controlsStateMonoTime, out.selfdriveStateMonoTime = controls, engaged
    out.previousTarget, out.inputTarget, out.outputTarget = float(previous), float(before), float(after)
    out.fusedStage = approach.fused_stage
    out.primarySinceMonoTime = approach.entered
    out.primarySamples = len(approach.history)
    if approach.history:
      out.primaryFirstMonoTime = approach.history[0][0]
    out.referenceAligned = bool(aligned)
    track = approach.track
    out.rawStage = approach.raw_stage
    if track.last is not None:
      out.rawTrackId = int(track.last.track)
    out.rawSamples, out.cameraVotes = track.frames, track.votes
    out.rawSinceMonoTime, out.lastCameraVoteMonoTime = track.start, track.last_vote
    out.rawConfirmed, out.fusedConfirmed = bool(approach.raw_confirmed), bool(approach.fused_confirmed)
    out.rawReinforced = bool(approach.raw_confirmed and not approach.fused_confirmed and after < before)
    if preview is not None:
      out.previewAccel = float(preview)
      out.previewAvailable = True
    out.version = 1
    # Older builds wrote v1 without search detail or decisionVersion. Preserve the base
    # record even if a newer diagnostic is unavailable or incomplete.
    out.rawSearch = approach.raw_search
    if decision is not None:
      out.from_dict(decision)
      out.decisionVersion = 1
  except Exception:
    # A diagnostic failure must never suppress the companion or its existing fields.
    return


def write_steering(state, owner, controls_ns, command_ns, active):
  try:
    before, delay, current, limited, safety = owner.sonata_inputs
    stamps = owner.sm.logMonoTime
    out = state.init('sonataSteering')
    out.controlsStateMonoTime, out.carControlMonoTime = controls_ns, command_ns
    out.carStateMonoTime = _stamp(stamps, 'carState', controls_ns)
    out.modelMonoTime = _stamp(stamps, 'modelV2', controls_ns)
    out.carOutputMonoTime = _stamp(stamps, 'carOutput', controls_ns)
    out.vehicleParametersMonoTime = _stamp(stamps, 'vehicleParameters', controls_ns)
    out.lateralDelayMonoTime = _stamp(stamps, 'lateralDelay', controls_ns)
    out.active, out.outputCurrent = bool(active), bool(current)
    out.safetyLimited, out.curvatureLimited = bool(safety), bool(limited)
    out.delay, out.beforeDamping = float(delay), float(before)
    lane = owner.lane_damping
    if lane is not None:
      out.laneModelMonoTime = lane.model_ns
      out.laneWeight, out.laneConfidence = float(lane.weight), float(lane.confidence)
      if lane.weight > 0.:
        out.outwardSpeed = float(lane.outward_speed)
        out.damping = float(lane.weighted_damping)
        out.planLead = float(lane.correction - lane.weighted_damping)
    terms = owner.LaC.sonata_terms
    if active and terms is not None:
      used, measurement, actual, delayed, future, base, friction, wheel, final, frozen = terms
      out.predictorUsed = bool(used)
      out.predictedCorrection = float(measurement - actual)
      out.delayedRequest, out.policyRequest = float(delayed), float(future)
      out.friction = float(friction - base)
      out.wheelDamping, out.reversalDamping = float(wheel - friction), float(final - wheel)
      out.integratorFrozen = bool(frozen)
      out.termsAvailable = True
    out.version = 1
    preference, automatic, unlocked, wanted, ready, admitted, assist, rolling = owner.sonata_turn
    out.longitudinalPlanMonoTime = _stamp(stamps, 'longitudinalPlan', controls_ns)
    out.turnPreference, out.automaticTurn = bool(preference), bool(automatic)
    out.turnUnlocked, out.turnWanted, out.turnReady = bool(unlocked), bool(wanted), bool(ready)
    out.turnAdmitted, out.assistReady, out.rolling = bool(admitted), bool(assist), bool(rolling)
    if lane is not None:
      out.laneStage = lane.stage
      if lane.weight > 0.:
        out.planLeadBeforeGuard = float(lane.weight * lane.lead)
        out.plannedLateralSpeed = float(lane.planned_speed)
    out.steeringDetailVersion = 1
    # All control and publication decisions have finished. Keep these source
    # stamps independent of actuator authority and commit the marker last.
    axis_sample = getattr(owner, 'sonata_axis_sample_ns', 0)
    out.authoritySampleMonoTime = axis_sample if type(axis_sample) is int and 0 < axis_sample <= controls_ns else 0
    out.selfdriveStateMonoTime = _stamp(stamps, 'selfdriveState', controls_ns)
    out.onroadEventsMonoTime = _stamp(stamps, 'onroadEvents', controls_ns)
    if out.authoritySampleMonoTime:
      out.aolAxisStateMonoTime = _stamp(stamps, 'aolAxisState', controls_ns)
      out.aolSafetyWireMonoTime = _stamp(stamps, 'aolSafetyWire', controls_ns)
    out.authorityDetailVersion = 1
  except Exception:
    return
