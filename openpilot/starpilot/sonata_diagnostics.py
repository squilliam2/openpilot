"""Optional Sonata Hybrid drive evidence. No control path reads these fields.

Use only records with version == 1. The enclosing event's validity and the
source messages' own freshness/validity still apply. No sensor resampling,
new service, per-frame disk I/O or string formatting in either control loop.
"""


def _stamp(stamps, name, now):
  t = stamps.get(name, 0)
  return t if type(t) is int and 0 < t <= now else 0


def approach_snapshot(sm, now, previous, before, after, aligned, preview):
  # Freeze the planner's clocks. Never look up the latest radar at publication.
  try:
    stamps = sm.logMonoTime
    return (now, _stamp(stamps, 'modelV2', now), _stamp(stamps, 'radarState', now), _stamp(stamps, 'radarTracks', now),
            _stamp(stamps, 'carState', now), _stamp(stamps, 'carControl', now), _stamp(stamps, 'controlsState', now),
            _stamp(stamps, 'selfdriveState', now), previous, before, after, aligned, preview)
  except Exception:
    return None


def write_approach(hold, approach, snapshot):
  try:
    now, model, radar, raw, state, command, controls, engaged, previous, before, after, aligned, preview = snapshot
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
  except Exception:
    return
