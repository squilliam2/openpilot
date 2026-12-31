import assert from "node:assert/strict"
import { parkedAnalysisProgress, trainingReportForDisplay, validTrainingResults, trainingSummary, detailText, learningReason, offroadView, tunerStatus, SURFACE_NAMES, FRICTION_NAMES, surfaceRows, offroadCoordinateEvidence, UNSUPPORTED_TRAINING_REPORT } from "../web/js/flm-training-results.js"

const report = () => ({ version: 1, current: { fresh: true, ageSeconds: .1, enabled: true,
  status: "collecting", reason: "independent_evidence", progress: { samples: 140, blocks: 3, requiredBlocks: 16 },
  fit: null, application: { applied: false, reason: "No fit has passed validation" },
  details: { accepted_samples: 140, rejected_reasons: { steering_override: 4 }, coordinates: [0, 0] } }, history: [] })
assert(validTrainingResults(report()))
const counters = report(); counters.current.details.rejected_reasons = Object.fromEntries(Array.from({ length: 24 }, (_, i) => [`reason_${i}`, i]))
assert(validTrainingResults(counters))
assert(validTrainingResults({ version: 1, current: null, history: [] }))
const missing = report(); missing.current.progress.samples = null
assert(validTrainingResults(missing))
assert.equal(detailText(null), "Not reported")
assert.equal(detailText({ steering_override: 4 }), "steering override: 4")
assert.match(trainingSummary({ version: 1, current: null, history: [] }), /No training results/)
const stale = report(); stale.current.fresh = false
assert.match(trainingSummary(stale), /Saved report only/)
assert.match(trainingSummary(report(), "Disconnected"), /out of date/)
assert.equal(tunerStatus(report(), false, false, UNSUPPORTED_TRAINING_REPORT).title, "Training report unavailable")
assert.equal(tunerStatus(report(), false, false, "Disconnected").title, "Connection interrupted")
for (const mutate of [value => value.current.progress.blocks = -1,
  value => value.current.ageSeconds = Infinity, value => value.current.fit = { status: "rejected", reason: "x" },
  value => value.history = Array.from({ length: 21 }, () => ({ time: "now", status: "collecting", reason: "x", applied: false })),
  value => value.current.details = { invalid: { nested: { deeper: { too_deep: true } } } }]) {
  const value = report(); mutate(value); assert(!validTrainingResults(value))
}
console.log("Training wire validation, bounded details and stale/no-data labels passed")

// The live producer's full30 flat acknowledgement and nested refusal schema
// must not be rejected as generic oversized/deep diagnostic objects.
const receiver = Object.fromEntries(['deviceMotion','extrinsicsCalibration','carState','driverMonitoringState'].map(name => [name,
  {seen:true,alive:true,valid:true,freqOk:false,sourceEventMonoTime:1,receivedMonoTime:2}]))
const snapshot = {reason:'receiver_health',observedMonoTime:3,readyPairs:4,currentNative:true,
  controlMonoTime:1,applyMonoTime:2,originalNativeObservedMonoTime:1,originalNativeValidUntilMonoTime:3,receiver}
const sourceRefusals = {publisherRefusal:'unknown_not_transmitted',scope:'learner receiver only; not the Controls publisher admission reason',
  counts:{receiver_health:1},lastRefusal:{reason:'receiver_health',observedMonoTime:3},lastException:null,
  firstRefusal:snapshot,firstReadyPairRefusal:snapshot}
const actualShape=report();actualShape.current.details['GLOBAL source observation refusals']=sourceRefusals
actualShape.current.details['Applied correction coordinates']=Array(30).fill(0)
assert(validTrainingResults(actualShape))
for(const mutate of [v=>v.current.details['Applied correction coordinates'].pop(),
  v=>v.current.details['Applied correction coordinates'].push(0),
  v=>v.current.details['Applied correction coordinates'][0]=.251,
  v=>v.current.details['Applied correction coordinates'][0]=true,
  v=>v.current.details['GLOBAL source observation refusals'].firstRefusal.receiver.carState.freqOk=1,
  v=>v.current.details['GLOBAL source observation refusals'].counts.receiver_health=-1,
  v=>v.current.details['GLOBAL source observation refusals'].firstRefusal.receiver.unknown={},
  v=>v.current.details['GLOBAL source observation refusals'].firstRefusal.unexpected=0]) {
 const invalid=structuredClone(actualShape);mutate(invalid);assert(!validTrainingResults(invalid))
}
const alias=report();alias.current.details['GLOBAL source observation refusals ']=sourceRefusals
assert(!validTrainingResults(alias),'No generic nesting or alias relaxation')
console.log('Exact live full30 acknowledgement and bounded source-refusal telemetry accepted; malformed and unknown fields refused')

const completed = report()
completed.preference = { version: 1, valid: true, enabled: true, parked: true, vehicle: 'declared-torque-car' }
completed.current.reason = 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application'
completed.current.details = {
  'Completed drive analyzed': 'declared-drive', 'Recorded steering observations': 241573,
  'Analysis decision': completed.current.reason, 'Automatic configuration changed': false,
  'Recorded route suggestions': ['highway_center_taper_max', 'turn_in_boost_left', 'unwind_taper_left',
    'turn_in_boost_right', 'unwind_taper_right'].map(name => [name, .005, 9, 'controller_native_checks_not_passed']),
}
assert(validTrainingResults(completed))
const unfamiliarDetail = structuredClone(completed)
unfamiliarDetail.current.details['Recorded steering response'] = { version: 2 }
assert(!validTrainingResults(unfamiliarDetail))
const display = trainingReportForDisplay(unfamiliarDetail)
assert.equal(display.omittedDetails, true)
assert.equal(offroadView(display.report).samples, 241573)
assert.equal(offroadView(display.report).suggestions.length, 5)
const malformedCore = structuredClone(unfamiliarDetail)
malformedCore.current.progress.samples = -1
assert.equal(trainingReportForDisplay(malformedCore), null)
unfamiliarDetail.current.details['Recorded suggestion assessments'] = [['ff_gain_left', 'unverified', 'unverified']]
assert.deepEqual(offroadView(trainingReportForDisplay(unfamiliarDetail).report).suggestions, [])
const longReset = report()
longReset.current.details['Collection reset reasons'] = { ['sequence changed after steering source was interrupted and the original control input expired']: 1 }
assert(!validTrainingResults(longReset), 'The device allows 96-character detail keys, while generic browser detail keys are capped at 80')
assert.equal(trainingReportForDisplay(longReset).report.current.progress.samples, 140)
assert.equal(trainingReportForDisplay({ ...completed, version: 2 }), null)

const fastReview = structuredClone(completed)
fastReview.current.details['Recorded coordinate recommendations'] = [
  ['turn_in_boost_left', .005, .025, 8, 'recorded_candidate_requires_automatic_checks'],
  ['turn_in_boost_right', .05, .01, 8, 'recorded_candidate_requires_automatic_checks'],
]
assert(validTrainingResults(fastReview), 'Fast Auto Tune reports must accept the worker’s 4% ceiling')
assert.equal(offroadView(fastReview).suggestions.length, 2)
fastReview.current.details['Controller and encoder check windows'] = [0, 17]
fastReview.current.details['Automatic tune refusal reasons'] = Array.from({ length: 17 }, (_, i) => [`reason_${i}`, 1])
assert(validTrainingResults(fastReview))
assert.equal(offroadView(fastReview).checks.refusals.length, 17)
fastReview.current.details['Recorded coordinate recommendations'][1][2] = .0099
assert(!validTrainingResults(fastReview), 'Recommendations above the worker’s ceiling must still be rejected')
assert.equal(offroadView(completed).suggestions.length, 5)
assert.equal(offroadView(completed).samples, 241573)
const straightReview = structuredClone(completed)
const wheelReview = structuredClone(completed)
const bySpeed = 'Wheel chatter by speed'
const byChange = 'Wheel chatter during speed changes'
assert.equal(offroadView(wheelReview).wheelChatter, undefined)
wheelReview.current.details[bySpeed] = [[8, 3, 2], [0, 0, 0], [6, 1, 1]]
wheelReview.current.details[byChange] = [[2, 1], [3, 2], [1, 0], [8, 1]]
assert(validTrainingResults(wheelReview))
const wheel = offroadView(wheelReview).wheelChatter
assert.equal(wheel.tracking, undefined)
wheelReview.current.details['Center tracking screens'] = [[1, 137, 145, 100, 1], [2, 54, 46, 100, 0]]
assert(validTrainingResults(wheelReview))
const why = offroadView(wheelReview).wheelChatter.tracking
assert.equal(why[0].slow, false)
assert.equal(why[0].low, true)
assert.deepEqual(why[1], { speed: '45 mph and up', train: '0.54', check: '0.46', limit: '1.00', low: false, slow: true })
for (const bad of [[[3, 54, 46, 100, 0]], [[1, 100, 100, 100, 0]], [[1, -1, 0, 100, 0]], [[0, 0, 0, 0, 0]]]) {
  wheelReview.current.details['Center tracking screens'] = bad
  assert.equal(offroadView(wheelReview).wheelChatter.tracking, undefined)
}
delete wheelReview.current.details['Center tracking screens']
assert.deepEqual([wheel.checks, wheel.flags, wheel.matching], [14, 4, 3])
assert.deepEqual(wheel.changes[1], { label: 'Slowing down', checked: 3, flagged: 2 })
assert.deepEqual(wheel.speeds[1], { label: '50–64 mph', checked: 0, flagged: 0 })
wheelReview.current.details['Wheel chatter trial'] = [12, 5, 2]
assert(validTrainingResults(wheelReview))
assert.deepEqual(offroadView(wheelReview).wheelChatter.trial, { pairs: 12, before: 5, after: 2 })
const higherRate = 'Higher rate wheel checks'
assert.equal(wheel.higherRate, undefined)
wheelReview.current.details[higherRate] = [4, 2, 1]
assert(validTrainingResults(wheelReview))
assert.deepEqual(offroadView(wheelReview).wheelChatter.higherRate, { checked: 4, confirmed: 2, matching: 1 })
for (const bad of [[], [0, 0, 0], [2, 3, 0], [4, 4, 4], [4, 0, 1], [5, 1, 1], [2, -1, 0], [2, 1, .5]]) {
  wheelReview.current.details[higherRate] = bad
  assert.equal(offroadView(wheelReview).wheelChatter.higherRate, undefined)
  assert.deepEqual(offroadView(wheelReview).wheelChatter.trial, { pairs: 12, before: 5, after: 2 })
}
delete wheelReview.current.details[higherRate]
const shifted = 'Shifted wheel checks'
assert.equal(wheel.shifted, undefined)
wheelReview.current.details[shifted] = 10
assert(validTrainingResults(wheelReview))
assert.equal(offroadView(wheelReview).wheelChatter.shifted, 10)
for (const bad of [0, -1, 1.5, 11, '1', true, [2], null]) {
  wheelReview.current.details[shifted] = bad
  assert.equal(offroadView(wheelReview).wheelChatter.shifted, undefined)
  assert.deepEqual(offroadView(wheelReview).wheelChatter.trial, { pairs: 12, before: 5, after: 2 })
}
delete wheelReview.current.details[shifted]
// Saved by the earlier paired comparison: shown as before, never as the same-model comparison.
assert.equal(offroadView(wheelReview).wheelChatter.comparison, undefined)
for (const invalid of [[], [0, 0, 0], [12, 13, 3], [12, 4, 5], [15, 0, 1]]) {
  wheelReview.current.details['Wheel chatter trial'] = invalid
  assert.equal(offroadView(wheelReview).wheelChatter.trial, undefined)
}
delete wheelReview.current.details['Wheel chatter trial']
// One recorded driving model at the setting's speeds: checks and flags before, then with the trial, their minutes, the verdict.
wheelReview.current.details['Wheel chatter trial comparison'] = [120, 6, 14, 4, 24, 12, 3]
assert(validTrainingResults(wheelReview))
assert.deepEqual(offroadView(wheelReview).wheelChatter.comparison, { verdict: 'withinDrives', beforeChecks: 120, beforeFlags: 6, beforeRate: 5,
  beforeMinutes: 24, afterChecks: 14, afterFlags: 4, afterRate: 29, afterMinutes: 12 })
assert.equal(offroadView(wheelReview).wheelChatter.trial, undefined)
for (const [code, verdict] of [[1, 'noRise'], [2, 'noMatchedRise'], [4, 'vetoed']]) {
  wheelReview.current.details['Wheel chatter trial comparison'] = [120, 6, 14, 4, 24, 12, code]
  assert.equal(offroadView(wheelReview).wheelChatter.comparison.verdict, verdict)
}
// Too few minutes on one recorded model (none at all, or a few on one side): only the minutes there were.
for (const few of [[0, 0, 0, 0, 0, 0, 0], [120, 6, 0, 0, 24, 0, 0], [12, 1, 14, 4, 3, 12, 0]]) {
  wheelReview.current.details['Wheel chatter trial comparison'] = few
  assert.deepEqual(offroadView(wheelReview).wheelChatter.comparison, { verdict: 'tooFew', beforeMinutes: few[4], afterMinutes: few[5] })
}
for (const invalid of [[], [120, 6, 14, 4], [120, 6, 14, 4, 24, 12], [120, 6, 14, 4, 24, 12, 5], [0, 0, 14, 4, 0, 12, 3],
  [120, 121, 14, 4, 24, 12, 3], [120, 6, 0, 0, 24, 0, 3], [120, 6, 15, 4, 24, 12, 3], [120, 6, 14, 5, 24, 12, 3],
  [120, 6, 3, 4, 24, 3, 3], [120, -1, 14, 4, 24, 12, 3], [120.5, 6, 14, 4, 24, 12, 3], [16384 * 60 + 1, 6, 14, 4, 24, 12, 3],
  [120, 6, 14, 4, 121, 12, 3], [120, 6, 14, 4, 24, 15, 3], [120, 6, 14, 4, 0, 12, 3], [120, 6, 14, 4, 24, 0, 4],
  [0, 0, 0, 0, 0, 1, 0], [0, 0, 0, 0, 1, 0, 0], [120, 6, 14, 4, 0, 12, 0], [120, 6, 14, 4, 24, 12, '3'], 'x']) {
  wheelReview.current.details['Wheel chatter trial comparison'] = invalid
  assert.equal(offroadView(wheelReview).wheelChatter.comparison, undefined)
  assert.equal(offroadView(wheelReview).wheelChatter.checks, 14)
}
delete wheelReview.current.details['Wheel chatter trial comparison']
for (const bad of [[], [[1, 0, 0]], [[8, 3, 4], [0, 0, 0], [6, 1, 1]], [[8, 3, 2], [0, 0, 0], [7, 1, 1]]]) {
  wheelReview.current.details[bySpeed] = bad
  assert.equal(offroadView(wheelReview).wheelChatter, undefined)
  assert.equal(offroadView(wheelReview).samples, 241573)
}
straightReview.current.details['Straight steering checks'] = [8, 17, 8]
assert.deepEqual(offroadView(straightReview).centerChecks, [8, 17, 8])
assert.match(offroadView(straightReview).chatterNote, /separate samples/)
straightReview.current.details['Straight steering checks'] = [8, 17, 0]
assert.equal(offroadView(straightReview).chatterNote, undefined)
straightReview.current.details['Straight steering checks'] = [8, -1, 8]
assert.equal(offroadView(straightReview).chatterNote, undefined)
assert.equal(offroadView(straightReview).centerChecks, undefined)
assert.equal(offroadView(straightReview).centerConflicts, undefined)
straightReview.current.details['Conflicting straight settings'] = 3
assert.equal(offroadView(straightReview).centerConflicts, 3)
straightReview.current.details['Conflicting straight settings'] = -1
assert.equal(offroadView(straightReview).centerConflicts, undefined)
assert.equal(offroadView(straightReview).calibrationChecks, undefined)
straightReview.current.details['Steering checks after calibration'] = [18, 166, 18]
assert(validTrainingResults(straightReview))
assert.deepEqual(offroadView(straightReview).calibrationChecks, { segment: 18, tracking: 166, wheel: 18 })
for (const bad of [[2, 3], [0, 0, 1], [0, 1, -1], [0, 1.5, 3], ['1', 2, 3]]) {
  straightReview.current.details['Steering checks after calibration'] = bad
  assert.equal(offroadView(straightReview).calibrationChecks, undefined)
}
delete straightReview.current.details['Steering checks after calibration']
assert.equal(offroadView(straightReview).motionChecks, undefined)
assert.equal(offroadView(straightReview).steeringContext, undefined)
straightReview.current.details['Steering context checks'] = [2, 9]
assert(validTrainingResults(straightReview))
assert.deepEqual(offroadView(straightReview).steeringContext, [2, 9])
straightReview.current.details['Steering context checks'] = [1, -1]
assert.equal(offroadView(straightReview).steeringContext, undefined)
delete straightReview.current.details['Steering context checks']
straightReview.current.details['Straight motion checks'] = [2, 3, 4]
assert(validTrainingResults(straightReview))
assert.deepEqual(offroadView(straightReview).motionChecks, [2, 3, 4])
for (const bad of [[2, 3], [0, 0, -1], [0, 1.5, 3], ['1', 2, 3]]) {
  straightReview.current.details['Straight motion checks'] = bad
  assert.equal(offroadView(straightReview).motionChecks, undefined)
}
// Dec 5: the overall review says which drives (routes) it reviewed, newest first, and which found something.
const reviewed = structuredClone(completed)
reviewed.current.details['Overall review'] = [3, 2]
reviewed.current.details['Overall review coordinates'] = ['friction_threshold_low:2:0:agreed']
reviewed.current.details['Overall review routes'] = [['00000014--f0d09e5996', true], ['00000013--ab5c5b8614', false], ['00000012--0123456789', true]]
assert(validTrainingResults(reviewed))
assert.deepEqual(offroadView(reviewed).overall.routes, [{ route: '00000014--f0d09e5996', found: true },
  { route: '00000013--ab5c5b8614', found: false }, { route: '00000012--0123456789', found: true }])
const wideReport = structuredClone(reviewed)
const votes = wideReport.current.details['Overall review coordinates'] = Array.from({ length: 35 }, (_, n) => 'setting' + n + ':2:1:agreed')
assert(validTrainingResults(wideReport))
assert.equal(offroadView(wideReport).overall.coordinates.length, 35)
votes[0] = 'setting0:3:1:agreed'
assert.equal(offroadView(wideReport).overall.coordinates.length, 34, 'A drive can only vote once')
votes.push('setting35:2:0:agreed')
assert(!validTrainingResults(wideReport))
const olderReport = structuredClone(reviewed); delete olderReport.current.details['Overall review routes']
assert.deepEqual(offroadView(olderReport).overall.routes, [], 'reports from before the route list still show the overall review')
const badRoutes = structuredClone(reviewed); badRoutes.current.details['Overall review routes'] = [['00000014--f0d09e5996', 'yes']]
assert.deepEqual(offroadView(badRoutes).overall.routes, [])
assert.equal(offroadView(badRoutes).overall.drives, 3)
assert.match(learningReason("observed_unwind_too_slow_right"), /right curves.*stronger than requested/)
const history = structuredClone(completed)
history.current.details['Drives in steering evidence history'] = 4
assert.equal(offroadView(history).evidenceDrives, 4)
history.current.details['Drives in steering evidence history'] = 9
assert.equal(offroadView(history).evidenceDrives, null)
assert.equal(offroadView(completed).evidenceDrives, null, 'Older reports must not imply cross-drive evidence')
assert.equal(tunerStatus(completed, true, true).title, 'Completed drive analyzed', 'Parked status must not mask completed analysis')
assert.match(tunerStatus(completed, true, true).description, /left your tune unchanged/)
assert.equal(completed.current.application.applied, false)
const oscillation = structuredClone(completed)
const observedPoints = Array.from({ length: 61 }, (_, i) => [1e9 + i * 2e8, .08 * Math.sin(i / 4), .08 * Math.sin((i - 2) / 4)])
const oscillationResponse = {
  version: 1, domain: 'lateral_acceleration', samples: 1200, windows: 6, error_rms: .02, route: 'declared-drive', segment: 18,
  source_start_ns: observedPoints[0][0], source_end_ns: observedPoints.at(-1)[0], points: observedPoints,
  sampling: 'input_ordered_original_endpoints_no_interpolation', observation: 'followed_repeated_steering_request',
}
oscillation.current.details['Recorded steering response'] = oscillationResponse
assert(validTrainingResults(oscillation))
assert.equal(offroadView(oscillation).observed.followedRepeatedRequest, true)
assert.equal(offroadView(oscillation).observed.points.at(-1).at, 12000)
assert.equal(offroadView(oscillation).saved, false)
delete oscillationResponse.observation
assert.equal(offroadView(oscillation).observed.followedRepeatedRequest, false)
const ignitionWait = { ...report(), preference: { version: 1, valid: true, enabled: true, parked: true,
  vehicle: 'TOYOTA_RAV4_PRIME', controller: 'torque' } }
ignitionWait.current.reason = 'waiting_for_ignition_off'
const waitingStatus = tunerStatus(ignitionWait, false, true, '', true)
assert.equal(waitingStatus.title, 'Waiting to analyze your drive')
assert.match(waitingStatus.description, /ignition on.*ignition turns off/)
assert.equal(ignitionWait.current.application.applied, false)
assert.notEqual(tunerStatus(ignitionWait, false, true, '', false).key, 'waiting-parked', 'An old blocker is not current permission evidence')
for (const reason of ['waiting_for_valid_deviceState', 'waiting_for_fresh_pandaStates', 'waiting_for_vehicle_offroad',
  'waiting_for_vehicle_to_switch_off', 'waiting_for_connected_panda_status', 'waiting_for_panda_controls_to_disarm',
  'waiting_for_panda_fault_to_clear', 'waiting_for_shutdown_to_finish', 'waiting_for_parked_permission']) {
  ignitionWait.current.reason = reason
  assert.equal(tunerStatus(ignitionWait, false, true, '', true).key, 'waiting-parked', reason)
}
ignitionWait.preference.parked = false
assert.notEqual(tunerStatus(ignitionWait, true, true, '', true).key, 'waiting-parked')
ignitionWait.preference.parked = true; ignitionWait.preference.enabled = false
assert.equal(tunerStatus(ignitionWait, false, true, '', true).key, 'off')
const earlierDrive = structuredClone(completed)
Object.assign(earlierDrive.current.details, {
  'Latest completed recording reviewed': 'declared-newer-manual-drive',
  'Latest recording analysis decision': 'more_independent_eligible_tracking_required',
  'Findings retained from earlier drive': 'declared-drive',
  'Drives in steering evidence history': 2,
})
assert(validTrainingResults(earlierDrive))
const priorFindings = offroadView(earlierDrive)
assert.equal(priorFindings.suggestions.length, 5, 'A newer recording without active steering must not erase earlier ideas')
assert.equal(priorFindings.earlierDrive, true)
assert.equal(priorFindings.latestRecording, 'declared-newer-manual-drive')
assert.equal(priorFindings.retained, false, 'Fresh historical findings must not claim analysis is still running')
assert.equal(priorFindings.saved, false)
assert.equal(priorFindings.savedValues, null)
assert.equal(priorFindings.evidenceDrives, 2)
assert.match(offroadCoordinateEvidence(earlierDrive, 'highway_center_taper_max'), /Earlier analyzed drive.*not saved/)
assert.equal(offroadView(completed).earlierDrive, false, 'Old reports remain readable without inventing history')
const recent = structuredClone(completed)
recent.current.details['Recorded coordinate recommendations'] = [
  ['turn_in_boost_right', 0, .005, 10, 'partial_drive_provisional_only'],
  ['unwind_taper_left', 0, .005, 8, 'recorded_candidate_requires_automatic_checks'],
]
recent.current.details['Recorded suggestion sources'] = [['turn_in_boost_right', 'earlier-partial-drive'], ['unwind_taper_left', 'earlier-full-drive']]
recent.current.details['Saved route configuration state'] = 'rolled_back'
assert(validTrainingResults(recent))
assert.equal(offroadView(recent).configurationState, 'rolled_back')
assert.deepEqual(offroadView(recent).suggestions.map(r => [r.sourceRoute, r.earlierDrive]),
  [['earlier-partial-drive', true], ['earlier-full-drive', true]])
assert.equal(offroadView(recent).partial, false, 'A partial historical finding must not relabel the latest completed drive')
const pendingReview = structuredClone(recent)
pendingReview.current.details['Recorded suggestion assessments'] = [
  ['turn_in_boost_right', 'a'.repeat(64), 'b'.repeat(64)], ['unwind_taper_left', 'c'.repeat(64), 'd'.repeat(64)],
]
assert(validTrainingResults(pendingReview))
assert.deepEqual(offroadView(pendingReview).suggestions.map(row => row.assessment), ['a'.repeat(64), 'c'.repeat(64)])
for (const links of [[['turn_in_boost_right', 'invalid', 'b'.repeat(64)]],
  [['ff_gain_left', 'a'.repeat(64), 'b'.repeat(64)]],
  [pendingReview.current.details['Recorded suggestion assessments'][0], pendingReview.current.details['Recorded suggestion assessments'][0]]]) {
  const bad = structuredClone(pendingReview);bad.current.details['Recorded suggestion assessments'] = links
  assert.equal(offroadView(bad), null)
}
const allSources = structuredClone(recent)
allSources.current.details['Recorded coordinate recommendations'] = [...SURFACE_NAMES, ...FRICTION_NAMES].map(name => [name, 0, .005, 6, 'unconfirmed'])
allSources.current.details['Recorded suggestion sources'] = [...SURFACE_NAMES, ...FRICTION_NAMES].map(name => [name, 'earlier-full-drive'])
assert(validTrainingResults(allSources), 'All 35 source-bound coordinates fit the report contract')
assert.equal(offroadView(allSources).suggestions.length, 35)
for (const sources of [[['unknown', 'route']], [['turn_in_boost_right', '']],
  [['turn_in_boost_right', 'route'], ['turn_in_boost_right', 'copy']], [['ff_gain_left', 'unmatched-finding']]]) {
  const bad = structuredClone(recent); bad.current.details['Recorded suggestion sources'] = sources
  assert.equal(offroadView(bad), null)
}
for (const mutate of [d => d['Latest completed recording reviewed'] = 7,
  d => d['Latest completed recording reviewed'] = 'declared-drive',
  d => d['Findings retained from earlier drive'] = 'different-source']) {
  const bad = structuredClone(earlierDrive); mutate(bad.current.details); assert.equal(offroadView(bad), null)
}
const configured = structuredClone(completed)
configured.current.details['Saved route configuration state'] = 'ready_for_next_drive'
assert.equal(tunerStatus(configured, true, true).title, 'Tune saved for the next drive')
assert.equal(configured.current.application.applied, false, 'Saving is not current application')
assert.notEqual(tunerStatus(configured, false, true).title, 'Tune saved for the next drive', 'Old reports cannot assert current saved state')
const relearning = structuredClone(configured)
relearning.current.details['Analysis decision'] = 'steering_calibration_changed'
assert.match(tunerStatus(relearning, true, true).description, /matching, stable steering calibration/)
assert.match(learningReason('steering_calibration_trial_expired'), /can reassess/)
assert.match(learningReason('wander_reduced_after_drive'), /kept the adjustment/)
for (const reason of ['wander_not_reduced_after_drive', 'wheel_chatter_increased_after_drive', 'onroad_quality_guard_withdrew_map'])
  assert.match(learningReason(reason), /restored the previous tune/)
const retained = structuredClone(configured)
retained.current.details['Saved route configuration state'] = 'retained_after_drive'
retained.current.details['Analysis decision'] = 'independent_actual_tracking_stable'
assert.equal(offroadView(retained).configurationState, 'retained_after_drive')
assert.equal(tunerStatus(retained, true, true).title, 'Completed drive analyzed')
assert.match(tunerStatus(retained, true, true).description, /adjustments are kept/)
assert.doesNotMatch(tunerStatus(retained, true, true).description, /improv|proven|uncertain/i)
assert.equal(retained.current.application.applied, false, 'Retained disk values do not establish current application')
const fitting = structuredClone(completed)
fitting.current.status = 'fitting'; fitting.current.reason = 'analyzing_last_completed_drive'
assert.equal(tunerStatus(fitting, true, true).title, 'Analyzing your drive')
const partial = structuredClone(completed)
Object.assign(partial.current.details, {
  'Drive analysis is partial': true, 'Partial drive segments': [9, 10], 'Analysis decision': 'partial_drive_provisional_only',
})
assert(validTrainingResults(partial))
assert.equal(offroadView(partial).partial, true)
assert.deepEqual(offroadView(partial).partialSegments, [9, 10])
for (const sections of [[32, 205], [204, 205], [26, 26], [16384, 16384]]) {
  const recovered = structuredClone(partial)
  recovered.current.details['Partial drive segments'] = sections
  assert.deepEqual(offroadView(recovered).partialSegments, sections)
}

assert.equal(tunerStatus(partial, true, true).key, 'partial')
const truncated = structuredClone(partial)
Object.assign(truncated.current.details, {
  'Final log segment truncated': true, 'Analysis decision': 'more_independent_eligible_tracking_required',
})
assert(validTrainingResults(truncated))
assert.equal(offroadView(truncated).truncatedTail, true)
assert.equal(tunerStatus(truncated, true, true).title, 'Intact drive sections analyzed')
truncated.current.details['Saved route configuration state'] = 'ready_for_next_drive'
assert.equal(tunerStatus(truncated, true, true).key, 'next-drive')
for (const coverage of [[0, 10], [11, 10], [9, 16385], [9.5, 10], [true, 10]]) {
  const bad = structuredClone(partial); bad.current.details['Partial drive segments'] = coverage
  assert.equal(offroadView(bad), null, 'Partial coverage cannot imply a complete drive or invent section counts')
}
const disabled = structuredClone(completed); disabled.preference.enabled = false
assert.equal(tunerStatus(disabled, true, true).title, 'Auto Learn is off')
for (const mutate of [v => v.current.details['Recorded route suggestions'][0][1] = .251,
  v => v.current.details['Recorded route suggestions'][0][3] = 'confirmed',
  v => v.current.details['Recorded route suggestions'][0][2] = -1]) {
  const malformed = structuredClone(completed); mutate(malformed); assert.equal(offroadView(malformed), null)
}
console.log('Completed-drive recommendations, parked analysis, saved-versus-applied state and malformed candidate refusal passed')

// Reproduce the user's observed combination: three saved curve changes, two
// UNSAVED scalar recommendations, no live application and empty event history.
const reconciled = structuredClone(completed)
Object.assign(reconciled.current.details, {
  'Saved route configuration state': 'ready_for_next_drive', 'Saved route adjustment count': 3,
  'Full surface coordinates': SURFACE_NAMES.map(name => [name, 0]),
  'Saved friction-curve adjustments': FRICTION_NAMES.map((name, index) => [name, [0, 0, .002775, .0037125, .0037125][index]]),
  'Controller and encoder check windows': [24, 24], 'Automatic tune refusal reasons': [],
  'Recorded route suggestions': [['turn_in_boost_left', .005, 13, 'controller_native_checks_not_passed'],
    ['unwind_taper_right', .005, 6, 'controller_native_checks_not_passed']],
})
assert(validTrainingResults(reconciled))
const observedState = offroadView(reconciled)
assert.equal(observedState.savedCount, 3)
assert.equal(Object.values(observedState.savedValues).filter(value => value !== 0).length, 3)
assert.equal(observedState.savedValues.friction_threshold_mid, .002775)
assert.equal(observedState.savedValues.friction_threshold_highway, .0037125)
assert.equal(observedState.savedValues.turn_in_boost_left, 0, 'A recommendation must not overwrite the saved map')
assert.equal(observedState.suggestions[0].delta, .005)
assert.equal(surfaceRows(reconciled, false).find(row => row.name === 'turn_in_boost_left').recommendations.length, 1)
assert(surfaceRows(reconciled, false).every(row => row.pending === null && row.applied === null))
assert.match(offroadCoordinateEvidence(reconciled, 'turn_in_boost_left'), /recommendation: change \+0.005; not saved/)
assert.doesNotMatch(offroadCoordinateEvidence(reconciled, 'turn_in_boost_left'), /applied now|Auto Learn saved/)
assert.match(offroadCoordinateEvidence(reconciled, 'friction_threshold_mid'), /Auto Learn saved: \+0.002775 for the next drive/)
assert.equal(reconciled.history.length, 0, 'The completed assessment must not fabricate history events')
assert.equal(reconciled.current.application.applied, false)
const noStore = structuredClone(reconciled)
delete noStore.current.details['Saved route configuration state']
assert.equal(offroadView(noStore).savedValues, null, 'An unqualified proposal must never be labeled a saved tune')
const badCurve = structuredClone(reconciled)
badCurve.current.details['Saved friction-curve adjustments'][0][1] = NaN
assert.equal(offroadView(badCurve).savedValues.friction_threshold_crawl, undefined)
const adjustedSlider = structuredClone(reconciled)
adjustedSlider.current.details['Full surface coordinates'][0][1] = .005
assert.match(offroadCoordinateEvidence(adjustedSlider, SURFACE_NAMES[0]), /Auto Learn saved: \+0.005 for the next drive/)
assert(surfaceRows(adjustedSlider, false).every(row => row.applied === null))
console.log('Saved curve and slider adjustments, unsaved recommendations, absent history and current application reconcile without writes')

// Current scan counts must never come from an earlier retained assessment.
const scan = report();scan.current.status = 'fitting';scan.current.reason = 'analyzing_last_completed_drive'
scan.current.details['Original route segments reviewed'] = [99, 99]
assert.equal(parkedAnalysisProgress(scan).percent, null)
for (const [phase, percent, detail] of [
  ['reading', 20, '2 of 10 sections read in this recording'],
  ['verifying', null, 'Checking that the recording is unchanged.'],
  ['checking', null, 'Checking the suggested changes.'],
]) {
  scan.current.details['Parked analysis progress'] = [phase, 2, 10]
  assert(validTrainingResults(scan))
  assert.equal(parkedAnalysisProgress(scan).percent, percent)
  assert.equal(parkedAnalysisProgress(scan).detail, detail)
}
scan.current.details['Parked analysis progress'] = ['reading', 6, 43]
scan.current.details['Parked recording queue'] = [2, 4]
assert(validTrainingResults(scan))
assert.equal(parkedAnalysisProgress(scan).detail, 'Recording 2 of 4. 6 of 43 sections read in this recording')
scan.current.details['Parked recording queue'] = [0, 4]
assert.match(parkedAnalysisProgress(scan).detail, /^Rechecking with evidence from other drives/)
scan.current.details['Parked recording queue'] = [8, 4]
assert.equal(parkedAnalysisProgress(scan).detail, '6 of 43 sections read in this recording')
delete scan.current.details['Parked recording queue']
scan.current.details['Parked analysis progress'] = ['reading', 3, 3]
assert.equal(parkedAnalysisProgress(scan).percent, null)
scan.current.reason = 'verifying_recorded_drive'
assert.equal(tunerStatus(scan, true).key, 'fitting')
for (const counts of [[11, 10], [-1, 10], [true, 10], [1, 16385], [1.5, 10], [null, null]]) {
  scan.current.details['Parked analysis progress'] = ['reading', ...counts]
  assert.equal(parkedAnalysisProgress(scan).percent, null)
  assert.equal(parkedAnalysisProgress(scan).total, null)
}
scan.current.details = {};scan.current.reason = 'loading_parked_analysis'
assert.equal(parkedAnalysisProgress(scan).phase, 'preparing')
for (const reason of ['not_a_phase', 'constructor', 'toString']) {
  scan.current.reason = reason;assert.equal(parkedAnalysisProgress(scan), null)
}
scan.current.status = 'collecting';assert.equal(parkedAnalysisProgress(scan), null)
console.log('Current section progress, indeterminate checks, retained-count separation and malformed-count refusal passed')

const longReview = structuredClone(truncated)
longReview.current.details['Partial drive segments'] = [311, 334]
longReview.current.details['Sections excluded for clock timing'] = 8
assert.equal(offroadView(longReview).clockExclusions, 8)
for (const invalid of [0, -1, true, 23, 1.5]) {
  longReview.current.details['Sections excluded for clock timing'] = invalid
  assert.equal(offroadView(longReview).clockExclusions, undefined)
}
const manySections = { current: { status: 'fitting', details: { 'Parked analysis progress': ['reading', 175, 334] } } }
assert.equal(parkedAnalysisProgress(manySections).total, 334)
assert.equal(parkedAnalysisProgress(manySections).completed, 175)

const cumulative = structuredClone(reviewed)
cumulative.current.details['Overall review'] = [18, 11]
const historyRows = cumulative.current.details['Overall review routes'] = Array.from({ length: 18 }, (_, i) =>
  [(0x57 - i).toString(16).padStart(8, '0') + '--aaaaaaaaaa', i < 11])
assert(validTrainingResults(cumulative))
assert.equal(offroadView(cumulative).overall.routes.at(-1).route, '00000046--aaaaaaaaaa')
historyRows.push(...Array.from({ length: 47 }, (_, i) => ['extra' + i, false]))
assert(!validTrainingResults(cumulative))
