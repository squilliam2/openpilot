const text = (value, limit = 240) => typeof value === "string" && value.length <= limit
const count = value => value === null || Number.isSafeInteger(value) && value >= 0
const record = value => value !== null && typeof value === 'object' && !Array.isArray(value)
const keysAre = (value, keys) => record(value) && Object.keys(value).length === keys.length && keys.every(key => Object.hasOwn(value, key))
const stamp = value => Number.isSafeInteger(value) && value >= 0
const reportReason = value => text(value, 512) // training_report._report_text
export const UNSUPPORTED_TRAINING_REPORT = "The device returned an unsupported training report."
const MAX_RECOMMENDATION_STEP = .04 // fast_tune.MAX_ROUTE_STEP_ANY, including older .01 reports
const MAX_LOCAL_RECORDINGS = 16384 // drive_history.MAX_ROOT_ENTRIES
const REFUSAL_SERVICES = ['deviceMotion', 'extrinsicsCalibration', 'carState', 'driverMonitoringState']
function refusalSnapshot(value) {
  return value === null || keysAre(value, ['reason', 'observedMonoTime', 'readyPairs', 'currentNative', 'controlMonoTime',
    'applyMonoTime', 'originalNativeObservedMonoTime', 'originalNativeValidUntilMonoTime', 'receiver']) &&
    text(value.reason) && stamp(value.observedMonoTime) && stamp(value.readyPairs) && typeof value.currentNative === 'boolean' &&
    ['controlMonoTime', 'applyMonoTime', 'originalNativeObservedMonoTime', 'originalNativeValidUntilMonoTime'].every(key => value[key] === null || stamp(value[key])) &&
    keysAre(value.receiver, REFUSAL_SERVICES) && REFUSAL_SERVICES.every(service => {
      const row = value.receiver[service]
      return keysAre(row, ['seen', 'alive', 'valid', 'freqOk', 'sourceEventMonoTime', 'receivedMonoTime']) &&
        ['seen', 'alive', 'valid', 'freqOk'].every(key => typeof row[key] === 'boolean') &&
        stamp(row.sourceEventMonoTime) && stamp(row.receivedMonoTime)
    })
}
export function validSourceRefusals(value) {
  return keysAre(value, ['publisherRefusal', 'scope', 'counts', 'lastRefusal', 'lastException', 'firstRefusal', 'firstReadyPairRefusal']) &&
    value.publisherRefusal === 'unknown_not_transmitted' &&
    value.scope === 'learner receiver only; not the Controls publisher admission reason' &&
    record(value.counts) && Object.keys(value.counts).length <= 24 &&
    Object.entries(value.counts).every(([key, amount]) => text(key, 96) && stamp(amount)) &&
    (value.lastRefusal === null || keysAre(value.lastRefusal, ['reason', 'observedMonoTime']) && text(value.lastRefusal.reason) && stamp(value.lastRefusal.observedMonoTime)) &&
    (value.lastException === null || keysAre(value.lastException, ['observedMonoTime', 'type', 'message']) &&
      stamp(value.lastException.observedMonoTime) && text(value.lastException.type, 96) && text(value.lastException.message, 192)) &&
    refusalSnapshot(value.firstRefusal) && refusalSnapshot(value.firstReadyPairRefusal)
}
const detailValue = (value, depth = 0) => value === null || typeof value === "boolean" ||
  typeof value === "number" && Number.isFinite(value) || text(value, 500) ||
  depth < 2 && (Array.isArray(value) ? value.length <= 16 && value.every(item => detailValue(item, depth + 1)) :
    value && typeof value === "object" && Object.keys(value).length <= 64 &&
    Object.entries(value).every(([key, item]) => text(key, 80) && detailValue(item, depth + 1)))
const detailValid = (key, item) => text(key, 80) &&
  (["Full surface coordinates", "Actual full surface coordinates"].includes(key) ? fullCoordinates(item) !== null :
    key === 'Applied correction coordinates' && Array.isArray(item) && item.length === 30 ?
      item.every(number => typeof number === 'number' && Number.isFinite(number) && Math.abs(number) <= .25) :
    key === 'GLOBAL source observation refusals' ? validSourceRefusals(item) :
    ['Saved Sonata turn response', 'Actual Sonata turn response'].includes(key) ? namedCoordinates(item, SONATA_TURN_NAMES, .06) !== null :
    ['Saved Sonata extension', 'Actual Sonata extension'].includes(key) ? namedCoordinates(item, SONATA_EXTENSION_NAMES, .25) !== null :
    key === 'Sonata speed response' ? record(item) && Object.entries(item).every(([label, rows]) =>
      ['Saved', 'Actual'].includes(label) && responseCoordinates(rows) !== null) :
    key === 'Recorded steering response' ? item === null || recordedSteeringView(item) !== null :
    key === 'Recorded coordinate recommendations' ? validCoordinateRecommendations(item) :
    key === 'Recorded suggestion sources' ? validSuggestionSources(item) :
    key === 'Recorded suggestion assessments' ? validSuggestionAssessments(item) :
    key === 'Suggestions held to the combined steering limit' ? validCombinedLimitHeld(item) :
    key === 'Suggestions no longer shown' ? validDroppedFindings(item) :
    key === 'Automatic tune refusal reasons' ? validTuneRefusals(item) : detailValue(item))

export function validTrainingResults(value) {
  if (!value || value.version !== 1 || !Array.isArray(value.history) || value.history.length > 20) return false
  if (value.preference !== undefined && !validLearningPreference(value.preference)) return false
  if (value.savedHistory !== undefined && !validSavedHistory(value.savedHistory)) return false
  if (!value.history.every(validHistoryRow)) return false
  const row = value.current
  if (row === null) return true
  if (!row || typeof row.fresh !== "boolean" || !Number.isFinite(row.ageSeconds) || row.ageSeconds < 0 ||
      ![true, false, null].includes(row.enabled) || !text(row.status, 64) || !reportReason(row.reason) || !row.progress ||
      ![row.progress.samples, row.progress.blocks, row.progress.requiredBlocks].every(count)) return false
  if (row.fit !== null && (!row.fit || !text(row.fit.status, 64) || !reportReason(row.fit.reason) ||
      ![row.fit.trainWindows, row.fit.heldoutWindows].every(count))) return false
  if (row.application !== null && (!row.application || typeof row.application.applied !== "boolean" || !reportReason(row.application.reason))) return false
  if (row.tracking !== undefined && row.tracking !== null && !validTrackingResults(row.tracking)) return false
  if (row.trackingValues !== undefined && row.trackingValues !== null && !validTrackingValues(row.trackingValues)) return false
  if (row.trackingPlot !== undefined && row.trackingPlot !== null && !validTrackingPlot(row.trackingPlot)) return false
  return row.details === undefined || row.details && typeof row.details === "object" && !Array.isArray(row.details) &&
    Object.keys(row.details).length <= 64 && Object.entries(row.details).every(([key, item]) => detailValid(key, item))
}

const validHistoryRow = row => !!row && text(row.time, 80) && text(row.status, 64) && reportReason(row.reason) && typeof row.applied === "boolean"

// One unreadable optional part must not hide the whole report (owner, Dec 6: "The device returned an unsupported
// training report"). Parts that fail their own checks are left out and listed in `omitted`, so the page can name them
// and the device side can be fixed; what remains always passes validTrainingResults unchanged. A report whose core
// (version, status, reason, progress, fit, application) is malformed is still refused: null.
export function trainingReportForDisplay(value) {
  if (validTrainingResults(value)) return { report: value, omittedDetails: false, omitted: [] }
  if (!record(value) || value.version !== 1 || !Array.isArray(value.history)) return null
  const report = { ...value }, omitted = []
  if (report.preference !== undefined && !validLearningPreference(report.preference)) { delete report.preference; omitted.push('Learning preference') }
  if (report.savedHistory !== undefined && !validSavedHistory(report.savedHistory)) { delete report.savedHistory; omitted.push('Saved tune history') }
  const history = report.history.filter(validHistoryRow).slice(0, 20)
  if (history.length !== report.history.length) omitted.push('Earlier results')
  report.history = history
  const current = value.current
  if (record(current)) {
    const row = report.current = { ...current }
    for (const [key, valid, label] of [['tracking', validTrackingResults, 'Live tracking'],
      ['trackingValues', validTrackingValues, 'Live tracking values'], ['trackingPlot', validTrackingPlot, 'Live tracking plot']])
      if (row[key] !== undefined && row[key] !== null && !valid(row[key])) { delete row[key]; omitted.push(label) }
    if (record(current.details)) {
      const details = {}
      for (const [key, item] of Object.entries(current.details)) {
        if (Object.keys(details).length < 64 && detailValid(key, item)) details[key] = item
        else omitted.push(String(key).slice(0, 80))
      }
      // The suggestion fields refer to each other: when one is unreadable, all of them are left out together.
      const recommendationFields = ['Recorded coordinate recommendations', 'Recorded suggestion sources',
        'Recorded suggestion assessments', 'Recorded route suggestions']
      if (recommendationFields.some(key => Object.hasOwn(current.details, key) && !Object.hasOwn(details, key))) {
        for (const key of recommendationFields) if (Object.hasOwn(details, key)) { delete details[key]; omitted.push(key) }
      }
      row.details = details
    } else if (current.details !== undefined) { delete row.details; omitted.push('Report details') }
  }
  return omitted.length && validTrainingResults(report) ? { report, omittedDetails: true, omitted } : null
}
export function validSavedHistory(value) {
  return keysAre(value, ['status', 'historicalOnly', 'profiles']) && ['readable', 'unavailable'].includes(value.status) &&
    value.historicalOnly === true && Array.isArray(value.profiles) && value.profiles.length <= 8 &&
    (value.status !== 'unavailable' || value.profiles.length === 0) && value.profiles.every(row =>
      keysAre(row, ['completedAt', 'state', 'values']) && stamp(row.completedAt) &&
      ['ready_for_next_drive', 'accepted', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'].includes(row.state) &&
      Array.isArray(row.values) && row.values.length > 0 && row.values.length <= ROUTE_REVIEW_NAMES.length &&
      new Set(row.values.map(pair => Array.isArray(pair) ? pair[0] : null)).size === row.values.length &&
      row.values.every(pair => Array.isArray(pair) && pair.length === 2 && ROUTE_REVIEW_NAMES.includes(pair[0]) &&
        Number.isFinite(pair[1]) && pair[1] !== 0 && Math.abs(pair[1]) <= .25))
}
const labels = { collecting: "Gathering driving examples", unavailable: "Waiting for usable driving data",
  qualifiedFit: "Fit passed validation", qualified: "Fit passed validation", rejected: "Fit did not pass validation",
  fitting: "Evaluating a possible adjustment", applied: "Adjustment applied",
  independent_evidence: "Gathering independently measured driving examples",
  settings_receipt_expired: "Learning paused because its settings confirmation expired",
  no_current_controller_evidence: "Waiting for current steering measurements",
  capturing_steering_evidence: "Recording eligible steering measurements",
  awaiting_different_maneuver: "Current maneuver captured; waiting for a different driving example",
  evaluating_collected_maneuvers: "Checking the collected driving examples",
  whole_physical_event_support: "Too few complete independent event bundles for fitting",
  whole_event_export_support: "Too few complete bundles fit the replay export budget",
  event_storage_packet_support: "Waiting for enough retained storage packets",
  snapshot_context_changed: "Collection context or objective changed; waiting for its next snapshot selection",
  snapshot_preparing: "Complete bundles selected; export is not complete",
  snapshot_not_attempted: "No snapshot selection has run for this collection context",
  snapshot_ready: "Snapshot selected; child qualification is still required",
  no_current_collection_context: "Waiting for a current collection context",
  no_current_physical_context: "Waiting for a current physical context",
  unchanged_storage_since_submission: "Waiting for new storage after the submitted fit",
  event_snapshot_unavailable: "The snapshot could not be prepared",
  report_stale: "Current results are unavailable; this is an earlier report" }
export const readable = value => labels[value] || String(value ?? "Not reported").replaceAll("_", " ")
export const detailText = value => value === null ? "Not reported" : Array.isArray(value) ? value.map(detailText).join(", ") :
  typeof value === "boolean" ? value ? "Yes" : "No" : typeof value === "object" ?
    Object.entries(value).map(([key, item]) => `${readable(key)}: ${detailText(item)}`).join("; ") : String(value)
export const trainingSummary = (report, error = "") => error ? "Live update unavailable. Previous results may be out of date." :
  !report?.current ? "No training results have been reported yet." : !report.current.fresh ?
    "Saved report only. Current learning and application are unknown." : readable(report.current.status)

// Exact canonical order from canonical_surface_adapter.NAMES; no controller imports.
export const SURFACE_NAMES = Object.freeze([
  "ff_gain_left",
  "ff_gain_right",
  "turn_in_boost_left",
  "turn_in_boost_right",
  "unwind_taper_left",
  "unwind_taper_right",
  "center_taper_max",
  "highway_center_taper_max",
  "center_deadband_crawl_deg",
  "center_deadband_low_deg",
  "center_deadband_mid_deg",
  "center_deadband_fast_deg",
  "center_deadband_highway_deg",
  "turn_in_threshold_reduction_left",
  "turn_in_threshold_reduction_right",
  "unwind_threshold_increase_left",
  "unwind_threshold_increase_right",
  "crawl_turn_in_ff_boost_left",
  "crawl_turn_in_ff_boost_right",
  "low_speed_angle_assist_max_torque",
  "curvy_speed_min",
  "curvy_speed_max",
  "curvy_turn_in_trim_speed_min",
  "curvy_turn_in_trim_speed_max",
  "curvy_turn_in_trim_left",
  "curvy_turn_in_trim_right",
  "curvy_unwind_floor_relief_left",
  "curvy_unwind_floor_relief_right",
  "curvy_unwind_extra_reduction_left",
  "curvy_unwind_extra_reduction_right"
])
export const PID_UNSUPPORTED = Object.freeze([
  "turn_in_threshold_reduction_left", "turn_in_threshold_reduction_right",
  "unwind_threshold_increase_left", "unwind_threshold_increase_right",
])
export function fullCoordinates(rows) {
  if (!Array.isArray(rows) || rows.length !== SURFACE_NAMES.length || rows.some((row, i) =>
    !Array.isArray(row) || row.length !== 2 || row[0] !== SURFACE_NAMES[i] ||
    typeof row[1] !== "number" || !Number.isFinite(row[1]) || Math.abs(row[1]) > .25)) return null
  return Object.fromEntries(rows)
}
export function surfaceRows(report, live = false) {
  const details = report?.current?.details || {}
  const learned = fullCoordinates(details["Full surface coordinates"])
  const applied = live && report.current?.application?.applied === true ?
    fullCoordinates(details["Actual full surface coordinates"]) : null
  const values = validTrackingValues(report?.current?.trackingValues) ? report.current.trackingValues : null
  const accepted = values ? trackingCoordinates(values.accepted) : null
  const pending = values && live && report.current?.tracking?.bindingCurrent === true ? trackingCoordinates(values.pending) : null
  const route = offroadView(report)
  return SURFACE_NAMES.map(name => ({ name, baseline: 0, accepted: accepted?.[name] ?? null, pending: pending?.[name] ?? null, learned: learned?.[name] ?? null,
    saved: route?.savedValues?.[name] ?? null, recommendations: route?.suggestions.filter(row => row.parameter === name) || [],
    applied: applied?.[name] ?? null, pidSupported: !PID_UNSUPPORTED.includes(name) }))
}
export const coordinateText = value => value === null ? "Not reported" :
  value === 0 ? "0" : Math.abs(value) < 1e-6 ? value.toExponential(3) : (value > 0 ? "+" : "") + value.toFixed(6).replace(/0+$/, "").replace(/\.$/, "")

export const FRICTION_NAMES = Object.freeze(['friction_threshold_crawl', 'friction_threshold_low', 'friction_threshold_mid',
  'friction_threshold_fast', 'friction_threshold_highway'])
export const HIGHWAY_FRICTION_NAMES = Object.freeze(['friction_threshold_65_mph', 'friction_threshold_90_mph'])
export const SPEED_FRICTION_NAMES = Object.freeze([...FRICTION_NAMES, ...HIGHWAY_FRICTION_NAMES])
export const SONATA_CENTER_NAMES = Object.freeze([1, 3, 5, 8, 10, 15, 20, 25, 35, 40, 45, 55, 65, 75, 85, 90]
  .map(speed => 'center_response_' + speed + '_mph'))
export const SONATA_CALIBRATION = Object.freeze({
  sonata_predictor_delay: [200, 'ms', 'Predictor delay'],
  sonata_lane_bias: [40, 'cm', 'Lane bias correction'],
  sonata_highway_midpoint: [32, 'mph', 'Highway transition midpoint'],
  sonata_highway_width: [12, 'mph', 'Highway transition width'],
})
export const SONATA_CALIBRATION_NAMES = Object.freeze(Object.keys(SONATA_CALIBRATION))
const SONATA_TURN_MPH = [1, 5, 10, 20, 35, 50, 65, 90]
export const SONATA_TURN_GROUPS = Object.freeze(['entry', 'exit'].flatMap(phase => ['left', 'right'].map(side => ({
  id: 'sonata-' + phase + '-' + side,
  label: (side === 'left' ? 'Left' : 'Right') + (phase === 'entry' ? ' turn entry by speed' : ' curve exit by speed'),
  icon: 'bi-sliders',
  names: SONATA_TURN_MPH.map(speed => 'sonata_' + phase + '_' + side + '_' + speed + '_mph'),
  description: (phase === 'entry' ? 'Positive values add steering as the turn develops.' : 'Positive values ease steering sooner as the curve opens.') +
    ' The adjustment blends between speeds. Auto Learn can refine each point from your drives.',
}))))
export const SONATA_TURN_NAMES = Object.freeze(SONATA_TURN_GROUPS.flatMap(group => group.names))
// Older single settings the Sonata's by-speed settings replaced, as offroad_coordinate_policy.SONATA_SPEED_OWNED.
// Galaxy hides their sliders on the Sonata while they are at default, so each effect has one slider.
export const SONATA_SPEED_OWNED = Object.freeze([
  'turn_in_boost_left', 'turn_in_boost_right', 'crawl_turn_in_ff_boost_left', 'crawl_turn_in_ff_boost_right',
  'curvy_turn_in_trim_left', 'curvy_turn_in_trim_right', 'curvy_turn_in_trim_speed_min', 'curvy_turn_in_trim_speed_max',
  'unwind_taper_left', 'unwind_taper_right', 'curvy_unwind_floor_relief_left', 'curvy_unwind_floor_relief_right',
  'curvy_unwind_extra_reduction_left', 'curvy_unwind_extra_reduction_right', 'curvy_speed_min', 'curvy_speed_max',
  'center_taper_max', 'highway_center_taper_max', 'sonata_lane_bias'])
// Sonata extension settings (Dec 11): [display factor, unit, label] per normalized coordinate, as offroad_surface.SONATA_EXTENSION.
const speedPoints = (prefix, speeds, factor, unit, label) => speeds.map(speed => [`sonata_${prefix}_${speed}_mph`, [factor, unit, `${label} at ${speed} mph`]])
export const SONATA_EXTENSION = Object.freeze(Object.fromEntries([
  ['sonata_roll_gain', [100, '%', 'Road tilt compensation']],
  ['sonata_lane_change_gain', [100, '%', 'Lane change steering']],
  ['sonata_unwind_release', [200, '%', 'Curve exit integral release']],
  ['sonata_accel_coupling', [40, '%/(m/s²)', 'Braking and acceleration effect']],
  ...speedPoints('curve_lead', [20, 35, 50, 65, 80], 200, 'ms', 'Curve lead'),
  ...speedPoints('lane_bias', [25, 45, 65, 80], 40, 'cm', 'Lane bias'),
  ...speedPoints('integral', [10, 25, 45, 65, 80], 200, '%', 'Integral gain'),
]))
export const SONATA_EXTENSION_NAMES = Object.freeze(Object.keys(SONATA_EXTENSION))
const extensionNames = prefix => SONATA_EXTENSION_NAMES.filter(name => name.startsWith('sonata_' + prefix + '_'))
export const SONATA_EXTENSION_GROUPS = Object.freeze([
  { id: 'sonata-response', label: 'Road tilt, lane changes, exits and braking', icon: 'bi-sliders',
    names: ['sonata_roll_gain', 'sonata_lane_change_gain', 'sonata_unwind_release', 'sonata_accel_coupling'],
    description: 'Road tilt adds to the compensation for a sloped road. Lane change scales steering while the car changes lanes. ' +
      'Curve exit releases held correction faster as a curve opens. Braking and acceleration scales curve steering per m/s². Zero keeps the original behavior.' },
  { id: 'sonata-curve-lead', label: 'Curve lead by speed', icon: 'bi-sliders', names: extensionNames('curve_lead'),
    description: 'Positive values start steering into and out of curves earlier. The adjustment blends between speeds.' },
  { id: 'sonata-lane-bias', label: 'Lane bias by speed', icon: 'bi-sliders', names: extensionNames('lane_bias'),
    description: 'Positive nudges right and negative nudges left on straights with two reliable lane lines. Adds to the lane bias correction and blends between speeds.' },
  { id: 'sonata-integral', label: 'Integral gain by speed', icon: 'bi-sliders', names: extensionNames('integral'),
    description: 'Positive values close a lingering steering error faster in long curves; negative values reduce overshoot. The adjustment blends between speeds.' },
])
const STEADY_GROUPS = ['left', 'right'].map(side => ({
  id: 'sonata-steady-' + side,
  label: (side === 'left' ? 'Left' : 'Right') + ' steady curves by speed',
  icon: 'bi-sliders',
  names: SONATA_TURN_MPH.map(speed => 'sonata_steady_' + side + '_' + speed + '_mph'),
  description: 'Adjust steering while holding a curve. Positive values add steering response. Auto Learn can refine each speed from your drives.',
}))
export const SONATA_STEADY_NAMES = Object.freeze(STEADY_GROUPS.flatMap(group => group.names))
const DELAY_MPH = [10, 15, 20]
export const SONATA_DELAY_NAMES = Object.freeze(DELAY_MPH.map(speed => 'sonata_delay_' + speed + '_mph'))
export const SONATA_UNITS = Object.freeze({ ...SONATA_CALIBRATION, ...SONATA_EXTENSION,
  ...Object.fromEntries(SONATA_DELAY_NAMES.map((name, index) => [name, [200, 'ms', DELAY_MPH[index] + ' mph delay offset']])),
})
export const SONATA_SPEED_GROUPS = Object.freeze([...SONATA_TURN_GROUPS, ...SONATA_EXTENSION_GROUPS, ...STEADY_GROUPS, {
  id: 'sonata-delay', label: 'Response delay by speed', icon: 'bi-stopwatch', names: SONATA_DELAY_NAMES,
  description: 'Adjust predictor delay in curves around 10–20 mph. Positive values compensate for slower steering response. Auto Learn uses measured steering lag. These offsets fade to zero at 8.5 mph.',
}])
export const ROUTE_REVIEW_NAMES = Object.freeze([...SURFACE_NAMES, ...SPEED_FRICTION_NAMES, ...SONATA_CENTER_NAMES,
  ...SONATA_CALIBRATION_NAMES, ...SONATA_TURN_NAMES, ...SONATA_EXTENSION_NAMES, ...SONATA_STEADY_NAMES, ...SONATA_DELAY_NAMES])
const namedCoordinates = (rows, names, limit) => Array.isArray(rows) && rows.length === names.length && rows.every((row, i) =>
  Array.isArray(row) && row.length === 2 && row[0] === names[i] && Number.isFinite(row[1]) && Math.abs(row[1]) <= limit) ? Object.fromEntries(rows) : null
const frictionCoordinates = rows => namedCoordinates(rows, FRICTION_NAMES, .25)

function responseCoordinates(rows) {
  if (!Array.isArray(rows)) return null
  const steady = namedCoordinates(rows.slice(0, SONATA_STEADY_NAMES.length), SONATA_STEADY_NAMES, .06)
  const delay = namedCoordinates(rows.slice(SONATA_STEADY_NAMES.length), SONATA_DELAY_NAMES, .10)
  return steady && delay ? { ...steady, ...delay } : null
}

function sonataSpeedValues(details, prefix) {
  return { ...namedCoordinates(details?.[prefix + ' Sonata center response'], SONATA_CENTER_NAMES, .10),
    ...namedCoordinates(details?.[prefix + ' Sonata highway friction'], HIGHWAY_FRICTION_NAMES, .12),
    ...namedCoordinates(details?.[prefix + ' Sonata calibration'], SONATA_CALIBRATION_NAMES, .25),
    ...namedCoordinates(details?.[prefix + ' Sonata turn response'], SONATA_TURN_NAMES, .06),
    ...namedCoordinates(details?.[prefix + ' Sonata extension'], SONATA_EXTENSION_NAMES, .25),
    ...responseCoordinates(details?.['Sonata speed response']?.[prefix]) }
}

export function routeAppliedValues(report) {
  const details = report?.current?.details
  return { ...fullCoordinates(details?.['Actual full surface coordinates']),
    ...frictionCoordinates(details?.['Actual friction-curve adjustments']), ...sonataSpeedValues(details, 'Actual') }
}

export function sonataFrictionPreview(values) {
  if (!SPEED_FRICTION_NAMES.every(name => Number.isFinite(values[name]))) return []
  const base = [0, 5, 10, 15, 25].map((speed, index) => [speed, values[FRICTION_NAMES[index]]])
  const offsets = [[25, 0], [65 * .44704, values[HIGHWAY_FRICTION_NAMES[0]]], [90 * .44704, values[HIGHWAY_FRICTION_NAMES[1]]]]
  const interpolate = (speed, points) => {
    const next = points.findIndex(point => point[0] > speed)
    if (next < 0) return points.at(-1)[1]
    const [start, low] = points[next - 1], [end, high] = points[next]
    return low + (high - low) * (speed - start) / (end - start)
  }
  const speeds = new Set([...base.map(([speed]) => speed), ...[1, 3, 5, 8, 10, 15, 20, 25, 35, 40, 45, 55, 65, 75, 85, 90].map(mph => mph * .44704)])
  return [...speeds].sort((a, b) => a - b).map(speed => ({ mph: Number((speed / .44704).toFixed(2)),
    value: interpolate(speed, base) + interpolate(Math.max(25, speed), offsets) }))
}

export function recommendationText(row, unit = null) {
  if (row.target === null) return 'No consistent suggested value'
  if (row.target === undefined) return `change ${coordinateText(row.delta)}`
  // The setting owner displays every canonical coordinate as percent, including window edges.
  const [factor, calibrationUnit] = SONATA_UNITS[row.parameter] || []
  const suffix = calibrationUnit ?? unit ?? '%'
  const display = value => factor ? `${coordinateText(value * factor)} ${suffix}` : `${coordinateText(suffix === '%' ? value * 100 : value)}${suffix === 'm/s' ? ' ' : ''}${suffix}`
  return `suggested ${display(row.target)} (from ${display(row.baseline)}; change ${display(row.delta)})`
}

export function offroadCoordinateEvidence(report, name, live = false, unit = null) {
  const route = offroadView(report), row = surfaceRows(report, live).find(row => row.name === name)
  const statements = []
  const [factor, calibrationUnit] = SONATA_UNITS[name] || []
  const display = value => factor ? `${coordinateText(value * factor)} ${calibrationUnit}` : unit === '%' ? `${coordinateText(value * 100)}%` : coordinateText(value) + (unit || '')
  const applied = row?.applied ?? (live && report?.current?.application?.applied ? routeAppliedValues(report)[name] : null)
  if (Number.isFinite(applied) && applied !== 0)
    statements.push(`Auto Learn applied now: ${display(applied)}.`)
  const saved = route?.savedValues?.[name]
  if (saved !== undefined && saved !== 0)
    statements.push(`Auto Learn saved: ${display(saved)}${route.configurationState === 'ready_for_next_drive' ? ' for the next drive' : ''}.`)
  for (const suggestion of route?.suggestions || []) if (suggestion.parameter === name)
    statements.push(`${route.retained || route.earlierDrive ? 'Earlier analyzed drive' : 'Previous-drive recommendation'}: ${recommendationText(suggestion, unit)}; not saved.${suggestion.reason ? ` ${learningReason(suggestion.reason)}` : ''}`)
  if (route && !statements.length) statements.push('No recommendation from this analyzed drive for this dial.')
  return statements.join(' ')
}

export function validLearningPreference(value) {
  return value !== null && typeof value === "object" && !Array.isArray(value) && value.version === 1 &&
    typeof value.valid === "boolean" && [true, false, null].includes(value.enabled) &&
    [true, false, null].includes(value.parked) && (value.vehicle === null || text(value.vehicle, 256)) &&
    (value.controller === undefined || [null, 'torque', 'pid', 'angle', 'curvature'].includes(value.controller)) &&
    (value.valid ? typeof value.enabled === "boolean" && typeof value.parked === "boolean" && value.vehicle !== null : value.enabled === null)
}

export const SURFACE_GROUPS = Object.freeze([
  { id: "balance", label: "Steering balance", icon: "bi-arrow-left-right", description: "Response to left and right steering requests.", names: ["ff_gain_left", "ff_gain_right", "turn_in_boost_left", "turn_in_boost_right", "unwind_taper_left", "unwind_taper_right"] },
  { id: "center", label: "Straight & center", icon: "bi-signpost-split", description: "Small corrections and straight-road steadiness.", names: ["center_taper_max", "highway_center_taper_max", ...SURFACE_NAMES.filter(name => name.startsWith("center_deadband_"))] },
  { id: "low", label: "Low speed", icon: "bi-speedometer", description: "Crawl-speed turn-in and angle assistance.", names: ["crawl_turn_in_ff_boost_left", "crawl_turn_in_ff_boost_right", "low_speed_angle_assist_max_torque"] },
  { id: "entry", label: "Corner entry", icon: "bi-arrow-up-right", description: "Friction thresholds and turn-in trimming.", names: ["turn_in_threshold_reduction_left", "turn_in_threshold_reduction_right", "curvy_turn_in_trim_left", "curvy_turn_in_trim_right"] },
  { id: "exit", label: "Corner exit", icon: "bi-arrow-return-right", description: "Friction and relief as steering unwinds.", names: ["unwind_threshold_increase_left", "unwind_threshold_increase_right", "curvy_unwind_floor_relief_left", "curvy_unwind_floor_relief_right", "curvy_unwind_extra_reduction_left", "curvy_unwind_extra_reduction_right"] },
  { id: "speed", label: "Speed ranges", icon: "bi-sliders", description: "Where turn-in and unwind shaping take effect.", names: ["curvy_speed_min", "curvy_speed_max", "curvy_turn_in_trim_speed_min", "curvy_turn_in_trim_speed_max"] },
])

const REASONS = {
  partial_drive_provisional_only: "Only intact, fully saved sections were reviewed. These suggestions will not change your tune automatically.",
  "candidate encoder clipping regression": "This change did not pass the steering-limit checks.",
  newer_drive_refused_same_adjustment: "A newer drive did not support this same adjustment. Auto Learn left the tune unchanged.",
  controller_checks_did_not_support_change: "This change did not pass the steering-command checks. Auto Learn kept your existing tune.",
  heldout_profile_does_not_support_training_step: "Part of the drive suggested this setting; separate windows did not confirm it.",
  independent_support_for_frozen_training_profile: "Separate parts of your drive support this suggestion. The controller checks must also pass before it is saved.",
  training_candidate_not_independently_confirmed: "Some sections of the drive suggest this change. More independent driving is needed before Auto Learn can save it.",
  recording_repeats_previous_trial_evidence: "This recording repeats driving already reviewed for this trial. Auto Learn is waiting for a different drive.",
  recorded_candidate_requires_automatic_checks: "Your drive suggests this change. Auto Learn needs to confirm it before saving it automatically.",
  recorded_provisional_suggestion: "Your drive produced this steering suggestion. Review the setting while parked.",
  conflicting_recorded_candidates: "Different windows suggested different settings. No single setting is recommended.",
  trial_started_waiting_for_comparable_drive: "Your saved steering adjustments are kept for the next drive.",
  independent_actual_tracking_stable: "Your saved steering adjustments are kept. Auto Learn continues reviewing your drives.",
  trial_measurement_inconclusive: "Your saved steering adjustments are kept for the next drive.",
  trial_inconclusive_drive_limit: "Three trial drives did not establish an improvement. The prior tune was restored.",
  next_drive_observed_tracking_worse: "Comparable driving showed a steering regression, so the prior tune was restored.",
  analyzing_last_completed_drive: "Reading the completed drive.",
  verifying_recorded_drive: "The sections were read. Auto Learn is verifying the recording.",
  checking_recorded_steering_recommendations: "Checking the recorded-drive recommendations against the original controller and steering outputs.",
  recorded_tracking_suggestion_not_yet_qualified_for_automatic_application: "Auto Learn reviewed the drive and left your tune unchanged. Consistent suggestions are listed when available.",
  original_controller_or_registered_encoder_check_refused: "A tune was suggested, but at least one original controller or encoder check refused it. Your saved tune was kept.",
  original_scored_frame_not_eligible: "An original frame was inactive, limited or otherwise ineligible.",
  "candidate changed an actual limiter/support": "The candidate triggered an encoder limiter that the recorded request did not.",
  original_controller_or_registered_encoder_check_refused: "The recommendation failed an original controller or steering-output check. The saved tune was kept.",
  independent_drive_tracking_does_not_support_change: "The separate drive did not support the same adjustment. Your saved tune was kept.",
  no_new_native_feasible_training_step: "No bounded training step passed the original steering-output checks. The saved tune was kept.",
  no_consistent_adjustment_in_completed_drive: "The independent parts of this drive did not support the same adjustment. The saved tune was kept.",
  more_independent_eligible_tracking_required: "The drive was analyzed. More complete independent steering windows are needed before saving a tune.",
  bounded_trial_configured_for_next_drive: "Auto Learn saved your steering adjustments for the next drive.",
  pooled_agreement_trial_configured_for_next_drive: "Two or more of your drives agreed on this change, so Auto Learn saved it for the next drive. It is rolled back if that drive steers worse.",
  recorded_steering_window_inputs_unavailable: "The recording is missing inputs needed to verify its recommendations. The saved tune was kept.",
  saved_gm_flm_profile_blocks_learning: "Auto Learn is paused while an older manual FLM tune is active.",
  saved_gm_force_off_blocks_learning: "A saved GM steering setting turns off Auto Learn for this vehicle.",
  controller_collection_required: "Waiting for active steering before collecting samples.",
  fresh_physical_residual_window_required: "Checking the car's current steering response.",
  qualified_tracking_episodes_required: "Collecting complete, comparable steering windows.",
  uncensored_independent_comparison_baseline_required: "Measuring comparable driving before testing a correction.",
  qualified_consistent_hook_sensitivity_required: "Collecting repeated examples before choosing an adjustment.",
  stale_control: "Steering samples arrived late. Fresh data is required before learning can continue.",
  stale_applied_output: "Applied steering data arrived late. Those samples cannot be used.",
  invalid_applied_output: "The reported steering output could not be verified.",
  independent_baseline_trial_power_insufficient: "More comparable driving is needed to distinguish a correction from normal variation.",
  fresh_selected_native_probe_required: "Checking the proposed adjustment against the current steering commands.",
  genuine_native_sensitivity_unavailable: "The effect of this adjustment has not been verified yet.",
  consistent_later_tracking_improved: "Later comparable driving showed lower steering error.",
  independent_future_tracking_improved: "Independent trial windows showed lower steering error.",
  matched_tracking_not_consistently_improved: "The trial did not show a consistent improvement.",
  trial_tracking_or_oscillation_worse: "The trial increased steering error or oscillation, so it was rolled back.",
  trial_oscillation_batch_worse: "Comparable trial windows showed more oscillation, so the correction was rolled back.",
  predeclared_independent_future_look_required: "Collecting the next planned set of comparison windows.",
  prior_accepted_baseline_restored: "The controller returned to its prior baseline.",
  original_input_regime_after_baseline_ack_required: "The baseline is restored. Completed comparison samples are kept while waiting for the same driving conditions.",
  scoring_later_matched_whole_episodes: "Comparing new steering windows with the baseline.",
  accepted_target_currently_acknowledged: "The controller acknowledged the accepted correction.",
}
export function learningReason(reason) {
  if (reason === 'waiting_for_ignition_off' || reason === 'waiting_for_vehicle_to_switch_off')
    return 'The vehicle interface still reports ignition on. Drive analysis starts after the ignition turns off.'
  if (/^waiting_for_(valid|fresh)_(deviceState|pandaStates|peripheralState)$/.test(reason))
    return 'Waiting for current vehicle status before analyzing the recorded drive.'
  if (reason === 'waiting_for_controls_to_disengage' || reason === 'waiting_for_panda_controls_to_disarm')
    return 'Drive analysis is waiting for steering controls to disengage.'
  if (reason === 'waiting_for_panda_fault_to_clear') return 'Drive analysis is paused while the vehicle interface reports a fault.'
  if (reason === 'waiting_for_connected_panda_status') return 'Waiting for the vehicle interface before analyzing the recorded drive.'
  if (reason === 'waiting_for_shutdown_to_finish') return 'Drive analysis is waiting for shutdown to finish.'
  if (reason === 'waiting_for_vehicle_offroad' || reason === 'waiting_for_parked_permission')
    return 'Drive analysis is waiting for the vehicle to be offroad.'
  if (reason === 'vehicle_identity_unavailable') return 'This drive was reviewed on its own. Automatic saving is waiting for the car to identify itself.'
  if (reason === "Assessment cache full") return "FLM ran out of space in its review history. The latest analysis could not be saved; this does not mean your saved tune was erased."
  if (Object.hasOwn(REASONS, reason)) return REASONS[reason]
  const pattern = /^observed_(understeer|oversteer|late_turn_in|early_turn_in|unwind_too_slow|unwind_too_fast|low_speed_unwillingness|center_chatter|center_wander|notchy_mid_curve)_(left|right|center)$/.exec(reason)
  if (pattern) {
    const [, behavior, side] = pattern
    return {
      understeer: `On ${side} curves, the car turned less sharply than requested.`,
      oversteer: `On ${side} curves, the car turned more sharply than requested.`,
      late_turn_in: `Steering was slow to build as ${side} turns started.`,
      early_turn_in: `Steering built too early as ${side} turns started.`,
      unwind_too_slow: `While easing out of ${side} curves, steering stayed stronger than requested.`,
      unwind_too_fast: `While easing out of ${side} curves, steering eased off faster than requested.`,
      low_speed_unwillingness: `At low speed, steering was slow to build into ${side} turns.`,
      center_chatter: 'Small steering corrections kept reversing on straights.',
      center_wander: 'The car drifted slowly between the lane lines because steering near center responded too weakly.',
      notchy_mid_curve: `Steering made repeated corrections while holding ${side} curves.`,
    }[behavior]
  }
  return "The device's detailed report is available in Activity."
}
export function sourceCaptureCounts(report) {
  const value = report?.current?.details?.['GLOBAL original source capture']
  return validTrackingResults(report?.current?.tracking) && value &&
    ['poses', 'readyPairs'].every(key => Number.isSafeInteger(value[key]) && value[key] >= 0) ?
    { capturedPoses: value.poses, readyPairs: value.readyPairs } : null
}
const HISTORY_LABELS = { collecting: 'Collecting samples', calibrating: 'Measuring response',
  not_identifiable: 'More evidence needed', ready: 'Adjustment selected', trial_pending: 'Trial offered',
  trial_active: 'Evaluating a trial', confirmed: 'Correction confirmed', rollback: 'Returning to baseline', paused: 'Learning paused' }
export const historyTitle = status => Object.hasOwn(HISTORY_LABELS, status) ? HISTORY_LABELS[status] : readable(status)

export function validCoordinateRecommendations(rows) {
  const names = ROUTE_REVIEW_NAMES
  return Array.isArray(rows) && rows.length <= names.length && new Set(rows.map(row => row?.[0])).size === rows.length &&
    rows.every(row => Array.isArray(row) && row.length === 5 && names.includes(row[0]) &&
      typeof row[1] === 'number' && Number.isFinite(row[1]) && Math.abs(row[1]) <= 1000 &&
      (row[2] === null && row[4] === 'conflicting_recorded_candidates' ||
        typeof row[2] === 'number' && Number.isFinite(row[2]) && Math.abs(row[2]) <= 1000 &&
        Math.abs(row[2] - row[1]) > 1e-12 && Math.abs(row[2] - row[1]) <= MAX_RECOMMENDATION_STEP + 1e-12) &&
      stamp(row[3]) && row[3] > 0 && text(row[4], 240))
}

function validTuneRefusals(rows) {
  return Array.isArray(rows) && rows.length <= 36 &&
    rows.every(row => Array.isArray(row) && row.length === 2 && reportReason(row[0]) && stamp(row[1]))
}

export function isConsistentSuggestion(row) {
  return row.target !== null && !['conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step',
    'controller_checks_did_not_support_change'].includes(row.reason)
}

function validSuggestionSources(rows) {
  return Array.isArray(rows) && rows.length <= ROUTE_REVIEW_NAMES.length && new Set(rows.map(row => row?.[0])).size === rows.length &&
    rows.every(row => Array.isArray(row) && row.length === 2 && ROUTE_REVIEW_NAMES.includes(row[0]) &&
      text(row[1], 180) && row[1].length > 0)
}

// Rows from older drives may omit the source route and number of windows.
const limitValue = value => typeof value === 'number' && Number.isFinite(value) && Math.abs(value) <= .25
export function validCombinedLimitHeld(rows) {
  const names = ROUTE_REVIEW_NAMES
  return Array.isArray(rows) && rows.length <= names.length && new Set(rows.map(row => row?.[0])).size === rows.length &&
    rows.every(row => Array.isArray(row) && (row.length === 4 || row.length === 6 &&
        text(row[4], 180) && row[4].length > 0 && stamp(row[5]) && row[5] > 0) && names.includes(row[0]) &&
      limitValue(row[1]) && limitValue(row[2]) && row[2] !== row[1] && (row[3] === null || limitValue(row[3]) &&
        row[3] !== row[1] && row[3] !== row[2] && (row[3] - row[1]) * (row[2] - row[3]) > 0))
}

// Suggestions an earlier review showed that the newest review no longer shows, and why (besttest, Dec 9):
// [setting, why, drives pointing up, drives pointing down, drive, reason code].
export const DROPPED_STATES = ['saved', 'setting_changed', 'refused', 'conflicting', 'whole_drive_did_not_confirm', 'no_longer_supported',
  'replaced_by_speed_setting']
const shortText = (value, limit) => typeof value === 'string' && value.length <= limit
export function validDroppedFindings(rows) {
  const names = ROUTE_REVIEW_NAMES
  return Array.isArray(rows) && rows.length <= 16 && new Set(rows.map(row => row?.[0])).size === rows.length &&
    rows.every(row => Array.isArray(row) && row.length === 6 && names.includes(row[0]) && DROPPED_STATES.includes(row[1]) &&
      stamp(row[2]) && stamp(row[3]) && row[2] <= 64 && row[3] <= 64 && shortText(row[4], 180) && shortText(row[5], 240))
}

function validSuggestionAssessments(rows) {
  return Array.isArray(rows) && rows.length <= ROUTE_REVIEW_NAMES.length && new Set(rows.map(row => row?.[0])).size === rows.length &&
    rows.every(row => Array.isArray(row) && row.length === 3 && ROUTE_REVIEW_NAMES.includes(row[0]) &&
      row.slice(1).every(value => typeof value === 'string' && /^[0-9a-f]{64}$/.test(value)))
}

export function offroadView(report) {
  const details = report?.current?.details
  if (!record(details) || !text(details['Completed drive analyzed'], 180) || !details['Completed drive analyzed'] ||
      !stamp(details['Recorded steering observations']) || !reportReason(details['Analysis decision'])) return null
  if (report.preference?.valid && report.vehicle && report.preference.vehicle !== report.vehicle) return null
  const rows = details['Recorded route suggestions'] ?? []
  if (!Array.isArray(rows) || rows.length > 16 || rows.some(row => !Array.isArray(row) || row.length !== 4 ||
      !text(row[0], 500) || typeof row[1] !== 'number' || !Number.isFinite(row[1]) || Math.abs(row[1]) > .25 ||
      !stamp(row[2]) || row[3] !== 'controller_native_checks_not_passed')) return null
  const observed = recordedSteeringView(details['Recorded steering response'])
  const recommendations = details['Recorded coordinate recommendations']
  if (recommendations !== undefined && !validCoordinateRecommendations(recommendations)) return null
  const sources = details['Recorded suggestion sources'] ?? []
  if (!validSuggestionSources(sources) || sources.some(([name]) => !recommendations?.some(row => row[0] === name))) return null
  const sourceFor = Object.fromEntries(sources)
  const assessments = details['Recorded suggestion assessments'] ?? []
  if (!validSuggestionAssessments(assessments) || assessments.some(([name]) => !recommendations?.some(row => row[0] === name))) return null
  const assessmentFor = Object.fromEntries(assessments.map(([name, hash]) => [name, hash]))
  const heldRaw = details['Suggestions held to the combined steering limit'] ?? []
  const held = validCombinedLimitHeld(heldRaw) ? heldRaw : []
  const limitedFor = Object.fromEntries(held.filter(row => row[3] !== null).map(([name, , evidence, offered]) => [name, { evidence, offered }]))
  const heldBack = held.filter(([name, , , offered]) => offered === null && !recommendations?.some(row => row[0] === name && row[2] !== null))
    .map(([parameter, baseline, evidence, , sourceRoute, windows]) => ({
      parameter, baseline, evidence, ...(sourceRoute === undefined ? {} : { sourceRoute, windows }),
    }))
  const droppedRaw = details['Suggestions no longer shown'] ?? []
  const dropped = (validDroppedFindings(droppedRaw) ? droppedRaw : [])
    .filter(([name]) => !recommendations?.some(row => row[0] === name) && !heldBack.some(row => row.parameter === name))
    .map(([parameter, state, up, down, sourceRoute, why]) => ({ parameter, state, up, down, sourceRoute, why }))
  const savedCount = details['Saved route adjustment count']
  const partial = details['Drive analysis is partial'] === true
  const partialSegments = details['Partial drive segments']
  const truncatedTail = partial && details['Final log segment truncated'] === true
  if (partial && (!Array.isArray(partialSegments) || partialSegments.length !== 2 || !partialSegments.every(stamp) ||
      partialSegments[0] < 1 || partialSegments[0] > partialSegments[1] || partialSegments[1] > 16384)) return null
  const latestRecording = details['Latest completed recording reviewed'], earlierSource = details['Findings retained from earlier drive']
  const earlierDrive = latestRecording !== undefined || earlierSource !== undefined
  if (earlierDrive && (!text(latestRecording, 180) || !latestRecording || latestRecording === details['Completed drive analyzed'] ||
      earlierSource !== details['Completed drive analyzed'])) return null
  const checked = details['Controller and encoder check windows'], refused = details['Automatic tune refusal reasons']
  const checks = Array.isArray(checked) && checked.length === 2 && checked.every(stamp) && checked[0] <= checked[1] && checked[1] <= 36 &&
    validTuneRefusals(refused) ?
    { passed: checked[0], required: checked[1], refusals: refused.map(([reason, count]) => ({ reason, count })) } : null
  const configurationState = details['Saved route configuration state'] ?? null
  const stored = ['ready_for_next_drive', 'accepted', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'].includes(configurationState)
  const savedSurface = stored ? fullCoordinates(details['Full surface coordinates']) : null
  const savedFriction = stored ? frictionCoordinates(details['Saved friction-curve adjustments']) : null
  const savedValues = savedSurface ? { ...savedSurface, ...savedFriction, ...sonataSpeedValues(details, 'Saved') } : null
  const overallRaw = details['Overall review'], overallRows = details['Overall review coordinates'] ?? []
  const overallRoutes = details['Overall review routes'] ?? []
  const overall = Array.isArray(overallRaw) && overallRaw.length === 2 && overallRaw.every(stamp) && overallRaw[1] <= overallRaw[0] &&
    Array.isArray(overallRows) && overallRows.length <= 16 && overallRows.every(row => text(row, 160)) ?
    { drives: overallRaw[0], withFindings: overallRaw[1], coordinates: overallRows.map(row => {
      const [parameter, up, down, state] = row.split(':')
      // 'combined_limit': the drives agreed, but the combined 25% check leaves no room (besttest).
      return { parameter, up: Number(up), down: Number(down), agreed: state === 'agreed' || state === 'combined_limit' }
    }).filter(row => Number.isSafeInteger(row.up) && Number.isSafeInteger(row.down)),
    // Which drives were reviewed, newest first (older reports have none).
    routes: Array.isArray(overallRoutes) && overallRoutes.length <= 16 &&
      overallRoutes.every(row => Array.isArray(row) && row.length === 2 && text(row[0], 64) && typeof row[1] === 'boolean') ?
      overallRoutes.map(([route, found]) => ({ route, found })) : [] } : null
  return { route: details['Completed drive analyzed'], samples: details['Recorded steering observations'], overall,
    partial, truncatedTail, partialSegments: partial ? partialSegments : null,
    evidenceDrives: stamp(details['Drives in steering evidence history']) && details['Drives in steering evidence history'] <= 8 ?
      details['Drives in steering evidence history'] : null,
    reason: details['Analysis decision'], saved: details['Automatic configuration changed'] === true,
    configurationState, savedValues,
    observed, checks, savedCount: stamp(savedCount) && savedCount <= ROUTE_REVIEW_NAMES.length ? savedCount : null,
    retained: details['Earlier analysis shown while updating'] === true,
    earlierDrive, latestRecording: earlierDrive ? latestRecording : null,
    suggestions: (recommendations === undefined ? rows.map(([parameter, delta, windows, qualification]) => ({ parameter, delta, windows, qualification })) :
      recommendations.map(([parameter, baseline, target, windows, reason]) => ({ parameter, baseline, target,
        delta: target === null ? null : target - baseline, windows, reason, sourceRoute: sourceFor[parameter] ?? details['Completed drive analyzed'],
        ...(assessmentFor[parameter] ? { assessment: assessmentFor[parameter] } : {}),
        ...(target !== null && limitedFor[parameter]?.offered === target ? { limitedFrom: limitedFor[parameter].evidence } : {}),
        earlierDrive: sourceFor[parameter] !== undefined && sourceFor[parameter] !== details['Completed drive analyzed'],
        qualification: 'controller_native_checks_not_passed' }))
        .filter(row => row.target === null || row.target !== savedValues?.[row.parameter])).filter(isConsistentSuggestion),
    heldBack, dropped, moreSuggestions: details['More recorded suggestions omitted'] === true }
}

export function recordedSteeringView(value) {
  if (!record(value) || value.version !== 1 || !['lateral_acceleration', 'steering_angle'].includes(value.domain) ||
      !stamp(value.samples) || value.samples < 20 || !stamp(value.windows) || value.windows < 1 ||
      !Number.isFinite(value.error_rms) || value.error_rms < 0 || !text(value.route, 180) ||
      !stamp(value.segment) || !stamp(value.source_start_ns) || !stamp(value.source_end_ns) ||
      value.source_start_ns <= 0 || value.source_end_ns <= value.source_start_ns ||
      value.sampling !== 'input_ordered_original_endpoints_no_interpolation' ||
      !Array.isArray(value.points) || value.points.length < 20 || value.points.length > 64 ||
      value.points.some((r, i) => !Array.isArray(r) || r.length !== 3 || !stamp(r[0]) ||
        r[0] < value.source_start_ns || r[0] > value.source_end_ns || i > 0 && r[0] <= value.points[i - 1][0] ||
        !r.slice(1).every(v => Number.isFinite(v) && Math.abs(v) <= 10000)) ||
      value.points[0][0] !== value.source_start_ns || value.points.at(-1)[0] !== value.source_end_ns) return null
  return { errorRms: value.error_rms, samples: value.samples, windows: value.windows, route: value.route,
    segment: value.segment, units: value.domain === 'lateral_acceleration' ? 'm/s²' : 'degrees',
    followedRepeatedRequest: value.domain === 'lateral_acceleration' && value.observation === 'followed_repeated_steering_request',
    points: value.points.map(([ns, desired, actual]) => ({ at: (ns - value.source_start_ns) / 1e6, desired, actual })) }
}

export function parkedAnalysisProgress(report) {
  const current = report?.current
  if (current?.status !== 'fitting') return null
  const labels = { preparing: 'Preparing drive analysis', reading: 'Reading a recorded drive',
    verifying: 'Verifying the recording', checking: 'Checking steering suggestions' }
  const fallback = { loading_parked_analysis: 'preparing', analyzing_last_completed_drive: 'reading',
    verifying_recorded_drive: 'verifying', checking_recorded_steering_recommendations: 'checking' }[current.reason]
  const value = current.details?.['Parked analysis progress']
  const phase = Array.isArray(value) && value.length === 3 && Object.hasOwn(labels, value[0]) ? value[0] : fallback
  if (!Object.hasOwn(labels, phase)) return null
  const [, done, total] = Array.isArray(value) ? value : []
  const counted = Array.isArray(value) && value.length === 3 && Object.hasOwn(labels, value[0]) && Number.isSafeInteger(done) && Number.isSafeInteger(total) && done >= 0 && total > 0 && done <= total && total <= 16384
  const steps = { preparing: 'Starting the parked analyzer.', reading: 'Reading the recording sections.',
    verifying: 'Checking that the recording is unchanged.', checking: 'Checking the suggested changes.' }
  const detail = counted && phase === 'reading' ? `${done} of ${total} sections read in this recording` : steps[phase]
  const queue = current.details?.['Parked recording queue']
  const [position, recordings] = Array.isArray(queue) && queue.length === 2 ? queue : []
  const queued = Number.isSafeInteger(position) && Number.isSafeInteger(recordings) &&
    position >= 0 && position <= recordings && recordings > 0 && recordings <= MAX_LOCAL_RECORDINGS
  const recording = queued && position === 0 ? 'Rechecking with evidence from other drives. ' :
    queued && recordings > 1 ? `Recording ${position} of ${recordings}. ` : ''
  return { phase, label: labels[phase], completed: counted ? done : null, total: counted ? total : null,
    percent: counted && phase === 'reading' && done < total ? done / total * 100 : null, detail: recording + detail }
}

export function tunerStatus(report, live = false, choiceLive = false, error = "", reportFresh = live) {
  const preference = choiceLive && validLearningPreference(report?.preference) ? report.preference : null
  const current = report?.current
  if (error === UNSUPPORTED_TRAINING_REPORT)
    return { key: "offline", tone: "muted", title: "Training report unavailable", description: "Galaxy reached your device. Earlier results are available below." }
  if (error) return { key: "offline", tone: "muted", title: "Connection interrupted", description: "Earlier results are available below. Current steering activity is unknown." }
  if (preference?.valid && preference.enabled === false || !preference && live && current?.enabled === false)
    return { key: "off", tone: "muted", title: "Auto Learn is off", description: "No driving samples are being collected by the learner. Turn it on in steering settings to begin." }
  if (reportFresh && current?.status === 'fitting' && ['analyzing_last_completed_drive', 'verifying_recorded_drive', 'checking_recorded_steering_recommendations'].includes(current.reason))
    return { key: 'fitting', tone: 'active', title: 'Analyzing your drive', description: learningReason(current.reason) + (offroadView(report)?.retained ? ' Earlier drive findings remain below while this analysis runs.' : '') }
  if (reportFresh && preference?.valid && preference.enabled && preference.parked && current?.reason?.startsWith('waiting_for_'))
    return { key: 'waiting-parked', tone: 'muted', title: 'Waiting to analyze your drive', description: learningReason(current.reason) }
  const route = reportFresh && (!preference || preference.parked) ? offroadView(report) : null
  if (route) {
    if (route.partial && !route.truncatedTail) {
      const allSections = route.partialSegments[0] === route.partialSegments[1]
      const title = allSections ? 'Drive reviewed, ending missing' : 'Part of your drive reviewed'
      return { key: 'partial', tone: 'warning', title, description: learningReason(route.reason) }
    }
    if (route.configurationState === 'ready_for_next_drive')
      return { key: 'next-drive', tone: 'ready', title: 'Tune saved for the next drive', description: learningReason(
        ['trial_started_waiting_for_comparable_drive', 'trial_measurement_inconclusive'].includes(route.reason)
          ? route.reason : 'bounded_trial_configured_for_next_drive') }
    return { key: 'analyzed', tone: route.suggestions.length ? 'warning' : 'ready',
      title: route.truncatedTail ? 'Intact drive sections analyzed' : 'Completed drive analyzed', description: learningReason(route.reason) }
  }
  if (preference?.valid && preference.enabled && preference.parked)
    return { key: "parked", tone: "ready", title: "Auto Learn is on", description: "Collection starts while driving. No new correction is being applied while parked." }
  if (!current) return { key: "waiting", tone: "muted", title: "Waiting for the learner", description: preference?.enabled ? "Auto Learn is on, but no learner report has arrived yet." : preference ? "The device has not identified a current vehicle and Auto Learn setting." : "Connect to your device to see its learning activity and steering tune." }
  if (!live) return { key: "stale", tone: "muted", title: "No current learner report", description: "These are earlier observations. They do not establish a correction being applied now." }
  const tracking = trackingView(report, live)
  if ((tracking?.reason || current.reason) === "controller_collection_required")
    return { key: "waiting", tone: "muted", title: "Waiting for active steering", description: learningReason("controller_collection_required") }
  if (tracking && !tracking.bindingCurrent)
    return { key: "paused", tone: "warning", title: "Learning paused", description: "Current steering evidence is unavailable. A fresh qualified window is required." }
  if (tracking?.acknowledged && tracking.status === "confirmed") return { key: "confirmed", tone: "success", title: "Correction applied", description: "The comparison passed and the controller acknowledged this correction. Disk saving is a separate result." }
  if (tracking?.acknowledged && tracking.status === "trial_active") return { key: "testing", tone: "active", title: "Testing a small correction", description: "The controller acknowledged the trial. Comparable new driving windows decide whether to keep it." }
  if (tracking?.status === "trial_pending") return { key: "pending", tone: "active", title: "Waiting for the controller", description: "A trial was offered. It has not yet been acknowledged as applied." }
  if (tracking?.status === "rollback" && tracking.acknowledged && tracking.reason === "original_input_regime_after_baseline_ack_required")
    return { key: "waiting", tone: "ready", title: "Waiting for matching road", description: learningReason(tracking.reason) }
  if (tracking?.status === "rollback") return { key: "rollback", tone: "warning", title: "Returning to the baseline", description: tracking.acknowledged ? "The controller acknowledged the rollback." : "A rollback was requested. Current application is not yet acknowledged." }
  if (tracking?.status === "paused" || current.status === "unavailable") return { key: "paused", tone: "warning", title: "Learning paused", description: learningReason(tracking?.reason || current.reason) }
  return { key: "collecting", tone: "active", title: tracking?.status === "calibrating" ? "Measuring steering response" : "Collecting driving samples", description: learningReason(tracking?.reason || current.reason) }
}


const TRACKING_STATES = ['calibrating', 'collecting', 'not_identifiable', 'ready', 'trial_pending', 'trial_active', 'confirmed', 'rollback', 'paused']
const optionalMeasurement = value => value === null || typeof value === 'number' && Number.isFinite(value) && value >= 0
const episodeCount = value => Number.isSafeInteger(value) && value >= 0 && value <= 24
const optionalStamp = value => value === null || Number.isSafeInteger(value) && value > 0
export function validTrackingResults(value) {
  return value !== null && typeof value === 'object' && !Array.isArray(value) && value.version === 1 &&
    TRACKING_STATES.includes(value.status) && text(value.reason) &&
    (value.group === null || text(value.group, 80)) && Array.isArray(value.names) && value.names.length <= 4 &&
    value.names.every(name => SURFACE_NAMES.includes(name)) && new Set(value.names).size === value.names.length &&
    (value.trialId === null || typeof value.trialId === 'string' && /^[0-9a-f]{64}$/.test(value.trialId)) &&
    (value.phase === null || text(value.phase, 64)) &&
    (value.requiredEpisodes === null || Number.isSafeInteger(value.requiredEpisodes) && value.requiredEpisodes >= 3 && value.requiredEpisodes <= 24) && episodeCount(value.beforeEpisodes) && episodeCount(value.futureEpisodes) &&
    ['valid', 'stale', 'drift', 'unavailable'].includes(value.modelStatus) &&
    optionalMeasurement(value.lagMs) && (value.lagMs === null || value.lagMs <= 500) &&
    [value.baselineErrorRms, value.futureErrorRms, value.baselineReversalHz, value.futureReversalHz].every(optionalMeasurement) &&
    typeof value.applicationAcknowledged === 'boolean' && typeof value.bindingCurrent === 'boolean' &&
    optionalStamp(value.applicationSettledMonoTime) && optionalStamp(value.lastCorrectionMonoTime)
}
const trackingLabels = {
  calibrating: 'Measuring steering response', collecting: 'Collecting comparable driving examples',
  not_identifiable: 'Waiting for identifiable steering response', ready: 'Ready to evaluate a small correction',
  trial_pending: 'Correction offered; awaiting controller acknowledgement',
  trial_active: 'Trial awaiting current application evidence', confirmed: 'Future checks passed',
  rollback: 'Rollback awaiting controller acknowledgement', paused: 'Learning paused',
}
export function trackingView(report, live = false) {
  const value = report?.current?.tracking
  if (!validTrackingResults(value)) return null
  live = live && report.current.fresh && report.current.ageSeconds <= 2
  const expectedPhase = { trial_pending: 'trial', trial_active: 'trial', confirmed: 'confirmed', rollback: 'rollback' }[value.status]
  const matchingPhase = expectedPhase !== undefined && value.phase === expectedPhase
  const actual = fullCoordinates(report.current.details?.['Actual full surface coordinates'])
  // The producer acknowledgement binds the actual owner target; a zero offer alone is never evidence.
  const neutralRollback = value.status === 'rollback' && matchingPhase && actual !== null &&
    Object.values(actual).every(coordinate => coordinate === 0)
  const acknowledged = live && matchingPhase && value.status !== 'trial_pending' && value.bindingCurrent && value.applicationAcknowledged &&
    value.applicationSettledMonoTime !== null && value.trialId !== null && actual !== null &&
    (report.current.application?.applied === true || neutralRollback)
  let label = trackingLabels[value.status]
  if (value.status === 'trial_active' && acknowledged) label = 'Evaluating correction'
  if (value.status === 'confirmed' && acknowledged) label = 'Confirmed correction acknowledged'
  if (value.status === 'rollback' && acknowledged) label = 'Correction rollback acknowledged'
  if (value.status === 'rollback' && acknowledged && value.reason === 'original_input_regime_after_baseline_ack_required') label = 'Baseline restored; waiting for matching road'
  if (value.status !== 'paused' && (value.phase !== null && !matchingPhase || expectedPhase !== undefined && !matchingPhase)) label = 'Learning state reported; trial application unknown'
  if (live && !value.bindingCurrent) label = 'Learning paused; current steering evidence unavailable'
  if (!live) label = 'Earlier learning report; current application unknown'
  return { ...value, label, acknowledged, changedParameters: value.names.map(readable).join(', '),
    measurements: [
      { label: 'Tracking error RMS · m/s²', before: value.baselineErrorRms, future: value.futureErrorRms },
      { label: 'Steering reversals · Hz', before: value.baselineReversalHz, future: value.futureReversalHz },
    ] }
}
export const measurementText = value => value === null ? 'Not measured' :
  value !== 0 && value < .001 ? value.toExponential(2) : value.toFixed(3).replace(/0+$/, '').replace(/\.$/, '')


const sha256 = value => typeof value === 'string' && /^[0-9a-f]{64}$/.test(value)
export function trackingCoordinates(rows) {
  if (!Array.isArray(rows) || rows.length !== SURFACE_NAMES.length || rows.some((row, i) =>
    !row || typeof row !== 'object' || Array.isArray(row) || row.name !== SURFACE_NAMES[i] ||
    typeof row.value !== 'number' || !Number.isFinite(row.value) || Math.abs(row.value) > .25)) return null
  return Object.fromEntries(rows.map(row => [row.name, row.value]))
}
export function validTrackingValues(value) {
  return value !== null && typeof value === 'object' && !Array.isArray(value) && value.version === 1 &&
    trackingCoordinates(value.accepted) !== null && sha256(value.acceptedSha256) &&
    (value.pending === null && value.pendingSha256 === null || trackingCoordinates(value.pending) !== null && sha256(value.pendingSha256))
}
export function validTrackingPlot(value) {
  if (!value || value.version !== 'live-tracking-paired-plot-v1' || typeof value.bindingCurrent !== 'boolean' ||
      typeof value.ageSeconds !== 'number' || !Number.isFinite(value.ageSeconds) || value.ageSeconds < 0 ||
      !sha256(value.episodeId) || !sha256(value.profileSha256) || value.units !== 'm/s²' ||
      !Number.isSafeInteger(value.lagNs) || value.lagNs < 0 || value.lagNs > 500_000_000 ||
      !Array.isArray(value.points) || value.points.length < 2 || value.points.length > 64 ||
      !Number.isSafeInteger(value.totalEndpoints) || value.totalEndpoints < value.points.length || value.totalEndpoints < 4 || value.totalEndpoints > 240 ||
      value.sampled !== (value.totalEndpoints > value.points.length)) return false
  return value.points.every((point, i) => point &&
    ['controlMonoTime', 'applyMonoTime', 'poseMonoTime'].every(key => Number.isSafeInteger(point[key]) && point[key] > 0) &&
    point.applyMonoTime >= point.controlMonoTime && point.poseMonoTime >= point.applyMonoTime + value.lagNs &&
    point.poseMonoTime <= point.applyMonoTime + value.lagNs + 30_000_000 &&
    ['desiredForceAccel', 'measuredForceAccel', 'errorForceAccel'].every(key => typeof point[key] === 'number' && Number.isFinite(point[key])) &&
    Math.abs(point.desiredForceAccel - point.measuredForceAccel - point.errorForceAccel) <=
      1e-9 * Math.max(1, Math.abs(point.desiredForceAccel), Math.abs(point.measuredForceAccel)) &&
    (i === 0 || point.controlMonoTime > value.points[i - 1].controlMonoTime && point.poseMonoTime > value.points[i - 1].poseMonoTime))
}
export function trackingPlotView(report, elapsedMs = 0) {
  const value = report?.current?.trackingPlot
  if (!validTrackingPlot(value)) return null
  const first = value.points[0].poseMonoTime
  return { ...value, age: value.ageSeconds + report.current.ageSeconds + Math.max(0, elapsedMs) / 1000,
    points: value.points.map(point => ({ ...point, at: (point.poseMonoTime - first) / 1e6 })) }
}
export const sourceSeconds = value => (value / 1e9).toFixed(6)
