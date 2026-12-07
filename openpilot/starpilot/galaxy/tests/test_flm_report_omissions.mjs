import assert from "node:assert/strict"
import { trainingReportForDisplay, validTrainingResults, offroadView, UNSUPPORTED_TRAINING_REPORT } from "../web/js/flm-training-results.js"
import { FlmPage } from "../web/js/flm.js"

// Owner, Dec 6: Auto Tune showed "The device returned an unsupported training report." because one part of the report
// failed the page's checks and the page refused all of it. Now only unreadable parts are left out, and named.
const route = "0000002a--0123456789"
const report = () => ({
  version: 1, history: [{ time: "now", status: "collecting", reason: "independent_evidence", applied: false }],
  preference: { version: 1, valid: true, enabled: true, parked: true, vehicle: "HYUNDAI_SONATA_HYBRID", controller: "torque" },
  savedHistory: { status: "readable", historicalOnly: true, profiles: [] },
  current: {
    fresh: true, ageSeconds: .1, enabled: true, status: "collecting", reason: "no_consistent_adjustment_in_completed_drive",
    progress: { samples: 140, blocks: 3, requiredBlocks: 6 }, fit: null,
    application: { applied: false, reason: "saved_configuration_is_not_current_application" },
    details: { "Completed drive analyzed": route, "Recorded steering observations": 140,
      "Analysis decision": "no_consistent_adjustment_in_completed_drive", "Overall review": [3, 1],
      "Recorded coordinate recommendations": [["ff_gain_left", 0, .005, 3, "recorded_candidate_requires_automatic_checks"]],
      "Recorded route suggestions": [["ff_gain_left", .005, 3, "controller_native_checks_not_passed"]],
      "Recorded suggestion sources": [["ff_gain_left", route]],
      "Recorded suggestion assessments": [["ff_gain_left", "a".repeat(64), "b".repeat(64)]] },
  },
})

// A valid report passes through untouched.
const valid = report()
assert(validTrainingResults(valid))
assert.deepEqual(trainingReportForDisplay(valid), { report: valid, omittedDetails: false, omitted: [] })
assert.equal(offroadView(valid).suggestions.length, 1)

// Generic details: each unreadable one is left out and named; the rest is kept and passes the strict check.
const bad = report()
Object.assign(bad.current.details, {
  "Seventeen items": Array.from({ length: 17 }, (_, i) => i), "Long text": "x".repeat(501),
  "Too deep": { a: { b: { c: 1 } } }, "Recorded steering response": { version: 2 }, ["k".repeat(81)]: 1,
})
const before = structuredClone(bad)
assert.equal(validTrainingResults(bad), false)
const shown = trainingReportForDisplay(bad)
assert(shown && shown.omittedDetails && validTrainingResults(shown.report))
assert.deepEqual(shown.omitted, ["Seventeen items", "Long text", "Too deep", "Recorded steering response", "k".repeat(80)])
assert.deepEqual(shown.report.current.details, report().current.details)
assert.deepEqual(bad, before, "The received report is not modified")
assert.equal(offroadView(shown.report).suggestions.length, 1, "Readable suggestions are still shown")

// The suggestion fields refer to each other: one unreadable field leaves all four out, and the drive review still
// renders (a recommendations list dropped alone would leave sources pointing at nothing and hide the whole review).
const linked = report()
linked.current.details["Recorded coordinate recommendations"][0][2] = null  // null target is only valid for conflicts
const linkedShown = trainingReportForDisplay(linked)
assert(linkedShown && validTrainingResults(linkedShown.report))
assert.deepEqual(linkedShown.omitted, ["Recorded coordinate recommendations", "Recorded suggestion sources",
  "Recorded suggestion assessments", "Recorded route suggestions"])
const view = offroadView(linkedShown.report)
assert(view, "The drive review renders without the suggestion fields")
assert.equal(view.route, route)
assert.deepEqual(view.suggestions, [])

// Optional top-level parts: an unreadable preference, saved history, history row or tracking view is left out alone.
const top = report()
top.preference = { ...top.preference, controller: "magic" }
top.savedHistory = { status: "readable", historicalOnly: true, profiles: [{ completedAt: 1, state: "unknown", values: [["ff_gain_left", .01]] }] }
top.history.push({ time: "now", status: "s".repeat(65), reason: "x", applied: false })
top.current.trackingPlot = { version: 99 }
const topShown = trainingReportForDisplay(top)
assert(topShown && validTrainingResults(topShown.report))
assert.deepEqual(topShown.omitted, ["Learning preference", "Saved tune history", "Earlier results", "Live tracking plot"])
assert.equal(topShown.report.preference, undefined)
assert.equal(topShown.report.history.length, 1)
assert.equal(offroadView(topShown.report).suggestions.length, 1)

// More than 64 details: the first 64 readable ones are kept, the rest named.
const many = report()
for (let i = 0; i < 70; i++) many.current.details[`Extra ${i}`] = i
const manyShown = trainingReportForDisplay(many)
assert(manyShown && validTrainingResults(manyShown.report))
assert.equal(Object.keys(manyShown.report.current.details).length, 64)
assert.equal(manyShown.omitted.length, 8 + 70 - 64)

// The report's core is still checked: a malformed status, reason, progress, fit, application or version is refused.
for (const mutate of [value => value.current.status = "s".repeat(65), value => value.current.progress.samples = -1,
  value => value.current.reason = 7, value => value.current.fit = { status: "x" }, value => value.current.application = {},
  value => value.version = 2, value => value.history = "none", value => value.current.ageSeconds = Infinity]) {
  const value = report(); mutate(value)
  assert.equal(trainingReportForDisplay(value), null)
}
console.log("Training report: unreadable optional parts are left out and named, linked suggestion fields go together")

// The Auto Tune page loads such a report, keeps the drive review and names what it left out, on every tab but plots.
function instance() {
  const vm = { ...FlmPage.data(), activePage: true, mode: "local", unauthorized: () => {}, poller: { stop() {}, start() {} },
    $nextTick: callback => Promise.resolve().then(callback) }
  for (const [name, method] of Object.entries(FlmPage.methods)) vm[name] = method.bind(vm)
  for (const [name, method] of Object.entries(FlmPage.computed)) Object.defineProperty(vm, name, { get: () => method.call(vm) })
  return vm
}
assert.match(FlmPage.template, /v-else-if="reportDetailsOmitted && view !== 'plots'" data-role="report-fields-omitted"/)
assert.match(FlmPage.template, /could not be read and are hidden: \{\{ reportOmitted\.join\(', '\) \}\}/)
const originalFetch = globalThis.fetch, originalDocument = globalThis.document
try {
  globalThis.document = { getElementById: () => null, hidden: false, addEventListener() {}, removeEventListener() {} }
  let served = bad
  globalThis.fetch = async () => ({ ok: true, json: async () => structuredClone(served) })
  const vm = instance()
  assert.equal(await vm.load(), true)
  assert.equal(vm.error, "", "No 'unsupported training report' error for one unreadable field")
  assert.equal(vm.report.current.details["Completed drive analyzed"], route)
  assert.equal(vm.reportDetailsOmitted, true)
  assert.deepEqual(vm.reportOmitted, shown.omitted)
  served = report()
  await vm.load()
  assert.equal(vm.reportDetailsOmitted, false, "A clean report clears the notice")
  assert.deepEqual(vm.reportOmitted, [])
  served = { ...report(), current: { ...report().current, status: "s".repeat(65) } }
  assert.equal(await vm.load(), false)
  assert.equal(vm.error, UNSUPPORTED_TRAINING_REPORT, "A malformed core is still refused")
  clearTimeout(vm.freshnessTimer)
} finally { globalThis.fetch = originalFetch; globalThis.document = originalDocument }
console.log("Auto Tune page keeps the review and lists the omitted report fields")
