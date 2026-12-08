import assert from "node:assert/strict"
import { trainingReportForDisplay, validTrainingResults, offroadView, validCombinedLimitHeld } from "../web/js/flm-training-results.js"
import { ideaDetails, heldBackText, reviewModel } from "../web/js/flm-review.js"

// Owner, Dec 8: accepting Left turn-in boost 6.3% -> 8.7% failed with "Composed route FF envelope exceeds 25%".
// The device now offers only what StarPilot's combined 25% check accepts and reports what it capped or held back.
const route = "00000017--c41d1a3206"
const HELD = "Suggestions held to the combined steering limit"
const report = (held, offered = .08) => ({
  version: 1, history: [],
  current: {
    fresh: true, ageSeconds: .1, enabled: true, status: "collecting", reason: "partial_drive_provisional_only",
    progress: { samples: 140, blocks: 3, requiredBlocks: 6 }, fit: null, application: null,
    details: { "Completed drive analyzed": route, "Recorded steering observations": 140,
      "Analysis decision": "partial_drive_provisional_only", "Overall review": [2, 2],
      "Overall review coordinates": ["turn_in_boost_left:2:0:agreed", "ff_gain_left:2:0:combined_limit"],
      "Recorded coordinate recommendations": [["turn_in_boost_left", .063, offered, 3, "partial_drive_provisional_only"]],
      "Recorded route suggestions": [["turn_in_boost_left", offered - .063, 3, "controller_native_checks_not_passed"]],
      "Recorded suggestion sources": [["turn_in_boost_left", route]],
      "Recorded suggestion assessments": [["turn_in_boost_left", "a".repeat(64), "b".repeat(64)]],
      ...(held === undefined ? {} : { [HELD]: held }) },
  },
})

// A capped finding: the offered value is shown, with what the drives pointed to and why it is lower.
const capped = report([["turn_in_boost_left", .063, .087, .08], ["ff_gain_left", .17, .2, null]])
assert(validTrainingResults(capped))
const view = offroadView(capped)
const [finding] = view.suggestions
assert.equal(finding.target, .08)
assert.equal(finding.limitedFrom, .087)
assert.deepEqual(ideaDetails(finding).slice(-3), [{ label: "Suggested value", value: "8%" },
  { label: "Drives pointed to", value: "8.7%" }, { label: "Why it is lower", value: "Kept within StarPilot’s 25% combined steering limit" }])

// A finding with no room is not offered; it is listed with plain words saying what to do.
assert.deepEqual(view.heldBack, [{ parameter: "ff_gain_left", baseline: .17, evidence: .2 }])
assert.equal(heldBackText(view.heldBack[0], "Left FF gain"), "Left FF gain: your drives pointed from 17% to 20%, but your current " +
  "tune has no room for it under StarPilot’s 25% combined steering limit, so it is not offered. To use it, lower another steering " +
  "setting on the same side first.")
// Drives that agreed but hit the limit are not counted as disagreeing.
assert(view.overall.coordinates.every(row => row.agreed))
assert(!reviewModel(view).description.includes("disagreeing"))

// Without the field (older devices, or nothing capped) nothing changes.
const plain = offroadView(report(undefined, .087))
assert.equal(plain.suggestions[0].target, .087)
assert.equal(plain.suggestions[0].limitedFrom, undefined)
assert.deepEqual(plain.heldBack, [])
assert.deepEqual(ideaDetails(plain.suggestions[0]).map(row => row.label), ["Source drive", "Starting value", "Suggested value"])

// An offered value that does not match the finding is not described as capped.
assert.equal(offroadView(report([["turn_in_boost_left", .063, .087, .07]])).suggestions[0].limitedFrom, undefined)

// Shape checks: a malformed field is left out by name and the rest of the report is still shown.
for (const bad of [[["not_a_setting", 0, .01, null]], [["ff_gain_left", 0, .3, null]], [["ff_gain_left", 0, .02, .03]],
  [["ff_gain_left", 0, .02, 0]], [["ff_gain_left", .01, .01, null]], [["ff_gain_left", 0, .02]], "text",
  Array.from({ length: 17 }, () => ["ff_gain_left", 0, .02, null])]) {
  assert.equal(validCombinedLimitHeld(bad), false, JSON.stringify(bad))
  const shown = trainingReportForDisplay(report(bad))
  assert(shown && validTrainingResults(shown.report))
  assert.deepEqual(shown.omitted, [HELD])
  assert.equal(offroadView(shown.report).suggestions.length, 1)
}
assert(validCombinedLimitHeld([["friction_threshold_low", .1, .14, .13], ["turn_in_boost_right", -.05, -.09, -.06]]))
