import assert from "node:assert/strict"
import { trainingReportForDisplay, validTrainingResults, offroadView, validCombinedLimitHeld } from "../web/js/flm-training-results.js"
import { ideaDetails, ideaExplanation, ideaStatus, reviewModel } from "../web/js/flm-review.js"

// Owner, Dec 8: accepting Left turn-in boost 6.3% -> 8.7% failed with "Composed route FF envelope exceeds 25%".
// The device offers only what StarPilot's combined 25% check accepts and reports what it capped or held back.
// Owner, later on Dec 8: a held-back finding vanished from the review and the page said there was nothing to do.
// A finding with no room now stays listed for review, with what the drives pointed to, and cannot be accepted.
const route = "00000017--c41d1a3206"
const HELD = "Suggestions held to the combined steering limit"
const REASON = "partial_drive_provisional_only"
const report = (held, offered = .08, offeredRows = true) => ({
  version: 1, history: [],
  current: {
    fresh: true, ageSeconds: .1, enabled: true, status: "collecting", reason: REASON,
    progress: { samples: 140, blocks: 3, requiredBlocks: 6 }, fit: null, application: null,
    details: { "Completed drive analyzed": route, "Recorded steering observations": 140,
      "Analysis decision": REASON, "Overall review": [2, 2],
      "Overall review coordinates": ["turn_in_boost_left:2:0:" + (offeredRows ? "agreed" : "combined_limit"), "ff_gain_left:2:0:combined_limit"],
      "Recorded coordinate recommendations": offeredRows ? [["turn_in_boost_left", .063, offered, 3, REASON]] : [],
      "Recorded route suggestions": offeredRows ? [["turn_in_boost_left", offered - .063, 3, "controller_native_checks_not_passed"]] : [],
      "Recorded suggestion sources": offeredRows ? [["turn_in_boost_left", route]] : [],
      "Recorded suggestion assessments": offeredRows ? [["turn_in_boost_left", "a".repeat(64), "b".repeat(64)]] : [],
      ...(held === undefined ? {} : { [HELD]: held }) },
  },
})
const heldRow = (name, current, evidence, offered, source = route) => [name, current, evidence, offered, 3, REASON, source]

// A capped finding: the offered value is shown, with what the drives pointed to and why it is lower.
const capped = report([heldRow("turn_in_boost_left", .063, .087, .08), heldRow("ff_gain_left", .17, .2, null, "00000016--aaaaaaaaaa")])
assert(validTrainingResults(capped))
const view = offroadView(capped)
const finding = view.suggestions.find(row => row.parameter === "turn_in_boost_left")
assert.equal(finding.target, .08)
assert.equal(finding.limitedFrom, .087)
assert.equal(finding.heldBack, undefined)
assert.deepEqual(ideaDetails(finding).slice(-3), [{ label: "Suggested value", value: "8%" },
  { label: "Drives pointed to", value: "8.7%" }, { label: "Why it is lower", value: "Kept within StarPilot’s 25% combined steering limit" }])

// A finding with no room stays in the review list with its evidence, marked so it cannot be accepted.
const held = view.suggestions.find(row => row.parameter === "ff_gain_left")
assert.deepEqual({ ...held }, { parameter: "ff_gain_left", baseline: .17, evidence: .2, target: .2, delta: .2 - .17, windows: 3,
  reason: REASON, sourceRoute: "00000016--aaaaaaaaaa", heldBack: true, earlierDrive: true, qualification: "controller_native_checks_not_passed" })
assert.equal(view.suggestions.length, 2)
assert.equal(ideaStatus(held), "Over the 25% combined limit")
assert.equal(ideaExplanation(held), "From an earlier drive with the same setup. Your drives agree on this change, but your current tune " +
  "has no room for it under StarPilot’s 25% combined steering limit, so it cannot be accepted yet. To use it, lower another steering " +
  "setting on the same side first.")
assert.deepEqual(ideaDetails(held), [{ label: "Source drive", value: "00000016--aaaaaaaaaa" }, { label: "Starting value", value: "17%" },
  { label: "Drives pointed to", value: "20%" }, { label: "Why it cannot be accepted", value: "No room under StarPilot’s 25% combined steering limit" }])
const model = reviewModel(view)
assert.equal(model.count, 2)
assert(model.findings.some(row => row.parameter === "ff_gain_left" && row.heldBack))
// Drives that agreed but hit the limit are not counted as disagreeing.
assert(view.overall.coordinates.every(row => row.agreed))
assert(!model.description.includes("disagreeing"))

// The owner's case: every finding held back. The review still lists them and does not say there is nothing to do.
const allHeld = offroadView(report([heldRow("turn_in_boost_left", .063, .087, null), heldRow("ff_gain_left", .17, .19, null)], .08, false))
const allModel = reviewModel(allHeld)
assert.equal(allModel.count, 2)
assert.deepEqual(allModel.findings.map(row => [row.parameter, row.target, row.heldBack]), [["turn_in_boost_left", .087, true], ["ff_gain_left", .19, true]])
assert(!allModel.description.includes("No change was supported"), allModel.description)
assert(!allModel.next.includes("No action is needed"), allModel.next)

// Without the field (older devices, or nothing capped) nothing changes.
const plain = offroadView(report(undefined, .087))
assert.equal(plain.suggestions.length, 1)
assert.equal(plain.suggestions[0].target, .087)
assert.equal(plain.suggestions[0].limitedFrom, undefined)
assert.deepEqual(plain.heldBack, [])
assert.deepEqual(ideaDetails(plain.suggestions[0]).map(row => row.label), ["Source drive", "Starting value", "Suggested value"])

// An offered value that does not match the finding is not described as capped.
assert.equal(offroadView(report([heldRow("turn_in_boost_left", .063, .087, .07)])).suggestions[0].limitedFrom, undefined)

// Shape checks: a malformed field is left out by name and the rest of the report is still shown.
for (const bad of [[heldRow("not_a_setting", 0, .01, null)], [heldRow("ff_gain_left", 0, .3, null)], [heldRow("ff_gain_left", 0, .02, .03)],
  [heldRow("ff_gain_left", 0, .02, 0)], [heldRow("ff_gain_left", .01, .01, null)], [["ff_gain_left", 0, .02, null]],
  [["ff_gain_left", 0, .02, null, 0, REASON, route]], [["ff_gain_left", 0, .02, null, 3, 7, route]], [["ff_gain_left", 0, .02, null, 3, REASON, ""]],
  "text", Array.from({ length: 17 }, () => heldRow("ff_gain_left", 0, .02, null))]) {
  assert.equal(validCombinedLimitHeld(bad), false, JSON.stringify(bad))
  const shown = trainingReportForDisplay(report(bad))
  assert(shown && validTrainingResults(shown.report))
  assert.deepEqual(shown.omitted, [HELD])
  assert.equal(offroadView(shown.report).suggestions.length, 1)
}
assert(validCombinedLimitHeld([heldRow("friction_threshold_low", .1, .14, .13), heldRow("turn_in_boost_right", -.05, -.09, -.06)]))
