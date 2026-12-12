import assert from "node:assert/strict"
import { trainingReportForDisplay, validTrainingResults, offroadView, validDroppedFindings } from "../web/js/flm-training-results.js"
import { droppedText, reviewModel } from "../web/js/flm-review.js"

// Owner, Dec 9: a suggestion under "Small corrections by speed" showed up, then disappeared after the routes were
// analyzed again, with no explanation. The device now lists each suggestion an earlier review showed that the
// newest review no longer shows, and why: [setting, why, drives up, drives down, drive, reason].
const route = "00000018--aaaaaaaaaa"
const DROPPED = "Suggestions no longer shown"
const report = (dropped, recommendations = []) => ({
  version: 1, history: [],
  current: {
    fresh: true, ageSeconds: .1, enabled: true, status: "collecting", reason: "more_independent_eligible_tracking_required",
    progress: { samples: 140, blocks: 3, requiredBlocks: 6 }, fit: null, application: null,
    details: { "Completed drive analyzed": route, "Recorded steering observations": 140,
      "Analysis decision": "more_independent_eligible_tracking_required", "Overall review": [3, 1],
      "Overall review coordinates": [], "Recorded coordinate recommendations": recommendations,
      "Recorded route suggestions": [], ...(dropped === undefined ? {} : { [DROPPED]: dropped }) },
  },
})
const rows = [
  ["friction_threshold_mid", "whole_drive_did_not_confirm", 0, 0, "00000017--c41d1a3206", ""],
  ["friction_threshold_fast", "conflicting", 1, 1, "", ""],
  ["turn_in_boost_left", "refused", 1, 0, route, "heldout_profile_does_not_support_training_step"],
  ["unwind_taper_left", "saved", 0, 0, "00000016--bbbbbbbbbb", ""],
  ["ff_gain_left", "setting_changed", 0, 0, "00000016--bbbbbbbbbb", ""],
  ["unwind_taper_right", "no_longer_supported", 0, 0, "00000015--cccccccccc", ""],
]

// Valid rows are shown on the review, split between the steering settings and the speed curve.
assert(validTrainingResults(report(rows)))
const view = offroadView(report(rows))
assert.deepEqual(view.dropped.map(row => [row.parameter, row.state]), rows.map(row => [row[0], row[1]]))
const model = reviewModel(view)
assert.equal(model.count, 0, "a dropped suggestion is never counted as a finding")
assert.deepEqual(model.dropped.filter(row => row.kind === "curve").map(row => row.parameter), ["friction_threshold_mid", "friction_threshold_fast"])

// Each reason reads in plain words and names what was measured.
const text = Object.fromEntries(model.dropped.map(row => [row.parameter, droppedText(row)]))
assert.match(text.friction_threshold_mid, /part of a drive \(00000017--c41d1a3206\) reviewed before the recording finished/)
assert.match(text.friction_threshold_mid, /whole drive did not show the same change/)
assert.match(text.friction_threshold_fast, /1 pointed up and 1 pointed down.*two thirds/)
assert.match(text.turn_in_boost_left, /newest drive with this setting \(00000018--aaaaaaaaaa\) did not support the change: the sections held back for checking did not confirm it/)
assert.equal(text.unwind_taper_left, "It is now part of your saved tune.")
assert.match(text.ff_gain_left, /saved value for this setting changed/)
assert.match(text.unwind_taper_right, /newest 16/)

// A setting that is suggested again is shown as a suggestion, not as dropped.
const again = offroadView(report(rows, [["friction_threshold_mid", 0, .01, 3, "recorded_provisional_suggestion"]]))
assert(!again.dropped.some(row => row.parameter === "friction_threshold_mid"))

// Older reports have no such section; a malformed one is left out on its own and named, keeping the rest.
assert.deepEqual(offroadView(report(undefined)).dropped, [])
for (const bad of [[["not_a_setting", "saved", 0, 0, "", ""]], [["ff_gain_left", "guessed", 0, 0, "", ""]],
  [["ff_gain_left", "saved", -1, 0, "", ""]], [["ff_gain_left", "saved", 0, 0, ""]], [rows[0], rows[0]]]) {
  assert(!validDroppedFindings(bad))
  const shown = trainingReportForDisplay(report(bad))
  assert(shown && shown.omitted.includes(DROPPED), JSON.stringify(bad))
  assert.equal(shown.report.current.details["Completed drive analyzed"], route)
  assert.deepEqual(offroadView(shown.report).dropped, [])
}
// Owner, Dec 11: on the Sonata the by-speed points own turn entry, curve exit and center response. The device still
// reports why an older single-setting suggestion left, but Galaxy does not list it: the by-speed setting tunes that effect.
{
  const replaced = ["turn_in_boost_right", "replaced_by_speed_setting", 0, 0, route, ""]
  assert(validDroppedFindings([replaced]))
  const shown = trainingReportForDisplay(report([replaced]))
  assert.deepEqual(shown.omitted, [])
  assert.equal(offroadView(shown.report).dropped.length, 1)
  assert.deepEqual(reviewModel(offroadView(shown.report)).dropped, [])
  const other = ["ff_gain_left", "no_longer_supported", 0, 0, route, ""]
  assert.deepEqual(reviewModel(offroadView(trainingReportForDisplay(report([replaced, other])).report)).dropped.map(row => row.parameter), ["ff_gain_left"])
}
console.log("ok")
