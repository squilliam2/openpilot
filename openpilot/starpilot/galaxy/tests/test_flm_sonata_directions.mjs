import assert from 'node:assert/strict'
import { compile } from '../web/vendor/vue/vue.esm-browser.js'
import { FlmPage } from '../web/js/flm.js'
import { SURFACE_NAMES, FRICTION_NAMES, validSavedHistory, learningReason } from '../web/js/flm-training-results.js'
import { displayCoordinate, reviewModel } from '../web/js/flm-review.js'

const pref = Object.freeze({ valid: true, vehicle: 'HYUNDAI_SONATA_HYBRID', controller: 'torque', sonataController: true })
const page = { preference: pref, ...FlmPage.methods }
const keys = [...SURFACE_NAMES, ...FRICTION_NAMES]
let n = 0
for (const name of keys) {
  const result = displayCoordinate(name, pref)
  if (name.endsWith('_left') || name.endsWith('_right')) {
    n++
    assert.notEqual(result, name)
    assert.equal(displayCoordinate(result, pref), name)
    assert.match(page.parameterLabel(name), name.endsWith('_left') ? /Right/ : /Left/)
  } else assert.equal(result, name)
  for (const other of [{ ...pref, vehicle: 'HYUNDAI_SONATA' }, { ...pref, controller: 'pid' },
      { ...pref, valid: false }, { ...pref, sonataController: undefined }, { ...pref, sonataController: 'true' }, null])
    assert.equal(displayCoordinate(name, other), name)
}
assert.equal(n, 18)
assert.equal(page.ideaHeading('ff_gain_right'), 'Steering response in left turns')
assert.equal(page.ideaHeading('turn_in_boost_left'), 'Starting right turns')
assert.equal(page.ideaHeading('unwind_taper_right'), 'Finishing left turns')
assert.equal(page.parameterLabel('ff_gain_left'), 'Right steering gain')
const saved = { completedAt: 123, state: 'accepted', values: [['ff_gain_right', .089816381247], ['ff_gain_left', .05]] }
const historic = { ...saved, sonataController: true }
const snapshot = { status: 'readable', historicalOnly: true, profiles: [historic, saved] }
assert(validSavedHistory(snapshot))
assert.match(learningReason('saved_tune_requires_controller_compatibility_review'), /compatibility check.*while parked/)
assert(!validSavedHistory({ ...snapshot, profiles: [{ ...saved, sonataController: 'true' }] }))
assert(!validSavedHistory({ ...snapshot, profiles: [{ ...historic, other: true }] }))
assert.equal(page.parameterLabel('ff_gain_left', historic), 'Right steering gain')
assert.equal(page.parameterLabel('ff_gain_left', saved), 'Left steering gain')
const idea = { parameter: 'ff_gain_left', baseline: .05, target: .06, delta: .01, windows: 17, reason: 'recorded_candidate_requires_automatic_checks' }
const input = { suggestions: [idea], savedValues: null, saved: false, configurationState: null }
const original = JSON.stringify(input)
const review = reviewModel(input)
assert.equal(review.findings[0].parameter, 'ff_gain_left')
assert.equal(review.findings[0].target, .06)
assert.equal(JSON.stringify(input), original)
assert.equal(typeof compile(FlmPage.template, { decodeEntities: value => value.replaceAll('&amp;', '&') }), 'function')

for (const [side, displayed] of [['left', 'right'], ['right', 'left']]) {
  const parameter = 'ff_gain_' + side
  const other = 'ff_gain_' + displayed
  const label = page.parameterLabel(parameter)
  const row = { coordinate: parameter, displayCoordinate: other, value: '.75', unit: '%' }
  const original = JSON.stringify(row)
  const compare = { ...page, findingAccepted: () => false }
  for (const symptom of ['understeer', 'oversteer', 'late_turn_in', 'early_turn_in', 'unwind_too_slow', 'unwind_too_fast',
      'low_speed_unwillingness', 'notchy_mid_curve']) {
    const reason = 'observed_' + symptom + '_' + side
    for (const name of [parameter, other, 'center_taper_max']) {
      assert(compare.ideaExplanation({ parameter: name, reason }).includes(displayed))
      assert(({ ...compare, preference: null }).ideaExplanation({ parameter: name, reason }).includes(side))
      assert(({ ...compare, preference: { ...pref, controller: 'pid' } }).ideaExplanation({ parameter: name, reason }).includes(side))
    }
  }
  assert.equal(compare.ideaExplanation({ parameter, reason: 'observed_center_chatter_center' }), 'Small steering corrections kept reversing on straights.')
  for (const preference of [pref, null, { ...pref, sonataController: false }, { ...pref, valid: false }]) {
    const dial = { ...page, preference, manualState: { data: { rows: [row] } }, acceptedFindings: [] }
    assert.equal(dial.manualLabel(row), label)
    for (const value of [undefined, parameter, 'unwind_taper_left', '__proto__']) {
      assert.equal(dial.manualLabel({ ...row, displayCoordinate: value }), page.parameterLabel(other))
    }
    dial.beginManualWrite([[parameter, .75, '%']])
    dial.publishManual({ status: 'ready', data: { rows: [{ ...row }] } })
    assert.equal(FlmPage.computed.manualReadbackText.call(dial), label + ': saved value confirmed at 0.75%.')
    dial.publishManual({ status: 'ready', data: { rows: [{ ...row, displayCoordinate: undefined }] } })
    assert.equal(dial.manualWrite.status, 'unconfirmed')
  }
  assert.equal(JSON.stringify(row), original)
}

const previousAuto = { saved: [{ parameter: 'ff_gain_left', value: .0075 }] }
for (const locked of [true, false]) {
  const manualRow = { coordinate: 'ff_gain_left', displayCoordinate: 'ff_gain_right',
    coordinateLocked: locked, acceptedFindingValue: .0075, value: '.75', unit: '%' }
  const context = { ...page, preference: null, manualState: { data: { rows: [manualRow] } }, review: previousAuto }
  const stale = FlmPage.computed.savedSettings.call(context)
  assert.equal(stale.personal[0].label, 'Right steering gain')
  assert.equal(stale.personal[0].parameter, 'ff_gain_left')
  assert.equal(stale.automatic.length, locked ? 0 : 1)
  const consistent = FlmPage.computed.savedSettings.call({ ...context, preference: pref })
  assert.equal(consistent.personal.length, locked ? 1 : 0)
  assert.equal(consistent.automatic.length, locked ? 0 : 1)
}

const finding = { parameter: 'ff_gain_left', reason: 'observed_understeer_left', target: .04, assessment: 'b'.repeat(64) }
const row = { coordinate: finding.parameter, displayCoordinate: 'ff_gain_right', learningEligible: true, acceptedFindingValue: finding.target }
for (const acceptedFindings of [[], [finding]]) {
  const panel = { ...page, acceptedFindings, manualState: { data: { rows: [row] } } }
  assert(panel.findingAccepted(finding))
  assert(!panel.findingAccepted({ ...finding, target: undefined }))
  assert(!panel.findingAccepted({ ...finding, blockedByLimit: true }))
  for (const change of [{ learningEligible: false }, { displayCoordinate: undefined }]) {
    const stale = { ...panel, manualState: { data: { rows: [{ ...row, ...change }] } } }
    assert(!stale.findingAccepted(finding))
    assert.match(stale.ideaExplanation(finding), /On right curves/)
  }
}

const changed = { ...page, activePage: true, mode: 'local', findingDraft: finding, canReviewFindings: true,
  findingBusy: false, acceptedFindings: [], async freshFinding() { this.findingDraft = null } }
await changed.acceptFinding()
assert.match(changed.findingError, /steering setup changed/)
assert.equal(changed.acceptedFindings.length, 0)

for (const action of ['backupRestored', 'confirmManualReset']) {
  const saved = { ...page, manualState: { data: { rows: [row] } }, findingDraft: finding, findingNotice: 'Saved',
    acceptedFindings: [finding, { parameter: 'friction_threshold_mid', target: .007 }], load() {}, manualFeed: { load() {}, confirm() {} } }
  await saved[action]()
  assert.deepEqual(saved.acceptedFindings, [])
  assert.equal(saved.findingNotice, '')
  assert.equal(saved.findingDraft, null)
}
for (const acceptedFindingValue of [undefined, .01, .04]) {
  const panel = { ...page, manualState: { data: { rows: [row] } }, findingNotice: 'Saved', acceptedFindings: [finding] }
  panel.publishManual({ status: 'ready', data: { rows: [{ ...row, acceptedFindingValue }] } })
  const same = acceptedFindingValue === finding.target
  assert.equal(panel.findingAccepted(finding), same)
  assert.equal(panel.findingNotice, same ? 'Saved' : '')
}

// A reset from another session removes all five friction rows from the settings payload.
const curve = { parameter: 'friction_threshold_mid', target: .007, assessment: 'c'.repeat(64) }
const reset = { ...page, manualState: { data: { rows: [row, { coordinate: curve.parameter, acceptedFindingValue: curve.target }] } },
  findingNotice: 'Saved', acceptedFindings: [curve, finding] }
reset.publishManual({ status: 'loading', data: null })
assert.equal(reset.acceptedFindings.length, 2)
reset.publishManual({ status: 'ready', data: { rows: [row] } })
assert.deepEqual(reset.acceptedFindings, [finding])
assert.equal(reset.findingNotice, '')

// A parked result survives switching this vehicle's controller. Manual dials
// and earlier profiles must never inherit the newly displayed review mode.
for (const recorded of ['sonata', 'standard', 'starpilot', 'unknown', null]) {
  for (const selected of [pref, { ...pref, sonataController: undefined }]) {
    const panel = { ...page, preference: { ...selected, enabled: true, parked: true }, mode: 'local',
      current: { reviewController: recorded }, manualState: { data: { rows: [] } }, acceptedFindings: [] }
    const verified = ['sonata', 'starpilot', 'standard'].includes(recorded)
    const matching = verified && ((selected.sonataController === true) === (recorded === 'sonata'))
    const idea = { parameter: 'ff_gain_left', reason: 'observed_understeer_left', target: .0025 }
    const side = recorded === 'sonata' ? 'right' : 'left'
    for (const label of [panel.ideaHeading(idea.parameter), panel.ideaExplanation(idea), panel.parameterLabel(idea.parameter), panel.findingReason(idea)]) {
      if (verified) assert(label.toLowerCase().includes(side), label)
      else assert.doesNotMatch(label, /left|right/i)
    }
    assert.equal(FlmPage.computed.canReviewFindings.call(panel), matching)
    assert.equal(!!FlmPage.computed.reviewDirectionNote.call(panel), !matching)
    assert.equal(panel.parameterLabel('ff_gain_left', historic), 'Right steering gain')
    assert.equal(panel.manualLabel({ coordinate: 'ff_gain_left' }), 'Left steering gain')
    assert(!panel.findingAccepted(idea))
  }
}
