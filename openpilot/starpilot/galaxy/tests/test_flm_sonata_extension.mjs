import assert from "node:assert/strict"
import { SONATA_EXTENSION_GROUPS, SONATA_EXTENSION_NAMES, ROUTE_REVIEW_NAMES, recommendationText, routeAppliedValues, trainingReportForDisplay }
  from "../web/js/flm-training-results.js"
import { dialPercent } from "../web/js/flm-review.js"

// Owner, Dec 11: road tilt, lane change, curve lead, exit release, braking/acceleration, lane bias by speed and
// integral gain by speed. Names, units and order match openpilot/starpilot/flm/offroad_surface.py SONATA_EXTENSION.
const names = ['sonata_roll_gain', 'sonata_lane_change_gain', 'sonata_unwind_release', 'sonata_accel_coupling',
  ...[20, 35, 50, 65, 80].map(speed => `sonata_curve_lead_${speed}_mph`), ...[25, 45, 65, 80].map(speed => `sonata_lane_bias_${speed}_mph`),
  ...[10, 25, 45, 65, 80].map(speed => `sonata_integral_${speed}_mph`)]
assert.deepEqual(SONATA_EXTENSION_NAMES, names)
assert.deepEqual(SONATA_EXTENSION_GROUPS.flatMap(group => group.names), names, 'every new setting has a slider group')
assert(names.every(name => ROUTE_REVIEW_NAMES.includes(name)), 'findings for the new settings are reviewable')

assert.equal(dialPercent(.1, 'sonata_curve_lead_35_mph'), '20 ms')
assert.equal(dialPercent(.25, 'sonata_lane_bias_45_mph'), '10 cm')
assert.equal(dialPercent(.1, 'sonata_roll_gain'), '10 %')
assert.equal(recommendationText({ parameter: 'sonata_integral_45_mph', target: .1, baseline: 0, delta: .1 }),
  'suggested +20 % (from 0 %; change +20 %)')

// The saved and applied rows (18 entries, over the generic 16-item limit) survive the report check.
const values = names.map((name, index) => [name, index % 2 ? .01 : -.01])
const report = { version: 1, history: [], current: {
  fresh: true, ageSeconds: .1, enabled: true, status: "collecting", reason: "more_independent_eligible_tracking_required",
  progress: { samples: 140, blocks: 3, requiredBlocks: 6 }, fit: null, application: null,
  details: { "Completed drive analyzed": "00000018--aaaaaaaaaa", "Recorded steering observations": 140,
    'Saved Sonata extension': values, 'Actual Sonata extension': values } } }
const shown = trainingReportForDisplay(report)
assert.deepEqual(shown.omitted, [])
assert.deepEqual(shown.report.current.details['Actual Sonata extension'], values)
report.current.details['Actual Sonata extension'] = values.map(([name]) => [name, .3])
assert(trainingReportForDisplay(report).omitted.includes('Actual Sonata extension'), 'out-of-range values are refused')

const applied = routeAppliedValues({ current: { details: { 'Actual Sonata extension': values } } })
assert.equal(applied.sonata_lane_bias_25_mph, .01)  // index 9
assert.equal(applied.sonata_integral_80_mph, .01)  // index 17
assert.equal(applied.sonata_roll_gain, -.01)
console.log('Sonata extension settings: groups, units and report rows')

// Owner, Dec 11: one slider per effect on the Sonata. Every setting sits in exactly one group, and an older single
// setting a by-speed setting replaced keeps its slider only while it holds a non-default value.
{
  const { FlmPage } = await import('../web/js/flm.js')
  const { SONATA_SPEED_OWNED, SURFACE_NAMES } = await import('../web/js/flm-training-results.js')
  const page = (rows, savedValues = {}) => {
    const context = { ...FlmPage.data(), report: null, mode: 'local', unauthorized() {} }
    for (const [name, fn] of Object.entries(FlmPage.methods)) context[name] = fn.bind(context)
    for (const [name, fn] of Object.entries(FlmPage.computed)) if (name !== 'offroad') Object.defineProperty(context, name, { get: () => fn.call(context) })
    context.manualState = { status: 'ready', data: { rows }, error: '' }
    Object.defineProperty(context, 'offroad', { get: () => ({ savedValues, suggestions: [], heldBack: [], dropped: [], saved: false, configurationState: null }) })
    return context
  }
  const row = (coordinate, value = 0) => ({ id: 'torque:surface:' + coordinate, coordinate, value })
  const all = ROUTE_REVIEW_NAMES.map(name => row(name))
  const names = context => context.navigationGroups.flatMap(group => group.names)
  const sonata = page(all)
  assert.equal(names(sonata).length, new Set(names(sonata)).size, 'no setting is in two groups')
  for (const name of SONATA_SPEED_OWNED) assert(!names(sonata).includes(name), name)
  assert.deepEqual(names(sonata).sort(), ROUTE_REVIEW_NAMES.filter(name => !SONATA_SPEED_OWNED.includes(name)).sort())
  assert(names(sonata).includes('sonata_exit_left_35_mph') && names(sonata).includes('sonata_lane_bias_45_mph') && names(sonata).includes('ff_gain_left'))
  assert(!sonata.navigationGroups.some(group => group.id === 'speed'), 'a group left empty is not shown')
  assert.equal(new Set(sonata.navigationGroups.map(group => group.label)).size, sonata.navigationGroups.length)
  const kept = page(all.map(r => r.coordinate === 'unwind_taper_left' ? row('unwind_taper_left', .01) : r), { sonata_lane_bias: .05 })
  assert(names(kept).includes('unwind_taper_left') && names(kept).includes('sonata_lane_bias') && !names(kept).includes('unwind_taper_right'))
  assert(kept.replacedSetting('unwind_taper_left') && !kept.replacedSetting('ff_gain_left'))
  // Other controllers keep every original slider.
  const plain = page(SURFACE_NAMES.map(name => row(name)))
  assert.deepEqual([...names(plain)].filter(name => SURFACE_NAMES.includes(name)).sort(), [...SURFACE_NAMES].sort())
}
console.log('ok')
