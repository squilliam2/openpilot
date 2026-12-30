// The actual FlmPage template, mounted without a browser: the rolling review warns that accepting restarts the
// parked review, the log download names the real failure, and a failed review is not announced as ready.
import assert from 'node:assert/strict'
import { createRenderer, nextTick, h } from '../web/vendor/vue/vue.esm-browser.js'
import { SURFACE_NAMES } from '../web/js/flm-training-results.js'
import { FlmPage } from '../web/js/flm.js'

globalThis.document = { hidden: false, addEventListener() {}, removeEventListener() {}, getElementById: () => null,
  body: { append() {} }, createElement: () => ({ click() {}, remove() {} }) }
let report = null, logs = null
globalThis.fetch = async url => {
  const respond = (body, status = 200) => ({ ok: status < 400, status, json: async () => structuredClone(body) })
  if (url.includes('/api/flm/training-results')) return respond(report)
  if (url.includes('/api/flm/logs/download')) return logs()
  return respond({ error: 'Not in this fixture' }, 503)
}
const node = (type, text = '') => ({ type, text, props: {}, style: {}, children: [], parent: null })
const renderer = createRenderer({
  createElement: type => node(type), createText: text => node('#text', text), createComment: () => node('#comment'),
  setText: (item, text) => { item.text = text }, setElementText: (item, text) => { item.children = [node('#text', text)] },
  patchProp: (item, key, before, after) => { item.props[key] = after },
  insert: (item, parent, anchor = null) => { item.parent = parent; const i = parent.children.indexOf(anchor); parent.children.splice(i < 0 ? parent.children.length : i, 0, item) },
  remove: item => { const i = item.parent?.children.indexOf(item); if (i >= 0) item.parent.children.splice(i, 1) },
  parentNode: item => item.parent, nextSibling: item => item.parent?.children[item.parent.children.indexOf(item) + 1] ?? null,
})
const text = item => item.type === '#text' ? item.text : item.children.map(text).join(' ')
const role = (item, name) => item.props?.['data-role'] === name ? item : item.children?.map(child => role(child, name)).find(Boolean)
const none = { render: () => null }, wrap = { render() { return h('div', this.$slots.default?.()) } }
const Page = { ...FlmPage, components: { ...FlmPage.components, WikiHelp: none, PlotsPage: none, FlmBackup: none, PlotGraph: none,
  GalaxySettingRow: none, GxState: wrap, GxNotice: wrap, GxDialog: wrap } }
const settle = async () => { for (let i = 0; i < 5; i++) { await new Promise(resolve => setTimeout(resolve, 2)); await nextTick() } }

const hash = 'a'.repeat(64), source = 'b'.repeat(64)
const fixture = (status, reason, extra = {}) => ({ version: 1, history: [], vehicle: 'HYUNDAI_SONATA_HYBRID',
  preference: { version: 1, valid: true, enabled: true, parked: true, vehicle: 'HYUNDAI_SONATA_HYBRID', controller: 'torque' },
  current: { fresh: true, ageSeconds: 0, enabled: true, status, reason, progress: { samples: 0, blocks: 0, requiredBlocks: 6 }, fit: null,
    application: { applied: false, reason: 'saved_configuration_is_not_current_application' }, details: {
      'Completed drive analyzed': '00000032', 'Recorded steering observations': 150064, 'Analysis decision': 'bounded_trial_configured_for_next_drive',
      'Recorded coordinate recommendations': [['friction_threshold_highway', .0191, .0239, 9, 'independent_support_for_frozen_training_profile'],
        ['turn_in_threshold_reduction_left', .12, .144, 9, 'training_candidate_not_independently_confirmed']],
      'Recorded suggestion assessments': [['friction_threshold_highway', hash, source], ['turn_in_threshold_reduction_left', hash, source]],
      'Overall review': [1, 1], 'Overall review coordinates': ['friction_threshold_highway:1:0:agreed', 'turn_in_threshold_reduction_left:1:0:agreed'],
      'Overall review routes': [['00000032', true]], 'Offroad assessment hash': hash, ...extra } } })

async function mount(value) {
  report = value
  const root = node('#root'), app = renderer.createApp(Page, { mode: 'local', unauthorized: () => {} })
  app.config.compilerOptions.decodeEntities = raw => raw.replaceAll('&amp;', '&')
  app.config.warnHandler = () => {}
  const vm = app.mount(root)
  await settle()
  return { vm, root, app }
}

// A rolling review during a 44-recording backlog: accepting writes the saved tune, which every review is keyed to.
{
  const { vm, root, app } = await mount(fixture('fitting', 'analyzing_last_completed_drive', {
    'Earlier analysis shown while updating': true, 'Parked analysis progress': ['reading', 8, 19], 'Parked recording queue': [11, 44] }))
  assert.equal(vm.rollingReview, true)
  assert.equal(vm.review.title, 'Suggestions so far')
  assert.match(text(role(root, 'accept-restarts-review')), /review your recordings again from the newest one/)
  const queue = text(role(root, 'rolling-review'))
  assert.match(queue, /Repeated finding/)
  assert.match(queue, /Possible change/, 'A weaker finding keeps its label next to the accept button')
  assert.doesNotMatch(queue, /checks each change before saving a trial/)
  vm.reviewFinding(vm.reviewQueue[0]); await settle()
  assert.match(text(role(root, 'accept-restarts-analysis')), /Recording 11 of 44/)
  app.unmount()
}
// A completed review has no running analysis to restart.
{
  const { vm, root, app } = await mount(fixture('collecting', 'bounded_trial_configured_for_next_drive'))
  assert.equal(vm.rollingReview, false)
  assert.equal(role(root, 'accept-restarts-review'), undefined)
  assert.match(text(role(root, 'reviewed-routes')), /^\s*1 drive reviewed/)
  // Log download failures: a device error is not reported as a Wi-Fi problem.
  vm.selectView('activity'); await settle()
  for (const [respond, expected] of [
    [async () => ({ ok: false, status: 503, json: async () => ({ error: 'FLM diagnostics unavailable' }) }), /device could not prepare the FLM logs: FLM diagnostics unavailable/],
    [async () => { throw new TypeError('Failed to fetch') }, /Check the device’s Wi-Fi/],
    [async () => { throw new DOMException('Galaxy took too long to respond', 'TimeoutError') }, /took too long/],
    [async () => ({ ok: true, status: 200, json: async () => ({ version: 1 }) }), /incomplete FLM logs/],
  ]) {
    logs = respond
    await vm.downloadLogs(); await settle()
    assert.match(vm.logError, expected)
    assert.match(text(role(root, 'log-error')), expected)
  }
  app.unmount()
}
// A failed review keeps the last completed findings: the page header must not call it ready.
{
  const { vm, app } = await mount(fixture('unavailable', 'Recorded drive could not be decoded'))
  assert.equal(vm.review.title, 'Drive review could not finish')
  assert.equal(vm.heroTitle, 'Drive review could not finish')
  assert.notEqual(vm.heroTitle, 'Drive review ready')
  app.unmount()
}
// A parked interruption is also reported as 'unavailable'. It keeps its waiting headline, not a failure.
{
  const { vm, app } = await mount(fixture('unavailable', 'waiting_for_vehicle_to_switch_off'))
  assert.equal(vm.heroTitle, 'Waiting to analyze your drive')
  assert.doesNotMatch(vm.heroDescription, /Download FLM logs/)
  app.unmount()
}
// A normal poll can supersede a proposal while its confirmation is still open.
for (const change of ['empty', 'target', 'source', 'unavailable', 'other']) {
  const full = fixture('collecting', 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application')
  const { vm, app } = await mount(full)
  vm.poller.stop()
  vm.reviewFinding(vm.reviewQueue[0])
  assert(vm.findingDraft)
  const draft = vm.findingDraft
  report = structuredClone(full)
  const details = report.current.details
  if (change === 'empty') {
    details['Recorded coordinate recommendations'] = []
    details['Recorded suggestion assessments'] = []
  } else if (change === 'target') details['Recorded coordinate recommendations'][0][2] = .024
  else if (change === 'source') details['Recorded suggestion assessments'][0][1] = 'd'.repeat(64)
  else if (change === 'unavailable') report.current.status = 'unavailable'
  else {
    details['Offroad assessment hash'] = 'd'.repeat(64)
    details['Recorded coordinate recommendations'][1][2] = .145
  }
  await vm.load()
  await settle()
  assert.equal(vm.findingDraft, change === 'other' ? draft : null)
  app.unmount()
}

// A successful poll may contain just a waiting state. Keep previous values as text within this page and setup.
{
  const names = SURFACE_NAMES.slice(0, 26)
  const full = fixture('collecting', 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application', {
    'Recorded coordinate recommendations': names.map(name => [name, 0, .01, 9, 'independent_support_for_frozen_training_profile']),
    'Recorded suggestion assessments': names.map(name => [name, hash, source]),
  })
  full.reviewScope = 'c'.repeat(32)
  full.savedHistory = { status: 'readable', historicalOnly: true, profiles: [] }
  full.preference.sonataController = true
  full.current.reviewController = 'sonata'
  const blank = { ...full, current: null }
  const blocked = { ...full, current: { ...full.current, status: 'collecting', reason: 'waiting_for_fresh_deviceState', details: {} } }
  const broken = structuredClone(full)
  broken.current.details['Recorded suggestion assessments'][0][1] = 'unreadable'
  const empty = structuredClone(full)
  empty.current.details['Recorded coordinate recommendations'] = []
  empty.current.details['Recorded suggestion assessments'] = []

  const { vm, root, app } = await mount(full)
  vm.poller.stop()
  const read = async value => { report = value; await vm.load(); await settle() }
  const prior = () => role(root, 'previous-suggestions')
  assert.equal(vm.reviewQueue.length, 26)
  vm.reviewFinding(vm.reviewQueue[0])
  assert(vm.findingDraft)
  for (const value of [blank, blocked, broken]) {
    await read(value)
    assert.equal(vm.reviewQueue.length, 0)
    assert.equal(vm.findingDraft, null)
    assert.equal(vm.canReviewFindings, false)
    assert.equal(vm.canAcceptFindings, false)
    assert.equal(vm.previousSuggestions.length, 26)
    assert.deepEqual(Object.keys(vm.previousSuggestions[0]), ['label', 'value'])
    assert.equal(vm.previousSuggestions[0].label, 'Right steering gain')
    assert.match(text(prior()), /26 earlier suggestions.*Read only/)
    assert(!text(prior()).includes('Accept finding'))
    assert.doesNotMatch(text(root), /nothing you need to do|\b0 findings|No new suggestions/)
  }
  await read(full)
  assert.equal(vm.reviewQueue.length, 26)
  assert(!prior())
  for (const value of [empty, { ...blank, reviewScope: 'd'.repeat(32) },
    { ...blank, reviewScope: undefined }, { ...blank, preference: { ...blank.preference, parked: false } },
    { ...blank, preference: { ...blank.preference, vehicle: 'OTHER' } }, { ...blank, preference: { ...blank.preference, sonataController: false } },
    { ...blocked, current: { ...blocked.current, reason: 'waiting_for_new_drive_after_acceptance' } }]) {
    await read(full); await read(value)
    assert(!prior())
    assert.equal(vm.previousSuggestions.length, 0)
  }
  await read(full)
  vm.acceptedFindings = [vm.reviewQueue[0]]
  await read(blank)
  assert(!prior())
  await read(full)
  await read(blank)
  const fetch = globalThis.fetch
  try {
    globalThis.fetch = async () => { throw new TypeError('offline') }
    await vm.load()
    assert.equal(vm.previousSuggestions.length, 26)
    assert.equal(vm.canReviewFindings, false)
    globalThis.fetch = async () => ({ ok: false, status: 401, json: async () => ({ error: 'Sign in' }) })
    await vm.load()
    assert.equal(vm.report, null)
    assert.equal(vm.previousSuggestions.length, 0)
  } finally { globalThis.fetch = fetch }
  app.unmount()
}
// A server restart can recover earlier per-drive suggestions without ever making them current proposals.
{
  const full = fixture('collecting', 'recorded_with_other_sonata_steering')
  full.preference.sonataController = true
  full.reviewScope = 'c'.repeat(32)
  full.savedHistory = { status: 'readable', historicalOnly: true, profiles: [] }
  const latest = 1750000000000, rows = SURFACE_NAMES.slice(0, 26).map(name => [name, .01, .012, 3, latest, false])
  const old = { kind: 'review', sameLaw: false, latest, drives: 2, partial: 1, rows }
  const history = { ...full, current: null, historicalReview: { version: 1, groups: [old] } }
  const { vm, root, app } = await mount(history)
  vm.poller.stop()
  const reload = async value => { report = value; await vm.load(); await settle() }
  const earlier = () => role(root, 'earlier-steering')
  assert.equal(vm.reviewQueue.length, 0)
  assert.equal(vm.canAcceptFindings, false)
  assert.equal(vm.findingDraft, null)
  assert.match(text(earlier()), /Earlier suggestions.*2 drives.*26 settings.*1 incomplete.*Review each value/)
  assert.match(text(earlier()), /Right steering gain.*1% → 1.2%/)
  assert.doesNotMatch(text(earlier()), /Accept finding/)
  assert(!role(root, 'rolling-review'))
  await reload({ ...full, historicalReview: history.historicalReview })
  assert.equal(vm.reviewQueue.length, 2)
  assert(earlier())
  await reload(history)
  assert(earlier())
  assert.equal(vm.reviewQueue.length, 0)
  assert.equal(vm.previousSuggestions.length, 2)
  await reload({ ...history, historicalReview: { version: 1, groups: [{ ...old, kind: 'measurement', rows: [] }] } })
  assert.match(text(earlier()), /Steering review.*No consistent change/)
  for (const group of [{ ...old, rows: [...rows, rows[0]] }, { ...old, sameLaw: true }, { ...old, rows: [['ff_gain_left', 0, .09, 1, latest, false]] },
    { ...old, rows: [['unknown', 0, .01, 1, latest, false]] }, { ...old, partial: 3 }, { ...old, application: true }]) {
    await reload({ ...history, historicalReview: { version: 1, groups: [group] } })
    assert(!earlier())
  }
  for (const value of [{ ...history, reviewScope: null }, { ...history, preference: { ...full.preference, parked: false } },
    { ...history, preference: { ...full.preference, sonataController: false } }, { ...history, vehicle: 'OTHER' }]) {
    await reload(value)
    assert(!earlier())
  }
  app.unmount()
}

// Restarted Galaxy may show the last verified same-setup review while waiting for a fresh status.
{
  const base = fixture('collecting', 'waiting_for_fresh_deviceState')
  base.preference.sonataController = true
  const waiting = { ...base, current: { ...base.current, details: {} }, reviewScope: 'd'.repeat(32),
    savedHistory: { status: 'readable', historicalOnly: true, profiles: [] },
    retainedReview: { version: 1, truncated: true, rows: SURFACE_NAMES.slice(0, 26).map(name => [name, 0, .002, 6]) } }
  const { vm, root, app } = await mount(waiting)
  vm.poller.stop()
  const prior = () => role(root, 'retained-suggestions')
  const reload = async value => { report = value; await vm.load(); await settle() }
  assert.match(text(prior()), /Last verified review.*26 suggestions.*Read only.*verified sections/)
  assert.equal(vm.canReviewFindings, false)
  assert.equal(vm.canAcceptFindings, false)
  assert.equal(vm.reviewQueue.length, 0)
  assert.equal(vm.findingDraft, null)
  assert.match(text(prior()), /Right steering gain.*0% → 0.2%/)
  assert.doesNotMatch(text(prior()), /Accept finding/)
  await reload({ ...waiting, current: null })
  assert(prior())
  for (const change of [{ reviewScope: undefined }, { current: base.current }, { retainedReview: { version: 1, rows: [['ff_gain_left', 0, 2, 1]] } },
    { preference: { ...base.preference, enabled: false } }, { current: { ...waiting.current, reason: 'waiting_for_new_drive_after_acceptance' } },
    { current: { ...waiting.current, details: { 'Recorded coordinate recommendations': [] } } }]) {
    await reload({ ...waiting, ...change })
    assert(!prior())
  }
  app.unmount()
}

// Reading older history cannot suspend a currently verified actionable review.
{
  const prior = fixture('fitting', 'analyzing_last_completed_drive', {
    'Earlier analysis shown while updating': true, 'Parked analysis progress': ['reading', 8, 19],
    'Parked recording queue': [11, 44], 'Historical observation only': true })
  const { vm, root, app } = await mount(prior)
  assert.equal(vm.analysisProgress.label, 'Reviewing an older recording')
  assert.match(vm.analysisProgress.detail, /Recording 11 of 44.*8 of 19.*History only/)
  assert(role(root, 'rolling-review'))
  assert.equal(vm.reviewQueue.length, 2)
  app.unmount()
}

// Replay counts and outcomes from recordings 51 and 55, without personal identifiers.
for (const [observations, checked, total] of [[41448, 7, 8], [143454, 24, 25]]) {
  const reason = 'recorded_with_other_sonata_steering'
  const value = fixture('collecting', reason, {
    'Analysis decision': reason, 'Recorded steering observations': observations, 'Drive analysis is partial': true,
    'Partial drive segments': [checked, total], 'Final log segment truncated': true,
    'Recorded coordinate recommendations': [], 'Recorded suggestion assessments': [],
    'Overall review': [1, 0], 'Overall review coordinates': [], 'Overall review routes': [['00000032', false]],
  })
  value.preference.sonataController = true
  const { vm, root, app } = await mount(value)
  assert.equal(vm.review.count, 0)
  assert.equal(vm.reviewQueue.length, 0)
  assert.equal(vm.heroTitle, 'Sonata steering history')
  const card = item => item.props?.['aria-label'] === 'Drive review' ? item : item.children?.map(card).find(Boolean)
  const visible = text(card(root))
  assert(visible.includes('reviewed ' + checked + ' of ' + total + ' sections'))
  assert.match(visible, /Sonata steering history.*steering code has changed.*Review available values below/)
  assert.doesNotMatch(visible, /recorded_with_other|nothing you need to do|Accept finding/)
  app.unmount()
}

for (const [reason, title] of [
  ['review_controller_changed', 'Steering setup changed'], ['review_steering_settings_changed', 'Steering settings changed'],
  ['review_vehicle_changed', 'Different vehicle'], ['review_parked_configuration_unavailable', 'Steering setup unverified'],
  ['vehicle_identity_unavailable', 'Vehicle identity unverified'],
]) {
  const { vm, root, app } = await mount(fixture('collecting', reason, {
    'Analysis decision': reason, 'Recorded coordinate recommendations': [], 'Recorded suggestion assessments': [],
  }))
  assert.equal(vm.review.title, title)
  assert(text(root).includes(title))
  assert.doesNotMatch(vm.review.description, /nothing you need to do|review_|identity_unavailable/)
  app.unmount()
}


// Drive history keeps repeated settings, a day boundary and a drive with no change.
{
  const full = fixture('fitting', 'analyzing_last_completed_drive', {
    'Parked analysis progress': ['reading', 2, 5], 'Parked recording queue': [4, 8], 'Older recordings available': 15 })
  full.preference.sonataController = true
  full.reviewScope = 'f'.repeat(32)
  full.savedHistory = { status: 'readable', historicalOnly: true, profiles: [] }
  const end = new Date(2026, 11, 24, 2, 30).getTime()
  const drives = Array.from({ length: 37 }, (_, i) => {
    const time = end - 86400000 * i
    return [time, time - 18000000, 'measurement', false, true, i === 1 ? [] : [['ff_gain_left', 0, .01, i + 2]]]
  })
  const { vm, root, app } = await mount({ ...full, steeringDrives: drives })
  vm.poller.stop()
  assert.match(vm.analysisProgress.detail, /Recording 4 of 8.*15 older recordings/)
  assert.equal(vm.visibleDrives.length, 32)
  const history = () => role(root, 'steering-drives')
  assert.match(text(history()), /Showing 32 of 37.*Right steering gain.*No consistent change/)
  assert.doesNotMatch(text(history()), /Accept finding/)
  vm.historyLimit += 32
  assert.equal(vm.visibleDrives.length, 37)
  vm.historyFrom = '2026-12-23'
  assert.equal(vm.visibleDrives.length, 2)
  for (const bad of [[...drives].reverse(), [[end, end + 1, 'measurement', true, false, []]],
    [[end, end, 'review', true, false, drives[0][5]]], [[end, end, 'measurement', true, false, [['unknown', 0, .01, 3]]]]]) {
    report = { ...full, steeringDrives: bad }
    await vm.load()
    await settle()
    assert(!history())
  }
  app.unmount()
}

// A real SettingsFeed preview must not confirm an archived value, even while
// the original controller's report is unavailable. Match the physical side.
{
  const full = fixture('fitting', 'analyzing_last_completed_drive')
  full.current = null
  full.preference.sonataController = true
  full.reviewScope = 'f'.repeat(32)
  full.savedHistory = { status: 'readable', historicalOnly: true, profiles: [] }
  const end = new Date(2026, 11, 24, 2, 30).getTime()
  const sample = ['unwind_taper_left', .0675, .07725, 4]
  full.steeringDrives = [[end, end - 18000000, 'measurement', false, true, [sample]]]
  full.historicalReview = { version: 1, groups: [{ kind: 'measurement', sameLaw: false, latest: end,
    drives: 1, partial: 1, rows: [[...sample, end, true]] }] }
  const { vm, root, app } = await mount(full)
  vm.poller.stop()
  const page = { view: 'saved-view', parked: true, page: 'tuning', rows: [
    { coordinate: 'unwind_taper_right', displayCoordinate: 'unwind_taper_left', value: '4.0000' },
    { coordinate: sample[0], displayCoordinate: 'unwind_taper_right', value: '6.7500', step: .25, minimum: -15, maximum: 15,
      unit: '%', available: true, action: true, learningEligible: true, coordinateLocked: false }] }
  let previews = 0, saves = 0
  vm.manualFeed.fetcher = async (url, options) => {
    const response = body => ({ ok: true, status: 200, json: async () => structuredClone(body) })
    if (url.includes('pages/tuning')) return response(page)
    const body = JSON.parse(options.body)
    if (url.endsWith('/preview')) {
      assert.deepEqual(body, { view: page.view, row: 1, value: 7.75 })
      previews++
      return response({ intent: 'preview-id', proposed: '7.75' })
    }
    assert(url.endsWith('/confirm'))
    assert.deepEqual(body, { intent: 'preview-id', confirmed: true, page: 'tuning' })
    saves++
    page.rows[1].value = '7.7500'
    // A pre-save poll can still be in flight when the device confirms.
    const old = structuredClone(report)
    const read = globalThis.fetch
    globalThis.fetch = async () => {
      await new Promise(resolve => setTimeout(resolve, 20))
      return response(old)
    }
    vm.load()
    globalThis.fetch = read
    report.reviewScope = 'b'.repeat(32)
    return response({ saved: true, page })
  }
  const review = async (grouped = false) => {
    report = structuredClone(full)
    await vm.load()
    vm.selectView('overview')
    const drive = (grouped ? vm.reviewHistory : vm.visibleDrives)[0]
    await vm.reviewHistoryValue(drive, drive.rows[0], grouped)
    await nextTick()
  }
  await review()
  assert.equal(previews, 1, vm.historyDraft?.error)
  assert.equal(saves, 0)
  assert.match(text(root), /Steering code changed.*6.75%.*7.725%.*7.75%/s)
  vm.cancelHistory()
  assert.equal(vm.manualState.pending, null)
  assert.equal(saves, 0)
  for (const change of [() => { report.preference.parked = false }, () => { report.reviewScope = 'a'.repeat(32) },
    () => { report.steeringDrives = [] }, () => { vm.manualState.data.rows[1].value = '6.5000' },
    () => { vm.manualState.data.rows[1].coordinateLocked = true }, () => { vm.manualState.data.rows[1].displayCoordinate = sample[0] }]) {
    await review()
    assert(vm.historyDraft.intent)
    change()
    await vm.saveHistory()
    assert(vm.historyDraft.error)
    assert.equal(saves, 0)
    vm.cancelHistory()
  }
  vm.now = vm.receivedAt + 5000
  assert(!vm.choiceLive)
  const old = vm.reviewHistory[0]
  await vm.reviewHistoryValue(old, old.rows[0], true)
  assert(vm.historyDraft.intent, vm.historyDraft.error)
  assert.equal(vm.view, 'overview')
  assert.equal(vm.choiceLive, true)
  await Promise.all([vm.saveHistory(), vm.saveHistory()])
  assert.equal(saves, 1)
  assert.equal(vm.historyResult.ok, true)
  assert.match(vm.historyResult.message, /saved value confirmed at 7.75%/)
  assert.equal(vm.report.reviewScope, 'b'.repeat(32))
  assert.equal(vm.historyResult.source, vm.reviewHistory[0].source)
  assert.notEqual(vm.historyResult.source, old.source)
  assert.equal(vm.view, 'overview')
  assert.equal(vm.manualFeed.active, false)
  assert.equal(vm.acceptedFindings.length, 0)
  await review()
  assert.match(vm.historyDraft.error, /already has/)
  assert.equal(saves, 1)
  app.unmount()
}

// Four checks in the Dec 28 Sonata summary. A review opens the real SettingsFeed
// preview. Only a second click can confirm the dial, and each save changes the view.
{
  const full = fixture('fitting', 'analyzing_last_completed_drive')
  full.current = null
  full.preference.sonataController = true
  full.savedHistory = { status: 'readable', historicalOnly: true, profiles: [] }
  full.reviewScope = 'f'.repeat(32)
  const end = new Date(2026, 11, 28, 17).getTime()
  // Recorded coordinates use the opposite convention from the physical steering labels.
  const cases = [
    ['unwind_taper_left', 'Right unwind taper', 6.75, 7.75, 11, 7.75],
    ['ff_gain_right', 'Left steering gain', 8.981638, 12.981638, 3, 13],
    ['turn_in_boost_right', 'Left turn-in boost', 8.725, 9.225, 4, 9.25],
    ['unwind_taper_right', 'Left unwind taper', 6.25, 6.75, 4, 6.75],
  ]
  full.historicalReview = { version: 1, groups: [{ kind: 'measurement', sameLaw: false, latest: end, drives: 7, partial: 7,
    rows: cases.map(([name, , base, target, count]) => [name, base / 100, target / 100, count, end, true]) }] }
  const dialog = Page.components.GxDialog
  Page.components.GxDialog = { render() { return h('div', [...this.$slots.default(), ...this.$slots.actions()]) } }
  const { vm, root, app } = await mount(full)
  vm.poller.stop()
  const page = { view: 'view-0', parked: true, page: 'tuning', rows: [
    ['ff_gain_left', 'ff_gain_right', 1, -25], ['ff_gain_right', 'ff_gain_left', 8.981638, -25],
    ['turn_in_boost_left', 'turn_in_boost_right', 2, -10], ['turn_in_boost_right', 'turn_in_boost_left', 8.725, -10],
    ['unwind_taper_left', 'unwind_taper_right', 6.75, 0], ['unwind_taper_right', 'unwind_taper_left', 6.25, 0],
  ].map(([coordinate, displayCoordinate, value, minimum]) => ({ coordinate, displayCoordinate, value: value.toFixed(4),
    unit: '%', minimum, maximum: 25, step: .25, action: true, available: true, coordinateLocked: false, learningEligible: true })) }
  const previews = [], saves = []
  vm.manualFeed.fetcher = async (url, options) => {
    const response = body => ({ ok: true, status: 200, json: async () => structuredClone(body) })
    if (url.includes('pages/tuning')) return response(page)
    const body = JSON.parse(options.body)
    if (url.endsWith('/preview')) {
      previews.push(body)
      return response({ intent: 'intent-' + previews.length, proposed: String(body.value) })
    }
    assert(url.endsWith('/confirm'))
    saves.push(body)
    const preview = previews.at(-1)
    page.rows[preview.row].value = preview.value.toFixed(4)
    page.view = 'view-' + saves.length
    // Each settings write retires the display token, even on this same controller.
    report.reviewScope = String(saves.length).repeat(32)
    return response({ saved: true, page })
  }
  const buttons = item => item.type === 'button' ? [item] : item.children.flatMap(buttons)
  for (const [i, [name, label, , target, count, expected]] of cases.entries()) {
    await vm.selectView('overview')
    await settle()
    const group = role(root, 'earlier-steering')
    assert(group)
    assert.match(text(group), /7 incomplete/)
    const row = vm.reviewHistory[0].rows[i]
    assert.deepEqual([row.name, row.label, row.windows], [name, label, count])
    const review = buttons(group).filter(button => /^Review( value)?$/.test(text(button).trim()))[i]
    assert(review && !review.props.disabled)
    await review.props.onClick()
    await settle()
    assert.equal(vm.historyDraft?.label, label)
    assert.equal(vm.historyDraft?.setting?.recorded, target, vm.historyDraft?.error)
    assert.equal(previews.length, i + 1)
    assert.deepEqual(previews[i], { view: 'view-' + i, row: [4, 1, 3, 5][i], value: expected })
    assert.equal(saves.length, i)
    const accept = buttons(root).find(button => text(button).trim() === 'Accept value')
    assert(accept && !accept.props.disabled)
    await accept.props.onClick()
    await settle()
    assert.equal(saves.length, i + 1, vm.historyDraft?.error)
    assert.deepEqual(saves[i], { intent: 'intent-' + (i + 1), confirmed: true, page: 'tuning' })
    assert.equal(vm.historyDraft, null)
    assert.equal(vm.acceptedFindings.length, 0)
    assert.equal(vm.historyResult.ok, true)
    assert.equal(vm.report.reviewScope, report.reviewScope)
    assert.equal(vm.historyResult.source, vm.reviewHistory[0].source)
    if (i === cases.length - 1) {
      await vm.load()
      await nextTick()
      assert.equal(vm.historyResult?.ok, true)
    }
    assert.equal(vm.manualWrite.values[0], expected)
    assert.equal(vm.view, "overview")
    assert.equal(vm.manualFeed.active, false)
  }
  assert.deepEqual(page.rows.map(row => Number(row.value)), [1, 13, 2, 9.25, 7.75, 6.75])
  app.unmount()
  Page.components.GxDialog = dialog
}

console.log("FLM rolling review, history, parked previews and readback passed")
process.exit(0)
