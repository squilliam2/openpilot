import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { compile } from '../web/vendor/vue/vue.esm-browser.js'
import { ZeroGPage } from '../web/js/zerog.js'

const app = readFileSync(new URL('../web/js/app.js', import.meta.url), 'utf8')
assert.match(app, /<ZeroGPage [^>]*:mode="state.monitorMode"/)
const settings = readFileSync(new URL('../web/js/settings.js', import.meta.url), 'utf8')
assert.match(settings, /<ZeroGPage [^>]*:mode="mode"[^>]*settings-only/)
assert.equal(ZeroGPage.props.settingsOnly, Boolean)
assert.equal(ZeroGPage.props.mode, String)
assert.match(ZeroGPage.template, /v-if="mode !== 'local'"/)
assert.equal(typeof compile(ZeroGPage.template, { decodeEntities: value => value.replaceAll('&amp;', '&') }), 'function')
const original = globalThis.fetch
const documentDescriptor = Object.getOwnPropertyDescriptor(globalThis, 'document')
const colors = new Map()
const root = { dataset: {}, style: {
  setProperty(name, value) { colors.set(name, value) },
  removeProperty(name) { colors.delete(name) },
} }
const requests = []
let expired = 0
try {
  globalThis.document = { documentElement: root }
  globalThis.fetch = async (path, options) => {
    requests.push([path, options])
    return { ok: true, status: 200, json: async () => ({ parked: true, revision: 'known', installed: [], sources: [], accent: '#81D5ba' }) }
  }
  const page = { ...ZeroGPage.data(), ...ZeroGPage.methods, unauthorized() { expired++ } }
  page.state.parked = true
  for (const mode of ['sample', '', null, undefined, 'unknown']) {
    page.mode = mode
    assert.equal(ZeroGPage.computed.locked.call(page), true)
    await page.run()
    await page.run('refresh')
    assert.equal(requests.length, 0)
  }
  page.mode = 'local'
  await page.run()
  assert.equal(page.error, '')
  assert.equal(colors.get('--starboard-accent'), '#81D5ba')
  assert.equal(root.dataset.starboard, 'active')
  assert.equal(ZeroGPage.computed.locked.call(page), false)
  assert.equal(requests.length, 1)
  assert.equal(requests[0][0], './api/zerog')
  assert.equal(requests[0][1].credentials, 'same-origin')
  assert.equal(requests[0][1].cache, 'no-store')
  assert.equal(requests[0][1].method, undefined)
  await page.run('refresh')
  assert.equal(requests[1][1].method, 'POST')
  assert.deepEqual(JSON.parse(requests[1][1].body), { action: 'refresh', revision: 'known' })
  page.mode = 'sample'
  await page.run('refresh')
  assert.equal(requests.length, 2)
  page.mode = 'local'
  const pkg = { source: 'fixture', id: 'sample', settings: [{ id: 'show', type: 'toggle', default: true }], settingValues: { show: true } }
  page.settingsOnly = true
  page.state = { parked: true, revision: 'known', installed: [pkg], sources: [] }
  let saves = 0
  globalThis.fetch = async (path, options) => {
    saves++
    assert.equal(path, './api/zerog')
    assert.equal(options.method, 'POST')
    assert.deepEqual(JSON.parse(options.body), { action: 'setting', revision: 'known', source: 'fixture', id: 'sample', key: 'show', value: false })
    return { ok: true, status: 200, json: async () => ({ ...page.state, accent: 'invalid', installed: [{ ...pkg, settingValues: { show: false } }] }) }
  }
  Object.defineProperty(page, 'locked', { get: () => ZeroGPage.computed.locked.call(page) })
  for (const [mode, parked, safeMode, allowed] of [['sample', true, false, false], ['local', false, false, false],
    ['local', true, true, false], ['local', true, false, true]]) {
    page.mode = mode
    Object.assign(page.state, { parked, safeMode })
    assert.equal(await page.saveSetting(pkg, 0, 'Off'), allowed)
    assert.equal(saves, allowed ? 1 : 0)
  }
  assert.equal(page.error, '')
  assert.equal(colors.has('--starboard-accent'), false)
  assert.equal(root.dataset.starboard, undefined)
  globalThis.fetch = async () => ({ status: 401 })
  await page.run()
  assert.equal(expired, 1)
  assert.equal(page.busy, '')
} finally {
  globalThis.fetch = original
  if (documentDescriptor) Object.defineProperty(globalThis, 'document', documentDescriptor)
  else delete globalThis.document
}
