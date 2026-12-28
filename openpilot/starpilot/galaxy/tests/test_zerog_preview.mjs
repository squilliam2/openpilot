import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { compile } from '../web/vendor/vue/vue.esm-browser.js'
import { ZeroGPage } from '../web/js/zerog.js'

const app = readFileSync(new URL('../web/js/app.js', import.meta.url), 'utf8')
assert.match(app, /<ZeroGPage [^>]*:mode="state.monitorMode"/)
assert.match(ZeroGPage.template, /v-if="mode !== 'local'"/)
assert.equal(typeof compile(ZeroGPage.template, { decodeEntities: value => value.replaceAll('&amp;', '&') }), 'function')
const original = globalThis.fetch
const requests = []
let expired = 0
try {
  globalThis.fetch = async (path, options) => {
    requests.push([path, options])
    return { ok: true, status: 200, json: async () => ({ parked: true, revision: 'known', installed: [], sources: [] }) }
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
  globalThis.fetch = async () => ({ status: 401 })
  await page.run()
  assert.equal(expired, 1)
  assert.equal(page.busy, '')
} finally {
  globalThis.fetch = original
}
