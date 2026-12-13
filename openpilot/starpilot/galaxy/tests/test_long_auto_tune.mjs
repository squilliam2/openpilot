import assert from "node:assert/strict"
import { readFileSync } from "node:fs"
import { LongAutoTunePage, comparison } from "../web/js/long-auto-tune.js"

const app = readFileSync(new URL("../web/js/app.js", import.meta.url), "utf8")
assert(app.includes("route.path === '/tuning/longitudinal'"))
for (const file of ["flm", "driving"]) {
  assert(readFileSync(new URL("../web/js/" + file + ".js", import.meta.url), "utf8").includes("go('/tuning/longitudinal')"))
}

const page = { ...LongAutoTunePage.data(), ...LongAutoTunePage.methods, mode: "local" }
const launch = page.areas.find(a => a.key === "launch")
const profile = { options: { FasterLeadTakeoff: false }, comparisons: {}, metrics: { launch: { typical: 1.3, ready: true } } }
assert.match(comparison(profile, launch), /Waiting/)
profile.comparisons.FasterLeadTakeoff = { typical: 1.25, drives: 3 }
assert.match(comparison(profile, launch), /Similar/)
profile.comparisons.FasterLeadTakeoff.typical = .9
assert.match(comparison(profile, launch), /Review On/)

const original = globalThis.fetch
try {
  let calls = 0
  globalThis.fetch = async (url, options) => {
    assert.equal(url, "./api/flm/longitudinal")
    assert.equal(options.method || "GET", "GET")
    calls++
    return { ok: true, json: async () => ({ profile }) }
  }
  await page.refresh()
  assert.equal(page.selected, "launch")
  assert.equal(page.report.profile, profile)
  page.mode = "preview"
  await page.refresh()
  assert.equal(calls, 1)
  page.mode = "local"
  let expired = false
  page.unauthorized = () => { expired = true }
  globalThis.fetch = async () => ({ ok: false, status: 401, json: async () => ({}) })
  await page.refresh()
  assert(expired)
  assert.equal(page.report, null)
} finally {
  globalThis.fetch = original
}
