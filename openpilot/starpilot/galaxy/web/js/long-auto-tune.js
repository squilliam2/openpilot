import { GxState } from "./state.js"
import { GxNotice } from "./notice.js"
import { PollTimer, connectionError } from "./polling.js"
import { requestJson } from "./startup.js"

const areas = [
  { key: "finish", title: "Final roll", unit: "m/s²", detail: "Peak deceleration below 1 m/s before a complete stop." },
  { key: "release", title: "Brake release", unit: "m/s³", detail: "How quickly deceleration eased near standstill. A higher value can feel abrupt." },
  { key: "braking", title: "Braking at speed", unit: "m/s²", detail: "Peak deceleration during sustained braking above 3 m/s." },
  { key: "lead", title: "Closing on a lead", unit: "m/s²", detail: "Braking events with a slower lead within 25 m.", option: "LeadApproachBuffer", label: "Approaching lead buffer" },
  { key: "gap", title: "Stopped gap", unit: "m", detail: "Estimated distance after both cars stopped. Gaps vary with the scene." },
  { key: "launch", title: "Lead departure", unit: "s", detail: "From the lead reaching 0.6 m/s to your car reaching 0.5 m/s.", option: "FasterLeadTakeoff", label: "Faster Takeoffs" },
]

export function comparison(profile, area) {
  const enabled = profile.options[area.option]
  if (typeof enabled !== "boolean") return "Setting unavailable in this recording."
  const state = enabled ? "On" : "Off"
  const other = profile.comparisons[area.option]
  const current = profile.metrics[area.key]
  if (!other || !current?.ready) return state + " in this group. Waiting for enough comparable drives with both settings."
  const alternate = enabled ? "Off" : "On"
  const result = state + " · " + current.typical.toFixed(2) + " " + area.unit +
    "   /   " + alternate + " · " + other.typical.toFixed(2) + " " + area.unit + " across " + other.drives + " other drives. "
  if (Math.abs(current.typical - other.typical) <= .1 * Math.max(current.typical, other.typical)) return result + "Similar results."
  return result + "Review " + (current.typical < other.typical ? state : alternate) +
    (area.key === "launch" ? " for shorter recorded delays." : " for lower recorded peaks.")
}

export const LongAutoTunePage = {
  components: { GxState, GxNotice },
  props: { mode: String, unauthorized: Function, go: Function },
  data: () => ({ areas, report: null, error: "", selected: "finish" }),
  computed: {
    profile() { return this.report?.profile },
    area() { return areas.find(a => a.key === this.selected) },
    prior() { return this.profile?.metrics[this.selected]?.priorBuild },
    options() { return areas.filter(a => a.option) },
    maximum() { return Math.max(.01, ...this.profile.history.map(r => r.metrics[this.selected]?.[1] || 0)) },
  },
  mounted() {
    this.poll = new PollTimer({ read: () => this.refresh(), interval: 15000 })
    this.start()
  },
  watch: { mode() { this.start() } },
  beforeUnmount() { this.stop() },
  methods: {
    comparison,
    start() {
      this.stop()
      this.report = null
      this.error = ""
      if (this.mode === "local") { this.poll.start(); this.refresh() }
    },
    stop() { this.poll.stop(); this.controller?.abort(); this.controller = null },
    async refresh() {
      if (this.controller || this.mode !== "local") return
      const controller = this.controller = new AbortController()
      try {
        const data = await requestJson("./api/flm/longitudinal", { request: { signal: controller.signal } })
        if (controller.signal.aborted) return
        if (!data || !("profile" in data)) throw new Error("Update Galaxy to read the longitudinal profile.")
        this.report = data
        this.error = ""
        if (!data.profile?.metrics[this.selected]) this.selected = Object.keys(data.profile?.metrics || {})[0] || "finish"
      } catch (error) {
        if (controller.signal.aborted) return
        this.report = null
        if (error.status === 401 || ["access_unavailable", "setup_required"].includes(error.code)) this.unauthorized()
        else this.error = connectionError(error)
      } finally {
        if (controller === this.controller) this.controller = null
      }
    },
    date(time) { return new Date(time * 1000).toLocaleString(undefined, { month: "short", day: "numeric", hour: "numeric", minute: "2-digit" }) },
    value(number) { return Number.isFinite(number) ? number.toFixed(2) : "—" },
  },
  template: `<div class="gx-view gx-tuner gx-long">
    <header class="gx-page-header gx-settings__header gx-tuner__heading"><div><h1>Long Auto Tune</h1>
      <p>Galaxy learns from local recordings while parked. You decide which settings to change.</p></div></header>
    <GxState v-if="mode !== 'local'">Connect to your device to see your drives.</GxState>
    <GxNotice v-else-if="error" tone="danger">{{ error }}</GxNotice>
    <GxState v-else-if="!report" loading>Loading your profile…</GxState>
    <template v-else>
      <GxNotice v-if="report.corrupt" tone="warn">Drive history could not be read.</GxNotice>
      <details v-if="report.failed" class="gx-card gx-tuner__section">
        <summary>{{ report.failed }} {{ report.failed === 1 ? 'recording' : 'recordings' }} unavailable in drive history</summary>
        <p class="gx-tuner__caption">This includes other builds. Usable drives still count toward your profile.</p>
        <p v-for="failure in report.failures" :key="failure.route" class="gx-tuner__caption">
          <strong>{{ failure.route }}</strong> · {{ failure.reason }} · {{ failure.retry ? 'Will retry while parked' : 'Waiting for the recording to change' }}
        </p>
        <p v-if="report.failures?.length && report.failed > report.failures.length">Showing the {{ report.failures.length }} most recent failures.</p>
      </details>
      <GxNotice v-if="report.running || report.pending" :busy="report.running">{{ report.running ? 'Analyzing recordings…' : 'Waiting for parked analysis.' }}</GxNotice>
      <GxState v-if="!profile" title="Waiting for longitudinal data">Your profile starts after Galaxy finds a recorded drive with active speed control and usable braking or lead measurements.</GxState>
      <template v-else>
        <section class="gx-card gx-tuner__section">
          <div class="gx-tuner__section-heading"><div><p class="gx-tuner__eyebrow">LEARNED BASELINE</p>
            <h3>{{ profile.vehicle.replaceAll('_', ' ') }}</h3></div><span class="gx-tuner__pill gx-pill">{{ profile.history.length }} matching drives · {{ profile.build.slice(0,8) }}</span></div>
          <p class="gx-tuner__caption">Select a measurement to compare drives. Each drive counts equally.</p>
          <div class="gx-long__metrics">
            <button v-for="a in areas" :key="a.key" type="button" :aria-pressed="selected === a.key" @click="selected = a.key">
              <span>{{ a.title }}</span><strong>{{ value(profile.metrics[a.key]?.typical) }} <small>{{ a.unit }}</small></strong>
              <small v-if="profile.metrics[a.key]">{{ profile.metrics[a.key].events }} events · {{ profile.metrics[a.key].drives }} drives</small>
              <small v-else>Waiting for samples</small>
            </button>
          </div>
          <h3>{{ area.title }}</h3><p class="gx-tuner__caption">{{ area.detail }}</p>
          <p v-if="profile.metrics[selected]?.previous != null" class="gx-long__summary">Last observed {{ value(profile.metrics[selected].latest) }} {{ area.unit }} · Earlier baseline {{ value(profile.metrics[selected].previous) }} {{ area.unit }}</p>
          <p v-if="prior" class="gx-long__summary">Earlier build {{ prior.build.slice(0, 8) }} had a baseline of {{ value(prior.typical) }} {{ area.unit }} over {{ prior.drives }} matching drives.</p>
          <div v-for="row in profile.history" :key="row.time" class="gx-long__row">
            <span>{{ date(row.time) }}<small v-if="row.partial"> · Partial</small></span>
            <div class="gx-tuner__analysis-track gx-progress"><span class="gx-progress__fill" :style="{width: 100 * (row.metrics[selected]?.[1] || 0) / maximum + '%'}"></span></div>
            <span>{{ value(row.metrics[selected]?.[1]) }} {{ area.unit }}</span>
          </div>
        </section>
        <section class="gx-card gx-tuner__section">
          <h3>Settings to review</h3>
          <p class="gx-tuner__caption">Comparisons need five events over at least two drives per setting. Differences up to 10% count as similar. Traffic and road conditions can affect the result.</p>
          <div v-for="a in options" :key="a.key" class="gx-long__summary"><strong>{{ a.label }}</strong><p>{{ comparison(profile, a) }}</p></div>
          <button class="gx-btn gx-btn--tonal" type="button" @click="go('/driving/profiles')">Review longitudinal profiles</button>
        </section>
        <details class="gx-tuner__disclosure gx-disclosure"><summary>How learning works</summary>
          <p>Galaxy uses the median for each drive, then the median across up to 20 drives with matching car, software build and recorded starting settings. Comparisons vary one recorded switch at a time.</p>
          <p>Partial drives contribute only readable segments. Pedal overrides, inactive speed control and signal gaps interrupt measurements. Ignored drives are excluded. Signals are estimates and cannot determine why braking was necessary.</p>
          <p>Learning never changes brake or accelerator commands. Review settings while parked.</p>
        </details>
      </template>
    </template>
  </div>`,
}
