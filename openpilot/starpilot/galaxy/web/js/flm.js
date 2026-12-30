import { WikiHelp } from './wiki-help.js'
import { GxState } from "./state.js"
import { GxNotice } from "./notice.js"
import { GxDialog } from "./dialog.js"
import { SettingsFeed, settingsBusy } from "./settings.js"
import { GalaxySettingRow, settingControl, numericBounds, snapNumeric } from "./galaxy-setting-row.js"
import { PollTimer, connectionError } from "./polling.js"
import { requestJson } from "./startup.js"
import { bluetoothConnection } from "./bluetooth-notice.js"
import { FlmBackup } from './flm-backup.js'
import { PlotGraph, PlotsPage, chartGeometry } from "./plots.js"
import { trainingReportForDisplay, readable, detailText, surfaceRows, coordinateText, trackingView, measurementText, validTrackingValues, trackingPlotView, sourceSeconds, validLearningPreference, SURFACE_GROUPS, tunerStatus, learningReason, sourceCaptureCounts, historyTitle, offroadView, FRICTION_NAMES, offroadCoordinateEvidence, recommendationText } from "./flm-training-results.js"

import { reviewModel, displayCoordinate, manualDisplayCoordinate, dialPercent, ideaStatus, ideaExplanation, ideaValue, ideaHeading, curvePointLabel, ideaDetails, coordinateStatus } from "./flm-review.js"
import { archivedDrives, steeringDrives, retainedRows, parkedAnalysisProgress, UNSUPPORTED_TRAINING_REPORT } from './flm-training-results.js'

const VIEWS = ["overview", "tune", "activity", "plots"]
const GROUP_DESCRIPTIONS = {
  balance: 'How steering response differs between left and right curves.',
  center: 'Small steering corrections while travelling straight.',
  low: 'Steering support in tight, slower turns.',
  entry: 'How steering starts a turn.',
  exit: 'How steering settles as a turn ends.',
  speed: 'Choose the speed ranges for changes at the start and end of a curve.',
}
const PARAMETER_LABELS = {
  friction_threshold_crawl: "Crawl friction threshold", friction_threshold_low: "Low-speed friction threshold",
  friction_threshold_mid: "Mid-speed friction threshold", friction_threshold_fast: "Fast friction threshold", friction_threshold_highway: "Highway friction threshold",
  ff_gain_left: "Left steering gain", ff_gain_right: "Right steering gain",
  turn_in_boost_left: "Left turn-in boost", turn_in_boost_right: "Right turn-in boost",
  unwind_taper_left: "Left unwind taper", unwind_taper_right: "Right unwind taper",
  center_taper_max: "Center taper", highway_center_taper_max: "Highway center taper",
  center_deadband_crawl_deg: "Crawl center deadband", center_deadband_low_deg: "Low-speed center deadband",
  center_deadband_mid_deg: "Mid-speed center deadband", center_deadband_fast_deg: "Fast center deadband",
  center_deadband_highway_deg: "Highway center deadband",
  turn_in_threshold_reduction_left: "Left turn-in threshold", turn_in_threshold_reduction_right: "Right turn-in threshold",
  unwind_threshold_increase_left: "Left unwind threshold", unwind_threshold_increase_right: "Right unwind threshold",
  crawl_turn_in_ff_boost_left: "Left crawl turn-in boost", crawl_turn_in_ff_boost_right: "Right crawl turn-in boost",
  low_speed_angle_assist_max_torque: "Low-speed angle assistance",
  curvy_speed_min: "Unwind range · lower speed", curvy_speed_max: "Unwind range · upper speed",
  curvy_turn_in_trim_speed_min: "Turn-in range · lower speed", curvy_turn_in_trim_speed_max: "Turn-in range · upper speed",
  curvy_turn_in_trim_left: "Left turn-in trim", curvy_turn_in_trim_right: "Right turn-in trim",
  curvy_unwind_floor_relief_left: "Left unwind floor relief", curvy_unwind_floor_relief_right: "Right unwind floor relief",
  curvy_unwind_extra_reduction_left: "Left extra unwind relief", curvy_unwind_extra_reduction_right: "Right extra unwind relief",
}

// A completed review can outlive the selected controller. The recorded mode
// governs its side labels. Manual dials and saved profiles have their own sources.
function reviewPreference(page) {
  const mode = page.current?.reviewController
  const pref = page.preference
  if (mode === undefined) return pref
  if (!pref?.valid || pref.vehicle !== 'HYUNDAI_SONATA_HYBRID' || !['sonata', 'standard', 'starpilot'].includes(mode))
    return { directionUnknown: true }
  return { ...pref, controller: 'torque', sonataController: mode === 'sonata' }
}

function reviewChanged(page) {
  const p = reviewPreference(page)
  return p?.directionUnknown || (p?.sonataController === true) !== (page.preference?.sonataController === true)
}

function currentFinding(page, draft) {
  const row = page.review.findings.find(item => !item.blockedByLimit && item.parameter === draft.parameter && item.target === draft.target)
  return row && (row.assessment || page.current?.details?.['Offroad assessment hash']) === draft.assessment ? row : null
}

function suggestionsOmitted(omitted) {
  return omitted.some(key => ['Report details', 'Recorded coordinate recommendations', 'Recorded route suggestions',
    'Recorded suggestion sources', 'Recorded suggestion assessments'].includes(key))
}

// Keep only formatted text when a parked report disappears between polls. Never put it into the live queue,
// settings or acceptance flow. A new completed review (including an empty list) replaces the old display.
function previousSuggestions(page, report, complete) {
  const scope = report.reviewScope, pref = report.preference
  if (complete || typeof scope !== 'string' || !/^[0-9a-f]{32}$/.test(scope) || scope !== page.report?.reviewScope ||
      !pref?.valid || !pref.enabled || !pref.parked || pref.controller !== 'torque' || pref.vehicle !== page.preference?.vehicle ||
      pref.sonataController !== page.preference?.sonataController || report.savedHistory?.status !== 'readable' ||
      report.current?.reason === 'waiting_for_new_drive_after_acceptance' || report.current?.reason === 'vehicle_identity_unavailable' ||
      report.current?.details?.['Settings waiting for a new drive'] || report.current?.details?.['Recorded vehicle identity'] === 'unavailable' ||
      (report.vehicle && report.vehicle !== pref.vehicle) || reviewChanged(report)) return []
  if (!page.reviewQueue.length) return page.previousSuggestions
  if (reviewChanged(page) || page.current?.reason === 'vehicle_identity_unavailable' ||
      page.current?.details?.['Recorded vehicle identity'] === 'unavailable' || page.findingBusy || page.acceptedFindings.length) return []
  return page.reviewQueue.filter(row => !page.findingAccepted(row)).map(row => ({
    label: page.parameterLabel(row.parameter), value: ideaValue(row),
  }))
}

// A settings save changes the review scope. The record alone can keep the
// same row open and show a receipt, but never authorizes a preview or a save.
function historyIdentity(scope, ...record) {
  return { source: JSON.stringify([scope, ...record]), record: JSON.stringify(record) }
}

function unknownSide(name, preference) {
  return preference?.directionUnknown && /_(left|right)$/.test(name)
}

export const FlmPage = {
  name: "FlmPage",
  components: { WikiHelp, GxState, GxNotice, GxDialog, PlotGraph, PlotsPage, GalaxySettingRow, FlmBackup },
  props: { initialView: { type: String, default: "overview" }, mode: { type: String, required: true }, unauthorized: { type: Function, required: true },
    go: { type: Function, default: path => { window.location.hash = path } } },
  data: () => ({ report: null, reportDetailsOmitted: false, reportOmitted: [], error: "", loading: false, request: null, receivedAt: 0, now: 0, bluetooth: bluetoothConnection(),
    historyDraft: null, historyBusy: false, historyResult: null,
    manualState: { status: "idle", data: null, pending: null, error: "" }, manualResetRequested: false, manualWrite: null,
    logBusy: false, logError: '', logNotice: '', logRequest: null, receivedReportAt: null,
    findingDraft: null, findingBusy: false, findingPhase: '', findingError: '', findingNotice: '', acceptedFindings: [], previousSuggestions: [], reportRead: null,
    historyFrom: '', historyLimit: 32, headerOffset: 88, view: "overview", group: "balance", showAllHistory: false, groups: SURFACE_GROUPS }),
  watch: {
    'report.reviewScope'() { this.historyResult = null; this.historyFrom = ''; this.historyLimit = 32 },
    'steeringArchive.length'(count) { if (!count) { this.historyFrom = ''; this.historyLimit = 32 } },
    initialView(view) { this.selectView(view) }, mode() {
      this.cancelHistory()
      this.request?.abort()
      this.report = null
      this.previousSuggestions = []
      this.clearFindingReview()
      this.syncManualControls()
    },
    'manualState.error'(error, previous) {
      if (error) this.$nextTick(() => {
        const notice = this.$el.querySelector('.gx-tuner__manual-error')
        this.revealSection(notice, true)
      })
      else if (previous && this.manualWrite?.status === 'checked') this.$nextTick(() => this.revealSection(this.$el.querySelector('.gx-tuner__manual-readback'), true))
    },
  },
  mounted() {
    this.activePage = true
    const appbar = this.$el?.closest?.('.gx-app')?.querySelector('.gx-appbar')
    if (appbar) {
      const measure = () => { this.headerOffset = Math.ceil(appbar.getBoundingClientRect().bottom) + 8 }
      measure()
      if (typeof ResizeObserver !== 'undefined') { this.headerObserver = new ResizeObserver(measure); this.headerObserver.observe(appbar) }
    }
    this.manualFeed = new SettingsFeed({ publish: update => this.publishManual(update), unauthorized: this.unauthorized })
    this.selectView(this.initialView)
    this.poller = new PollTimer({ read: () => this.load(), interval: 1000 })
    this.visibility = () => {
      this.now = Date.now()
      if (document.hidden) this.request?.abort()
      else this.load()
    }
    document.addEventListener("visibilitychange", this.visibility)
    if (this.mode === "local") { this.poller.start(); this.load() }
  },
  beforeUnmount() {
    this.headerObserver?.disconnect()
    this.logRequest?.abort()
    this.activePage = false; this.manualFeed?.stop(); clearTimeout(this.freshnessTimer); this.poller?.stop(); this.request?.abort(); this.request = null
    document.removeEventListener("visibilitychange", this.visibility)
  },
  computed: {
    reviewDirectionNote() {
      if (reviewPreference(this)?.directionUnknown) return 'This drive’s steering controller could not be verified. Review a drive made with the current setup to confirm the direction.'
      return reviewChanged(this) ? 'These directions describe the controller used for this drive. Review a drive with the selected controller before accepting a change.' : ''
    },
    reviewIncomplete() { return suggestionsOmitted(this.reportOmitted) },
    canReviewFindings() { return !!this.current && !this.retainedSuggestions?.length && this.current.status !== 'unavailable' && !this.previousSuggestions?.length &&
      !this.reviewIncomplete && !reviewChanged(this) && !this.error && this.current?.reason !== 'vehicle_identity_unavailable' &&
      this.current?.details?.['Recorded vehicle identity'] !== 'unavailable' && this.mode === 'local' &&
      this.preference?.valid === true && this.preference.enabled === true &&
      this.preference.parked === true && this.preference.controller === 'torque' && !this.manualBusy },
    canAcceptFindings() { return this.canReviewFindings && this.reportFresh && this.choiceLive && !this.error },
    analysisProgress() { return parkedAnalysisProgress(this.report) },
    rollingReview() { return !!(this.analysisProgress && this.offroad?.retained && this.offroad.overall) },
    retainedSuggestions() {
      if (this.mode !== 'local' || this.error || this.reviewIncomplete || this.findingBusy || this.acceptedFindings.length) return []
      return retainedRows(this.report).map(([name, baseline, target]) => {
        const coordinate = displayCoordinate(name, this.preference, { sonataController: true })
        return { label: PARAMETER_LABELS[coordinate] || readable(coordinate), value: dialPercent(baseline) + ' → ' + dialPercent(target) }
      })
    },
    FRICTION_NAMES() { return FRICTION_NAMES },
    steeringArchive() {
      return this.mode === 'local' && !this.error ? steeringDrives(this.report) : []
    },
    datedDrives() {
      const since = this.historyFrom ? new Date(this.historyFrom + 'T00:00:00').getTime() : 0
      return this.steeringArchive.filter(drive => drive[0] >= since)
    },
    visibleDrives() {
      const format = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })
      return this.datedDrives.slice(0, this.historyLimit).map(([end, start, kind, sameLaw, partial, rows], index) => ({
        ...historyIdentity(this.report.reviewScope, end, start, kind, sameLaw, partial, rows),
        key: [end, start, kind, index].join('-'),
        date: start === end ? format.format(end) : format.formatRange(start, end),
        title: kind === 'review' ? 'Saved suggestions' : 'Drive measurements', sameLaw, partial,
        rows: rows.map(([name, base, target, windows]) => {
          const coordinate = displayCoordinate(name, this.preference, { sonataController: true })
          return { name, coordinate, target, label: PARAMETER_LABELS[coordinate] || readable(coordinate), windows,
            value: dialPercent(base) + ' → ' + dialPercent(target) }
        }),
      }))
    },
    reviewHistory() {
      if (this.mode !== 'local' || this.error) return []
      const date = stamp => new Date(stamp).toLocaleDateString(undefined, { month: 'short', day: 'numeric', year: 'numeric' })
      return archivedDrives(this.report).map((group, index) => ({
        ...historyIdentity(this.report.reviewScope, group),
        ...group, date: date(group.latest), key: [group.kind, group.latest, index].join('-'),
        title: group.kind === 'review' ? 'Earlier suggestions' : 'Steering review',
        rows: group.rows.map(([name, base, target, windows, time, partial]) => {
          const coordinate = displayCoordinate(name, this.preference, { sonataController: true })
          return { name, coordinate, target, label: PARAMETER_LABELS[coordinate] || readable(coordinate), windows, date: date(time), partial,
            value: dialPercent(base) + ' → ' + dialPercent(target) }
        }),
      }))
    },
    reviewQueue() {
      const votes = new Map((this.offroad?.overall?.coordinates || []).map(row => [row.parameter, row]))
      return this.review.findings.filter(idea => !idea.blockedByLimit && Number.isFinite(idea.target) && idea.assessment &&
        idea.kind !== 'earlier').map(idea => {
          const vote = votes.get(idea.parameter)
          const support = vote?.agreed ? (idea.target > idea.baseline ? vote.up : vote.down) : 0
          return { ...idea, support }
        })
    },
    manualRows() { return (this.manualState.data?.rows || []).map((row, index) => ({ row, index })).filter(({ row }) => this.selectedGroup.names.includes(row.coordinate)) },
    savedSettings() {
      const own = (this.manualState.data?.rows || []).flatMap(row => {
        const status = coordinateStatus(row)
        if (!status) return []
        const value = row.coordinateLocked ? Number(row.value) / 100 : row.acceptedFindingValue
        return [{ parameter: row.coordinate, label: this.manualLabel(row), value, locked: row.coordinateLocked === true, status }]
      })
      const automatic = this.review.saved.filter(row => !own.some(setting => setting.parameter === row.parameter && setting.locked))
      // Accepting a finding also copies the existing learned values into the saved manual document.
      const personal = own.filter(row => !automatic.some(saved => saved.parameter === row.parameter &&
        saved.value === row.value && row.label === this.parameterLabel(saved.parameter)))
      return { automatic, personal }
    },
    manualActions() { return (this.manualState.data?.rows || []).map((row, index) => ({ row, index })).filter(({ row }) => row.confirm) },
    manualBusy() { return settingsBusy(this.manualState) },
    manualErrorText() { return this.manualWrite?.status === 'unconfirmed' ? 'Could not confirm this change was saved. Reconnecting to check the saved values.' : this.manualState.error },
    manualReadbackText() {
      if (this.manualWrite?.status !== 'checked') return ''
      const { requests, values } = this.manualWrite
      if (requests.length === 1) {
        const [, target, unit, label] = requests[0], value = values[0]
        return value === target ? `${label}: saved value confirmed at ${value}${unit || ''}.` :
          `${label}: the saved value is ${value}${unit || ''}. The requested ${target}${unit || ''} is not the current saved value.`
      }
      return values.every((value, i) => value === requests[i][1]) ? 'Reset confirmed: your manual overrides are cleared.' :
        'Saved values checked. Some manual overrides are still set; the reset is not confirmed.'
    },
    connectionLabel() {
      if (this.loading && !this.report) return 'Connecting…'
      if (!this.choiceLive && !this.live) return this.state.key === 'offline' ? this.state.title : 'Waiting for device'
      if (this.preference?.controller !== undefined && this.preference.controller !== 'torque') return 'Connected'
      return this.preference?.valid ? 'Connected · Auto Learn ' + (this.preference.enabled ? 'on' : 'off') : 'Connected'
    },

    connectionTone() { return this.error || !this.choiceLive ? 'muted' : this.preference?.enabled ? 'ready' : 'muted' },
    connectionState() {
      if (!this.choiceLive) return 'Waiting for vehicle status'
      if (this.preference.parked) return 'Parked'
      return this.currentApplied ? 'Learned tune in use' : 'Driving'
    },
    current() { return this.report?.current },
    preference() { return validLearningPreference(this.report?.preference) ? this.report.preference : null },
    choiceLive() { return !this.error && !!this.preference && Math.max(0, this.now - this.receivedAt) <= 2000 },
    nonTorqueController() { return this.choiceLive && ['pid', 'angle', 'curvature'].includes(this.preference?.controller) },
    reportFresh() { return !this.error && !!this.current?.fresh && this.current.ageSeconds + Math.max(0, this.now - this.receivedAt) / 1000 <= 2 },
    live() { return this.reportFresh &&
      !(this.choiceLive && (this.preference.enabled === false || this.preference.parked === true)) },
    state() { return tunerStatus(this.report, this.live, this.choiceLive, this.error, this.reportFresh) },
    // Only replace a 'ready' headline. A parked interruption (waiting_for_*) keeps its own waiting headline.
    failedReview() { return !this.error && this.current?.status === 'unavailable' && !!this.offroad && ['analyzed', 'next-drive'].includes(this.state.key) },
    heroTitle() { if (!this.current && !this.error) return 'Waiting for a drive report'; if (this.failedReview) return 'Drive review could not finish'; if (this.state.key === 'next-drive') return 'Next-drive tune is ready'; return this.state.key === 'analyzed' ? 'Drive review ready' : this.state.title },
    heroDescription() { if (!this.current && !this.error) return 'When the device reports steering measurements, your drive review will appear here.'; if (this.failedReview) return 'Findings from the last completed review stay below. Download FLM logs in Activity for details.'; if (this.state.key === 'next-drive') return 'Saved for your next drive. New driving is still needed to judge the result.'; return this.state.key === 'analyzed' ? 'Review what the drive found below.' :
      this.state.key === 'fitting' ? 'Checking your completed drive. Earlier findings stay available while this runs.' : this.state.description },
    vehicle() { return this.preference?.vehicle ? this.preference.vehicle.replaceAll("_", " ").toLowerCase().replace(/\b\w/g, c => c.toUpperCase()) : "Your steering, measured" },
    currentApplied() { return this.live && this.current?.enabled === true && this.current?.application?.applied === true },
    rows() { return surfaceRows(this.report, this.live) },
    tracking() { return trackingView(this.report, this.live) },
    trackingValues() { return validTrackingValues(this.current?.trackingValues) ? this.current.trackingValues : null },
    trackingProgress() { return sourceCaptureCounts(this.report) },
    measurements() { return this.tracking ? this.trackingProgress?.capturedPoses ?? null : this.current?.progress?.samples ?? null },
    trackingPlot() { return trackingPlotView(this.report, this.now - this.receivedAt) },
    offroad() { return offroadView(this.report) },
    review() {
      const result = reviewModel(this.offroad, this.offroad?.retained, this.offroad?.retained)
      if (this.reviewIncomplete || (!this.current && this.report)) {
        return { ...result, title: 'Drive report unavailable', tone: 'neutral',
          description: 'Galaxy could not verify the current list of suggestions. It will check again automatically.',
          next: 'Wait for a complete drive report.' }
      }
      if (!this.offroad && typeof this.current?.details?.['Completed drive analyzed'] === 'string') {
        const otherVehicle = this.preference?.vehicle && this.report?.vehicle && this.preference.vehicle !== this.report.vehicle
        return { ...result, title: otherVehicle ? 'This report is for another vehicle' : 'The drive report is incomplete',
          description: otherVehicle ? 'These findings do not match your current vehicle. Waiting for its own completed-drive report.' :
            'An analysis was reported, but it is missing information needed for a complete drive review. Waiting for the full report.' }
      }
      if (this.current?.status === 'unavailable') return { ...result, title: 'Drive review could not finish', tone: 'neutral',
        description: learningReason(this.current.reason), next: 'This is an analysis problem, not a report that your saved tune was erased. Download FLM logs in Activity for details.' }
      if (!this.offroad && this.current) return { ...result, title: this.state.title, description: this.state.description }
      return result
    },
    savedSummary() {
      if (this.offroad?.saved && !['ready_for_next_drive', 'accepted', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'].includes(this.offroad.configurationState)) return 'Saved state not confirmed'
      return this.acceptedCount === null ? 'Saved count not reported' : this.amount(this.acceptedCount) + ' saved'
    },
    savedAdjustments() { return Object.entries(this.offroad?.savedValues || {}).filter(([, value]) => value !== 0).map(([name, value]) => ({ name, value })) },
    earlierSaved() { return this.report?.savedHistory?.profiles || [] },
    frictionRecommendations() { return (this.offroad?.suggestions || []).filter(row => FRICTION_NAMES.includes(row.parameter)) },
    savedFriction() { return this.savedAdjustments.filter(row => FRICTION_NAMES.includes(row.name)) },
    recordedTrackingChart() { return chartGeometry(this.offroad?.observed?.points || [], ['desired', 'actual']) },
    pairedTrackingChart() { return chartGeometry(this.trackingPlot?.points || [], ["desiredForceAccel", "measuredForceAccel"]) },
    pairedErrorChart() { return chartGeometry(this.trackingPlot?.points || [], ["errorForceAccel"]) },
    details() { return Object.entries(this.current?.details || {}).filter(([key]) => !['Recorded coordinate recommendations', 'Recorded route suggestions', 'Recorded suggestion count', 'More recorded suggestions omitted'].includes(key)) },
    reportAge() { return this.current ? this.current.ageSeconds + Math.max(0, this.now - this.receivedAt) / 1000 : null },
    appliedCount() { return this.currentApplied && this.rows.every(row => row.applied !== null) ? this.rows.filter(row => row.applied !== 0).length : null },
    acceptedCount() { return this.offroad ? this.offroad.savedCount : this.trackingValues ? this.rows.filter(row => row.accepted !== null && row.accepted !== 0).length : null },
    groupRows() { return this.rows.filter(row => this.selectedGroup.names.includes(row.name)) },
    navigationGroups() { return [...this.groups.map(group => ({ ...group, description: GROUP_DESCRIPTIONS[group.id] || group.description })), { id: 'friction', label: 'Small corrections by speed', icon: 'bi-bezier2',
      description: 'Five speed settings managed by Auto Learn, separate from the manual sliders.', names: FRICTION_NAMES }] },
    selectedGroup() { return this.navigationGroups.find(group => group.id === this.group) || this.groups[0] },
    frictionRows() { return FRICTION_NAMES.map(name => ({ name, saved: this.offroad?.savedValues?.[name] ?? null,
      ideas: this.review.curve.filter(row => row.parameter === name) })) },
    recordedDuration() { const points = this.offroad?.observed?.points; return points?.length > 1 ? ((points.at(-1).at - points[0].at) / 1000).toFixed(1) : null },
    historyRows() { return this.showAllHistory ? this.report?.history || [] : (this.report?.history || []).slice(0, 6) },
    improvement() {
      const before = this.tracking?.baselineErrorRms, after = this.tracking?.futureErrorRms
      return Number.isFinite(before) && before > 0 && Number.isFinite(after) ? (before - after) / before * 100 : null
    },
    quota() {
      const required = this.tracking?.requiredEpisodes, completed = this.tracking?.futureEpisodes
      return Number.isSafeInteger(required) && required > 0 ? { required, completed, percent: Math.min(100, completed / required * 100) } : null
    },
    losses() {
      const d = this.current?.details || {}, baseline = d["Fit baseline loss"], learned = d["Fit candidate loss"]
      return typeof baseline === "number" && Number.isFinite(baseline) && baseline >= 0 &&
        typeof learned === "number" && Number.isFinite(learned) && learned >= 0 ? { baseline, learned } : null
    },
  },
  methods: {
    coordinateStatus,
    saveJson(name, value) {
      const url = URL.createObjectURL(new Blob([JSON.stringify(value, null, 2)], { type: 'application/json' }))
      const link = document.createElement('a')
      link.href = url
      link.download = name
      document.body.append(link)
      try { link.click() } finally {
        link.remove()
        setTimeout(() => URL.revokeObjectURL(url), 30000)
      }
    },
    async downloadLogs() {
      if (this.logBusy || this.bluetooth || this.mode !== 'local') return
      const controller = new AbortController()
      this.logRequest = controller
      this.logBusy = true
      this.logError = ''
      this.logNotice = ''
      try {
        const data = await requestJson('./api/flm/logs/download', { timeout: 15000, request: { signal: controller.signal } })
        if (data?.version !== 1 || !data.current || !Array.isArray(data.checkpoints)) throw new Error('Incomplete diagnostics')
        this.saveJson('starpilot-flm-logs.json', data)
        this.logNotice = 'FLM logs sent to your browser. Check Downloads.'
      } catch (error) {
        if (controller.signal.aborted) return
        if (error.status === 401) { this.unauthorized();return }
        // Only a failed connection points at Wi-Fi. The device can also answer with its own error, or answer too slowly.
        this.logError = error.status ? `The device could not prepare the FLM logs: ${error.message}. Try again in a minute.` :
          error.name === 'TimeoutError' ? 'The device took too long to send the FLM logs. Try again in a minute.' :
          error.message === 'Incomplete diagnostics' ? 'The device sent incomplete FLM logs. Nothing was saved. Try again.' :
          'Could not download FLM logs. Check the device’s Wi-Fi and Galaxy address, then retry.'
      } finally {
        this.logRequest = null
        this.logBusy = false
      }
    },
    saveLastReview() {
      if (!this.current || !this.offroad) return
      const { reason, savedCount, configurationState, overall, calibrationChecks } = this.offroad
      const review = {
        version: 1, kind: 'last_displayed_review', receivedAt: this.receivedReportAt,
        description: 'Previously displayed review only. Full device logs and current vehicle status are unavailable.',
        analysis: this.analysisProgress, reason, savedCount, configurationState, calibrationChecks,
        drives: overall?.drives, withFindings: overall?.withFindings, coordinates: overall?.coordinates,
        suggestions: this.review.findings.map(({ parameter, baseline, target, windows, reason, blockedByLimit }) =>
          ({ parameter, baseline, target, windows, reason, blockedByLimit })),
      }
      try {
        this.saveJson('starpilot-last-review.json', review)
        this.logNotice = 'Last displayed review sent to your browser. Full FLM logs require a connection.'
      } catch {
        this.logError = 'The browser could not save the last displayed review. Check your download settings.'
      }
    },
    reviewFinding(idea) {
      if (!this.canReviewFindings || this.findingBusy || idea.blockedByLimit || !Number.isFinite(idea.target) ||
          !this.review.findings.some(row => !row.blockedByLimit && row.parameter === idea.parameter && row.target === idea.target)) return
      const assessment = idea.assessment || this.current?.details?.['Offroad assessment hash']
      if (!/^[0-9a-f]{64}$/.test(assessment || '')) { this.findingError = 'Refresh the drive review before accepting a finding.'; return }
      this.findingError = '';this.findingDraft = { parameter: idea.parameter, target: idea.target, assessment }
    },
    async acceptFinding() {
      if (!this.findingDraft || this.findingBusy || !this.canReviewFindings) return
      const draft = { ...this.findingDraft }
      this.findingBusy = true;this.findingPhase = 'checking';this.findingError = '';this.findingNotice = ''
      this.poller?.stop()
      try {
        await this.freshFinding(draft)
        if (!this.findingDraft) throw new Error('The steering setup changed. Review the finding again.')
        this.findingPhase = 'saving'
        const result = await requestJson('./api/settings/flm-finding/accept', { request: { method: 'POST',
          headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(draft) } })
        if (result.status !== 'saved' || result.parameter !== draft.parameter || result.value !== draft.target || result.learning !== 'automatic')
          throw new Error('Could not confirm this finding was saved. Refresh the saved settings.')
        this.previousSuggestions = []
        this.acceptedFindings = [...this.acceptedFindings.filter(row => row.parameter !== draft.parameter), draft]
        this.findingNotice = `${this.parameterLabel(draft.parameter)} accepted for your next drive. Auto Learn stays on and will review this setting on new drives.`
        this.findingDraft = null
        if (this.manualFeed?.active) await this.manualFeed.load('tuning')
      } catch (error) {
        if (error.status === 401) this.unauthorized()
        this.findingError = this.findingPhase === 'checking' ? error.message : error.status ? error.message :
          'Could not confirm this finding was saved. Refresh the saved settings before trying again.'
        this.findingDraft = null
      } finally {
        this.findingBusy = false;this.findingPhase = ''
        if (this.activePage && this.mode === 'local') this.poller?.start()
      }
    },
    async freshFinding(draft) {
      for (let attempt = 0; attempt < 3; attempt++) {
        if (!this.activePage || this.mode !== 'local') throw new Error('Connect to the parked device before accepting a finding.')
        const read = await this.load()
        if (!read) throw new Error('Could not refresh the device report. No change was sent. Reconnect and try again.')
        if (!this.activePage || this.mode !== 'local') throw new Error('Connect to the parked device before accepting a finding.')
        if (read) {
          const finding = currentFinding(this, draft)
          if (!finding)
            throw new Error('The drive findings changed. Review the latest finding before accepting it.')
          if (!this.canReviewFindings) throw new Error('The vehicle or settings changed. Review this finding again while parked.')
          if (this.canAcceptFindings || (this.current?.fresh === false && !this.error && finding.assessment)) return
        }
        if (attempt < 2) await this.waitFindingRefresh()
      }
      throw new Error('A fresh device report is not available yet. Your tune has not changed. Try again when the connection is ready.')
    },
    waitFindingRefresh() { return new Promise(resolve => setTimeout(resolve, 1000)) },
    clearFindingReview() {
      this.acceptedFindings = []
      this.findingDraft = null
      this.findingNotice = ''
    },
    backupRestored() {
      this.previousSuggestions = []
      this.clearFindingReview()
      this.manualWrite = null
      this.manualResetRequested = false
      this.manualFeed?.load('tuning')
      return this.load()
    },
    dialPercent, ideaStatus, ideaValue, curvePointLabel, ideaDetails, readable, detailText, coordinateText, measurementText, sourceSeconds, learningReason, historyTitle, recommendationText,
    findingAccepted(idea) {
      if (reviewChanged(this) || idea.blockedByLimit || !Number.isFinite(idea.target)) return false
      const saved = this.manualState.data?.rows?.find(row => row.coordinate === idea.parameter)
      if (saved && (saved.learningEligible === false || manualDisplayCoordinate(saved) !== displayCoordinate(idea.parameter, this.preference))) return false
      return saved?.acceptedFindingValue === idea.target || this.acceptedFindings.some(row =>
        row.parameter === idea.parameter && row.target === idea.target &&
        row.assessment === (idea.assessment || this.current?.details?.['Offroad assessment hash']))
    },
    ideaExplanation(idea) { return this.findingAccepted(idea) ? 'This value is saved for your next drive. Auto Learn can keep refining it.' :
      idea.reason?.startsWith('observed_') ? this.findingReason(idea) : ideaExplanation(idea) },
    findingReason(idea) {
      const pref = reviewPreference(this)
      if (pref?.directionUnknown && /^observed_.*_(left|right)$/.test(idea.reason)) return 'The direction of this observation could not be verified.'
      return learningReason(idea.reason, pref)
    },
    manualEvidence(name, unit) { return reviewChanged(this) ? null : offroadCoordinateEvidence(this.report, name, this.live, unit) },
    beginManualWrite(requests) {
      this.previousSuggestions = []
      const valid = requests.filter(([name, value]) => typeof name === 'string' && Number.isFinite(value))
      this.acceptedFindings = this.acceptedFindings.filter(row => !valid.some(([coordinate]) => coordinate === row.parameter))
      const labeled = valid.map(([name, value, unit]) => {
        const row = this.manualState.data?.rows?.find(item => item.coordinate === name)
        return [name, value, unit, this.manualLabel(row || { coordinate: name })]
      })
      this.manualWrite = labeled.length ? { requests: labeled, status: 'saving', values: null } : null
    },
    publishManual(update) {
      const previous = this.manualState.data
      if (this.manualWrite?.status === 'saving' && update.error) this.manualWrite.status = 'unconfirmed'
      Object.assign(this.manualState, update)
      if (update.status !== 'ready' || update.error || !update.data || update.data === previous) return
      // A fresh settings read supersedes an earlier save response, including a
      // reset or a different value saved from a second Galaxy session.
      const current = this.acceptedFindings.filter(finding => {
        const row = update.data.rows?.find(item => item.coordinate === finding.parameter)
        return row && row.acceptedFindingValue === finding.target && row.learningEligible !== false &&
          manualDisplayCoordinate(row) === displayCoordinate(finding.parameter, this.preference)
      })
      if (current.length !== this.acceptedFindings.length) this.findingNotice = ''
      this.acceptedFindings = current
      if (this.manualWrite && ['saving', 'unconfirmed', 'checked'].includes(this.manualWrite.status)) {
        const values = this.manualWrite.requests.map(([name, , unit, label]) => {
          const row = update.data.rows?.find(row => row.coordinate === name)
          return row && this.manualLabel(row) === label && (row.unit || '') === (unit || '') && row.value !== null && row.value !== undefined && row.value !== '' && Number.isFinite(Number(row.value)) ? Number(row.value) : null
        })
        this.manualWrite = { ...this.manualWrite, status: values.every(value => value !== null) ? 'checked' : 'unconfirmed', values }
      }
    },
    resetManualDefault(index) {
      const row = this.manualState.data?.rows?.[index]
      this.beginManualWrite(row?.coordinate ? [[row.coordinate, Number(row.defaultValue), row.unit]] : [])
      return this.manualFeed.resetDefault(index)
    },

    detailLabel(key) { return ['Fit attempts', 'Fit results', 'Fit in progress', 'Submitted fit jobs (reporter lifetime)'].includes(key) ? 'Legacy fitter · ' + key : readable(key) },
    amount(value) { return value === null || value === undefined ? "—" : value.toLocaleString() },
    ideaHeading(name) {
      const pref = reviewPreference(this)
      return unknownSide(name, pref) ? 'Steering adjustment' : ideaHeading(displayCoordinate(name, pref))
    },
    manualLabel(row) { return PARAMETER_LABELS[manualDisplayCoordinate(row)] || row.label || readable(row.coordinate) },
    parameterLabel(name, profile = null) {
      const pref = profile === null ? reviewPreference(this) : this.preference
      if (unknownSide(name, pref)) return 'Steering adjustment (direction unverified)'
      return PARAMETER_LABELS[displayCoordinate(name, pref, profile)] || readable(name)
    },
    groupChanges(group) {
      if (this.offroad) {
        const saved = this.review.saved.filter(row => group.names.includes(row.parameter)).length
        const suggested = this.review.findings.filter(row => group.names.includes(row.parameter)).length
        return [saved ? `${saved} saved` : '', suggested ? `${suggested} ${suggested === 1 ? 'finding' : 'findings'}` : ''].filter(Boolean).join(' · ') || 'No new findings'
      }
      if (!this.trackingValues) return "Not reported"
      const count = this.rows.filter(row => group.names.includes(row.name) && row.accepted !== null && row.accepted !== 0).length
      return count ? `${count} accepted` : "Baseline"
    },
    ideaHelp(name) {
      if (reviewChanged(this)) return this.reviewDirectionNote
      const help = this.manualState.data?.rows?.find(row => row.coordinate === name)?.reason
      return help ? help.split('. ')[0] + (help.includes('. ') ? '.' : '') : 'Review what this setting changes before making a manual adjustment.'
    },
    groupHasIdeas(group) { return [...this.review.manual, ...this.review.curve].some(row => group.names.includes(row.parameter)) },
    dialIdeas(name) { return reviewChanged(this) ? [] : this.review.manual.filter(row => row.parameter === name) || [] },
    dialState(name) { return this.rows.find(row => row.name === name) },
    dialSummary(row) {
      const status = this.coordinateStatus(row), state = this.dialState(row.coordinate)
      const learned = state?.applied != null && state.applied !== 0 ? `Auto Learn applied ${this.dialPercent(state.applied)}` : state?.saved ? `Auto Learn saved ${this.dialPercent(state.saved)}` : ""
      return [this.dialIdeas(row.coordinate).length ? status?.label : "", status?.learning, learned].filter(Boolean).join(" · ")
    },
    async reviewSetting(name) {
      this.selectView('tune')
      const group = this.navigationGroups.find(group => group.names.includes(name))
      if (group) this.group = group.id
      await this.$nextTick()
      const target = document.getElementById(FRICTION_NAMES.includes(name) ? 'tuner-friction' : 'tuner-dial-' + name)
      this.revealSection(target, true)
    },
    revealSection(target, focus = false) {
      if (!target) return
      target.scrollIntoView({ block: 'start', behavior: 'instant' })
      const tabs = this.$el.querySelector('.gx-tuner__tabs')
      if (tabs) window.scrollBy({ top: target.getBoundingClientRect().top - tabs.getBoundingClientRect().bottom - 16, behavior: 'instant' })
      if (focus) target.focus({ preventScroll: true })
    },
    async reviewGroup(id) {
      if (!this.navigationGroups.some(group => group.id === id)) return
      this.group = id
      await this.$nextTick()
      this.revealSection(this.$el.querySelector('.gx-tuner__parameters'), true)
    },
    selectView(view) {
      if (!VIEWS.includes(view)) return
      if (view !== 'tune') this.cancelHistory()
      const changed = this.view !== view
      this.view = view
      const controls = this.syncManualControls()
      if (changed) this.$nextTick(() => {
        this.revealSection(document.getElementById('tuner-panel-' + view))
      })
      return controls
    },
    syncManualControls() {
      if (!this.manualFeed) return
      if (this.activePage && this.mode === "local" && this.view === "tune") {
        if (!this.manualFeed.active) return this.manualFeed.start("tuning")
      } else { this.manualResetRequested = false; this.manualFeed.stop() }
    },
    async reviewManualReset(index, direction) {
      const row = this.manualState.data?.rows?.[index]
      if (this.view !== "tune" || this.manualBusy || this.manualState.error || !row?.confirm || !row.available) return
      this.manualResetRequested = true
      await this.manualFeed.preview(index, direction)
      if (!this.manualState.pending) this.manualResetRequested = false
    },
    cancelManualReset() { this.manualResetRequested = false; this.manualFeed.cancel() },
    async confirmManualReset() {
      this.clearFindingReview()
      const rows = this.manualState.data?.rows || []
      this.beginManualWrite(rows.filter(row => row.coordinate && !FRICTION_NAMES.includes(row.coordinate)).map(row => [row.coordinate, 0, row.unit]))
      await this.manualFeed.confirm()
      this.manualResetRequested = false
    },
    // Historical measurements carry no current approval. A separate, explicitly
    // confirmed slider edit uses the existing parked settings intent and readback.
    historySetting(draft) {
      const data = this.manualState.data
      if (!this.activePage || this.view !== 'overview' || this.mode !== 'local' || !this.choiceLive || this.reviewIncomplete ||
          !this.manualFeed?.active || this.manualState.status !== 'ready' || this.manualState.error ||
          !data?.view || data.page !== 'tuning' || data.parked !== true || this.preference?.valid !== true ||
          !this.preference.sonataController || !this.preference.enabled || !this.preference.parked) return null
      const source = (draft.grouped ? this.reviewHistory : this.visibleDrives).find(item => item.source === draft.source)
      const entry = source?.rows.find(item => item.name === draft.name)
      const index = data.rows.findIndex(item => item.coordinate === draft.name)
      const row = data.rows[index]
      if (!entry || !row?.available || !row.action || row.unit !== '%' || row.coordinateLocked || !row.learningEligible ||
          !this.navigationGroups.some(area => area.names.includes(row.coordinate)) || settingControl(row) !== 'slider' ||
          manualDisplayCoordinate(row) !== entry.coordinate || this.manualLabel(row) !== entry.label) return null
      const bounds = numericBounds(row), recorded = entry.target * 100
      if (!Number.isFinite(recorded) || recorded < bounds.min - 1e-9 || recorded > bounds.max + 1e-9) return null
      const value = snapNumeric(recorded, bounds), current = Number(row.value)
      if (value === null || !Number.isFinite(current)) return null
      return { index, current, value, recorded: Number(recorded.toFixed(8)), view: data.view, label: entry.label }
    },
    cancelHistory() {
      if (this.historyDraft && this.manualFeed?.pending && !this.manualResetRequested) this.manualFeed.cancel()
      this.historyDraft = null
      if (this.view !== 'tune' && this.manualFeed?.active) this.manualFeed.stop()
    },
    async reviewHistoryValue(source, entry, grouped = false) {
      if (this.historyBusy || this.historyDraft || this.findingBusy || this.findingDraft || this.mode !== 'local' ||
          this.view !== 'overview' || FRICTION_NAMES.includes(entry.name)) return
      this.historyBusy = true
      this.historyResult = null
      this.historyDraft = { name: entry.name, label: entry.label, date: entry.date || source.date, source: source.source,
        record: source.record,
        sameLaw: source.sameLaw, partial: entry.partial ?? source.partial, grouped }
      const draft = this.historyDraft
      try {
        // A background tab can have a valid history and an expired status.
        // Refresh in place, then resolve the exact source again before preview.
        const fresh = await this.load()
        if (this.historyDraft !== draft) return
        if (!fresh || !this.choiceLive || !this.preference?.parked || !this.preference.enabled) {
          draft.error = 'Connect to the parked device with Auto Learn enabled and try again.'
          return
        }
        await this.manualFeed.start('tuning')
        if (this.historyDraft !== draft) return
        const setting = this.historySetting(draft)
        if (!setting || this.manualBusy) {
          draft.error = 'The dial is locked, unavailable or has changed. Check the latest drive and dial under Your tune.'
          return
        }
        draft.setting = setting
        if (setting.current === setting.value) {
          draft.error = 'This dial already has the closest available value.'
          return
        }
        await this.manualFeed.previewValue(setting.index, setting.value, { review: true })
        if (this.historyDraft !== draft) return
        const pending = this.manualState.pending
        if (!pending?.intent || Number(pending.proposed) !== setting.value) {
          draft.error = 'The device could not verify this value. No change was sent.'
          return
        }
        draft.intent = pending.intent
      } finally { this.historyBusy = false }
    },
    async saveHistory() {
      const draft = this.historyDraft
      if (!draft?.intent || draft.error || this.historyBusy) return
      this.historyBusy = true
      try {
        const fresh = await this.load()
        if (this.historyDraft !== draft) return
        if (!fresh || this.manualFeed.pending?.intent !== draft.intent || this.manualState.pending?.intent !== draft.intent ||
            JSON.stringify(this.historySetting(draft)) !== JSON.stringify(draft.setting)) {
          draft.error = 'The drive or settings changed. No change was sent. Review the value again.'
          return
        }
        this.beginManualWrite([[draft.name, draft.setting.value, '%']])
        const vehicle = this.preference.vehicle
        const from = this.historyFrom, limit = this.historyLimit
        const archive = (from || limit > 32) ? JSON.stringify(this.steeringArchive) : null
        await this.manualFeed.confirm()
        if (this.historyDraft !== draft) return
        const checked = this.manualWrite?.status === 'checked' && this.manualWrite.values[0] === draft.setting.value
        const message = this.manualReadbackText || 'Could not verify the saved value. Check Your tune before trying again.'
        // Drain any poll started before the save. Then read the new scope before
        // enabling another Review. Never retry a write or rebind the intent.
        if (this.reportRead) await this.reportRead
        if (this.historyDraft !== draft) return
        await this.load()
        await this.$nextTick()
        if (this.historyDraft !== draft) return
        if (this.preference?.vehicle === vehicle && this.preference?.sonataController && this.preference.parked) {
          if (archive && archive === JSON.stringify(this.steeringArchive)) {
            this.historyFrom = from
            this.historyLimit = limit
          }
          const current = (draft.grouped ? this.reviewHistory : this.visibleDrives)
            .find(item => item.record === draft.record && item.rows.some(row => row.name === draft.name && row.label === draft.label))
          this.historyResult = { source: current?.source, name: draft.name, ok: checked, message }
        }
        this.cancelHistory()
      } finally { this.historyBusy = false }
    },
    async saveManual(index, value) {
      const row = this.manualState.data?.rows?.[index]
      if (this.view !== "tune" || !this.manualFeed?.active || this.manualBusy || this.manualState.error ||
          !this.selectedGroup.names.includes(row?.coordinate) || !row.available || !row.action || settingControl(row) !== "slider") return false
      this.beginManualWrite([[row.coordinate, value, row.unit]])
      await this.manualFeed.previewValue(index, value)
      return !this.manualState.error && this.manualState.status === "ready"
    },
    tabKey(event) {
      const delta = { ArrowRight: 1, ArrowLeft: -1, Home: -VIEWS.length, End: VIEWS.length }[event.key]
      if (delta === undefined) return
      event.preventDefault()
      const index = VIEWS.indexOf(this.view)
      const next = event.key === "Home" ? 0 : event.key === "End" ? VIEWS.length - 1 : (index + delta + VIEWS.length) % VIEWS.length
      this.selectView(VIEWS[next])
      event.currentTarget.parentElement.querySelectorAll('[role="tab"]')[next]?.focus()
    },
    load() {
      if (!this.reportRead) this.reportRead = this.readReport().finally(() => { this.reportRead = null })
      return this.reportRead
    },
    async readReport() {
      this.now = Date.now()
      if (!this.activePage || this.mode !== "local" || this.request || document.hidden) return false
      const controller = new AbortController()
      this.request = controller; this.loading = true
      try {
        const result = await requestJson("./api/flm/training-results", { request: { signal: controller.signal } })
        if (this.request !== controller || !this.activePage || this.mode !== 'local' || controller.signal.aborted) return false
        if (this.report?.reviewScope && this.report.reviewScope !== result?.reviewScope) {
          this.report = null
          this.previousSuggestions = []
          this.clearFindingReview()
        }
        const display = trainingReportForDisplay(result)
        if (!display) throw new Error(UNSUPPORTED_TRAINING_REPORT)
        const value = display.report
        const complete = !suggestionsOmitted(display.omitted) && !!offroadView(value)
        this.previousSuggestions = previousSuggestions(this, value, complete)
        if (!complete) this.findingDraft = null
        if (this.report?.vehicle !== value.vehicle || this.preference?.vehicle !== value.preference?.vehicle ||
            this.preference?.controller !== value.preference?.controller ||
            this.preference?.sonataController !== value.preference?.sonataController ||
            this.current?.reviewController !== value.current?.reviewController) {
          this.clearFindingReview()
        }
        this.reportDetailsOmitted = display.omittedDetails; this.reportOmitted = display.omitted
        this.report = value; this.error = ""; this.receivedAt = this.now = Date.now()
        if (this.findingDraft && !this.findingBusy && (!this.canReviewFindings || !currentFinding(this, this.findingDraft))) {
          this.findingDraft = null
          this.findingError = 'The review changed while this suggestion was open. No change was saved.'
        }
        this.receivedReportAt = new Date(this.receivedAt).toISOString()
        clearTimeout(this.freshnessTimer)
        const age = value.current?.fresh ? value.current.ageSeconds * 1000 : 0
        this.freshnessTimer = setTimeout(() => { this.now = Date.now() }, Math.max(0, 2000 - age) + 1)
        return true
      } catch (error) {
        if (this.request !== controller || !this.activePage || this.mode !== 'local' || controller.signal.aborted) return false
        if (error.status === 401 || ["access_unavailable", "setup_required"].includes(error.code)) {
          this.report = null
          this.previousSuggestions = []
          this.clearFindingReview()
          this.unauthorized()
        }
        else this.error = connectionError(error, "Live update unavailable. Reconnecting automatically…")
        return false
      } finally {
        if (this.request === controller) { this.request = null; this.loading = false }
      }
    },
  },
  template: `<div class="gx-view gx-tuner" :style="{ '--tuner-header-offset': headerOffset + 'px' }">
    <header class="gx-page-header gx-settings__header gx-tuner__heading"><div><h1>Your steering</h1><p>{{ vehicle }}</p></div><div class="gx-actions"><button type="button" class="gx-btn gx-btn--tonal" @click="go('/tuning/longitudinal')">Long Auto Tune</button><WikiHelp /></div></header>
    <GxState v-if="mode !== 'local'">Connect to your device to see its steering tune.</GxState>
    <template v-else>
      <p v-if="nonTorqueController" class="gx-tuner__caption" data-autotune-scope="torque-only">Autotune is available for torque steering only. Live plots remain available.</p>
      <p v-if="reviewDirectionNote" role="status" class="gx-tuner__caption">{{ reviewDirectionNote }}</p>
      <GxDialog v-if="findingDraft" labelledby="accept-finding-title" @close="!findingBusy && (findingDraft = null)"><h3 id="accept-finding-title">Accept this finding?</h3>
        <p>{{ parameterLabel(findingDraft.parameter) }}: {{ dialPercent(findingDraft.target) }}</p><p>Use this value for your next drive. Auto Learn can keep improving this setting.</p>
        <p>If a trial is pending, this replaces it. Previously accepted settings stay saved.</p>
        <p v-if="analysisProgress" data-role="accept-restarts-analysis">Parked analysis is running ({{ analysisProgress.detail }}). After you accept, Auto Learn reviews your recordings again from the newest one.</p>
        <p v-if="review.findings.some(row => row.parameter === findingDraft.parameter && row.reason === 'center_wander_unverified_tune')">{{ learningReason('center_wander_unverified_tune') }}</p>
        <template #actions><button type="button" class="gx-btn gx-btn--text" :disabled="findingBusy" @click="findingDraft = null">Cancel</button>
        <button type="button" class="gx-btn" :disabled="findingBusy || !canReviewFindings" @click="acceptFinding">{{ findingPhase === 'checking' ? 'Checking…' : findingBusy ? 'Saving…' : 'Accept finding' }}</button></template></GxDialog>
      <div v-if="view !== 'plots'" class="gx-tuner__connection" role="status"><span class="gx-tuner__status-dot" :data-tone="connectionTone" aria-hidden="true"></span><span>{{ connectionLabel }}</span><span class="gx-tuner__connection-state">{{ connectionState }}</span></div>
      <GxDialog v-if="historyDraft" labelledby="history-title" alert @close="!historyBusy && cancelHistory()">
        <h3 id="history-title">Review steering value</h3>
        <p>{{ historyDraft.label }} · {{ historyDraft.date }}<template v-if="historyDraft.partial"> · Partial drive</template></p>
        <p v-if="!historyDraft.sameLaw">Same Sonata controller selection. Steering code changed after this drive. Auto Learn has not validated this value with the current code.</p>
        <template v-if="historyDraft.setting">
          <p>Current dial {{ historyDraft.setting.current }}% · Recorded target {{ historyDraft.setting.recorded }}%</p>
          <p>Starting value to save <strong>{{ historyDraft.setting.value }}%</strong><template v-if="historyDraft.setting.value === 0"> · Restores the baseline</template></p>
        </template>
        <p v-if="historyDraft.error" role="alert">{{ historyDraft.error }}</p>
        <p v-else-if="historyBusy" role="status">Checking the parked device…</p>
        <p v-else>Accepting sets this dial manually for the next drive and replaces its previous acceptance. Auto Learn can adjust it later. This drive stays out of the current vote.</p>
        <template #actions><button type="button" class="gx-btn gx-btn--text" :disabled="historyBusy" @click="cancelHistory">Cancel</button>
        <button v-if="historyDraft.intent && !historyDraft.error" type="button" class="gx-btn" :disabled="historyBusy" @click="saveHistory">Accept value</button></template>
      </GxDialog>
      <GxDialog v-if="manualResetRequested && manualState.pending" labelledby="manual-tune-confirm-title" alert @close="cancelManualReset"><h3 id="manual-tune-confirm-title">Reset manual tune?</h3><p>{{ manualState.pending.question }}</p><template #actions><button type="button" class="gx-btn gx-btn--text" @click="cancelManualReset">Cancel</button><button type="button" class="gx-btn gx-btn--danger" @click="confirmManualReset">Reset</button></template></GxDialog>
      <nav class="gx-tuner__tabs gx-tabs gx-segmented" role="tablist" aria-label="Tuner views">
        <button v-for="tab in ['overview', 'tune', 'activity', 'plots']" :key="tab" type="button" role="tab" :id="'tuner-tab-' + tab" :aria-controls="'tuner-panel-' + tab" :aria-selected="view === tab" :tabindex="view === tab ? 0 : -1" @click="selectView(tab)" @keydown="tabKey">{{ tab === 'overview' ? 'Overview' : tab === 'tune' ? 'Your tune' : tab === 'activity' ? 'Activity' : 'Live plots' }}</button>
      </nav>
      <GxNotice v-if="error && view !== 'plots'" tone="danger">{{ error }}</GxNotice>
      <GxNotice v-else-if="reportDetailsOmitted && view !== 'plots'" data-role="report-fields-omitted">Some parts of the device report could not be read and are hidden: {{ reportOmitted.join(', ') }}. Everything else is shown.</GxNotice>
      <GxNotice v-if="findingError" tone="danger" data-role="finding-error">{{ findingError }}</GxNotice>
      <GxNotice v-if="findingNotice" tone="success" data-role="finding-saved">{{ findingNotice }}</GxNotice>
      <p v-if="view !== 'plots' && current?.details?.['Settings waiting for a new drive'] > 0" class="gx-tuner__caption">
        Auto Learn is waiting for a new drive before suggesting more changes to settings you accepted.
      </p>
      <section v-if="analysisProgress && view !== 'plots'" class="gx-card gx-tuner__analysis" aria-labelledby="flm-analysis-heading" data-role="analysis-progress">
        <div><h3 id="flm-analysis-heading" aria-live="polite"><template v-if="error">Last update · </template>{{ analysisProgress.label }}</h3><p>{{ analysisProgress.detail }}</p></div>
        <div class="gx-tuner__analysis-track gx-progress" :class="{ 'gx-progress--indeterminate': analysisProgress.percent === null }" role="progressbar" :aria-label="analysisProgress.percent === null ? analysisProgress.label : 'Sections read in the current recording'" aria-valuemin="0" aria-valuemax="100" :aria-valuenow="analysisProgress.percent ?? undefined" :aria-valuetext="analysisProgress.detail"><span class="gx-progress__fill" :style="analysisProgress.percent === null ? {} : { width: analysisProgress.percent + '%' }"></span></div>
      </section>
      <section v-if="view === 'overview'" id="tuner-panel-overview" role="tabpanel" aria-labelledby="tuner-tab-overview" class="gx-tuner__panel">
        <section class="gx-card gx-tuner__drive gx-card--featured" :data-tone="review.tone" aria-label="Drive review">
          <div class="gx-tuner__drive-mark" aria-hidden="true"><i class="bi" :class="review.tone === 'saved' ? 'bi-check2-circle' : review.count ? 'bi-lightbulb' : 'bi-speedometer2'"></i></div>
          <div class="gx-tuner__drive-copy"><p class="gx-tuner__eyebrow">{{ rollingReview ? 'CUMULATIVE DRIVE REVIEW' : offroad && !reviewIncomplete ? 'COMPLETED DRIVE REVIEW' : 'DRIVE REVIEW' }}</p><h3>{{ review.title }}</h3><p>{{ review.description }}</p><p class="gx-tuner__summary"><template v-if="current?.status === 'unavailable'">Latest review incomplete · </template><template v-else-if="!offroad || reviewIncomplete">Awaiting complete review · </template><template v-else><template v-if="offroad?.evidenceDrives > 1">{{ offroad.evidenceDrives }} drives in your steering history · </template><template v-if="analysisProgress && !review.count">No value ready yet</template><template v-else>{{ review.count }} {{ review.count === 1 ? 'finding' : 'findings' }}</template> · </template><template v-if="offroad">{{ savedSummary }}</template><template v-else-if="trackingValues">{{ amount(acceptedCount) }} accepted · saving not confirmed</template><template v-else>Saved tune not reported</template></p><p v-if="offroad?.earlierDrive" class="gx-tuner__caption" data-role="retained-drive-findings">These suggestions come from an earlier drive. Newer driving is reviewed separately.</p><p v-if="offroad?.centerChecks" class="gx-tuner__caption">Near-straight stretches checked {{ offroad.centerChecks[0] }} · Slow wander flags {{ offroad.centerChecks[1] }} · Center chatter flags {{ offroad.centerChecks[2] }}. Checks may overlap.</p>
            <p v-if="rollingReview && offroad.reason === 'steering_calibration_changed'" class="gx-tuner__caption" data-role="pending-calibration">
              Automatic confirmation is waiting for a drive with the same, settled steering calibration. No action is needed.
            </p>
            <p v-if="offroad?.calibrationChecks" class="gx-tuner__caption" data-role="calibration-checks">
              StarPilot's live steering estimates (steering response and delay) changed in segment {{ offroad.calibrationChecks.segment }}, about {{ offroad.calibrationChecks.segment }} minutes into the drive.
              Auto Tune used only the {{ offroad.calibrationChecks.tracking }} tracking windows and {{ offroad.calibrationChecks.wheel }} wheel checks recorded after that.
              The center chatter totals below cover the whole drive. A trial comparison uses only checks recorded after the change.
            </p>
            <p v-if="offroad?.chatterNote" class="gx-tuner__caption" data-role="center-chatter-note">{{ offroad.chatterNote }}</p>
            <details v-if="offroad?.wheelChatter" class="gx-tuner__disclosure gx-disclosure" data-role="wheel-chatter">
              <summary>Center chatter · {{ offroad.wheelChatter.flags }} of {{ offroad.wheelChatter.checks }} eight-second checks</summary>
              <p class="gx-tuner__caption">Each flag marks a possible oscillation of the wheel and steering torque at 20 samples per second.<template v-if="offroad.wheelChatter.flags"> The steering request also oscillated in {{ offroad.wheelChatter.matching }} {{ offroad.wheelChatter.matching === 1 ? 'check' : 'checks' }}.</template></p>
              <p v-if="offroad.wheelChatter.shifted" class="gx-tuner__caption" data-role="wheel-shifted">
                <strong>Additional observations</strong> · {{ offroad.wheelChatter.shifted }} more {{ offroad.wheelChatter.shifted === 1 ? 'interval showed' : 'intervals showed' }} possible chatter when checked two seconds earlier.
                Wheel motion, torque and steering request matched at two sample timings and at the higher recording rate. These observations are for review only and do not affect tuning or trial comparisons.
              </p>
              <p v-if="offroad.wheelChatter.higherRate" class="gx-tuner__caption" data-role="wheel-higher-rate">
                <strong>Higher sample rate</strong> · {{ offroad.wheelChatter.higherRate.confirmed }} of {{ offroad.wheelChatter.higherRate.checked }} rechecked flags still showed wheel and torque oscillation in the same band, using every recorded sample (about 100 per second).
                The request matched in {{ offroad.wheelChatter.higherRate.matching }}. A flag that does not show it again may be fast vibration, which can look like slow wobble at 20 samples per second, or a check close to its limits. This extra check does not change tuning: Auto Tune's trial comparison uses the 20-per-second flags.
              </p>
              <p class="gx-tuner__caption"><strong>By speed</strong> · <template v-for="(item, index) in offroad.wheelChatter.speeds" :key="item.label">{{ index ? ' · ' : '' }}{{ item.label }} {{ item.checked ? item.flagged + '/' + item.checked : '—' }}</template></p>
              <p class="gx-tuner__caption"><strong>By speed change</strong> · <template v-for="(item, index) in offroad.wheelChatter.changes" :key="item.label">{{ index ? ' · ' : '' }}{{ item.label }} {{ item.checked ? item.flagged + '/' + item.checked : '—' }}</template></p>
              <p v-if="offroad.wheelChatter.trial" class="gx-tuner__caption"><strong>Trial comparison</strong> · {{ offroad.wheelChatter.trial.pairs }} matched pairs · {{ offroad.wheelChatter.trial.before }} flags before, {{ offroad.wheelChatter.trial.after }} with the trial.</p>
              <p v-if="offroad.wheelChatter.comparison" class="gx-tuner__caption" data-role="wheel-chatter-trial"><strong>Trial comparison</strong> · <template v-if="offroad.wheelChatter.comparison.verdict === 'tooFew'">Too few minutes on one recorded driving model to compare: {{ offroad.wheelChatter.comparison.beforeMinutes }} min before and {{ offroad.wheelChatter.comparison.afterMinutes }} min with the trial on recorded models both drives share, at this setting's speeds. Both drives need 10 minutes of one model there, and conditions with matching speed, speed change and steering demand that make up a real part of each drive. Jetlink's big model does not record which model it is, so its minutes never compare.</template><template v-else>same recorded driving model, at this setting's speeds · {{ offroad.wheelChatter.comparison.beforeFlags }} of {{ offroad.wheelChatter.comparison.beforeChecks }} checks flagged before ({{ offroad.wheelChatter.comparison.beforeRate }}%, {{ offroad.wheelChatter.comparison.beforeMinutes }} min), {{ offroad.wheelChatter.comparison.afterFlags }} of {{ offroad.wheelChatter.comparison.afterChecks }} with the trial ({{ offroad.wheelChatter.comparison.afterRate }}%, {{ offroad.wheelChatter.comparison.afterMinutes }} min). <template v-if="offroad.wheelChatter.comparison.verdict === 'vetoed'">The rise was well beyond the usual difference between drives, overall and within matching speed, speed change and steering demand, so the previous tune was restored. After a first such rise Auto Tune may try the change once more from the same tune; a second rules it out.</template><template v-else-if="offroad.wheelChatter.comparison.verdict === 'withinDrives'">Ordinary drives can differ this much, so this alone did not restore the previous tune.</template><template v-else-if="offroad.wheelChatter.comparison.verdict === 'noMatchedRise'">The rise came from a different mix of speeds and speed changes: within matching conditions there was none.</template><template v-else>No rise.</template> One pair of drives can only show a large rise: a smaller one, even a doubling from a low rate, looks like an ordinary difference between drives. And it is checked only within speeds and speed changes that make up a real part of both drives.</template></p>
              <template v-if="offroad.wheelChatter.tracking">
                <p class="gx-tuner__caption"><strong>Why the tracking check skipped a correction</strong> · This separate check counts how often measured lateral acceleration crosses from clearly above the request to clearly below it, or vice versa. Speeds are approximate.</p>
                <p v-for="row in offroad.wheelChatter.tracking" :key="row.speed" class="gx-tuner__caption"><strong>{{ row.speed }}</strong> · {{ row.train }} reversals/s in training and {{ row.check }} in validation. <template v-if="row.slow">Both need at least {{ row.limit }}.</template> <template v-if="row.low">The tracking error was too small or uncertain in at least one set.</template></p>
              </template>
              <p class="gx-tuner__caption">Each fraction shows flags out of eligible near-straight checks. A speed change means about 1.8 mph or more in two seconds. Repeated flags can help choose between center corrections. Auto Tune can restore the prior tune if chatter rises sharply on comparable sections.</p>
            </details>
            <p v-if="offroad?.centerConflicts" class="gx-tuner__caption">Auto Tune held {{ offroad.centerConflicts }} straight driving settings because slow wandering and quick steering corrections called for opposite changes.</p>
            <p v-if="offroad?.steeringContext" class="gx-tuner__caption">Fast wheel and yaw reversals appeared in {{ offroad.steeringContext[0] }} checks. Auto Tune excluded {{ offroad.steeringContext[1] }} windows near signals, lane changes or driver input from the wander analysis.</p>
            <p v-if="offroad?.motionChecks" class="gx-tuner__caption">Lane and vehicle motion flags · Drift {{ offroad.motionChecks[0] }} · Persistent offset {{ offroad.motionChecks[1] }} · Overcorrection {{ offroad.motionChecks[2] }}. Drift or offset alone does not trigger an adjustment.</p>
            <p v-if="offroad?.overall?.routes?.length" class="gx-tuner__caption" data-role="reviewed-routes">{{ offroad.overall.drives }} {{ offroad.overall.drives === 1 ? 'drive' : 'drives' }} reviewed · {{ offroad.overall.withFindings }} with findings. Newest drives first · <template v-for="(row, index) in offroad.overall.routes" :key="row.route">{{ index ? ', ' : '' }}{{ row.route }}<template v-if="row.found"> (findings)</template></template></p></div>
          <div class="gx-tuner__drive-actions"><button v-if="review.saved.length" type="button" class="gx-btn gx-btn--tonal" @click="selectView('tune')">{{ review.historical ? 'View earlier saved values' : 'View saved change' }}<i class="bi bi-arrow-right" aria-hidden="true"></i></button><button v-if="review.count" type="button" class="gx-btn gx-btn--tonal gx-tuner__review-button" data-action="view-findings" @click="selectView('tune')">{{ review.saved.length ? 'View other findings' : 'View ' + review.count + (review.count === 1 ? ' finding' : ' findings') }}<i class="bi bi-arrow-right" aria-hidden="true"></i></button></div>
        </section>
        <p v-if="historyResult && !historyResult.source" class="gx-tuner__caption" role="status">{{ historyResult.message }}</p>
        <details v-for="(group, index) in reviewHistory" :key="group.key" :open="index === 0 && group.rows.length > 0 && group.rows.length <= 6" class="gx-card gx-tuner__section gx-tuner__disclosure gx-disclosure" data-role="earlier-steering">
          <summary>{{ group.title }} · {{ group.drives }} {{ group.drives === 1 ? 'drive' : 'drives' }} · {{ group.rows.length }} {{ group.rows.length === 1 ? 'setting' : 'settings' }}</summary>
          <p class="gx-tuner__caption">Through {{ group.date }}<template v-if="group.partial"> · {{ group.partial }} incomplete</template></p>
          <p v-if="group.rows.length" class="gx-tuner__caption">Review each value to compare it with your current dial. You can accept it as a starting value while parked.<template v-if="group.kind === 'measurement'"> These values come from recorded drives.</template></p>
          <dl v-if="group.rows.length" class="gx-tuner__exact-values">
            <template v-for="row in group.rows" :key="row.label">
              <dt>{{ row.label }}<br><small>{{ row.date }} · {{ row.windows }} {{ row.windows === 1 ? 'window' : 'windows' }}<template v-if="row.partial"> · Partial drive</template></small></dt>
              <dd>{{ row.value }}<br><button v-if="!FRICTION_NAMES.includes(row.name)" type="button" class="gx-btn gx-btn--tonal"
                  :disabled="historyBusy || findingBusy" @click="reviewHistoryValue(group, row, true)">Review</button><small v-else>Managed by Auto Learn</small>
                <small v-if="historyResult?.source === group.source && historyResult.name === row.name" role="status" data-role="history-result"><br>{{ historyResult.message }}</small></dd>
            </template>
          </dl>
          <p v-else class="gx-tuner__caption">No consistent change in the verified sections.</p>
        </details>
        <details v-if="steeringArchive.length" class="gx-card gx-tuner__section gx-tuner__disclosure gx-disclosure" data-role="steering-drives">
          <summary>Steering history by drive · {{ steeringArchive.length }}</summary>
          <p class="gx-tuner__caption">Auto Tune checks older recordings automatically while parked with enough power. Times use your local time zone. Partial drives include only verified sections.</p>
          <label>Filter displayed drives from <input type="date" :value="historyFrom" @change="historyFrom = $event.target.value; historyLimit = 32"></label>
          <p class="gx-tuner__caption">Showing {{ visibleDrives.length }} of {{ datedDrives.length }} matching drives</p>
          <details v-for="drive in visibleDrives" :key="drive.key" class="gx-tuner__disclosure gx-disclosure" data-role="steering-drive">
            <summary>{{ drive.date }} · {{ drive.rows.length }} {{ drive.rows.length === 1 ? 'setting' : 'settings' }}<template v-if="drive.partial"> · Partial</template></summary>
            <p>{{ drive.title }} · {{ drive.sameLaw ? 'Current steering code' : 'Sonata controller · Code updated since drive' }}</p>
            <dl v-if="drive.rows.length" class="gx-tuner__exact-values">
              <template v-for="row in drive.rows" :key="row.label">
                <dt>{{ row.label }}<br><small>{{ row.windows }} {{ row.windows === 1 ? 'window' : 'windows' }}</small></dt>
                <dd>{{ row.value }}<br><button v-if="!FRICTION_NAMES.includes(row.name)" type="button" class="gx-btn gx-btn--tonal"
                  :disabled="historyBusy || findingBusy" @click="reviewHistoryValue(drive, row)">Review</button><small v-else>Managed by Auto Learn</small>
                <small v-if="historyResult?.source === drive.source && historyResult.name === row.name" role="status" data-role="history-result"><br>{{ historyResult.message }}</small></dd>
              </template>
            </dl>
            <p v-else class="gx-tuner__caption">No consistent change in the verified sections.</p>
          </details>
          <button v-if="visibleDrives.length < datedDrives.length" type="button" class="gx-btn gx-btn--tonal" @click="historyLimit += 32">Show older drives</button>
        </details>
        <details v-if="retainedSuggestions.length && !reviewQueue.length" class="gx-card gx-tuner__section gx-tuner__disclosure gx-disclosure" data-role="retained-suggestions">
          <summary>Last verified review · {{ retainedSuggestions.length }} {{ retainedSuggestions.length === 1 ? 'suggestion' : 'suggestions' }}</summary>
          <p class="gx-tuner__caption">Read only while Galaxy waits for the current report.<template v-if="report?.retainedReview?.truncated"> The last drive ended early. Only verified sections were used.</template></p>
          <dl class="gx-tuner__exact-values"><template v-for="row in retainedSuggestions" :key="row.label"><dt>{{ row.label }}</dt><dd>{{ row.value }}</dd></template></dl>
        </details>
        <details v-else-if="previousSuggestions.length && !reviewQueue.length" class="gx-card gx-tuner__section gx-tuner__disclosure gx-disclosure" data-role="previous-suggestions">
          <summary>Last displayed review · {{ previousSuggestions.length }} earlier {{ previousSuggestions.length === 1 ? 'suggestion' : 'suggestions' }}</summary>
          <p class="gx-tuner__caption">Read only. These values came from an earlier report. Wait for Galaxy to verify the current suggestions before making a change.</p>
          <dl class="gx-tuner__exact-values"><template v-for="row in previousSuggestions" :key="row.label"><dt>{{ row.label }}</dt><dd>{{ row.value }}</dd></template></dl>
        </details>
        <details v-if="reviewQueue?.length" class="gx-card gx-tuner__section gx-tuner__disclosure gx-disclosure" data-role="rolling-review">
          <summary>Review {{ reviewQueue.length }} suggested {{ reviewQueue.length === 1 ? 'value' : 'values' }}</summary>
          <p class="gx-tuner__caption">Each setting shows its starting value and the current suggestion. Accepting a value saves it for your next drive, and Auto Learn keeps checking it.</p>
          <p v-if="analysisProgress" class="gx-tuner__caption" data-role="accept-restarts-review">Parked analysis is still running. Accepting a value changes your saved tune, so Auto Learn will review your recordings again from the newest one.</p>
          <p v-if="error" class="gx-tuner__caption">Showing the last received values. Reconnect to accept a change.</p>
          <p v-else-if="current?.status === 'unavailable'" class="gx-tuner__caption">Earlier findings are read only until a current drive report is available.</p>
          <p v-else-if="!canReviewFindings" class="gx-tuner__caption">You can accept changes while parked with Auto Learn enabled.</p>
          <div v-for="idea in reviewQueue" :key="idea.parameter" class="gx-tuner__curve-point" :data-review-coordinate="idea.parameter">
            <span>{{ parameterLabel(idea.parameter) }}</span><strong>{{ ideaValue(idea) }}</strong>
            <small>{{ ideaStatus(idea) }}</small>
            <small v-if="idea.support">{{ idea.support }} {{ idea.support === 1 ? 'drive supports' : 'drives support' }} this direction</small>
            <p v-if="idea.limitedFrom != null || idea.reason === 'partial_drive_provisional_only' || idea.reason === 'center_wander_unverified_tune'" class="gx-tuner__caption">
              {{ idea.limitedFrom != null ? 'Adjusted to stay within the combined steering limit.' : ideaExplanation(idea) }}
            </p>
            <button type="button" class="gx-btn gx-btn--tonal" :disabled="!canReviewFindings || findingBusy || findingAccepted(idea)"
              data-action="review-queued" @click="reviewFinding(idea)">{{ findingAccepted(idea) ? 'Accepted' : 'Accept finding' }}</button>
          </div>
        </details>
        <div class="gx-tuner__overview-grid"><section class="gx-card gx-tuner__section gx-tuner__response"><div class="gx-tuner__section-heading"><div><p class="gx-tuner__eyebrow">STEERING RESPONSE</p><h3>How your car followed the steering request</h3></div><span class="gx-tuner__pill gx-pill">{{ trackingPlot ? 'Completed window' : offroad?.observed ? 'One recorded section · ' + recordedDuration + 's' : offroad ? 'Recorded drive' : 'Waiting for samples' }}</span></div>
          <p v-if="!trackingPlot && offroad?.observed?.followedRepeatedRequest" class="gx-tuner__graph-explainer">The steering request kept swinging back and forth, and the car followed it.</p>
          <p v-else class="gx-tuner__graph-explainer">When these lines are close, the car is following the steering request closely in this sample.</p>
          <template v-if="trackingPlot"><PlotGraph :chart="pairedTrackingChart" title="Requested and measured steering acceleration, paired using the learner's measured delay" /><div class="gx-tuner__legend"><span class="gx-tuner__requested">What StarPilot asked for</span><span class="gx-tuner__measured">What the car did</span><small>m/s² · delay aligned</small></div><p class="gx-tuner__caption">{{ trackingPlot.totalEndpoints }} measured endpoints · {{ trackingPlot.age.toFixed(1) }}s since the last pose</p></template>
          <template v-else-if="offroad?.observed"><PlotGraph :chart="recordedTrackingChart" title="Recorded requested and measured steering" start-label="Start · 0s" :end-label="'End · ' + recordedDuration + 's'" /><div class="gx-tuner__legend"><span class="gx-tuner__requested">What StarPilot asked for</span><span class="gx-tuner__measured">What the car did</span></div><p class="gx-tuner__caption">One short recorded section, not a full-drive score or a before-and-after comparison.</p><details class="gx-tuner__disclosure gx-disclosure"><summary>About this graph</summary><p>{{ offroad.observed.units }} · original source times. Drive {{ offroad.observed.route }} · segment {{ offroad.observed.segment }} · original samples without interpolation or delay alignment. Baseline statistics use {{ amount(offroad.observed.windows) }} windows.</p></details></template>
          <div v-else-if="offroad" class="gx-tuner__empty"><i class="bi bi-activity" aria-hidden="true"></i><h4>{{ amount(offroad.samples) }} recorded steering observations</h4><p>{{ learningReason(offroad.reason) }}</p><p class="gx-tuner__caption">No recorded response series was included in this report.</p></div>
          <div v-else class="gx-tuner__empty"><i class="bi bi-activity" aria-hidden="true"></i><h4>Steering recording unavailable</h4><p>Once the device reports steering measurements, the request and the car response will appear here.</p></div>
        </section>
        <section class="gx-card gx-tuner__section"><div class="gx-tuner__section-heading"><div><p class="gx-tuner__eyebrow">{{ offroad ? 'RECORDED-DRIVE ANALYSIS' : live ? 'THE CURRENT EXPERIMENT' : 'LAST REPORTED EXPERIMENT' }}</p><h3>{{ offroad ? 'What happens next' : tracking?.acknowledged && tracking.status === 'trial_active' ? 'Trial in progress' : 'Trial results' }}</h3></div></div>
          <p v-if="tracking">{{ learningReason(tracking.reason) }}</p><template v-else-if="offroad"><p>{{ review.next }}</p><p v-if="review.count" class="gx-tuner__caption">{{ review.manual.length }} steering {{ review.manual.length === 1 ? 'finding' : 'findings' }} · {{ review.curve.length }} speed-range {{ review.curve.length === 1 ? 'finding' : 'findings' }}<template v-if="review.other.length"> · {{ review.other.length }} earlier grouped findings</template>. Find both in Your tune.</p><button v-if="review.count" type="button" class="gx-btn gx-btn--tonal" @click="selectView('tune')">Review the findings</button></template><p v-else>After active steering has been recorded, your drive review will appear here.</p>
          <details v-if="offroad" class="gx-tuner__disclosure gx-disclosure"><summary>Analysis details</summary><p>{{ learningReason(offroad.reason) }}</p><p v-if="offroad.checks">{{ offroad.checks.passed }} / {{ offroad.checks.required }} original controller and encoder windows passed.</p><p v-for="(refusal, index) in offroad.checks?.refusals || []" :key="index">{{ refusal.count }} window(s): {{ learningReason(refusal.reason) }}</p><p>{{ amount(offroad.samples) }} recorded steering observations.</p><p v-if="offroad.moreSuggestions">Additional candidates are retained in the device's full assessment.</p></details>
          <details class="gx-tuner__disclosure gx-disclosure" :open="!offroad"><summary>Steering comparison details</summary><div class="gx-tuner__comparison"><div><span>{{ offroad ? 'Recorded baseline' : 'Before' }}</span><strong>{{ measurementText(offroad?.observed?.errorRms ?? tracking?.baselineErrorRms ?? null) }}</strong></div><i class="bi bi-arrow-right" aria-hidden="true"></i><div><span>Trial</span><strong>{{ offroad ? offroad.configurationState === 'ready_for_next_drive' ? 'Awaiting next-drive measurement' : 'No pending trial reported' : measurementText(tracking?.futureErrorRms ?? null) }}</strong></div></div><p v-if="offroad?.observed" class="gx-tuner__caption">Uses {{ amount(offroad.observed.windows) }} recorded windows, not just the section in the graph.</p><p class="gx-tuner__caption">Tracking error RMS · {{ offroad?.observed?.units ?? 'm/s²' }} · lower is better</p>
          <p v-if="improvement !== null" class="gx-tuner__observed">{{ Math.abs(improvement).toFixed(1) }}% {{ improvement >= 0 ? 'lower' : 'higher' }} observed error<small>{{ state.key === 'confirmed' ? 'Comparison passed; controller acknowledged' : 'Observation so far, not a confirmed improvement' }}</small></p>
          <div v-if="quota" class="gx-tuner__quota"><div><span>Comparable trial windows</span><strong>{{ quota.completed }} / {{ quota.required }}</strong></div><div class="gx-tuner__progress" role="progressbar" aria-label="Comparable trial windows" :aria-valuenow="quota.completed" :aria-valuemax="quota.required" aria-valuemin="0"><span :style="{ width: quota.percent + '%' }"></span></div></div>
          <p class="gx-tuner__caption">Changes that make steering worse are rolled back. Accepted and saved values are shown separately.</p></details>
        </section></div>
      </section>
      <section v-if="view === 'tune'" id="tuner-panel-tune" role="tabpanel" aria-labelledby="tuner-tab-tune" class="gx-tuner__panel">
        <div v-if="!offroad" class="gx-tuner__section-heading"><div><h3>Make sense of your tune</h3><p>Review what Auto Learn found, or adjust a setting yourself.</p></div></div>
        <FlmBackup :unauthorized="unauthorized" :parked="preference?.parked === true" :bluetooth="bluetooth" @restored="backupRestored" />
        <div class="gx-tuner__tune-report">
        <section class="gx-card gx-tuner__saved-list" aria-labelledby="tuner-saved-title">
          <h3 id="tuner-saved-title">Saved settings</h3>
          <h4>Auto-learned settings</h4>
          <template v-if="savedSettings.automatic.length">
            <p>{{ review.historical ? 'Earlier saved Auto Learn values' : offroad.configurationState === 'ready_for_next_drive' ? 'Saved for the next drive' : 'Saved Auto Learn values' }}</p>
            <div v-for="row in savedSettings.automatic" :key="row.parameter" :data-saved-coordinate="row.parameter">
              <span>{{ parameterLabel(row.parameter) }}</span><span class="gx-tuner__saved-value"><strong>{{ dialPercent(row.value) }}</strong><small>Default 0%</small></span>
            </div>
          </template>
          <template v-else-if="!review.saved.length && earlierSaved.length">
            <span class="gx-tuner__badge gx-pill" data-tone="neutral">Earlier saved setup</span>
            <p v-if="earlierSaved[0].sonataController === true" class="gx-tuner__caption">These are historical values. After an update, Auto Tune checks compatibility before applying a saved setup. Review a drive with the current controller while parked.</p>
            <div v-for="[name, value] in earlierSaved[0].values" :key="name">
              <span>{{ parameterLabel(name, earlierSaved[0]) }}</span><span class="gx-tuner__saved-value"><strong>{{ dialPercent(value) }}</strong><small>Default 0%</small></span>
            </div>
          </template>
          <p v-else>{{ report?.savedHistory?.status === 'unavailable' ? 'Saved settings are temporarily unavailable.' : savedSummary === 'Saved state not confirmed' ? 'Saved state not confirmed.' : review.saved.length || acceptedCount === null ? 'No automatic save is shown here.' : 'No saved adjustments reported.' }}</p>
          <template v-if="savedSettings.personal.length">
            <h4>Your changes</h4>
            <div v-for="row in savedSettings.personal" :key="row.parameter" :data-saved-coordinate="row.parameter">
              <span>{{ row.label }}<small>{{ row.status.label }} · {{ row.status.learning }}</small></span>
              <span class="gx-tuner__saved-value"><strong>{{ dialPercent(row.value) }}</strong><small>Default 0%</small></span>
            </div>
          </template>
          <details v-if="earlierSaved.length" class="gx-tuner__disclosure gx-disclosure"><summary>Saved setup history</summary><section v-for="(profile, index) in earlierSaved" :key="index"><p>{{ profile.state === 'rolled_back' ? 'Restored setup' : 'Saved setup' }} · Drive completed {{ new Date(profile.completedAt).toLocaleString() }}</p><dl class="gx-tuner__exact-values"><template v-for="[name, value] in profile.values" :key="name"><dt>{{ parameterLabel(name, profile) }}</dt><dd>{{ dialPercent(value) }}</dd></template></dl></section></details>
        </section>
        <section v-if="offroad && !reviewIncomplete" class="gx-card gx-tuner__findings" :class="{ 'gx-tuner__findings--paired': review.manualGroups.length === 1 && review.curve.length > 0 }" aria-labelledby="tuner-suggestions-title"><div class="gx-tuner__section-heading"><div><p class="gx-tuner__eyebrow">SUGGESTIONS FROM RECENT DRIVING</p><h3 id="tuner-suggestions-title">{{ review.available ? 'Suggestions · needs more evidence' : review.count ? 'Drive findings' : 'No new suggestions' }}</h3><p v-if="review.findings.some(idea => findingAccepted(idea))">Accepted findings stay eligible for Auto Learn. Review the other suggested values below.</p><p v-else-if="review.count">These suggestions are not saved. Auto Learn needs more evidence before saving them automatically.</p><p v-else>No additional suggestions were reported for this drive.</p></div><span class="gx-tuner__badge gx-pill" :data-tone="review.count ? 'review' : 'neutral'">{{ review.count ? 'Review only' : 'No new change' }}</span></div>
          <p v-if="review.count" class="gx-tuner__caption">{{ review.manual.length }} steering {{ review.manual.length === 1 ? 'finding' : 'findings' }} · {{ review.curve.length }} speed-range {{ review.curve.length === 1 ? 'finding' : 'findings' }}<template v-if="review.other.length"> · {{ review.other.length }} earlier grouped findings</template>. Viewing an idea does not change your tune.</p>
          <div v-if="review.manual.length" class="gx-tuner__idea-grid"><template v-for="area in review.manualGroups" :key="area.id"><template v-if="area.findings.length === 1"><article v-for="idea in area.findings" :key="idea.parameter" class="gx-tuner__idea" :data-coordinate="idea.parameter"><h4>{{ ideaHeading(idea.parameter) }}</h4><span class="gx-tuner__badge gx-pill" data-tone="review">{{ findingAccepted(idea) ? 'Accepted for next drive' : idea.blockedByLimit ? ideaStatus(idea) : idea.target === null ? 'Conflicting findings' : 'Not saved' }}</span><p>{{ ideaExplanation(idea) }}</p><button v-if="!idea.blockedByLimit" type="button" class="gx-btn" :disabled="!canReviewFindings || findingBusy || findingAccepted(idea)" @click="reviewFinding(idea)" data-action="accept-finding">{{ findingAccepted(idea) ? 'Accepted · Auto Learn on' : 'Accept finding' }}</button><button type="button" class="gx-btn gx-btn--tonal" @click="reviewSetting(idea.parameter)">View setting<i class="bi bi-arrow-right" aria-hidden="true"></i></button><details class="gx-tuner__disclosure gx-disclosure"><summary>Evidence &amp; exact values</summary><p>{{ parameterLabel(idea.parameter) }}. {{ ideaHelp(idea.parameter) }}</p><dl class="gx-tuner__exact-values"><template v-for="value in ideaDetails(idea)" :key="value.label"><dt>{{ value.label }}</dt><dd>{{ value.value }}</dd></template></dl><p v-if="idea.windows">{{ amount(idea.windows) }} recorded windows.</p><p>{{ findingReason(idea) }}</p></details></article></template><article v-else class="gx-tuner__idea"><span class="gx-tuner__badge gx-pill" data-tone="review">{{ area.findings.length }} steering findings</span><h4>{{ area.label }}</h4><p>Review the findings for each setting below.</p><details class="gx-tuner__disclosure gx-disclosure"><summary>Review {{ area.findings.length }} findings</summary><section v-for="idea in area.findings" :key="idea.parameter" class="gx-tuner__grouped-idea" :data-coordinate="idea.parameter"><h4>{{ parameterLabel(idea.parameter) }}</h4><p>{{ ideaExplanation(idea) }}</p><span class="gx-tuner__badge gx-pill" data-tone="review">{{ findingAccepted(idea) ? 'Accepted for next drive' : ideaStatus(idea) }}</span><button v-if="!idea.blockedByLimit" type="button" class="gx-btn" :disabled="!canReviewFindings || findingBusy || findingAccepted(idea)" @click="reviewFinding(idea)" data-action="accept-finding">{{ findingAccepted(idea) ? 'Accepted · Auto Learn on' : 'Accept finding' }}</button><button type="button" class="gx-btn gx-btn--tonal" @click="reviewSetting(idea.parameter)">View setting</button><details><summary>Evidence &amp; exact values</summary><p>{{ ideaHelp(idea.parameter) }}</p><dl class="gx-tuner__exact-values"><template v-for="value in ideaDetails(idea)" :key="value.label"><dt>{{ value.label }}</dt><dd>{{ value.value }}</dd></template></dl><p v-if="idea.windows">{{ amount(idea.windows) }} recorded windows. {{ findingReason(idea) }}</p></details></section></details></article></template></div>
          <article v-if="review.curve.length" class="gx-tuner__idea gx-tuner__curve-summary"><span class="gx-tuner__badge gx-pill" data-tone="review">{{ review.curve.length }} speed-range findings · suggested changes</span><h4>Small steering corrections at different speeds</h4><p>Auto Learn manages this curve; your manual sliders are separate.</p><button type="button" class="gx-btn gx-btn--tonal" @click="reviewSetting(review.curve[0].parameter)">Review speed settings<i class="bi bi-arrow-right" aria-hidden="true"></i></button><details class="gx-tuner__disclosure gx-disclosure"><summary>See all {{ review.curve.length }} findings</summary><div v-for="idea in review.curve" :key="idea.parameter" class="gx-tuner__curve-point" :data-coordinate="idea.parameter"><span>{{ curvePointLabel(idea.parameter) }}</span><small>{{ findingAccepted(idea) ? 'Accepted for next drive' : ideaStatus(idea) }}</small><p v-if="idea.reason === 'center_wander_unverified_tune'">{{ ideaExplanation(idea) }}</p><button v-if="!idea.blockedByLimit" type="button" class="gx-btn" :disabled="!canReviewFindings || findingBusy || findingAccepted(idea)" @click="reviewFinding(idea)" data-action="accept-finding">{{ findingAccepted(idea) ? 'Accepted · Auto Learn on' : 'Accept finding' }}</button><dl class="gx-tuner__exact-values"><template v-for="value in ideaDetails(idea)" :key="value.label"><dt>{{ value.label }}</dt><dd>{{ value.value }}</dd></template></dl></div></details></article>
          <details v-if="review.other.length" id="tuner-earlier-findings" class="gx-tuner__disclosure gx-disclosure"><summary>{{ review.other.length }} earlier grouped findings</summary><p>This older report does not identify a single dial or absolute target for these findings. They are not changes to apply.</p><p v-for="(idea, index) in review.other" :key="index">{{ readable(idea.parameter) }} · {{ recommendationText(idea) }} · {{ amount(idea.windows) }} recorded windows.</p></details>
        </section>
        </div>
        <div class="gx-tuner__tune-layout"><div class="gx-tuner__section-heading"><div><h3>Explore your settings</h3><p>Choose an area below. Amber labels show findings from your drive.</p></div></div><nav class="gx-tuner__groups" aria-label="Steering parameter groups"><button v-for="item in navigationGroups" :key="item.id" type="button" :aria-pressed="group === item.id" :class="{ 'has-ideas': groupHasIdeas(item), 'gx-tuner__curve-tile': item.id === 'friction' }" @click="reviewGroup(item.id)"><i :class="['bi', item.icon]" aria-hidden="true"></i><span>{{ item.label }}<small>{{ item.id === 'friction' ? 'Auto Learn only · ' : '' }}{{ groupChanges(item) }}</small></span><i class="bi" :class="groupHasIdeas(item) ? 'bi-lightbulb' : 'bi-chevron-right'" aria-hidden="true"></i></button></nav>
          <section class="gx-card gx-tuner__section gx-tuner__parameters" :id="group === 'friction' ? 'tuner-friction' : undefined" :aria-labelledby="'tuner-group-' + group + '-title'" tabindex="-1"><div class="gx-tuner__section-heading"><div><p class="gx-tuner__eyebrow">{{ group === 'friction' ? 'MANAGED BY AUTO LEARN' : 'YOUR MANUAL CONTROLS' }}</p><h3 :id="'tuner-group-' + group + '-title'">{{ selectedGroup.label }}</h3><p>{{ selectedGroup.description }}</p></div></div>
            <section v-if="group !== 'friction'" class="gx-tuner__manual" aria-label="Manual tuning"><div class="gx-tuner__manual-note"><i class="bi bi-info-circle" aria-hidden="true"></i><p>Moving a slider locks only that setting. Default releases it. Accepting a finding uses its value while keeping Auto Learn enabled for it.</p></div>
              <GxNotice v-if="manualState.data?.parked === false">Manual tuning is locked while driving. Park to make changes.</GxNotice>
              <div v-if="manualErrorText" class="gx-tuner__manual-error" tabindex="-1"><GxNotice tone="danger">{{ manualErrorText }}</GxNotice><details v-if="manualWrite?.status === 'unconfirmed' && manualState.error" class="gx-tuner__disclosure gx-disclosure"><summary>Connection details</summary><p>{{ manualState.error }}</p></details></div><div v-if="manualReadbackText" class="gx-tuner__manual-readback" tabindex="-1"><GxNotice>{{ manualReadbackText }}</GxNotice></div>
              <p v-if="!manualState.data" class="gx-tuner__caption">{{ manualState.status === 'loading' ? 'Loading saved manual tune…' : 'Manual tuning unavailable. Reconnecting…' }}</p>
              <p v-else-if="!manualRows.length" class="gx-tuner__caption">{{ manualState.data.rows[0]?.reason || 'Manual tuning is unavailable for this controller.' }}</p>
              <article v-for="{ row, index } in manualRows" :key="row.coordinate" :id="'tuner-dial-' + row.coordinate" tabindex="-1" class="gx-tuner__dial" :class="{ 'has-ideas': dialIdeas(row.coordinate).length }"><div class="gx-tuner__dial-status"><span class="gx-tuner__badge gx-pill" :data-tone="dialIdeas(row.coordinate).length ? 'review' : coordinateStatus(row)?.tone || 'neutral'">{{ dialIdeas(row.coordinate).length ? 'Drive finding' : coordinateStatus(row)?.label || 'Manual setting' }}</span><small v-if="dialSummary(row)">{{ dialSummary(row) }}</small></div>
                <div v-for="idea in dialIdeas(row.coordinate)" :key="idea.parameter" class="gx-tuner__dial-idea"><strong>{{ findingAccepted(idea) ? 'Accepted for next drive' : ideaStatus(idea) }}</strong><p>{{ ideaExplanation(idea) }}</p><details class="gx-tuner__disclosure gx-disclosure"><summary>Recorded values</summary><dl class="gx-tuner__exact-values"><template v-for="value in ideaDetails(idea)" :key="value.label"><dt>{{ value.label }}</dt><dd>{{ value.value }}</dd></template></dl><p>Your manual value below is separate.</p></details></div>
                <GalaxySettingRow :row="{ ...row, label: manualLabel(row) }" :compact="true" :index="index" :busy="manualBusy" :disabled="!!manualState.error" :save-value="saveManual" @reset-default="resetManualDefault" />
              </article>
              <GalaxySettingRow v-for="{ row, index } in manualActions" :key="index" :row="row" :index="index" :busy="manualBusy" :disabled="!!manualState.error" :save-value="saveManual" @review="reviewManualReset" />
            </section>
            <section v-if="group === 'friction'" class="gx-tuner__curve"><p class="gx-tuner__manual-note">Auto Learn manages this curve automatically. Reviewing these values does not change them, and there are no manual sliders here.</p><article v-for="point in frictionRows" :key="point.name" class="gx-tuner__curve-point" :class="{ 'has-ideas': point.ideas.length }" :data-coordinate="point.name"><h4>{{ curvePointLabel(point.name) }}</h4><span v-if="point.saved !== null" class="gx-tuner__badge gx-pill" data-tone="saved">Saved {{ dialPercent(point.saved) }}</span><span v-else class="gx-tuner__caption">No saved value reported</span><template v-for="idea in point.ideas" :key="idea.parameter"><span class="gx-tuner__badge gx-pill" data-tone="review">{{ findingAccepted(idea) ? 'Accepted for next drive' : ideaStatus(idea) }}</span><p>{{ ideaExplanation(idea) }}</p><details class="gx-tuner__disclosure gx-disclosure"><summary>Evidence &amp; exact values</summary><p>{{ parameterLabel(idea.parameter) }}. {{ ideaExplanation(idea) }}</p><dl class="gx-tuner__exact-values"><template v-for="value in ideaDetails(idea)" :key="value.label"><dt>{{ value.label }}</dt><dd>{{ value.value }}</dd></template></dl><p v-if="idea.windows">{{ amount(idea.windows) }} recorded windows. {{ findingReason(idea) }}</p></details></template><small v-if="!point.ideas.length">No new finding from this drive</small></article></section>
            <details v-if="group !== 'friction'" class="gx-tuner__disclosure gx-tuner__all-values gx-disclosure">            <summary>All saved &amp; applied values</summary><p class="gx-tuner__caption">These reported results are separate from your manual settings.</p>
            <div class="gx-tuner__parameter-head" aria-hidden="true"><span>Parameter</span><span>{{ offroad ? 'Saved' : trackingValues ? 'Accepted' : 'Proposal' }}</span><span>{{ offroad ? 'Recommendation · not saved' : 'Trial' }}</span><span>Applied now</span></div>
            <div v-for="row in groupRows" :key="row.name" class="gx-tuner__parameter"><div><h4>{{ parameterLabel(row.name) }}</h4><small v-if="!row.pidSupported">Torque only · PID unsupported</small></div><div><span class="gx-tuner__mobile-label">{{ offroad ? 'Saved' : trackingValues ? 'Accepted' : 'Proposal' }}</span><strong>{{ coordinateText(offroad ? row.saved : trackingValues ? row.accepted : row.learned) }}</strong></div><div><span class="gx-tuner__mobile-label">{{ offroad ? 'Recommendation · not saved' : 'Trial' }}</span><template v-if="offroad"><strong v-for="(suggestion, index) in row.recommendations" :key="index">{{ recommendationText(suggestion) }}</strong><strong v-if="!row.recommendations.length">None reported</strong></template><strong v-else :class="{ 'gx-tuner__pending': row.pending !== null && row.pending !== row.accepted }">{{ coordinateText(row.pending) }}</strong></div><div><span class="gx-tuner__mobile-label">Applied now</span><strong :class="{ 'gx-tuner__applied': row.applied !== null && row.applied !== 0 }">{{ coordinateText(row.applied) }}</strong></div></div>
            <details class="gx-tuner__disclosure gx-disclosure"><summary>How to read these values</summary><p>Zero is the original baseline. These are correction coordinates, not raw degrees or torque. Speed-window coordinates scale the original speed range; deadband and angle assistance use the controller's physical normalizer. A trial is an offer, not proof of application. All 30 stages exist for torque; 26 exist for torque-actuated PID.</p></details>
</details>
          </section></div>
      </section>
      <section v-show="view === 'plots'" id="tuner-panel-plots" role="tabpanel" aria-labelledby="tuner-tab-plots" class="gx-tuner__panel"><PlotsPage :mode="mode" :unauthorized="unauthorized" :active="view === 'plots'" embedded /></section>
      <section v-if="view === 'activity'" id="tuner-panel-activity" role="tabpanel" aria-labelledby="tuner-tab-activity" class="gx-tuner__panel"><section class="gx-card gx-tuner__section"><div class="gx-tuner__section-heading"><div><p class="gx-tuner__eyebrow">LEARNING ACTIVITY</p><h3>What the tuner found</h3></div><button v-if="!bluetooth" type="button" class="gx-btn gx-btn--tonal" data-action="download-flm" :disabled="logBusy" @click="downloadLogs"><i class="bi bi-download" aria-hidden="true"></i>{{ logBusy ? 'Downloading…' : 'Download FLM logs' }}</button><span v-else class="gx-tuner__caption">Connect over Wi-Fi to download FLM logs.</span></div>
          <p v-if="logError" role="alert" class="gx-tuner__caption" data-role="log-error">{{ logError }}</p>
          <p v-if="logNotice" role="status" class="gx-tuner__caption">{{ logNotice }}</p>
          <button v-if="offroad && (error || logError)" class="gx-btn gx-btn--tonal" type="button" data-action="save-last-review" @click="saveLastReview">Save last displayed review</button>
          <template v-if="offroad"><h4>{{ review.title }}</h4><p>{{ review.description }}</p><div class="gx-tuner__area-tags"><span v-for="area in review.areas" :key="area">{{ area }}</span></div><button type="button" class="gx-btn gx-btn--tonal" @click="selectView('tune')">{{ rollingReview && review.count ? 'View ' + review.count + (review.count === 1 ? ' finding' : ' findings') : 'View drive findings' }}</button><details class="gx-tuner__disclosure gx-disclosure"><summary>Analysis details</summary><p>{{ offroad.retained || offroad.earlierDrive ? 'Earlier analyzed drive' : 'Completed drive' }} {{ offroad.route }}</p><p>{{ learningReason(offroad.reason) }}</p><p v-if="offroad.checks">{{ offroad.checks.passed }} / {{ offroad.checks.required }} controller and encoder windows passed.</p></details></template>
          <div v-if="!bluetooth && preference?.controller === 'torque'" class="gx-tuner__drive-actions">
            <button type="button" class="gx-btn gx-btn--tonal" @click="go('/recordings')">Review a recording segment</button>
          </div>
          <ol v-if="historyRows.length" class="gx-tuner__timeline"><li v-for="(row, index) in historyRows" :key="index"><span class="gx-tuner__timeline-dot" :class="{ 'gx-tuner__timeline-dot--applied': row.applied }"></span><div><strong>{{ historyTitle(row.status) }}</strong><p>{{ learningReason(row.reason) }}</p><small>{{ row.time }}<template v-if="row.applied"> · Applied at that time</template></small></div></li></ol>
          <div v-else-if="!offroad" class="gx-tuner__empty"><i class="bi bi-clock-history" aria-hidden="true"></i><h4>{{ current?.status === 'unavailable' ? 'Drive review could not finish' : 'Waiting for a drive report' }}</h4><p>{{ current?.status === 'unavailable' ? learningReason(current.reason) : 'This will show real collection, trial and rollback events as the learner reports them.' }}</p></div>
          <button v-if="(report?.history.length || 0) > 6" type="button" class="gx-btn gx-btn--tonal" @click="showAllHistory = !showAllHistory">{{ showAllHistory ? 'Show recent activity' : 'Show all reported activity' }}</button>
        </section>
        <details class="gx-card gx-tuner__section gx-tuner__disclosure gx-disclosure"><summary>Diagnostics &amp; source details</summary><dl class="gx-tuner__diagnostics"><template v-if="tracking"><dt>Live learner state</dt><dd>{{ tracking.status }}</dd><dt>Live learner reason</dt><dd>{{ tracking.reason }}</dd></template><template v-if="trackingProgress"><dt>Paired inputs retained</dt><dd>{{ amount(trackingProgress.readyPairs) }}</dd></template><dt>Legacy collector state</dt><dd>{{ readable(current?.status) }}</dd><dt>Legacy collector reason</dt><dd>{{ readable(current?.reason) }}</dd><dt>Legacy retained blocks</dt><dd>{{ amount(current?.progress?.blocks) }}</dd><template v-if="current?.fit"><dt>Latest legacy fit</dt><dd>{{ readable(current.fit.status) }} · {{ readable(current.fit.reason) }}</dd><dt>Training / held-out windows</dt><dd>{{ amount(current.fit.trainWindows) }} / {{ amount(current.fit.heldoutWindows) }}</dd></template><template v-if="losses"><dt>Baseline / candidate loss</dt><dd>{{ losses.baseline.toPrecision(5) }} / {{ losses.learned.toPrecision(5) }}</dd></template><template v-for="[key, value] in details" :key="key"><dt>{{ detailLabel(key) }}</dt><dd>{{ detailText(value) }}</dd></template></dl>
          <template v-if="trackingPlot"><h4>Delay-paired error</h4><PlotGraph :chart="pairedErrorChart" title="Delay-paired steering error" /><p class="gx-tuner__caption">Episode {{ trackingPlot.episodeId }} · {{ trackingPlot.sampled ? 'Selected' : 'All' }} original endpoints. No interpolation.</p><p class="gx-tuner__caption">Control / applied output / pose: {{ sourceSeconds(trackingPlot.points.at(-1).controlMonoTime) }} / {{ sourceSeconds(trackingPlot.points.at(-1).applyMonoTime) }} / {{ sourceSeconds(trackingPlot.points.at(-1).poseMonoTime) }} monotonic seconds.</p></template>
        </details>
      </section>
    </template>
  </div>`,
}
