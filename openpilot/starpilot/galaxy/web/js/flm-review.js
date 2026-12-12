import { SPEED_FRICTION_NAMES as FRICTION_NAMES, SURFACE_GROUPS, SONATA_CENTER_NAMES, SONATA_UNITS, SONATA_CALIBRATION_NAMES, SONATA_SPEED_GROUPS, ROUTE_REVIEW_NAMES, isConsistentSuggestion, learningReason } from './flm-training-results.js'

export function dialPercent(value, name) {
  if (!Number.isFinite(value)) return 'Not reported'
  if (SONATA_UNITS[name]) {
    const [factor, unit] = SONATA_UNITS[name]
    return `${Number((value * factor).toFixed(4))} ${unit}`
  }
  const percent = value * 100
  return `${percent !== 0 && Math.abs(percent) < .000001 ? percent.toPrecision(3) : Number(percent.toFixed(6))}%`
}

export function ideaStatus(row) {
  if (row.blockedByLimit) return 'Steering adjustment limit'
  if (row.reason === 'partial_drive_provisional_only') return 'Partial-drive suggestion'
  if (row.target === null) return 'Conflicting findings'
  if (row.reason === 'heldout_profile_does_not_support_training_step') return 'Not confirmed across the drive'
  if (row.reason === 'training_candidate_not_independently_confirmed') return 'Possible change'
  if (row.reason === 'independent_support_for_frozen_training_profile') return 'Repeated finding'
  return 'Suggested change'
}

export function ideaExplanation(row) {
  if (row.blockedByLimit) return 'Your current tune has no room for this adjustment within StarPilot’s 25% steering adjustment limit.'
  if (!isConsistentSuggestion(row)) return 'Different parts of the drive did not support the same change. Your tune was left unchanged.'
  const source = row.earlierDrive ? 'From an earlier drive with the same setup. ' : ''
  const next = !FRICTION_NAMES.includes(row.parameter) ? ' You can review the suggested value and adjust this setting manually while parked.' :
    ' Auto Learn will review it as more driving is recorded.'
  if (row.reason === 'partial_drive_provisional_only')
    return source + 'This suggestion comes from intact sections of an incomplete recording. Auto Learn will not save it automatically.' + next
  if (row.reason === 'independent_support_for_frozen_training_profile')
    return source + 'Separate parts of your drive support this suggestion. Auto Learn still needs to confirm the controller checks before saving it.' + next
  return source + 'Your drive suggests this change, but Auto Learn needs more evidence before saving it automatically.' + next
}

export function coordinateStatus(row) {
  if (!ROUTE_REVIEW_NAMES.includes(row?.coordinate)) return null
  if (row.coordinateLocked === true) return { label: 'Manual override', tone: 'manual', learning: 'Auto Learn locked for this setting' }
  if (typeof row.acceptedFindingValue !== 'number' || !Number.isFinite(row.acceptedFindingValue)) return null
  if (row.coordinateLocked === false && row.learningEligible === true)
    return { label: 'Change confirmed', tone: 'saved', learning: 'Eligible for Auto Learn' }
  return { label: 'Saved change', tone: 'neutral', learning: row.learningEligible === false ? 'Review needed before learning' : 'Learning eligibility unavailable' }
}

export function reviewModel(route, historical = false, updating = false) {
  if (!route) return { title: 'Your next drive starts here', description: 'After a completed drive, Auto Learn will show what it found and whether it saved a change.',
    next: 'Wait for a completed-drive report.', tone: 'neutral', manual: [], manualGroups: [], curve: [], other: [], findings: [], saved: [], areas: [], count: 0, available: 0, dropped: [] }
  const blocked = (route.heldBack || []).map(row => ({ ...row, target: null, blockedByLimit: true }))
  const findings = [...route.suggestions.filter(isConsistentSuggestion), ...blocked].map(row => ({ ...row,
    kind: ROUTE_REVIEW_NAMES.includes(row.parameter) && !FRICTION_NAMES.includes(row.parameter) ? 'manual' : FRICTION_NAMES.includes(row.parameter) ? 'curve' : 'earlier',
    destination: ROUTE_REVIEW_NAMES.includes(row.parameter) && !FRICTION_NAMES.includes(row.parameter) ? 'tuner-dial-' + row.parameter : FRICTION_NAMES.includes(row.parameter) ? 'tuner-friction' : 'tuner-earlier-findings',
  }))
  const manual = findings.filter(row => row.kind === 'manual')
  const curve = findings.filter(row => row.kind === 'curve')
  const other = findings.filter(row => row.kind === 'earlier')
  const manualGroups = [...SURFACE_GROUPS, { id: 'sonata-center', label: 'Center response by speed', names: SONATA_CENTER_NAMES },
    { id: 'sonata-calibration', label: 'Sonata calibration', names: SONATA_CALIBRATION_NAMES }, ...SONATA_SPEED_GROUPS].map(group => ({ ...group, findings: manual.filter(row => group.names.includes(row.parameter)) })).filter(group => group.findings.length)
  const saved = Object.entries(route.savedValues || {}).filter(([, value]) => value !== 0).map(([parameter, value]) => ({ parameter, value }))
  const areas = manualGroups.map(group => group.label)
  if (curve.length) areas.push('Small corrections by speed')
  if (other.length) areas.push('Earlier grouped findings')
  const count = findings.length
  const available = count - blocked.length
  let title = count ? 'Your drive suggestions' : 'Your drive review'
  if (['no_new_native_feasible_training_step', 'no_consistent_adjustment_in_completed_drive',
    'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application',
    'original_controller_or_registered_encoder_check_refused'].includes(route.reason)) title = count ? 'Your drive suggestions' : 'Your tune stayed the same'
  let description = count ? 'Review these suggestions alongside your saved tune. Auto Learn saves changes after confirming them against your driving.' :
    'No new change was saved. Your current tune stays in place, and there is nothing you need to do.'
  let tone = count ? 'review' : 'neutral'
  let next = count ? 'Auto Learn will save changes it can confirm. You can also review these suggestions and adjust the manual settings while parked.' : 'No action is needed. Auto Learn can review the next completed drive when it is enabled.'
  if (route.configurationState === 'ready_for_next_drive') {
    title = 'Auto Learn saved a tune'
    description = 'These are the last reported saved values. The controller checks that they match your setup before using them.'
    tone = 'saved'
    next = 'Your saved adjustments are ready for your next drive.'
  } else if (route.configurationState === 'rolled_back') {
    title = 'Your previous tune was restored'
    description = 'The trial was rolled back. Any other ideas below are separate from the restored tune.'
    tone = 'neutral'
    next = 'The restored values are listed in Your tune. Other findings are separate ideas.'
  } else if (['accepted', 'accepted_after_drive', 'retained_after_drive'].includes(route.configurationState)) {
    title = 'Your learned tune is saved'
    description = 'Your learned values are saved. In-use status is reported separately during driving.'
    tone = 'saved'
    next = 'The learned values are saved. The controller reports their use separately during driving.'
  }
  if (route.saved && !['ready_for_next_drive', 'accepted', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'].includes(route.configurationState)) {
    title = 'A configuration change was reported'
    description = 'The report does not identify its saved state. Check the latest report before treating it as ready for the next drive.'
    tone = 'neutral'
    next = 'Wait for a complete saved-state report before treating the change as ready.'
  }
  // A stale analysis heartbeat does not make findings old: the device still accepts them when bound to the current setup.
  if (historical && !updating && !count) {
    if (saved.length || ['ready_for_next_drive', 'accepted', 'accepted_after_drive', 'retained_after_drive'].includes(route.configurationState)) {
      tone = 'neutral'
      title = 'Previously saved tune'
      description = 'These saved values come from an earlier report. Current use is shown separately during driving.'
      next = 'Review the latest saved state before treating an earlier tune as current.'
    }
  }

  if (route.overall && route.overall.drives > 1 && (!historical || count)) {
    const conflicts = route.overall.coordinates.filter(row => !row.agreed).length
    title = count ? `Overall review of your last ${route.overall.drives} drives` : `Reviewed your last ${route.overall.drives} drives`
    description = count ?
      `${route.overall.withFindings} of ${route.overall.drives} reviewed drives support these changes. Each suggestion combines every drive that agreed on it` +
        (conflicts ? `; ${conflicts} setting${conflicts === 1 ? '' : 's'} with disagreeing drives ${conflicts === 1 ? 'was' : 'were'} left unchanged.` : '.') :
      'No change was supported across the reviewed drives. Your current tune stays in place.'
    if (tone === 'neutral' && count) tone = 'review'
  }
  if (route.truncatedTail) {
    // Every section read means the cut-off last one was read up to its break (owner, Dec 12).
    const [read, total] = route.partialSegments
    const coverage = read === total
      ? 'The final log was truncated. Auto Learn reviewed all ' + total + ' sections, the last one up to where it was cut off.'
      : 'The final log was truncated. Auto Learn reviewed ' + read + ' of ' + total + ' sections.'
    if (route.saved || route.configurationState === 'ready_for_next_drive') {
      description = coverage + ' ' + description
    } else {
      title = 'Intact drive sections analyzed'
      // With no findings, say why: the device's own decision for this drive, not just the coverage (owner, Dec 12).
      description = count ? coverage : coverage + ' ' + learningReason(route.reason)
      next = 'An automatic trial requires matching steering data and controller replay checks.'
      tone = count ? 'review' : 'neutral'
    }
  } else if (route.partial) {
    title = 'Part of your drive could be reviewed'
    description = `${route.partialSegments[0]} of ${route.partialSegments[1]} recorded sections were usable. Your saved tune stayed the same.`
    next = count ? 'These are provisional suggestions from those sections. This partial review will not change your tune automatically.' :
      'No supported suggestion was found in the usable sections. Your existing tune was kept.'
    tone = count ? 'review' : 'neutral'
  }
  if (!available && blocked.length) {
    description = 'Your drives supported changes that exceed the combined steering limit with your current tune.'
    next = 'Review the recorded values below.'
  }
  // Earlier suggestions this review no longer shows, with why; never counted as findings.
  // A setting the Sonata's by-speed settings took over is still tuned, through them: no notice for it (owner, Dec 11).
  const dropped = (route.dropped || []).filter(row => row.state !== 'replaced_by_speed_setting').map(row => ({ ...row, kind: FRICTION_NAMES.includes(row.parameter) ? 'curve' : 'manual' }))
  return { title, description, next, tone, manual, manualGroups, curve, other, findings, saved, areas, count, available, historical, dropped }
}

const REFUSAL_WHY = {
  heldout_profile_does_not_support_training_step: 'the sections held back for checking did not confirm it',
  controller_checks_did_not_support_change: 'the controller checks did not support it',
  conflicting_recorded_candidates: 'different parts of that drive pointed different ways',
}

// Why an earlier suggestion is no longer shown (besttest, Dec 9).
export function droppedText(row) {
  const drive = row.sourceRoute ? ` (${row.sourceRoute})` : ''
  if (row.state === 'saved') return 'It is now part of your saved tune.'
  if (row.state === 'setting_changed')
    return 'Your saved value for this setting changed after this suggestion, so it no longer applies. New drives are reviewed from the new value.'
  if (row.state === 'refused') {
    const why = REFUSAL_WHY[row.why] ? `: ${REFUSAL_WHY[row.why]}` : ''
    return `Your newest drive with this setting${drive} did not support the change${why}. Earlier suggestions for it stay set aside until a newer drive supports it again.`
  }
  if (row.state === 'conflicting')
    return `Your drives disagree: ${row.up} pointed up and ${row.down} pointed down. A change needs at least two thirds of the drives that voted on it.`
  if (row.state === 'whole_drive_did_not_confirm')
    return `It came from part of a drive${drive} reviewed before the recording finished. The review of the whole drive did not show the same change, so the whole drive's result is used.`
  if (row.state === 'replaced_by_speed_setting')
    return 'On the Sonata, the matching by-speed setting (turn entry, curve exit, center response or lane bias by speed) now learns this. Your saved value stays in use and Auto Learn no longer changes it, so this older suggestion is not offered.'
  return 'None of the drives kept for review (the newest 16) point to a change for this setting any more.'
}

export function ideaValue(row) {
  if (row.blockedByLimit) return dialPercent(row.baseline, row.parameter) + ' → ' + dialPercent(row.evidence, row.parameter)
  if (row.target === null) return 'No single suggested value'
  if (row.target === undefined) return `Change ${row.delta > 0 ? '+' : ''}${dialPercent(row.delta, row.parameter)}`
  return `${dialPercent(row.baseline, row.parameter)} → ${dialPercent(row.target, row.parameter)}`
}


export function ideaHeading(name) {
  if (SONATA_UNITS[name]) return SONATA_UNITS[name][2]
  const group = SONATA_SPEED_GROUPS.find(item => item.names.includes(name))
  if (group) return group.label.replace(' by speed', ' at ' + name.split('_')[3] + ' mph')
  const labels = {
    highway_center_taper_max: 'Highway steering smoothness', center_taper_max: 'Small straight-road corrections',
    ff_gain_left: 'Steering response in left turns', ff_gain_right: 'Steering response in right turns',
    turn_in_boost_left: 'Starting left turns', turn_in_boost_right: 'Starting right turns',
    unwind_taper_left: 'Finishing left turns', unwind_taper_right: 'Finishing right turns',
  }
  return labels[name] || SURFACE_GROUPS.find(group => group.names.includes(name))?.label || 'Steering setting to review'
}

export function curvePointLabel(name) {
  return { friction_threshold_crawl: 'Crawling speed', friction_threshold_low: 'Low speed',
    friction_threshold_mid: 'Mid speed', friction_threshold_fast: 'Higher speeds', friction_threshold_highway: 'Highway speed',
    friction_threshold_65_mph: '65 mph highway offset', friction_threshold_90_mph: '90 mph highway offset' }[name] || name
}

export function ideaDetails(row) {
  const baseline = [ ...(row.sourceRoute ? [{ label: 'Source drive', value: row.sourceRoute }] : []),
    ...(Number.isFinite(row.baseline) ? [{ label: 'Starting value', value: dialPercent(row.baseline, row.parameter) }] : []) ]
  if (row.blockedByLimit) return [...baseline, { label: 'Drives pointed to', value: dialPercent(row.evidence, row.parameter) }]
  if (row.target === null) return [...baseline, { label: 'Suggested value', value: 'No single suggested value' }]
  if (row.target === undefined) return [...baseline, { label: 'Suggested change', value: (row.delta > 0 ? '+' : '') + dialPercent(row.delta, row.parameter) }]
  const limited = Number.isFinite(row.limitedFrom) ? [{ label: 'Drives pointed to', value: dialPercent(row.limitedFrom, row.parameter) },
    { label: 'Why it is lower', value: 'Kept within StarPilot’s 25% steering adjustment limit' }] : []
  return [...baseline, { label: 'Suggested value', value: dialPercent(row.target, row.parameter) }, ...limited]
}
