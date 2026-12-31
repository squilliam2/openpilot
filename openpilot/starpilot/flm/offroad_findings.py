"""Display and pool observations from independently assessed parked routes."""

import math
from statistics import median
from typing import Any

from openpilot.starpilot.flm import sonata_wander_review as wander_review
from openpilot.starpilot.flm.offroad_cache import MAX_CHECKPOINTS
from openpilot.starpilot.flm.offroad_route import LOCAL_ID, original_segment_hashes
from openpilot.starpilot.flm.offroad_store import MAX_ROUTE_STEP, RouteScope
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES as NAMES

ZERO = dict.fromkeys(NAMES, 0.0)
# The overall review's list of pooled drives (route, time, found); the count itself is never truncated.
MAX_LISTED_ROUTES = 64
WANDER_OPEN_MPS = 1000.0


def assessment_segment_hashes(receipt):
  return original_segment_hashes(receipt.get('segments', ()),
                                 intact=receipt.get('decoded_segments') if receipt.get('truncated_tail') is True else None)


def calibration_phase(phases):
  """Unknown or mixed learner state cannot qualify a new Sonata trial."""
  if type(phases) is not dict or len(phases) != 1:
    return None
  phase, samples = next(iter(phases.items()))
  if phase in ('initial_initial', 'initial_estimated', 'learned_initial', 'learned_estimated') and type(samples) is int and samples > 0:
    return phase
  return None


def wander_speeds(name):
  """Speeds (m/s) where one wander-voted setting acts (the policy's own knots); None for any other setting."""
  from openpilot.starpilot.flm.canonical_surface_adapter import DEADBANDS
  from openpilot.starpilot.flm.offroad_surface import CURVE_NAMES, CURVE_SPEEDS

  if name in wander_review.TAPERS:
    # These two reductions overlap. Neither switches off on the highway.
    return wander_review.taper_start(name), WANDER_OPEN_MPS
  for names in (CURVE_NAMES, DEADBANDS):
    if name in names:
      index = names.index(name)
      return CURVE_SPEEDS[max(index - 1, 0)], CURVE_SPEEDS[index + 1] if index + 1 < len(CURVE_SPEEDS) else WANDER_OPEN_MPS
  return None


def recent_findings(cache, results, display, *, automatic=False, vote_bounds=None):
  """Keep compatible provisional findings; never merge save decisions or evidence counts."""
  from openpilot.starpilot.flm.offroad_surface import route_bounds, route_values
  from openpilot.starpilot.flm.review_settings import compatible_review_values, review_evidence_bounds, same_review_controller, verified_start

  latest = results[0]
  if latest.get('status') not in ('collecting', 'ready_for_next_drive', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'):
    return display

  history = cache.route_reviews()
  documents = {entry['result']['assessment_sha256']: entry['binding'] for entry in history.values()}

  def binding(digest):
    if digest not in documents:
      original = cache.get(digest)
      # Retain only the identity fields during this pass, not whole decoded reports.
      keys = ('current_scope', 'route', 'review_settings_sha256', 'vehicle', 'recommendation_policy', 'steering_calibration', 'wander_coordinates',
              'straight_conflicts', 'wander_bands', 'manual_sonata_review')
      summary = {k: original['assessment'][k] for k in keys if k in original['assessment']}
      summary['first_evidence_ns'], summary['last_evidence_ns'] = review_evidence_bounds(original['assessment'])
      documents[digest] = {'kind': original['kind'], 'assessment': summary}
    return documents[digest]

  def first_recording(digest):
    evidence = binding(digest)['assessment']
    return verified_start(evidence.get('first_evidence_ns'), evidence.get('last_evidence_ns'))

  def source(value):
    document = binding(value['assessment_sha256'])
    assessment = document['assessment']
    receipt = assessment['route']
    if (document['kind'] not in ('completed_assessment', 'partial_assessment')
        or document['kind'] == 'partial_assessment' and value.get('partial_drive') is not True
        or receipt['route_id'] != value['completed_route'] or receipt['source_sha256'] != value['source_sha256']):
      raise ValueError('Source-bound recent findings required')
    scope = RouteScope(**assessment['current_scope']).validate()
    if receipt['cp_sha256'] != scope.cp_sha256:
      raise ValueError('Recent finding vehicle identity changed')
    partial = document['kind'] == 'partial_assessment'
    stamp = receipt.get('last_intact_wall_ns') if partial else receipt.get('completed_wall_ns')
    if type(stamp) is not int or stamp <= 0:
      raise ValueError('Original recent-drive chronology required')
    vehicle = assessment.get('vehicle', value.get('vehicle'))
    if vehicle is not None and value.get('vehicle') != vehicle:
      raise ValueError('Recent finding vehicle fingerprint changed')
    return (scope, partial, stamp, assessment.get('review_settings_sha256'), vehicle, assessment.get('recommendation_policy'),
            partial and receipt.get('truncated_tail') is True)

  try:
    current_scope, _, latest_stamp, current_settings, current_vehicle, _, _ = source(latest)
    latest_evidence = binding(latest['assessment_sha256'])['assessment']
    active_phase = latest_evidence.get('steering_calibration')
    if 'configured_values' in latest:
      current = route_values(latest['configured_values'])
    elif 'review_values' in latest:
      current = route_values(latest['review_values'])
    else:
      current = ZERO if latest.get('saved_adjustments') == 0 else None
  except (KeyError, OSError, TypeError, ValueError):
    return display
  if current is None:
    return display

  def is_compatible(scope, settings, vehicle):
    if current_vehicle is not None and vehicle is not None and vehicle != current_vehicle:
      return False
    if settings is not None and current_settings is not None and settings != current_settings:
      return False
    return scope == current_scope or (type(settings) is str and len(settings) == 64 and not settings.strip('0123456789abcdef')
      and settings == current_settings and same_review_controller(scope, current_scope, same_fingerprint=bool(vehicle and vehicle == current_vehicle)))

  compatible = []
  for index, value in enumerate([*results, *(entry['result'] for entry in history.values())]):
    try:
      scope, partial, stamp, settings, vehicle, _, _ = source(value)
    except (KeyError, OSError, TypeError, ValueError):
      continue
    if is_compatible(scope, settings, vehicle):
      compatible.append((stamp, index, partial, value))
  # Checkpoints schedule work. The separate history holds original votes, including backfilled drives.
  # Every route behind a pooled finding casts one vote per coordinate. A route
  # can be reviewed more than once (sections reviewed while it was still partial, then the whole drive); those are
  # still one drive, voting from its whole-drive review once there is one, else its newest section. A direction
  # backed by at least two thirds of the voting routes is shown with the median of its proposed steps; otherwise the
  # coordinate is reported as conflicting. A refusal from the newest route blocks the coordinate; older abstentions
  # do not count against the majority.
  reviewed = {}  # route -> newest review time, findings or not

  def note(route, stamp):
    reviewed[route] = max(reviewed.get(route, stamp), stamp)

  # candidates[route][name]: that route's votes, one per reviewed source of the route (first seen = newest view).
  # A pooled finding the combined check cut down was stored at the cut-down value, and later reviews carried that copy
  # forward, so the original drive's value never came back. The cutting review recorded the original next to the cut:
  # [name, baseline, target, offered, route, windows] (route = the finding's source drive), or [name, baseline, target,
  # offered] in the first version, whose source drive is in that review's recommendation_sources. Votes use the
  # original; this review applies the current check again (besttest, Dec 9).
  cut = {}
  for _, _, _, value in sorted(compatible, key=lambda row: (-row[0], row[1])):
    held_rows = value.get('combined_limit_held')
    for held_row in held_rows if type(held_rows) in (list, tuple) else ():
      if (type(held_row) not in (list, tuple) or len(held_row) not in (4, 6) or held_row[0] not in NAMES
          or not all(type(number) in (int, float) and math.isfinite(number) for number in held_row[1:4])):
        continue
      try:
        origin = held_row[4] if len(held_row) == 6 else dict(value.get('recommendation_sources', ())).get(held_row[0])
      except (TypeError, ValueError):
        continue
      if type(origin) is str:
        cut.setdefault((held_row[0], held_row[1], held_row[3], origin), held_row[2])  # newest review first
  candidates, best, seen = {}, {}, set()  # best[route] = (rank, source_sha256): whole-drive review first, then newest
  order = 0
  for checkpoint_stamp, _, checkpoint_partial, value in sorted(compatible, key=lambda row: (-row[0], row[1])):
    if value['source_sha256'] in seen:
      continue
    seen.add(value['source_sha256'])
    # A stored checkpoint's 'recommendations' is the pooled view: it carries older drives' findings
    # forward (with provenance) but drops coordinates its own drive disagreed on. The drive's own findings
    # vote first, then the carried ones; checkpoints written before this field use the pooled view only.
    groups = [('recommendations', 'recommendation_assessments', 'recommendation_sources')]
    if 'drive_recommendations' in value:
      groups.insert(0, ('drive_recommendations', 'drive_recommendation_assessments', 'drive_recommendation_sources'))
    rows_with_keys = []
    if not automatic:
      # Use only original votes. A pooled copy can differ from the source
      # and must never qualify a change, even after checkpoint rotation.
      manual = binding(value['assessment_sha256'])['assessment'].get('manual_sonata_review')
      if manual and compatible_review_values(manual['values'], current, latest.get('accepted_at_ns', {}), checkpoint_stamp):
        rows_with_keys.extend((row, '', '') for row in manual['rows'])
    for row_key, link_key, source_key in groups:
      group = value.get(row_key, ())
      if type(group) in (list, tuple):
        rows_with_keys.extend((row, link_key, source_key) for row in group)
    sources = [(value['completed_route'], value['source_sha256'], checkpoint_partial, checkpoint_stamp)]
    for row, link_key, source_key in rows_with_keys:
      if type(row) is not dict:
        continue
      name = row.get('parameter')
      if (name not in NAMES or name in latest.get('manual_locked_parameters', ())
          or type(row.get('baseline')) not in (int, float) or row['baseline'] != current[name]
          or type(row.get('reason')) is not str or len(row['reason']) > 240):
        continue
      try:
        provenance = value.get(link_key, ())
        links = [link for link in provenance if type(link) in (list, tuple) and len(link) == 3 and link[0] == name]
        if len(links) > 1:
          continue
        routes = dict(value.get(source_key, ()))
        if links and routes[name] in history and link_key == 'recommendation_assessments':
          # A carried median can differ from its named drive's own vote.
          continue
        origin = dict(value, assessment_sha256=links[0][1], source_sha256=links[0][2], completed_route=routes[name]) if links else value
        if links:
          origin['partial_drive'] = binding(links[0][1])['kind'] == 'partial_assessment'
        origin_scope, origin_partial, origin_stamp, origin_settings, origin_vehicle, origin_policy, origin_tail = source(origin)
        original = binding(origin['assessment_sha256'])['assessment'].get('manual_sonata_review')
        if row['reason'] == MANUAL_SONATA and link_key:
          continue  # Never use a previously pooled estimate as another vote.
        if original and (automatic or not compatible_review_values(original['values'], current, latest.get('accepted_at_ns', {}), origin_stamp)):
          continue
        cutoff = latest.get('accepted_at_ns', {}).get(name)
        if cutoff is not None:
          # Include every pooled source. An older index without chronology cannot prove freshness.
          if type(cutoff) is not int or not 0 < cutoff < first_recording(origin['assessment_sha256']):
            continue
        if origin_partial and current[name] != 0 and origin_policy not in ('recorded_baseline_v1', 'recorded_baseline_v2'):
          continue  # Older partial reports may contain steps rebased onto a saved value.
        if not is_compatible(origin_scope, origin_settings, origin_vehicle):
          continue
        if automatic and origin_partial and (not origin_tail or origin_scope.controller_mode != 'sonata'):
          continue
        origin = dict(origin, truncated_tail=origin_tail)
      except (KeyError, OSError, TypeError, ValueError):
        continue
      origin_route, origin_source = origin['completed_route'], origin['source_sha256']
      sources.append((origin_route, origin_source, origin_partial, origin_stamp))
      # One vote per ORIGINATING review: a checkpoint carries earlier drives' findings forward with
      # provenance links, and counting the carrier as well would let one drive vote twice.
      per_source = candidates.setdefault(origin_route, {}).setdefault(origin_source, {})
      if name in per_source:
        continue
      target = row.get('target')
      if link_key == 'recommendation_assessments' and type(target) in (int, float):  # pooled copy: undo an earlier cut
        target = cut.get((name, row['baseline'], target, origin_route), target)
      if target is None or row.get('reason') in (
        'conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step', 'controller_checks_did_not_support_change'
      ):
        per_source[name] = (None, row, origin, origin_route, origin_partial)
        continue
      low, high = route_bounds(name)
      if (type(target) not in (int, float) or not math.isfinite(target) or not low <= target <= high
          or not 1e-12 < abs(target - current[name]) <= MAX_ROUTE_STEP + 1e-12
          or type(row.get('whole_windows')) is not int or not 0 < row['whole_windows'] < 2**63):
        continue
      per_source[name] = (target - current[name], row, origin, origin_route, origin_partial)
    for route, digest, partial, stamp in sources:
      note(route, stamp)
      rank = (not partial, stamp, -order)
      if route not in best or rank > best[route][0]:
        best[route] = (rank, digest)
      order += 1
  note(latest['completed_route'], latest_stamp)
  # Manual review keeps compatible pending suggestions. Automatic trials
  # only count original evidence in the logger window, even when a newer
  # checkpoint carries a copy or we are assessing a backlog recording.
  pooled = sorted(reviewed, key=lambda route: (-reviewed[route], route))
  if automatic:
    newest = max(compatible, key=lambda row: row[0])[3]['completed_route']
    if LOCAL_ID.fullmatch(newest):
      counter = int(newest.split('--')[0], 16)
      pooled = [route for route in pooled if LOCAL_ID.fullmatch(route) and
                (counter - int(route.split('--')[0], 16)) % 2**32 < MAX_CHECKPOINTS]
    pooled = pooled[:MAX_CHECKPOINTS]
  votes, contributing, counted_segments = {}, set(), set()
  for route in pooled:  # newest route first, so a name's first vote is the newest route's
    if route not in best:
      continue
    entries = candidates.get(route, {}).get(best[route][1], {})
    if automatic and entries:
      origin = next(iter(entries.values()))[2]
      evidence = binding(origin['assessment_sha256'])['assessment']
      if current_scope.controller_mode == 'sonata' and current_scope.controller_domain == 'torque':
        prior_phase = calibration_phase(evidence.get('steering_calibration'))
        if prior_phase is None or prior_phase != calibration_phase(active_phase):
          continue  # Preserve all reviews for manual use. Pool automatic votes within one native learning state.
      receipt = evidence['route']
      require_provenance = receipt.get('truncated_tail') or (current_scope.controller_mode == 'sonata' and active_phase)
      if require_provenance and 'segments' not in receipt and 'segment_hashes' not in receipt:
        # Older compact reviews can be checked only while the full report remains.
        try:
          receipt = cache.get(origin['assessment_sha256'])['assessment']['route']
        except (KeyError, OSError, ValueError, TypeError):
          continue
      digests = assessment_segment_hashes(receipt) if 'segments' in receipt else set(receipt.get('segment_hashes', ()))
      if require_provenance and not digests:
        continue
      if counted_segments & digests:
        continue
      counted_segments.update(digests)
    for name, entry in entries.items():
      if automatic and ((entry[4] and not entry[2].get('truncated_tail'))
                        or entry[1]['reason'] in (TRACKING_ONLY, 'partial_drive_provisional_only')):
        continue
      if automatic and current_scope.controller_mode == 'sonata' and wander_speeds(name) is not None and entry[0] is not None:
        own = binding(entry[2]['assessment_sha256'])['assessment']
        if 'straight_conflicts' not in own:
          # Legacy compact receipts lack the disputed names. A surviving full
          # report can establish that no settings were disputed. Otherwise keep
          # the historical review visible without treating it as new agreement.
          try:
            full = cache.get(entry[2]['assessment_sha256'])['assessment']
          except (KeyError, OSError, ValueError, TypeError):
            continue
          if full.get('counts', {}).get('center_conflicting_settings'):
            continue
          own['straight_conflicts'] = []
        if name in own['straight_conflicts']:
          continue
      if automatic and name in latest_evidence.get('wander_coordinates', ()) and entry[0] is not None:
        # A turn symptom can touch the same threshold. It is not a second wander observation.
        own = binding(entry[2]['assessment_sha256'])['assessment']
        supporting = any(entry[0] * (row['target'] - current[name]) > 0 for row in latest.get('recommendations', ())
                         if row['parameter'] == name and row.get('target') is not None)
        if supporting:
          if name not in own.get('wander_coordinates', ()) and entry[1]['reason'] != 'observed_center_wander_center':
            continue
          band = latest_evidence.get('wander_bands', {}).get(name)
          if band is not None:
            prior_band = own.get('wander_bands', {}).get(name)
            if 'wander_bands' not in own:
              # Existing reports may predate the compact speed evidence.
              # Reconstruct only from original windows at this tune.
              try:
                original = cache.get(entry[2]['assessment_sha256'])['assessment']
                prior_band = wander_review.event_band(original, current, name, wander_speeds(name), motion=entry[0] > 0)
              except (KeyError, OSError, TypeError, ValueError):
                continue
            if prior_band != band:
              continue  # Never discard opposing evidence or a refusal by speed.
      votes.setdefault(name, []).append(entry)
      if entry[0] is not None:
        if automatic and vote_bounds is not None:
          digest = entry[2]['assessment_sha256']
          start = first_recording(digest)
          end = binding(digest)['assessment']['last_evidence_ns'] if start else 0
          first, last = vote_bounds.get(name, (start, end))
          vote_bounds[name] = min(first, start), max(last, end)
        contributing.add(route)
  from openpilot.starpilot.flm.combined_limit import within_combined_limit
  found, origins, assessments, support, held = {}, {}, {}, [], []
  for name in NAMES:
    ordered = votes.get(name, ())
    entries = [entry for entry in ordered if entry[0] is not None]
    if not entries:
      continue
    up = [entry for entry in entries if entry[0] > 0]
    down = [entry for entry in entries if entry[0] < 0]
    if ordered[0][0] is None:
      # The newest drive refused or could not support this change: older suggestions are not resurrected.
      support.append([name, len(up), len(down), 'refused'])
      continue
    major, minor = (up, down) if len(up) >= len(down) else (down, up)
    if len(major) < 2 * len(minor):
      support.append([name, len(up), len(down), 'conflicting'])
      continue
    low, high = route_bounds(name)
    if not automatic and current_scope.controller_mode == 'sonata' and current_vehicle == 'HYUNDAI_SONATA_HYBRID':
      # Rebuild the running estimate in drive order. Only original targets
      # relative to the actual driven value count, once per recording. An
      # unaccepted estimate must never be treated as the car's applied tune.
      delta = 0.
      for count, entry in enumerate(reversed(major), 1):
        delta += (entry[0] - delta) / count
    else:
      delta = median(entry[0] for entry in major)
    target = round(max(low, min(high, current[name] + max(-MAX_ROUTE_STEP, min(MAX_ROUTE_STEP, delta)))), 12)
    if not 1e-12 < abs(target - current[name]):
      continue
    limited = within_combined_limit(current, name, target, controller_mode=current_scope.controller_mode)
    newest = major[0]
    if limited != target:
      held.append([name, current[name], target, limited, newest[3], newest[1]['whole_windows']])
    if limited is None:
      support.append([name, len(up), len(down), 'combined_limit'])
      continue
    target = limited
    # Evidence is the newest agreeing drive's own windows: drives are never summed into stronger evidence.
    row = dict(newest[1], target=target)
    if any(entry[1]['reason'] == MANUAL_SONATA for entry in major):
      row['reason'] = MANUAL_SONATA
    elif any(entry[1]['reason'] == TRACKING_ONLY for entry in major):
      row['reason'] = TRACKING_ONLY
    elif any(entry[4] and not entry[2].get('truncated_tail') for entry in major):
      row['reason'] = 'partial_drive_provisional_only'
    found[name] = row
    origins[name] = newest[2]['completed_route']
    assessments[name] = [name, newest[2]['assessment_sha256'], newest[2]['source_sha256']]
    support.append([name, len(up), len(down), 'agreed'])
  rows = [found[name] for name in NAMES if name in found]
  # Drives reviewed: the current drive and every drive behind a pooled finding or refusal, so the summary is the
  # same whichever kept reviews a caller passes (a fresh review or a repeated poll of the same drive).
  voters = {entry[3] for entries in votes.values() for entry in entries}
  if latest['completed_route'] in pooled:
    voters.add(latest['completed_route'])
  voters.update(route for route in pooled if route in history)
  listed = sorted(voters, key=lambda route: (-reviewed[route], route))
  own = 'drive_recommendations' in display
  return dict(display, recommendations=rows, recommendation_count=len(rows),
              drive_recommendations=list(display['drive_recommendations'] if own else display.get('recommendations', ())),
              drive_recommendation_assessments=list(display.get('drive_recommendation_assessments' if own else 'recommendation_assessments', ())),
              drive_recommendation_sources=list(display.get('drive_recommendation_sources' if own else 'recommendation_sources', ())),
              recommendation_sources=[[row['parameter'], origins[row['parameter']]] for row in rows],
              recommendation_assessments=[assessments[row['parameter']] for row in rows],
              combined_limit_held=held,
              overall_review={'drives_reviewed': len(listed), 'drives_with_findings': len(contributing), 'coordinates': support,
                              # newest first; bounded so the stored review stays small
                              'routes': [[route, reviewed[route], route in contributing] for route in listed[:MAX_LISTED_ROUTES]]})


POOLED_POLICY = 'pooled_agreement_v1'
POOLED_MIN_DRIVES = 2
POOLED_MAX_GUARD_COHORTS = 4
MANUAL_SONATA = 'matched_sonata_settings_manual_review'
TRACKING_ONLY = 'center_wander_unverified_tune'
POOLED_REFUSALS = (MANUAL_SONATA, TRACKING_ONLY, 'conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step',
                   'controller_checks_did_not_support_change', 'partial_drive_provisional_only')


def pooled_agreement_proposals(cache, display, results, current, locked, scope, step):
  """Changes that two or more independent reviewed drives agree on, this drive included, with none disagreeing.

  This is the overall review's own vote (recent_findings): a coordinate counts only when every drive that
  voted on it points the same way. The step is the agreed median, bounded by the per-drive step (Fast Auto
  Tune sets it) and the coordinate's envelope; on the Sonata controller the verified paired offset is added.
  A proposal is only a candidate: it still has to pass the controller/encoder checks on this drive's own
  windows and then the next-drive comparison, which rolls it back if tracking gets worse.
  """
  from openpilot.starpilot.flm.offroad_coordinate_policy import offsets_for
  from openpilot.starpilot.flm.offroad_surface import route_bounds

  vote_bounds = {}
  pooled = recent_findings(cache, results, display, automatic=True, vote_bounds=vote_bounds)
  overall = pooled.get('overall_review')
  if type(overall) is not dict or type(overall.get('coordinates')) is not list:
    return []
  own = {row['parameter']: row for row in display.get('recommendations', ()) if type(row) is dict and row.get('parameter') in NAMES}
  rows = {row['parameter']: row for row in pooled.get('recommendations', ()) if type(row) is dict and row.get('parameter') in NAMES}
  offsets = offsets_for(scope) or {}
  found = []
  for entry in overall['coordinates']:
    if type(entry) not in (list, tuple) or len(entry) != 4:
      continue
    name, up, down, verdict = entry
    if verdict != 'agreed' or name not in rows or name in locked or min(up, down) != 0 or max(up, down) < POOLED_MIN_DRIVES:
      continue
    row, mine = rows[name], own.get(name)
    target = row.get('target')
    if (type(target) not in (int, float) or not math.isfinite(target) or row.get('reason') in POOLED_REFUSALS or mine is None
        or type(mine.get('target')) not in (int, float) or mine.get('reason') in POOLED_REFUSALS
        or (mine['target'] - current[name]) * (target - current[name]) <= 0):
      continue  # This drive must itself support the same direction.
    low, high = route_bounds(name)
    target = round(max(low, min(high, current[name] + max(-step, min(step, target - current[name])))), 12)
    if not 1e-12 < abs(target - current[name]):
      continue
    values = dict(current, **{name: target})
    first, last = vote_bounds.get(name, (0, 0))
    rule = offsets.get(name, {}).get('+' if target > current[name] else '-')
    if rule is not None and rule[0] not in rows and rule[0] not in locked:
      other, ratio = rule
      # Pairing is optional. An accepted companion can change only when every
      # vote behind this offset, including pooled originals, postdates its own cutoff.
      cutoff = display.get('accepted_at_ns', {}).get(other)
      if cutoff is None or (type(cutoff) is int and 0 < cutoff < first):
        other_low, other_high = route_bounds(other)
        values[other] = round(max(other_low, min(other_high, current[other] + max(-step, min(step, ratio * abs(target - current[name]))))), 12)
    found.append((-max(up, down), NAMES.index(name), {
      'values': values, 'parameter': 'stable:' + name, 'delta': target - current[name], 'policy': POOLED_POLICY, 'drives': max(up, down),
      'vote_bounds': (first, last),
    }))
  return [proposal for *_, proposal in sorted(found, key=lambda item: item[:2])]


def reported_checkpoint(cache, results):
  """Display useful current-profile evidence without changing any saved decision."""
  skipped = [row for row in results if row.get('route_skipped') is True]
  usable = [row for row in results if row.get('route_skipped') is not True]
  if skipped:
    value: dict[str, Any] = dict(reported_checkpoint(cache, usable), source_is_latest=False) if usable else dict(results[0])
    faults = []
    for row in skipped:
      for fault in row.get('skipped_routes', ()):
        if fault not in faults and len(faults) < 16:
          faults.append(fault)
    value['skipped_routes'] = faults
    return value
  latest = results[0]

  def has_windows(value):
    counts = value.get('analysis_counts', {})
    return type(counts) is dict and any(type(counts.get(key)) is int and counts[key] > 0
               for key in ('qualified_whole_windows', 'stable_qualified_whole_windows', 'diagnostic_whole_windows'))

  def scope(value):
    document = cache.get(value['assessment_sha256'])
    assessment = document['assessment']
    source = assessment['route']
    if (document['kind'] != 'completed_assessment' or source['route_id'] != value['completed_route']
        or source['source_sha256'] != value['source_sha256']):
      raise ValueError('Source-bound completed assessment required for retained findings')
    return RouteScope(**assessment['current_scope']).validate()

  if (latest.get('status') != 'collecting' or latest.get('reason') != 'more_independent_eligible_tracking_required'
      or has_windows(latest)):
    return recent_findings(cache, results, latest)
  try:
    current_scope = scope(latest)
  except (KeyError, OSError, TypeError, ValueError):
    return latest
  compatible = []
  for candidate in results:
    try:
      if candidate.get('status') == 'collecting' and scope(candidate) == current_scope:
        compatible.append(candidate)
    except (KeyError, OSError, TypeError, ValueError):
      continue
  # Recording order and input coverage choose the report, never fit quality or approval.
  retained = next((value for value in compatible if has_windows(value)), None)
  if retained is None:
    return recent_findings(cache, results, latest)
  value = dict(latest)
  for key in ('completed_route', 'vehicle', 'analysis_counts', 'recorded_tracking', 'source_sha256', 'assessment_sha256',
              'recommendations', 'suggestions', 'suggestion_count', 'qualification_summary'):
    if key in retained:
      value[key] = retained[key]
    else:
      value.pop(key, None)
  value['analysis_counts'] = dict(value['analysis_counts'])
  for key in ('evidence_drives', 'evidence_windows'):
    counts = [r.get('analysis_counts', {}).get(key, 0) for r in compatible if type(r.get('analysis_counts')) is dict]
    value['analysis_counts'][key] = max((n for n in counts if type(n) is int and 0 <= n < 2**63), default=0)
  value['source_is_latest'] = False
  value['retained_decision'] = retained['reason']
  value['latest_recording'] = {key: latest[key] for key in ('completed_route', 'reason', 'analysis_counts')}
  return recent_findings(cache, results, value)  # Save, application and rollback fields stay with the latest assessment.
