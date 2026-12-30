"""Automatic parked route tuning. Live optimization is deliberately deferred."""

import json
import os
from pathlib import Path
import signal
import sys
import tempfile
import time
import traceback
from typing import Any

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.flm.training_report import report_path, READ_MAX_BYTES, _report_bounded
from openpilot.starpilot.galaxy.drive_history import MAX_ROOT_ENTRIES

REVIEW_FIELDS = ('completed_route', 'vehicle', 'analysis_counts', 'recorded_tracking', 'source_sha256', 'assessment_sha256',
                'recommendations', 'suggestions', 'suggestion_count', 'source_is_latest', 'latest_recording', 'skipped_routes',
                'partial_drive', 'partial_segments', 'omitted_segments', 'truncated_tail', 'recommendation_sources', 'recommendation_assessments',
                'overall_review', 'combined_limit_held', 'saved_adjustments', 'vehicle_identity', 'settings_waiting_for_a_new_drive')
STORED_STATES = ('ready_for_next_drive', 'accepted', 'accepted_after_drive', 'retained_after_drive', 'rolled_back')


def _review_source(cache, value, restart):
  document = cache.get(value['assessment_sha256'])
  source = document['assessment']['route']
  partial = document['kind'] == 'partial_assessment' and value.get('partial_drive') is True
  if (document['kind'] != 'completed_assessment' and not partial or source['route_id'] != value.get('completed_route')
      or source['source_sha256'] != value.get('source_sha256')):
    raise ValueError('Historical report source changed')
  stamp = source.get('last_intact_wall_ns') if partial else source.get('completed_wall_ns')
  # A decoded assessment can contain many windows. Keep only the timestamp and eligibility across reads.
  compatible = restart is None or restart.compatible(value['assessment_sha256'], document['assessment'])
  return (stamp if type(stamp) is int and stamp > 0 else None), compatible


def checkpoint_review(cache, value, *, original=False, restart=None):
  """Bind a failed-drive display copy to the same pooled decision, including an empty one."""
  from openpilot.starpilot.flm.review_display import DISPLAY_ERRORS, revision
  from openpilot.starpilot.flm.runtime_adapter_registry import digest

  if cache is None:
    return None
  prior = value.get('pending_review', value)
  if (type(prior) is not dict or not prior.get('assessment_sha256') or type(prior.get('recommendations')) is not list
      or original and 'drive_recommendations' not in prior):
    return None
  review = {key: prior[key] for key in (*REVIEW_FIELDS, 'status', 'reason') if key in prior}
  try:
    votes = revision(cache, 'route-reviews.json')
    signature = digest(('parked_review_copy_v1', votes, review))
    if not original:
      if signature != value.get('review_revision'):
        return None
      stamp, compatible = _review_source(cache, review, restart)
      if stamp is None or not compatible:
        return None
      if restart is not None:
        review = restart.project(review)
      if revision(cache, 'route-reviews.json') != votes:
        return None
  except DISPLAY_ERRORS:
    return None
  return review, signature


class StatusReport:
  def __init__(self, *, path=None, clock_ns=time.monotonic_ns, params=None):
    self.params = params
    self.path = report_path() if path is None else Path(path)
    self.clock_ns = clock_ns
    self.started = self.clock_ns()
    self.current: dict[str, Any] = {'status': 'collecting', 'reason': 'waiting_for_completed_drive', 'vehicle': ''}
    self.previous: dict[str, Any] = {}
    self.next_ns = 0
    self.diagnostics = None
    self.review_cache = None
    self.checked_directions = {}

  def set(self, value, *, diagnostic_value=None):
    # The eight scheduling checkpoints may predate a completed backfill. A skipped
    # recording must not roll the review back to an earlier vote or mix sources.
    review = self.previous
    if not review and 'pending_review' in value:
      from openpilot.starpilot.flm.review_display import RestartReview
      if (kept := checkpoint_review(self.review_cache, value, restart=RestartReview(self.params))) is not None:
        review = kept[0]
    failed = value.get('status') == 'unavailable' or value.get('reason') == 'skipped_unreadable_historical_drive'
    if (failed and not value.get('assessment_sha256') and type(review) is dict and review.get('assessment_sha256')
        and (not value.get('vehicle') or value['vehicle'] == review.get('vehicle'))):
      diagnostic_value = value if diagnostic_value is None else diagnostic_value
      route = value.get('completed_route')
      failure = {key: item for key, item in value.items() if key not in REVIEW_FIELDS or key in ('skipped_routes', 'vehicle_identity')}
      value = {**{key: review[key] for key in REVIEW_FIELDS if key in review}, **failure,
               'retained_analysis': False, 'retained_decision': review.get('reason', 'waiting_for_completed_drive')}
      # A recording that failed after it was read names its own drive: the review shown is then an earlier drive's.
      if type(route) is str and route and route != review.get('completed_route'):
        value.update(source_is_latest=False, latest_recording={'completed_route': route, 'reason': str(value.get('reason', ''))[:300]})
      # A failed or skipped recording writes no tune: keep the saved state shown with its review, as analyzing() does.
      if review.get('configuration_state') in STORED_STATES:
        value.update({key: review[key] for key in ('configuration_state', 'configured_values', 'qualification_summary') if key in review})
    changed = (self.current.get('status'), self.current.get('reason')) != (value.get('status'), value.get('reason'))
    self.current = dict(value)
    if self.diagnostics is not None:
      try:
        self.diagnostics.observe(value if diagnostic_value is None else diagnostic_value)
      except (OSError, ValueError, TypeError, AttributeError) as error:
        self.diagnostics.error = f'Diagnostic state could not be recorded: {type(error).__name__}'
    if not failed and value.get('completed_route') and value.get('status') != 'fitting':
      self.previous = dict(value)
    if changed or (value.get('assessment_sha256') and value.get('status') != 'fitting'):
      # Two routes can finish with the same reason inside the throttle interval.
      # Publish each durable result before progress starts for the following one.
      self.next_ns = 0

  def analyzing(self, value):
    # Keep the last completed findings and saved values readable during a fit.
    # They are historical display data, never current application or permission.
    previous = {key: self.previous[key] for key in REVIEW_FIELDS if key in self.previous}
    if previous:
      previous['retained_decision'] = self.previous.get('retained_decision', self.previous.get('reason', 'waiting_for_completed_drive'))
      if self.previous.get('configuration_state') in STORED_STATES:
        for key in ('configuration_state', 'configured_values', 'saved_adjustments', 'qualification_summary'):
          if key in self.previous:
            previous[key] = self.previous[key]
    counts = value.get('analysis_counts', {})
    if type(counts) is not dict:
      counts = {}
    phase = {'loading_parked_analysis': 'preparing', 'analyzing_last_completed_drive': 'reading',
             'verifying_recorded_drive': 'verifying'}.get(value['reason'], 'checking')
    progress = value.get('analysis_progress', {'phase': phase,
      'completed': counts.get('original_segments_reviewed'), 'total': counts.get('original_segments_available')})
    # Later checking callbacks may omit progress, but belong to the same active recording.
    if phase == 'checking' and 'analysis_progress' not in value:
      prior_progress = self.current.get('analysis_progress', {})
      progress.update({key: prior_progress[key] for key in ('recording_position', 'recording_total', 'older_available') if key in prior_progress})
    # Do not present an in-flight candidate as a completed, acceptable review.
    # A result carries its own immutable source and qualification decision.
    self.set({**previous, 'status': 'fitting', 'reason': value['reason'], 'retained_analysis': bool(previous),
              'analysis_progress': progress}, diagnostic_value={**value, 'status': 'fitting'})

  def restore(self, cache):
    """Recover historical display data, never a current tune or permission."""
    self.review_cache = cache
    self.previous = {}
    from types import SimpleNamespace
    from openpilot.starpilot.flm.offroad_worker import _recorded_values, recorded_recommendations, reported_checkpoint
    from openpilot.starpilot.flm.offroad_surface import route_values
    from openpilot.starpilot.flm.review_display import DISPLAY_ERRORS, RestartReview

    restart = RestartReview(self.params)
    try:
      latest = cache.latest()
      if latest is None or type(latest.get('result')) is not dict:
        return
      result = dict(latest['result'])
      # A failed drive's copy is display-only. It has no per-drive vote, locks or acceptance cutoffs.
      # Only use that copy if all eight real decisions have aged out, and never pool it again.
      decisions = [row['result'] for row in cache.checkpoints() if row['result'].get('status') != 'unavailable']
      if not decisions:
        kept = checkpoint_review(cache, result, restart=restart)
        if kept is not None and cache.latest() == latest:
          self.previous = kept[0]
        return
      if 'assessment_sha256' not in decisions[-1]:
        return  # A newer parked configuration refusal supersedes older assessments.
      result = {}
      ordered = []
      for index, value in enumerate(decisions):
        if 'assessment_sha256' not in value:
          continue
        stamp, compatible = _review_source(cache, value, restart)
        if not compatible:
          continue
        if stamp is not None:
          ordered.append((stamp, index, value))
        elif value == latest['result']:
          result = dict(value)  # Legacy unclocked assessment.
      if ordered:
        result = dict(reported_checkpoint(cache, [value for _, _, value in sorted(ordered, key=lambda row: row[:2], reverse=True)]))
      if result.get('completed_route') and 'recommendations' not in result:
        saved = cache.get(result['assessment_sha256'])
        assessment = saved['assessment']
        route = assessment['route']
        if (saved['kind'] != 'completed_assessment' or route['route_id'] != result['completed_route']
            or route['source_sha256'] != result['source_sha256']):
          return
        groups = assessment.get('groups', ())
        if not groups or any(g['original_metadata']['cp_sha256'] != route['cp_sha256'] for g in groups):
          return
        baselines = [route_values(_recorded_values(g['original_metadata'])) for g in groups]
        if baselines and all(values == baselines[0] for values in baselines):
          inputs = SimpleNamespace(groups=groups, diagnostic_groups=assessment.get('diagnostic_groups', ()))
          result['recommendations'] = recorded_recommendations(inputs, baselines[0], assessment)
      result = restart.project(result)
      if cache.latest() == latest:
        self.previous = result
    except DISPLAY_ERRORS:
      pass  # The normal worker reports unreadable inputs; historical display is optional.

  def _review_controller(self, value):
    """Read the completed review's controller, including carried findings. No settings or receipt changes."""
    from openpilot.starpilot.flm.offroad_store import RouteScope

    archived = None

    def source(digest, origin, route):
      nonlocal archived
      # The cache verifies an exact digest or a retained compact binding.
      # Cache only validated identities, never entire assessments or permissions.
      if any(type(h) is not str or len(h) != 64 or h.strip('0123456789abcdef') for h in (digest, origin)):
        raise ValueError('Invalid review binding')
      key = (digest, origin, route)
      if key not in self.checked_directions:
        try:
          doc = self.review_cache.get(digest)
        except FileNotFoundError:
          # A pooled review can reference many archived drives. Decode and
          # verify the entire compact index at most once per report.
          if archived is None:
            archived = {row['result']['assessment_sha256']: row['binding'] for row in self.review_cache.route_reviews().values()}
          doc = archived[digest]
        assessment = doc['assessment']
        receipt = assessment['route']
        scope = RouteScope(**assessment['current_scope']).validate()
        if (doc['kind'] not in ('completed_assessment', 'partial_assessment') or
            assessment['vehicle'] != 'HYUNDAI_SONATA_HYBRID' or scope.cp_sha256 != receipt['cp_sha256'] or
            receipt['route_id'] != route or receipt['source_sha256'] != origin or scope.controller_domain != 'torque' or
            scope.controller_mode not in ('sonata', 'starpilot', 'standard')):
          raise ValueError('Unverified recorded controller')
        if len(self.checked_directions) >= 64:
          self.checked_directions.clear()
        self.checked_directions[key] = scope.controller_mode
      return self.checked_directions[key]

    try:
      if self.review_cache is not None:
        mode = source(value['assessment_sha256'], value['source_sha256'], value['completed_route'])
        sources = value.get('recommendation_sources', ())
        if len(sources) > 35:
          return None
        routes = dict(sources)
        links = value.get('recommendation_assessments', ())
        if len(routes) != len(sources) or len(routes) != len(links) or set(routes) != {row[0] for row in links}:
          return None
        if all(source(digest, origin, routes[key]) == mode for key, digest, origin in links):
          return mode
    except (OSError, KeyError, ValueError, TypeError, AttributeError, IndexError, OverflowError, RecursionError):
      pass
    return None

  def publish(self):
    now = self.clock_ns()
    if now < self.next_ns:
      return
    self.next_ns = now + 1_000_000_000
    value = self.current
    counts = value.get('analysis_counts', {})
    if type(counts) is not dict:
      counts = {}

    def count(key):
      value = counts.get(key, 0)
      return value if type(value) is int and 0 <= value < 2**63 else 0

    details: dict[str, Any] = {'Analysis runs while parked': True, 'Next-drive trial is reversible': True, 'Physical road improvement proven': False}
    progress = value.get('analysis_progress')
    if value.get('status') == 'fitting' and type(progress) is dict and progress.get('phase') in ('preparing', 'reading', 'verifying', 'checking'):
      completed, total = progress.get('completed'), progress.get('total')
      if not (type(completed) is int and type(total) is int and 0 <= completed <= total <= MAX_ROOT_ENTRIES and total > 0):
        completed = total = None
      details['Parked analysis progress'] = [progress['phase'], completed, total]
      position, recordings = progress.get('recording_position'), progress.get('recording_total')
      if type(position) is int and type(recordings) is int and 0 <= position <= recordings <= MAX_ROOT_ENTRIES and recordings > 0:
        details['Parked recording queue'] = [position, recordings]
    if value.get('vehicle_identity') == 'unavailable':
      details['Recorded vehicle identity'] = 'unavailable'
    if self.diagnostics is not None and self.diagnostics.error:
      details['Diagnostic persistence error'] = self.diagnostics.error
    if value.get('skipped_routes'):
      details['Skipped recorded drives'] = [list(row) for row in value['skipped_routes'][:16]]
    if value.get('partial_drive') is True:
      details['Drive analysis is partial'] = True
      details['Partial drive segments'] = value['partial_segments']
      details['Omitted recorded segments'] = value['omitted_segments'][:16]
      if value.get('truncated_tail') is True:
        details['Final log segment truncated'] = True
    for key, title in (('source_sha256', 'Original completed route hash'), ('assessment_sha256', 'Offroad assessment hash')):
      if key in value:
        details[title] = value[key]
    from openpilot.starpilot.flm.canonical_surface_adapter import NAMES
    from openpilot.starpilot.flm.offroad_surface import CURVE_NAMES, route_values

    if 'completed_route' in value:
      details['Earlier analysis shown while updating'] = value.get('retained_analysis') is True
      details['Completed drive analyzed'] = value['completed_route']
      details['Earlier completed drive reviewed'] = value.get('source_is_latest') is False
      latest_recording = value.get('latest_recording')
      if type(latest_recording) is dict:
        details['Latest completed recording reviewed'] = latest_recording['completed_route']
        details['Latest recording analysis decision'] = latest_recording['reason']
        details['Findings retained from earlier drive'] = value['completed_route']
      details['Recorded steering observations'] = count('recorded_tracking')
      reviewed, available = count('original_segments_reviewed'), count('original_segments_available')
      if reviewed and available:
        details['Recorded drive coverage'] = f'{reviewed} of {available} original recorded segments reviewed'
      details['Joined steering observations'] = count('joined_tracking')
      details['Retained control windows'] = count('qualified_whole_windows')
      details['Retained tracking windows'] = count('stable_qualified_whole_windows')
      details['Drives in steering evidence history'] = count('evidence_drives')
      details['Control windows in steering evidence history'] = count('evidence_windows')
      details['Original controller observations'] = count('original_control_metadata_rows')
      if any(key.startswith('wheel_checked_') for key in counts if isinstance(key, str)):
        from openpilot.starpilot.flm.sonata_chatter import BANDS, CHANGES

        details['Wheel chatter by speed'] = [
          [count(f'wheel_{field}_{band}') for field in ('checked', 'flagged', 'matched')] for band in BANDS
        ]
        details['Wheel chatter during speed changes'] = [
          [count(f'wheel_checked_{kind}'), count(f'wheel_flagged_{kind}')] for kind in CHANGES
        ]
        if count('wheel_rechecked'):
          details['Higher rate wheel checks'] = [count(k) for k in ('wheel_rechecked', 'wheel_confirmed', 'wheel_request_confirmed')]
        if count('wheel_shifted_matches'):
          details['Shifted wheel checks'] = count('wheel_shifted_matches')
        if 'wheel_trial_verdict' in counts:  # Also published when too few minutes compared (verdict 0).
          details['Wheel chatter trial comparison'] = [count(f'wheel_trial_{k}') for k in (
            'before_checks', 'before_flags', 'after_checks', 'after_flags', 'before_minutes', 'after_minutes', 'verdict')]
        elif count('wheel_trial_pairs'):  # Saved by the earlier paired comparison.
          details['Wheel chatter trial'] = [count(f'wheel_trial_{k}') for k in ('pairs', 'before', 'after')]
        screens = [[band, *(count(f'wheel_gate_{band}_{field}') for field in ('training', 'heldout', 'minimum', 'low_error'))]
                   for band in range(3) if count(f'wheel_gate_{band}_minimum')]
        if screens:
          details['Center tracking screens'] = screens
      if count('center_runs'):
        details['Straight steering checks'] = [count('center_runs'), count('center_wander_events'), count('center_chatter_events')]
        if count('center_conflicting_settings'):
          details['Conflicting straight settings'] = count('center_conflicting_settings')
        if count('center_fast_events') or count('center_settling_windows'):
          details['Steering context checks'] = [count('center_fast_events'), count('center_settling_windows')]
        if count('center_motion_checked_windows'):
          details['Straight motion checks'] = [count('center_drift_events'), count('center_bias_events'), count('center_overshoot_events')]
      details['Controller eligibility refusals'] = count('controller_fit_refusals')
      details['Automatic configuration changed'] = bool(value.get('configuration_changed', False))
      details['Analysis decision'] = value.get('retained_decision', value['reason'])
      details['Saved route adjustment count'] = value.get('saved_adjustments')
      details['Recorded steering response'] = value.get('recorded_tracking')
      checks = value.get('qualification_summary')
      if checks is not None:
        details['Controller and encoder check windows'] = [checks['passed'], checks['required']]
        details['Automatic tune refusal reasons'] = [list(row) for row in checks['refusals']]
      suggestions = value.get('suggestions', ())
      details['Recorded route suggestions'] = [[s['parameter'], s['delta'], s['whole_windows'], s['qualification']] for s in suggestions[:16]]
      details['Recorded suggestion count'] = value.get('suggestion_count', len(suggestions))
      details['More recorded suggestions omitted'] = value.get('suggestion_count', len(suggestions)) > len(suggestions)
      waiting = value.get('settings_waiting_for_a_new_drive')
      if type(waiting) is int and 0 < waiting <= 35:
        details['Settings waiting for a new drive'] = waiting
      if 'recommendations' in value:
        recommendations = value['recommendations'][:35]
        details['Recorded coordinate recommendations'] = [
          [s['parameter'], s['baseline'], s['target'], s['whole_windows'], s['reason']]
          for s in recommendations
        ]
        details['Recorded route suggestions'] = [
          [s['parameter'], s['target'] - s['baseline'], s['whole_windows'], 'controller_native_checks_not_passed']
          for s in recommendations if s['target'] is not None
        ][:16]
        details['Recorded suggestion count'] = len(recommendations)
        details['More recorded suggestions omitted'] = False
        if 'recommendation_sources' in value:
          details['Recorded suggestion sources'] = value['recommendation_sources']
        if 'recommendation_assessments' in value:
          details['Recorded suggestion assessments'] = value['recommendation_assessments']
      # Limit history is independent of the list of values available to accept.
      held = value.get('combined_limit_held')
      if type(held) is list and held:
        details['Suggestions held to the combined steering limit'] = [list(row) for row in held]
      overall = value.get('overall_review')
      if type(overall) is dict:
        # The coordinate list has its own bounded reader for all 35 steering settings.
        details['Overall review'] = [int(overall.get('drives_reviewed', 0)), int(overall.get('drives_with_findings', 0))]
        details['Overall review coordinates'] = [':'.join(str(part) for part in row) for row in overall.get('coordinates', ())][:35]
        # Which drives (routes) the overall review counted, newest first, and whether each one found something.
        routes = overall.get('routes', ())
        details['Overall review routes'] = [[str(row[0]), bool(row[2])] for row in routes
                                            if type(row) in (list, tuple) and len(row) == 3 and type(row[0]) is str][:16]
    proposal = value.get('suggestion')
    if proposal is not None:
      details['Full surface coordinates'] = [[n, proposal['values'][n]] for n in NAMES]
      details['Active trial parameters'] = [proposal['parameter']]
      details['Suggested adjustment is not confirmed'] = True
      if all(n in proposal['values'] for n in CURVE_NAMES):
        details['Proposed friction-curve adjustments'] = [[n, proposal['values'][n]] for n in CURVE_NAMES]
    if 'configured_values' in value:
      details['Full surface coordinates'] = [[n, value['configured_values'][n]] for n in NAMES]
      if all(n in value['configured_values'] for n in CURVE_NAMES):
        details['Saved friction-curve adjustments'] = [[n, value['configured_values'][n]] for n in CURVE_NAMES]
      details['Saved route configuration state'] = value['configuration_state']
    actual_values = None
    if value.get('actual_coordinates') is not None:
      try:
        candidate = route_values(dict(value['actual_coordinates']))
        if tuple(candidate.items()) == tuple(value['actual_coordinates']):
          actual_values = candidate
      except (TypeError, ValueError, OverflowError):
        pass
    if actual_values is not None and 0 < value.get('actual_control_ns', 0) <= now <= value['actual_control_ns'] + 100_000_000:
      actual = actual_values
      details['Actual full surface coordinates'] = [[n, actual[n]] for n in NAMES]
      if all(n in actual for n in CURVE_NAMES):
        details['Actual friction-curve adjustments'] = [[n, actual[n]] for n in CURVE_NAMES]
      details['Actual route control timestamp'] = value['actual_control_ns']
      details['Native delivery is not asserted by this status'] = True
    from openpilot.starpilot.flm.fullrate_collector import ControlEvidence
    from openpilot.starpilot.flm.offroad_surface import current_revision

    control = value.get('actual_control')
    applied = False
    if (
      type(control) is ControlEvidence
      and value.get('enabled') is True
      and control.valid
      and control.enabled
      and control.active
      and not (control.manual or control.override or control.fault or control.limited or control.saturated)
      and 0 < control.control_ns <= now <= control.control_ns + 100_000_000
      and current_revision(control.route_effect_revision)
      and len(control.route_configuration_scope) == 64
      and not control.route_configuration_scope.strip('0123456789abcdef')
    ):
      try:
        actual = route_values(dict(control.route_applied_coordinates))
        applied = (
          tuple(actual.items()) == control.route_applied_coordinates
          and value.get('actual_control_ns') == control.control_ns
          and tuple(value.get('actual_coordinates', ())) == control.route_applied_coordinates
        )
      except (TypeError, ValueError, OverflowError):
        pass
    if ('completed_route' in value and 'calibration_handover_segment' in counts and count('calibration_tracking_windows')
        and len(details) < 64):
      details['Steering checks after calibration'] = [
        count('calibration_handover_segment'), count('calibration_tracking_windows'), count('calibration_wheel_checks'),
      ]
    if type(progress) is dict and progress.get('historical') is True and 'Parked recording queue' in details and len(details) < 64:
      details['Historical observation only'] = True
    elif type(progress) is dict and 'Parked recording queue' in details and len(details) < 64:
      older = progress.get('older_available')
      if type(older) is int and 0 < older <= 512:
        details['Older recordings available'] = older
    if value.get('partial_drive') is True and count('excluded_clock_segments') and len(details) < 64:
      details['Sections excluded for clock timing'] = count('excluded_clock_segments')
    current = {
      'enabled': value.get('enabled'),
      'status': value['status'],
      'reason': value['reason'],
      'progress': {'samples': count('recorded_tracking'), 'blocks': count('qualified_whole_windows'), 'requiredBlocks': 6},
      'fit': None,
      'application': {'applied': applied, 'reason': 'actual_route_stage_observed' if applied else 'saved_configuration_is_not_current_application'},
      'details': details,
    }
    report = {'version': 1, 'observedMonoTime': now, 'vehicle': value.get('vehicle', ''), 'session': 'parked-route-v1', 'current': current, 'history': []}
    raw = json.dumps(report, allow_nan=False, separators=(',', ':')).encode()
    # Prefer the review and its exact acceptance bindings over the optional
    # plot and redundant legacy display rows if the telemetry envelope is full.
    for key in ('Shifted wheel checks', 'Recorded steering response', 'Recorded route suggestions', 'Overall review routes'):
      if len(details) <= 64 and len(raw) <= READ_MAX_BYTES:
        break
      if key != 'Shifted wheel checks' and 'Recorded coordinate recommendations' not in details:
        return
      details.pop(key, None)
      raw = json.dumps(report, allow_nan=False, separators=(',', ':')).encode()
    # Add optional RAM telemetry only after the existing report has met its budget.
    # If the identity cannot fit, the reader withholds unverified direction labels.
    if report['vehicle'] == 'HYUNDAI_SONATA_HYBRID' and 'completed_route' in value:
      mode = self._review_controller(value)
      if mode is not None:
        extended = json.dumps(dict(report, reviewController=mode), allow_nan=False, separators=(',', ':')).encode()
        if len(extended) <= READ_MAX_BYTES:
          raw = extended
    if not _report_bounded(report) or len(raw) > READ_MAX_BYTES:
      return
    temporary = None
    try:
      fd, temporary = tempfile.mkstemp(prefix='.flm-offroad-', dir=self.path.parent)
      with os.fdopen(fd, 'wb') as stream:
        stream.write(raw)
      os.replace(temporary, self.path)
    except OSError:
      pass  # Diagnostics cannot provide authority or interrupt Controls.
    finally:
      if temporary is not None:
        Path(temporary).unlink(missing_ok=True)


def parked_blocker(sm, params, *, stopped=False, now=None, powered_offroad=None):
  """Same fresh parked physical-state checks as the existing bench supervisor.

  Offroad analysis needs current status, not the nominal publication cadence.
  Do not rewrite freq_ok or use this predicate for current Controls authority.
  """
  services = ('deviceState', 'pandaStates', 'peripheralState')
  if stopped:
    return 'waiting_for_shutdown_to_finish'
  if not params.get_bool('IsOffroad'):
    return 'waiting_for_vehicle_offroad'
  if params.get_bool('IsEngaged'):
    return 'waiting_for_controls_to_disengage'
  for service in services:
    if not (sm.seen[service] and sm.alive[service] and sm.valid[service]):
      return 'waiting_for_valid_' + service
  if now is None:
    now = time.monotonic()
  for service in services:
    if not 0 <= now - sm.recv_time[service] <= 2.0:
      return 'waiting_for_fresh_' + service
  pandas = sm['pandaStates']
  if sm['deviceState'].started:
    return 'waiting_for_vehicle_to_switch_off'
  if not pandas:
    return 'waiting_for_connected_panda_status'
  if any(p.ignitionLine or p.ignitionCan for p in pandas) and not (
    powered_offroad is not None and all(str(getattr(p, 'safetyModel', '')) == 'noOutput' for p in pandas) and powered_offroad()
  ):
    return 'waiting_for_ignition_off'
  if any(p.controlsAllowed for p in pandas):
    return 'waiting_for_panda_controls_to_disarm'
  if any(p.faults for p in pandas):
    return 'waiting_for_panda_fault_to_clear'
  return None


def parked_status(sm, params, *, stopped=False, now=None):
  return parked_blocker(sm, params, stopped=stopped, now=now) is None


def wait_for_parked(sm, params, *, stopped=lambda: False, clock=time.monotonic, powered_offroad=None,
                    recover_device_state=False, on_refusal=None):
  """Refresh a lapped subscriber before resuming analysis; never use stale permission."""
  started = None
  wait = 0.75
  timeout = 0
  while True:
    sm.update(timeout)
    now = clock()
    reason = parked_blocker(sm, params, stopped=stopped(), now=now, powered_offroad=powered_offroad)
    if reason is None:
      return True
    if started is None:
      started = now
    # A late or temporarily invalid device report can overlap another stale feed.
    # Once recovery starts, keep its original deadline and recheck every parked gate.
    if recover_device_state and reason in ('waiting_for_fresh_deviceState', 'waiting_for_valid_deviceState'):
      wait = 2.0
    abort = None
    if stopped():
      abort = 'waiting_for_shutdown_to_finish'
    elif not params.get_bool('IsOffroad'):
      abort = 'waiting_for_vehicle_offroad'
    elif params.get_bool('IsEngaged'):
      abort = 'waiting_for_controls_to_disengage'
    elif sm['deviceState'].started:
      abort = 'waiting_for_vehicle_to_switch_off'
    elif reason == 'waiting_for_ignition_off' or (
      powered_offroad is None and any(p.ignitionLine or p.ignitionCan for p in sm['pandaStates'])
    ):
      abort = 'waiting_for_ignition_off'
    elif any(p.controlsAllowed for p in sm['pandaStates']):
      abort = 'waiting_for_panda_controls_to_disarm'
    elif any(p.faults for p in sm['pandaStates']):
      abort = 'waiting_for_panda_fault_to_clear'
    if abort is not None or now - started >= wait:
      if on_refusal is not None:
        on_refusal(abort or reason, round((now - started) * 1000), abort is None)
      return False
    timeout = 20


def _hardwared_process(sm, now):
  if (getattr(sm, 'seen', {}).get('managerState') and sm.valid['managerState'] and sm.alive['managerState']
      and 0 <= now - sm.recv_time['managerState'] <= 2.0
      and 0 < sm.logMonoTime['managerState'] and 0 <= now - sm.logMonoTime['managerState'] / 1e9 <= 2.0):
    return next((process for process in sm['managerState'].processes if process.name == 'hardwared'), None)
  return None


def _device_status_snapshot(sm, hardwared_pid, progress, *, now=None):
  """Keep relative ages and process state only, once per interrupted attempt."""
  now = time.monotonic() if now is None else now
  counts = {}
  for service, key in (('deviceState', 'device_state'), ('pandaStates', 'panda_states'),
                       ('peripheralState', 'peripheral_state'), ('managerState', 'manager_state')):
    receipt = sm.recv_time.get(service, 0.0)
    if sm.seen.get(service) and 0 < receipt <= now:
      counts[key + '_receive_age_ms'] = round((now - receipt) * 1000)
  if sm.seen.get('deviceState'):
    counts['device_state_valid'] = int(sm.valid['deviceState'])
    counts['device_state_alive'] = int(sm.alive['deviceState'])
    stamp = sm.logMonoTime['deviceState'] / 1e9  # hardwared uses CLOCK_MONOTONIC.
    received = sm.recv_time['deviceState']
    if 0 < stamp <= now:
      counts['device_state_message_age_ms'] = round((now - stamp) * 1000)
    if 0 < stamp <= received <= now:
      counts['device_state_age_at_receipt_ms'] = round((received - stamp) * 1000)
  process = _hardwared_process(sm, now)
  if process is not None:
    counts['hardwared_running'] = int(process.running)
    if process.running and process.pid > 0 and hardwared_pid is not None:
      counts['hardwared_pid_changed'] = int(process.pid != hardwared_pid)
  if progress is not None:
    completed, total = progress.get('completed'), progress.get('total')
    if type(completed) is int and type(total) is int and 0 <= completed <= total <= MAX_ROOT_ENTRIES and total > 0:
      counts.update(original_segments_reviewed=completed, original_segments_available=total)
  return counts


def run_parked_analysis(worker, report, *, permission_loss=lambda: None):
  """Advance promptly only after an unreadable input was durably skipped."""
  from openpilot.starpilot.flm.offroad_route import RouteInputError

  try:
    report.set(worker.run_once())
  except (ValueError, OSError, RuntimeError) as error:
    if (blocker := permission_loss()) is not None:
      reason, counts = blocker
      failure = {'status': 'unavailable', 'reason': reason}
      if counts:
        report.set(failure, diagnostic_value={**failure, 'analysis_counts': counts})
      else:
        report.set(failure)
      return False
    if isinstance(error, RouteInputError):
      cloudlog.warning(
        'FLM skipped unreadable drive %s: %s; continuing with other drives',
        error.route_id or 'last local recording', str(error)[:300],
      )
    else:
      traceback.print_exc()
    try:
      failure = worker.record_failure(error)
    except (ValueError, OSError, RuntimeError) as checkpoint_error:
      traceback.print_exc()
      failure = {'status': 'unavailable', 'reason': f'Could not record route failure: {checkpoint_error}'[:300]}
    report.set(failure if failure is not None else {'status': 'unavailable', 'reason': str(error)[:300]})
    return isinstance(error, RouteInputError) and type(failure) is dict and failure.get('route_skipped') is True
  return False


def _detached_usb_power(sm):
  """A comma four removed from the car can run on 5 V. Voltage alone is insufficient."""
  try:
    device, peripheral = sm['deviceState'], sm['peripheralState']
    if (str(device.deviceType) != 'mici' or device.started or str(peripheral.pandaType) != 'cuatro'
        or not 4750 <= peripheral.voltage <= 5250 or len(sm['pandaStates']) != 1):
      return False
    panda = sm['pandaStates'][0]
    return (str(panda.pandaType) == 'cuatro' and str(panda.harnessStatus) == 'notConnected'
            and str(panda.safetyModel) == 'noOutput' and not panda.controlsAllowed and not panda.faults
            and 4750 <= panda.voltage <= 5250 and not panda.heartbeatLost and str(panda.faultStatus) == 'none'
            and not panda.ignitionLine and not panda.ignitionCan)
  except (AttributeError, KeyError, IndexError, TypeError, ValueError):
    return False


def history_power_ready(sm, params):
  """Extra load gate only. The normal physical and offroad checks remain mandatory."""
  from openpilot.starpilot.power.offroad_preferences import effective, read_saved

  device, peripheral = sm['deviceState'], sm['peripheralState']
  return (str(device.thermalStatus) == 'ok' and str(peripheral.pandaType) != 'unknown'
          and (peripheral.voltage > effective(read_saved(params)).cutoff_tenths * 100 or _detached_usb_power(sm))
          and not params.get_bool('ForcePowerDown') and not params.get_bool('DoShutdown') and not params.get_bool('DoReboot'))


def _run():
  from openpilot.common.hardware.hw import Paths
  from openpilot.starpilot.drive_state.evidence import PhysicalSource
  from openpilot.starpilot.drive_state.owner import DriveStateOwner, Mode
  from openpilot.starpilot.flm.offroad_cache import directory_for_params
  from openpilot.starpilot.flm.diagnostic_state import ACTIVE, DiagnosticState
  from openpilot.starpilot.storage import starpilot_storage_root

  params = Params()
  stopped = False

  def stop(signum, frame):
    nonlocal stopped
    stopped = True

  previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP)}
  sm = None
  restart = False
  report = StatusReport(params=params)
  try:
    report.diagnostics = DiagnosticState(params)
    from openpilot.starpilot.flm.offroad_source import record_drive

    sm = messaging.SubMaster(['deviceState', 'pandaStates', 'peripheralState', 'managerState'])
    drive_state = DriveStateOwner(params, starpilot_storage_root() / 'drive-state')
    physical = PhysicalSource(sm)

    def powered_offroad():
      return drive_state.snapshot().mode is Mode.OFFROAD and physical.update_ready(params.get_bool('IsOffroad'))

    def parked():
      return wait_for_parked(sm, params, stopped=lambda: stopped, powered_offroad=powered_offroad)

    def blocker():
      return parked_blocker(sm, params, stopped=stopped, powered_offroad=powered_offroad) or 'waiting_for_parked_permission'

    interrupted = None
    hardwared_pid = None

    def record_refusal(reason, wait_ms, timed_out):
      nonlocal interrupted
      if interrupted is not None:
        return
      counts = _device_status_snapshot(sm, hardwared_pid, report.current.get('analysis_progress'))
      counts.update(parked_wait_ms=wait_ms, parked_wait_timed_out=int(timed_out))
      if reason in ('waiting_for_fresh_deviceState', 'waiting_for_valid_deviceState'):
        counts['parked_interrupted_wall_ns'] = time.time_ns()
      interrupted = reason, counts

    def permitted():
      allowed = wait_for_parked(sm, params, stopped=lambda: stopped, powered_offroad=powered_offroad,
                                recover_device_state=True, on_refusal=record_refusal)
      report.publish()
      return allowed

    def last_blocker():
      return interrupted

    def on_progress(progress):
      reason = {'verifying': 'verifying_recorded_drive', 'checking': 'checking_recorded_steering_recommendations'}.get(
        progress['phase'], 'analyzing_last_completed_drive')
      report.analyzing({'status': 'fitting', 'reason': reason, 'analysis_progress': progress})
      report.publish()

    cache = directory_for_params(params)
    worker = None
    next_analysis = 0.0
    while not stopped:
      if not params.get_bool('IsOffroad'):
        if worker is not None:
          restart = True
          break
        report.set({'enabled': True, 'status': 'collecting', 'reason': 'recording_for_offroad_analysis'})
        record_drive(
          params,
          stopped=lambda: stopped,
          on_status=lambda enabled, actual, withdrawn: (
            report.set(
              {
                'enabled': enabled,
                'status': 'collecting',
                'reason': 'quality_guard_returned_to_prior_map' if withdrawn else 'recording_for_offroad_analysis',
                'actual_control': actual,
                'actual_coordinates': None if actual is None else actual.route_applied_coordinates,
                'actual_control_ns': 0 if actual is None else actual.control_ns,
              }
            ),
            report.publish(),
          ),
        )
      elif not parked():
        if worker is not None:
          worker.invalidate_parked_idle()
        if not stopped and params.get_bool('IsOffroad'):
          reason = blocker()
          if report.current.get('reason') != reason:
            report.set({'status': 'collecting', 'reason': reason})
      elif time.monotonic() >= next_analysis:
        if worker is None:
          report.analyzing({'status': 'fitting', 'reason': 'loading_parked_analysis'})
          report.publish()
          from openpilot.starpilot.flm.offroad_worker import OffroadWorker
          from openpilot.starpilot.flm.segment_review import run_pending

          worker = OffroadWorker(
            params,
            Paths.log_root(),
            cache,
            permitted=permitted,
            older_permitted=lambda: history_power_ready(sm, params),
            on_analysis=lambda: report.analyzing({'status': 'fitting', 'reason': 'analyzing_last_completed_drive'}),
            on_progress=on_progress,
            on_assessment=lambda a: report.analyzing(
              {
                'status': 'fitting',
                'reason': 'checking_recorded_steering_recommendations',
                'completed_route': a.receipt.route_id,
                'vehicle': str(a.cp.carFingerprint),
                'analysis_counts': dict(a.counts),
                'recorded_tracking': a.recorded_tracking,
              }
            ),
            on_recommendations=lambda value: report.analyzing({**value, 'reason': 'checking_recorded_steering_recommendations'}),
          )
          report.restore(worker.cache)
        interrupted = None
        hardwared = _hardwared_process(sm, time.monotonic())
        hardwared_pid = hardwared.pid if hardwared is not None and hardwared.running and hardwared.pid > 0 else None
        try:
          run_pending(worker)
        except (OSError, ValueError, RuntimeError):
          cloudlog.exception('Could not complete manual FLM segment review')
        interrupted = None
        skipped = worker.parked_analysis_due() and run_parked_analysis(worker, report, permission_loss=last_blocker)
        next_analysis = time.monotonic() + (0.0 if skipped else 10.0)
      report.publish()
      if not stopped:
        time.sleep(0.05)
  except Exception as error:
    report.set({'status': 'unavailable', 'reason': f'{type(error).__name__}: {error}'[:300]})
    report.publish()
    raise
  finally:
    diagnostics = getattr(report, 'diagnostics', None)
    if diagnostics is not None and diagnostics.state['current'] is not None and diagnostics.state['current']['stage'] in ACTIVE:
      diagnostics.observe({'status': 'unavailable', 'reason': 'analysis_interrupted_by_shutdown'})
    try:
      if sm is not None:
        for sock in sm.sock.values():
          close = getattr(sock, 'close', None)
          if close is not None:
            close()
    finally:
      for sig, handler in previous.items():
        signal.signal(sig, handler)
  return restart and not stopped


_CLEAN_IMAGE = '--flm-clean-image'


def _clean_image():
  # Release both the manager's inherited heap and every parked allocation.
  # Reuse its launcher to retain crash/logging setup and the tracked PID.
  code = "from openpilot.system.manager.process import launcher; launcher('openpilot.starpilot.flm.offroad_daemon', 'steerlearnerd')"
  # Queued msgq wakeups can target the same PID until the new image opens its first socket.
  previous = signal.signal(signal.SIGUSR2, signal.SIG_IGN)
  try:
    os.execv(sys.executable, [sys.executable, '-c', code, _CLEAN_IMAGE])
  finally:
    signal.signal(signal.SIGUSR2, previous)


def main():
  if sys.argv[-1:] != [_CLEAN_IMAGE]:
    _clean_image()
    return
  if _run():
    _clean_image()


if __name__ == '__main__':
  main()
