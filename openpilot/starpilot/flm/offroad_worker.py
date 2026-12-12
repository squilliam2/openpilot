"""Parked-drive analysis, bounded next-drive trial, then real-drive assessment.

A stored proposal is explicitly provisional. It never means live confirmation,
a native permission, physical causal proof, or a thirty-parameter identification.
"""

from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
import math
from statistics import median
import os
from pathlib import Path
from typing import Any

from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES as NAMES
from openpilot.starpilot.flm.learned_lifecycle import decode
from openpilot.starpilot.flm.offroad_cache import AssessmentCache, MAX_CHECKPOINTS, trial_origin, trial_document
from openpilot.starpilot.flm.offroad_checks import qualify
from openpilot.starpilot.flm.offroad_processor import analyze_latest, CompletedAssessment
from openpilot.starpilot.flm.offroad_route import (
  latest_route, logger_marker, original_segment_hashes, route_inventory, source_revisions, trial_evidence_wall_ns,
  PartialRouteReceipt, RouteInputError, RouteReceipt, LOCAL_ID,
)
from openpilot.starpilot.flm.offroad_runtime import current_configuration as _current_configuration, VehicleIdentityUnavailable
from openpilot.starpilot.flm.offroad_store import BOUNDED_HIGHWAY, RouteScope, RouteStorage, KEY, MAX_BYTES, MAX_ROUTE_STEP, NAMESPACE, active_route_row
from openpilot.starpilot.flm.offroad_surface import (
  REVISION, SONATA_REVISION, SONATA_CALIBRATION_REVISION, SONATA_TURN_REVISION, SONATA_EXTENSION_REVISION, ROUTE_FIELD_SETS,
  SONATA_CALIBRATION, SONATA_EXTENSION_NAMES, SONATA_TURN_PHASES, current_revision, revision_for_manual, route_values,
  SONATA_RESPONSE_REVISION, SONATA_RESPONSE_NAMES, SONATA_DELAY_NAMES, SONATA_STEADY_SIDES, PREDICTOR_DELAY,
)
from openpilot.starpilot.flm.offroad_tracking import TrackingEstimate, compare_observed
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.flm.log_decode import LogDecodeCancelled
from openpilot.starpilot.flm.offroad_route import RouteInputCancelled

POLICY = 'bounded_provisional_next_drive_v1'
RECORDED_ASSESSOR = analyze_latest
MAX_TRIAL_SEGMENTS = 4096
MAX_REFRESH_POINTS = 150_000
ZERO = dict.fromkeys(NAMES, 0.0)
SONATA_POOLED_NAMES = frozenset((*SONATA_CALIBRATION, *SONATA_TURN_PHASES, *SONATA_EXTENSION_NAMES, *SONATA_RESPONSE_NAMES))
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, LEGACY_KEYS

SETTINGS = tuple(
  dict.fromkeys(
    (
      'SteeringLearningPreferences',
      'ForceAutoTuneOff',
      DOCUMENT_KEY,
      'AutoSteeringLearningReset',
      'LateralControllerSelection',
      'OpenpilotEnabledToggle',
      'SafeMode',
      'TurnAssist',
      'SteeringDelayPreferences',
      *LEGACY_KEYS,
      KEY,
    )
  )
)


def _digest(value):
  return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def _assessment_source_revision():
  """Invalidate old results when the controller or native replay changes too."""
  from opendbc import car
  from openpilot.starpilot.flm.native_primitives import native_identity

  here = Path(__file__).resolve()
  car_root = Path(car.__file__).resolve().parent
  roots = (here.parent, here.parents[1] / 'lateral', here.parents[2] / 'common',
           here.parents[2] / 'selfdrive/controls/lib', car_root,
           *(path for path in car_root.iterdir() if path.is_dir() and path.name != 'tests'))
  files = sorted({path for root in roots for path in root.glob('*.py')})
  if not files or len(files) > 2048:
    raise ValueError('Bounded assessment implementation sources required')
  hashes = []
  for path in files:
    raw = path.read_bytes()
    if len(raw) > 2 * 1024 * 1024:
      raise ValueError('Assessment implementation source bound')
    hashes.append((str(path), hashlib.sha256(raw).hexdigest()))
  receipt = here.parents[3] / 'prebuilt.json'
  binding = hashlib.sha256(receipt.read_bytes()).hexdigest() if receipt.is_file() else None
  return _digest((hashes, native_identity(), binding))




def _current_scope(cp, params):
  return _current_configuration(cp, params)[0]


def recorded_source_contract(cp, metadata, scope, params):
  from openpilot.starpilot.flm.manual_coordinates import selected_manual
  expected_revision = revision_for_manual(selected_manual(cp, params))
  recorded_revision = metadata.get('route_revision', '')
  if (recorded_revision in (SONATA_REVISION, SONATA_CALIBRATION_REVISION, SONATA_TURN_REVISION, SONATA_EXTENSION_REVISION, SONATA_RESPONSE_REVISION)
      and scope.controller_mode == 'sonata'):
    recorded_revision = REVISION  # Extended coordinate transport carries the same unlocked route math.
  if (recorded_revision and recorded_revision != expected_revision) or (not recorded_revision and expected_revision != REVISION):
    return None
  if metadata['route_scope'] == scope.key():
    return {'kind': 'same_recorded_scope', 'current_scope': scope.key()}
  if not metadata['route_scope']:
    return None
  from openpilot.starpilot.flm.runtime_adapter_registry import baseline_revision

  current, descriptor, numeric = _current_configuration(cp, params)
  if current != scope:
    raise ValueError('Current controller/settings changed during source comparison')
  revision = metadata['controller_revision']
  if type(revision) is not str or not 1 <= len(revision) <= 192:
    return None
  recorded_descriptor = replace(descriptor, controller_revision=revision)
  baseline = baseline_revision(recorded_descriptor, numeric)
  recorded_scope = replace(scope, controller_revision=revision, baseline_revision=baseline)
  if (
    metadata['cp_sha256'] != scope.cp_sha256
    or metadata['controller_mode'] != scope.controller_mode
    or tuple(metadata['baseline_values']) != numeric
    or metadata['baseline_revision'] != baseline
    or metadata['route_scope'] != recorded_scope.key()
  ):
    return None
  # This admits original inputs for NEW reconstruction, never an old tune or permission.
  return {
    'kind': 'original_inputs_require_current_controller_native_requalification_v1',
    'original_scope': recorded_scope.document(),
    'current_scope': scope.document(),
    'original_numeric_baseline': numeric,
    'stored_tune_migrated': False,
  }


def _recorded_values(metadata):
  pairs = metadata['route_values']
  if not pairs:
    return dict(ZERO) if not metadata['route_revision'] else None
  if not current_revision(metadata['route_revision']) or tuple(n for n, _ in pairs) not in ROUTE_FIELD_SETS:
    return None
  return route_values(dict(pairs))


def _est(value):
  value = dict(value)
  if value.get('kind') == 'uncommanded_residual_v1':
    from openpilot.starpilot.flm.offroad_residual import ResidualEstimate

    for key in ('windows', 'residual_interval', 'normalized_residual_interval'):
      value[key] = tuple(value[key])
    return ResidualEstimate(**value)
  for key in ('gain_interval', 'lag_interval_ns', 'bias_interval', 'windows', 'residual_interval'):
    if key in value:
      value[key] = tuple(value[key])
  return TrackingEstimate(**value)






def rejected_trial_change(cache, row, proposal):
  """A historical inconclusive timeout is not measured rejection of a tune."""
  if row is None or row['state'] != 'rolled_back':
    return False
  outcome = cache.get(row['analysis_sha256'])
  comparisons = outcome.get('comparisons')
  timeout = (
    outcome.get('kind') == 'next_drive_outcome'
    and outcome.get('outcome') == 'rolled_back'
    and outcome.get('reason') == 'trial_inconclusive_drive_limit'
    and outcome.get('observed_only') is True
    and type(comparisons) is list
    and type(outcome.get('assessment')) is dict
    and not outcome['assessment'].get('quality_stop_markers')
    and all(
      type(comparison) is dict and type(comparison.get('independent')) is list and len(comparison['independent']) == 2
      and all(type(result) is dict and result.get('worse') is False for result in comparison['independent'])
      for comparison in comparisons
    )
  )
  if timeout:
    return False  # Fresh independent/native qualification still runs below; no old value is restored here.
  trial = trial_document(cache, row['analysis_sha256'])
  return trial['parameter'] == proposal['parameter'] and trial['delta'] == proposal['delta']


def evidence_sources_current(root, sources, route_sha256s, *, permitted):
  """Every drive a trial was trained on is still exactly where it was found, before the trial is saved."""
  from openpilot.starpilot.flm.offroad_partial import partial_inventory, partial_sources

  required = [s for s in sources.values() if s.receipt.source_sha256 in route_sha256s]
  complete = [s.source_inventory for s in required if type(s.receipt) is not PartialRouteReceipt]
  for source in required:
    if type(source.receipt) is PartialRouteReceipt:
      # A drive cut off at its end is listed by its own sections, never in the complete-route inventory.
      try:
        if partial_sources(partial_inventory(root, source.receipt.route_id, permitted=permitted)) != partial_sources(source.source_inventory):
          return False
      except (ValueError, OSError, KeyError, TypeError):
        return False
  if not complete:
    return True
  inventory = route_inventory(root)
  return not inventory['scanIncomplete'] and all(sum(r == source for r in inventory['routes']) == 1 for source in complete)


def cut_off_sources_repeat(cache, row, sources, route_sha256s):
  """A cut-off drive's fingerprint covers its omission notes, so reading the same logs again can change it.

  The store's repeated-drive check compares fingerprints; for cut-off drives compare the recorded log bytes with the
  previous trial's sources instead. Unreadable trial history refuses (only cut-off sources reach this).
  """
  hashes = set()
  for source in sources.values():
    if type(source.receipt) is PartialRouteReceipt and source.receipt.source_sha256 in route_sha256s:
      hashes |= original_segment_hashes(source.receipt.segments, intact=source.receipt.decoded_segments)
  if not hashes or row is None:
    return False
  try:
    return bool(hashes & trial_segment_history(cache, row['analysis_sha256']))
  except (KeyError, OSError, ValueError, TypeError):
    return True


def assessment_segment_hashes(receipt):
  return original_segment_hashes(receipt.get('segments', ()),
                                 intact=receipt.get('decoded_segments') if receipt.get('truncated_tail') is True else None)


def trial_source_history(cache, digest):
  segments = set()
  complete = True
  for _ in range(8):
    document = cache.get(digest)
    if 'trial_source_segments' in document:
      saved = document['trial_source_segments']
      if (type(saved) is not list or len(saved) > MAX_TRIAL_SEGMENTS
          or any(type(s) is not str or len(s) != 64 or s.strip('0123456789abcdef') for s in saved) or len(set(saved)) != len(saved)
          or type(document.get('trial_source_history_complete')) is not bool):
        raise ValueError('Exact retained trial source history required')
      segments.update(saved)
      complete &= document['trial_source_history_complete']
    assessment = document.get('assessment', {})
    for receipt in (assessment.get('route', {}), *assessment.get('evidence_sources', ())):
      segments.update(assessment_segment_hashes(receipt))
    if document.get('kind') == 'next_drive_trial':
      return segments, complete
    if document.get('kind') != 'next_drive_outcome':
      break
    digest = document['trial_analysis_sha256']
  raise ValueError('Bounded original next-drive source history required')


def trial_segment_history(cache, digest):
  return trial_source_history(cache, digest)[0]


def previously_assessed(cache, row, receipt):
  if row is None:
    return False
  if receipt.source_sha256 in row['route_sha256s']:
    return True
  # Repairing or re-uploading a tail changes the route hash, not its existing samples.
  if not receipt.segments:
    return False
  try:
    document = cache.get(row['analysis_sha256'])
    previous = document.get('assessment', {}).get('route', {})
    if not (getattr(receipt, 'truncated_tail', False) or previous.get('truncated_tail') is True):
      origin = trial_document(cache, row['analysis_sha256'])
      if origin.get('assessment', {}).get('route', {}).get('truncated_tail') is not True:
        return False
    intact = receipt.decoded_segments if getattr(receipt, 'truncated_tail', False) else None
    return bool(original_segment_hashes(receipt.segments, intact=intact) & trial_segment_history(cache, row['analysis_sha256']))
  except (KeyError, OSError, ValueError, TypeError):
    return False  # Other provenance checks still apply before a saved trial can advance.


def quality_withdrawn(assessment, scope, values):
  from openpilot.starpilot.flm.offroad_surface import stop_marker, STOP_REASONS

  reasons = {r['reason'] for r in assessment.quality_stop_markers}
  return any(stop_marker(scope.key(), values, r) in reasons for r in STOP_REASONS)


def pending_routes(root, latest, *, on_skip=None):
  """Review retained local logger inputs in chronological order, newest first."""
  name = latest['routeId']
  if type(name) is not str or not LOCAL_ID.fullmatch(name):
    if type(latest.get('loggerCounter')) is not int:
      return [latest]
    counter = latest['loggerCounter']
  else:
    counter = int(name.split('--')[0], 16)
  inventory = route_inventory(root)
  if on_skip is not None:
    for row in inventory.get('routeErrors', ()):
      if LOCAL_ID.fullmatch(row['routeId']) and (counter - int(row['routeId'].split('--')[0], 16)) % 2**32 < 2**31:
        on_skip(row['routeId'], row['reason'])
  candidates = []
  for error in inventory.get('routeErrors', ()):
    if LOCAL_ID.fullmatch(error['routeId']):
      distance = (counter - int(error['routeId'].split('--')[0], 16)) % 2**32
      if 0 < distance < 2**31:
        candidates.append((distance, error['routeId'], {'routeId': error['routeId'], 'segments': [], 'selection_error': error['reason']}))
  for route in inventory['routes']:
    if not LOCAL_ID.fullmatch(route['routeId']):
      continue
    distance = (counter - int(route['routeId'].split('--')[0], 16)) % 2**32
    if 0 < distance < 2**31:
      if any(s['files']['rlog'] for s in route.get('segments', ())):
        candidates.append((distance, route['routeId'], route))
      elif on_skip is not None:
        on_skip(route['routeId'], 'Original dense recording is incomplete')
  counts = Counter(distance for distance, _, _ in candidates)
  ambiguous = {distance for distance, count in counts.items() if count > 1}
  if on_skip is not None:
    for distance, name, _ in candidates:
      if distance in ambiguous:
        on_skip(name, 'Ambiguous logger counter')
  return [latest] + [route for distance, _, route in sorted(candidates) if distance not in ambiguous]


def assess_next_drive(trial, assessment, scope, *, trial_started=True, recorded_backlog=False, previous_segments=()):
  """Compare independently held-out actual observations; no raw-RMS reward."""
  partial = type(getattr(assessment, 'receipt', None)) is PartialRouteReceipt
  if partial and not assessment.receipt.truncated_tail:
    return {'outcome': 'pending', 'reason': 'partial_drive_provisional_only', 'counts_as_new_drive': False,
            'observed_only': True, 'causal_road_benefit_proven': False, 'comparisons': []}
  if trial.get('policy') != POLICY or trial.get('kind') != 'next_drive_trial':
    raise ValueError('Exact provisional assessment provenance required')
  if quality_withdrawn(assessment, scope, trial['values']):
    return {
      'outcome': 'rolled_back',
      'reason': 'onroad_quality_guard_withdrew_map',
      'observed_only': True,
      'causal_road_benefit_proven': False,
      'comparisons': [],
    }
  boundary = trial.get('configured_after_route')
  if boundary is None and recorded_backlog:
    return {
      'outcome': 'pending', 'reason': 'trial_configuration_chronology_unavailable',
      'counts_as_new_drive': False, 'observed_only': True, 'causal_road_benefit_proven': False, 'comparisons': [],
    }
  if boundary is not None:
    observed = assessment.receipt.route_id
    if not LOCAL_ID.fullmatch(boundary) or not LOCAL_ID.fullmatch(observed):
      raise ValueError('Exact local trial chronology required')
    distance = (int(observed.split('--')[0], 16) - int(boundary.split('--')[0], 16)) % 2**32
    if not 0 < distance < 2**31:
      return {
        'outcome': 'pending', 'reason': 'recorded_drive_precedes_trial_configuration',
        'counts_as_new_drive': False, 'observed_only': True, 'causal_road_benefit_proven': False, 'comparisons': [],
      }
  intact = assessment.receipt.decoded_segments if partial else None
  if previous_segments and set(previous_segments).intersection(original_segment_hashes(assessment.receipt.segments, intact=intact)):
    return {
      'outcome': 'pending', 'reason': 'recording_repeats_previous_trial_evidence',
      'counts_as_new_drive': False, 'observed_only': True, 'causal_road_benefit_proven': False, 'comparisons': [],
    }
  before = trial['original_metadata']
  comparisons = []
  stable = trial['before']['training'].get('kind') == 'uncommanded_residual_v1'
  for group in assessment.stable_groups if stable else assessment.groups:
    metadata = group['original_metadata']
    if (
      metadata['route_scope'] != scope.key()
      or _recorded_values(metadata) != route_values(trial['values'])
      # Live vehicle-model estimates are evidence, not fixed vehicle identity.
      or _digest([metadata[key] for key in ('cp_sha256', 'controller_mode', 'domain', 'baseline_values')])
      != _digest([before[key] for key in ('cp_sha256', 'controller_mode', 'domain', 'baseline_values')])
    ):
      continue
    anchors = (before['vehicle_model_anchor'], metadata['vehicle_model_anchor'])
    if (
      any(type(a) not in (list, tuple) or len(a) not in (0, 3) for a in anchors)
      or len(anchors[0]) != len(anchors[1])
      or any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for a in anchors for v in a)
    ):
      continue
    # The actual original bindings remain in both immutable assessments.
    # This is a NEW derived numerical comparison key, not a rewritten source
    # identity, stored permission, clock, live trial ACK or registry hash.
    contract = _digest(
      (
        POLICY,
        scope.document(),
        before['controller_revision'],
        metadata['controller_revision'],
        before['baseline_values'],
        before['vehicle_model_anchor'],
        metadata['vehicle_model_anchor'],
        trial['cohort'],
      )
    )
    for cohort in group['cohorts']:
      if cohort['cohort'] != trial['cohort'] or 'training' not in cohort or 'heldout' not in cohort:
        continue
      results = []
      for role in ('training', 'heldout'):
        old = replace(_est(trial['before'][role]), context=contract)
        new = replace(_est(cohort[role]), context=contract)
        if stable:
          from openpilot.starpilot.flm.offroad_residual import compare_residual

          results.append(compare_residual(old, new))
        else:
          results.append(compare_observed(old, new))
      comparisons.append({'original_context_sha256': group['original_context_sha256'], 'comparison_contract_sha256': contract, 'independent': results})
  improved = bool(comparisons and all(all(r['improved'] for r in c['independent']) for c in comparisons))
  worse = any(r['worse'] for c in comparisons for r in c['independent'])
  if worse:
    outcome, reason = 'rolled_back', 'next_drive_observed_tracking_worse'
  elif improved:
    outcome, reason = 'accepted_after_drive', 'independent_actual_tracking_improved'
  else:
    outcome = 'pending'
    reason = 'trial_measurement_inconclusive' if comparisons else (
      'trial_started_waiting_for_comparable_drive' if trial_started else 'trial_not_applied_waiting_for_eligible_drive'
    )
  return {
    'outcome': outcome,
    'reason': reason,
    **({'counts_as_new_drive': bool(comparisons)} if partial else {}),
    'observed_only': True,
    'causal_road_benefit_proven': False,
    'comparisons': comparisons,
  }


def neutral_native_review(outcome, checks):
  """A comparable, verified drive can finish a review without proving benefit.

  Missing comparisons and mere elapsed drives never count. The original
  regression predicates and both actual-map/prior-map native checks remain
  required; the worker separately deduplicates original recording bytes.
  """
  comparisons = outcome.get('comparisons', ())
  if outcome['outcome'] != 'pending' or not comparisons or not checks or not all(r['qualified'] for r in checks):
    return False
  if any(type(c.get('independent')) is not list or len(c['independent']) != 2 for c in comparisons):
    return False
  return all(
    r.get('worse') is False and r.get('input_standardized') is True and r.get('residual_input_comparable') is True
    and (r.get('no_smoothness_regression') is True if r.get('kind') == 'uncommanded_residual_v1' else
         r.get('fit_supported') is True and all(r.get(key) is True for key in
           ('no_oscillation_regression', 'no_overshoot_regression', 'no_peak_error_regression')))
    for comparison in comparisons for r in comparison['independent']
  )


def observed_profile_reports(assessment, root, current, scope, params, *, selector, raw_observed, permitted):
  from openpilot.starpilot.flm.offroad_stable_bridge import StableRouteSelector

  reports = []

  for context, source in raw_observed:
    # A diagnostic identity uses a different context key from the native
    # windows, even when their source times overlap. Keep its reread and
    # caches separate; diagnostics cannot invalidate native input roles.
    observed_selector = StableRouteSelector(assessment, root, current, scope, permitted=permitted)
    observed_selector.spans, observed_selector.contexts = {}, {}
    observed_selector.include_observations(context, source['windows'])
    proof = observed_selector.observe(tuple(w['identity'] for w in source['windows']))
    proof['coordinate_candidates'] = [
      candidate for candidate in proof['coordinate_candidates']
      if all(source['coordinate_baselines'].get(name) == current[name] for name, target in candidate['values'].items() if target != current[name])
    ]
    reports.append(dict(
      proof, source_coordinate_baselines=source['coordinate_baselines'],
      original_metadata_missing_rows=source['missing_metadata_rows'], diagnostic_tracking_only=True,
    ))
  for group in assessment.groups:
    metadata = group['original_metadata']
    baseline = _recorded_values(metadata)
    if baseline is None or recorded_source_contract(assessment.cp, metadata, scope, params) is None:
      continue
    observed = group.get('observed_original_windows', ())
    source_selector = selector
    if baseline != current:
      source_selector = StableRouteSelector(assessment, root, baseline, scope, permitted=permitted)
      source_selector.rows = selector.rows
    if observed:
      proof = source_selector.observe(tuple(w['identity'] for w in observed))
      selector.rows = source_selector.rows
      receipt = assessment.receipt
      evidence_eligible = type(receipt) is RouteReceipt or type(receipt) is PartialRouteReceipt and receipt.truncated_tail
      if scope.controller_mode == 'sonata' and baseline == current and evidence_eligible:
        own = tuple(w['identity'] for w in observed if w['route'] == assessment.receipt.route_id)
        if len(own) >= 3:
          own_proof = proof if len(own) == len(observed) else source_selector.observe(own)
          proof['drive_calibration_candidates'] = [
            {'parameter': name, 'delta': candidate['delta'], 'original_windows': candidate['original_windows']}
            for candidate in own_proof['coordinate_candidates']
            if (name := candidate['parameter'].removeprefix('stable:')) in SONATA_POOLED_NAMES
          ]
      reports.append(dict(proof, source_baseline=baseline))
  return reports


def _superseded_sonata_settings(names):
  """Keep global gain and delay as fallbacks when no local correction is available."""
  from openpilot.starpilot.flm.offroad_coordinate_policy import SONATA_SPEED_OWNED
  names = set(names)
  blocked = set(SONATA_SPEED_OWNED)
  blocked.update('ff_gain_' + side for name, side in SONATA_STEADY_SIDES.items() if name in names)
  if names.intersection(SONATA_DELAY_NAMES):
    blocked.add(PREDICTOR_DELAY)
  return blocked


def recorded_recommendations(assessment, previous, report):
  """Publish original candidates independently of automatic qualification.

  These are read-only starting points, never an approval, Params write or a
  replacement profile. Disagreement retains a finding without inventing a
  single suggested setting. All original fitting/held-out/native gates remain.
  """
  from openpilot.starpilot.flm.offroad_surface import route_bounds

  found: dict[str, dict[str, Any]] = {}

  def add(proposal, windows, reason, baseline=None, feedback=()):
    baseline = previous if baseline is None else baseline
    if type(proposal) is not dict or type(windows) is not int or windows <= 0:
      return
    symptoms = proposal.get('symptoms', ())
    if len(symptoms) == 1 and len(symptoms[0]) == 2 and reason != 'heldout_profile_does_not_support_training_step':
      reason = 'observed_' + '_'.join(symptoms[0])
    values = proposal.get('values')
    if type(values) is not dict:
      name = proposal.get('parameter', '')
      if type(name) is not str:
        return
      name = name.removeprefix('stable:')
      delta = proposal.get('delta')
      if name not in NAMES or type(delta) not in (int, float) or not math.isfinite(delta):
        return
      values = {name: baseline[name] + delta}
    for name in NAMES:
      base, target = previous[name], values.get(name, previous[name])
      if type(target) not in (int, float) or not math.isfinite(target):
        continue
      if target == baseline[name]:
        continue
      if base != baseline[name] and (target - base) * (target - baseline[name]) <= 0:
        continue  # A change already taken past this old target is not a new recommendation.
      low, high = route_bounds(name)
      if not low <= target <= high or not 1e-12 < abs(target - base) <= MAX_ROUTE_STEP + 1e-12:
        continue
      coordinate_reason = next((r['reason'] for r in feedback if r['parameter'] == name and abs(r['target'] - target) <= 1e-12), reason)
      if coordinate_reason == 'conflicting_recorded_candidates':
        target = None
      if name in found:
        row = found[name]
        if row['target'] is None or target is None or (row['target'] - base) * (target - base) < 0:
          row.update(target=None, reason='conflicting_recorded_candidates')
        elif abs(target - base) < abs(row['target'] - base) - 1e-12:
          row.update(target=target, whole_windows=windows, reason=coordinate_reason)
        elif abs(row['target'] - target) <= 1e-12:
          row['whole_windows'] = max(windows, row['whole_windows'])
          if coordinate_reason in ('heldout_profile_does_not_support_training_step', 'independent_support_for_frozen_training_profile'):
            row['reason'] = coordinate_reason
      else:
        found[name] = {'parameter': name, 'baseline': base, 'target': target, 'whole_windows': windows, 'reason': coordinate_reason}

  for group in (*assessment.groups, *assessment.diagnostic_groups):
    for cohort in group['cohorts']:
      baseline = _recorded_values(group['original_metadata']) if 'original_metadata' in group else previous
      if baseline is not None:
        add(cohort.get('proposal'), cohort.get('whole_windows', 0), 'recorded_candidate_requires_automatic_checks', baseline)
        add(cohort.get('provisional_proposal'), cohort.get('whole_windows', 0), 'recorded_provisional_suggestion', baseline)
        for candidate in cohort.get('provisional_coordinate_candidates', ()):
          add(candidate, len(candidate['original_windows']), 'recorded_provisional_suggestion', baseline)
  for proof in (*report.get('stable_profile_reports', ()), *report.get('short_turn_profile_reports', ())):
    roles = proof.get('roles', {})
    windows = sum(len(roles.get(role, {}).get('original_windows', ())) for role in ('training', 'heldout'))
    feedback = proof.get('coordinate_review', ())
    add(proof.get('frozen_training_profile'), windows, proof.get('reason', 'recorded_candidate_requires_automatic_checks'), feedback=feedback)
    add(proof.get('observed_candidate'), windows, 'recorded_candidate_not_independently_confirmed')
    for proposal in roles.get('training', {}).get('coordinate_candidates', ()):
      add(proposal, windows, 'training_candidate_not_independently_confirmed', feedback=feedback)
  for proof in report.get('observed_profile_reports', ()):
    for proposal in proof.get('coordinate_candidates', ()):
      add(proposal, len(proposal.get('original_windows', proof['original_windows'])),
          'recorded_candidate_not_independently_confirmed', proof.get('source_baseline'))
  for name in report.get('refused_parameters', ()):
    if name in found and found[name]['target'] is not None:
      found[name]['reason'] = 'controller_checks_did_not_support_change'
  return [found[name] for name in NAMES if name in found]


def qualification_summary(checks):
  refusals = {}
  unperformed = checks.get('unperformed_windows', 0)
  if unperformed:
    refusals['independent_native_validation_not_run'] = unperformed
  for window in checks['windows']:
    if window['qualified']:
      continue
    check = window.get('numerical') or {}
    if check.get('qualified'):
      check = window.get('registered_encoder') or {}
    reason = window.get('reason') or check.get('detail') or check.get('reason') or 'original_window_not_qualified'
    refusals[reason] = refusals.get(reason, 0) + 1
  return {
    'passed': sum(w['qualified'] for w in checks['windows']),
    'required': len(checks['windows']) + unperformed,
    'refusals': sorted(refusals.items()),
  }


def input_coverage(cohort):
  references = []
  for role in ('training', 'heldout'):
    value = cohort.get(role, {}).get('reference_rms')
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or value <= 0:
      return 0.0
    references.append(float(value))
  return cohort['whole_windows'] * min(references) ** 2


def _candidate_order(choice):
  group, cohort, proposal = choice
  # Prefer a direct correction when independent sections both show notchy
  # curves. Use original coverage to order the remaining choices.
  return (proposal.get('notchy_curve_quieting') is not True,
          proposal.get('parameter', '').removeprefix('stable:') not in (*SONATA_TURN_PHASES, *SONATA_STEADY_SIDES),
          -input_coverage(cohort), -cohort['whole_windows'],
          cohort['cohort'], group['original_context_sha256'])


# Long drives may omit hundreds of unavailable segments; partial_segments carries the exact counts and
# the checkpoint document is size-bounded, so only the first omissions are listed (the UI shows 16).
MAX_LISTED_OMISSIONS = 64
# The overall review's list of pooled drives (route, time, found); the count itself is never truncated.
MAX_LISTED_ROUTES = 64
# Suggestions no longer shown, with why (Galaxy lists 16). Recomputed for every report, never stored in a checkpoint.
MAX_DROPPED = 16


def _save_route_trial(params, cp, trial, *, expected, authorized):
  storage = RouteStorage(params)
  from openpilot.starpilot.flm.offroad_store import MAX_SCOPES, validate_row

  scope = validate_row(trial)
  document = decode(expected)
  rows = document.get(NAMESPACE, {})
  if scope.key() in rows or not any(trial['previous'].values()):
    return storage.save(trial, expected=expected, authorized=authorized)
  # Derive the first rollback map from the actual saved settings, not the trial.
  if trial['state'] != 'ready_for_next_drive' or trial['sequence'] != 1:
    return False

  from openpilot.starpilot.flm.learned_lifecycle import encode
  from openpilot.starpilot.flm.manual_coordinates import selected_manual
  from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
  from openpilot.starpilot.saved_document import commit_exact

  if car_params_digest(cp) != scope.cp_sha256:
    return False
  manual = selected_manual(cp, params)
  if (manual is None or trial['previous'] != (ZERO | manual.starting_values)
      or any(trial['values'][name] != trial['previous'][name] for name in manual.locked)):
    return False

  def permitted():
    return (storage.directory == Path(params.get_param_path(KEY)).parent.resolve()
            and storage.directory.stat().st_uid == os.geteuid() and authorized() and selected_manual(cp, params) == manual)

  if not permitted() or read_saved(params, KEY, MAX_BYTES) != (expected, True):
    return False
  if len(rows) >= MAX_SCOPES:
    from openpilot.starpilot.flm.offroad_saved_history import SavedHistory

    SavedHistory(params).preserve(expected)
    del rows[min(rows, key=lambda key: (rows[key]['completed_wall_ns'], key))]
  rows[scope.key()] = trial
  desired = encode(dict(document, version=3, fullSurfaces=document.get('fullSurfaces', {}), routeSurfaces=rows))
  result = commit_exact(params, key=KEY, max_bytes=MAX_BYTES, raw=desired, expected=expected,
                        authorized=permitted, temp_prefix='.route-steering-')
  return result.committed and result.verified


def _input_spans(group, cohort, ids):
  name = 'qualification_original_windows' if 'qualification_roles' in cohort else 'selected_original_windows'
  return {
    (row.get('route', ''), row['segment'], row['start_ns'], row['end_ns'])
    for row in group.get(name, ())
    if row['identity'] in ids and all(key in row for key in ('segment', 'start_ns', 'end_ns'))
  }


def newer_original_refusal(cache, receipt, scope, values):
  """An older replay cannot overrule the same change failing on newer driving."""
  for row in reversed(cache.checkpoints()):
    result = row['result']
    if (result.get('reason') != 'original_controller_or_registered_encoder_check_refused'
        or result.get('suggestion', {}).get('values') != values):
      continue
    document = cache.get(result['assessment_sha256'])
    assessment = document['assessment']
    source = assessment['route']
    tail = document['kind'] == 'partial_assessment' and source.get('truncated_tail') is True
    if ((document['kind'] != 'completed_assessment' and not tail) or source['route_id'] != result['completed_route']
        or source['source_sha256'] != result['source_sha256']):
      raise ValueError('Original refused assessment source changed')
    if (RouteScope(**assessment['current_scope']).validate() == scope
        and assessment.get('all_original_window_checks', {}).get('qualified') is False
        and source['last_intact_wall_ns' if tail else 'completed_wall_ns'] >= trial_evidence_wall_ns(receipt)):
      return {'completed_route': source['route_id'], 'assessment_sha256': result['assessment_sha256']}
  return None


def drive_coordinate_support(report, name, delta):
  """Return same-drive candidates only when their directions agree."""
  candidates = [
    candidate for proof in report.get('observed_profile_reports', ())
    for candidate in proof.get('drive_calibration_candidates', ()) if candidate['parameter'] == name
  ]
  if any(candidate['delta'] * delta <= 0 for candidate in candidates):
    return []
  return candidates


def recent_findings(cache, results, display, *, automatic_calibration=False):
  """Keep compatible provisional findings; never merge save decisions or evidence counts."""
  from openpilot.starpilot.flm.offroad_surface import route_bounds, route_values
  from openpilot.starpilot.flm.review_settings import same_review_controller

  latest = results[0]
  if latest.get('status') not in ('collecting', 'ready_for_next_drive', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'):
    return display

  def source(value):
    document = cache.get(value['assessment_sha256'])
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
    return scope, partial, stamp, assessment.get('review_settings_sha256'), vehicle, partial and receipt.get('truncated_tail') is True

  try:
    current_scope, _, latest_stamp, current_settings, current_vehicle, _ = source(latest)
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
  from openpilot.starpilot.flm.offroad_coordinate_policy import SONATA_SPEED_OWNED
  # Older reviews may still carry findings for settings the Sonata's by-speed points now own: they no longer vote.
  owned = SONATA_SPEED_OWNED if current_scope.controller_mode == 'sonata' else frozenset()

  def is_compatible(scope, settings, vehicle):
    if current_vehicle is not None and vehicle is not None and vehicle != current_vehicle:
      return False
    return scope == current_scope or (type(settings) is str and len(settings) == 64 and not settings.strip('0123456789abcdef')
      and settings == current_settings and same_review_controller(scope, current_scope, same_fingerprint=bool(vehicle and vehicle == current_vehicle)))

  compatible = []
  for index, value in enumerate(results[:MAX_CHECKPOINTS + 1]):
    try:
      scope, partial, stamp, settings, vehicle, _ = source(value)
    except (KeyError, OSError, TypeError, ValueError):
      continue
    if is_compatible(scope, settings, vehicle):
      compatible.append((stamp, index, partial, value))
  # Overall review. Which reviews are pooled is StarPilot's rule (upstream recent_findings): the newest
  # MAX_CHECKPOINTS reviews kept on the device, the current one included, each carrying forward older drives'
  # findings (with provenance) with no age limit until a newer drive disagrees. The Sonata Hybrid owner asked for
  # the same rule as StarPilot (Dec 5): an 8-drive cap on carried findings had been added here and is gone again.
  # On top of that (besttest): every route (drive) behind a pooled finding casts one vote per coordinate. A route
  # can be reviewed more than once (sections reviewed while it was still partial, then the whole drive); those are
  # still one drive, voting from its whole-drive review once there is one, else its newest section. A direction
  # backed by at least two thirds of the voting routes is shown with the median of its proposed steps; otherwise the
  # coordinate is reported as conflicting. A refusal from the newest route blocks the coordinate; older abstentions
  # do not count against the majority.
  reviewed = {}  # route -> newest review time, findings or not

  def note(route, stamp):
    reviewed[route] = max(reviewed.get(route, stamp), stamp)

  # Recover a capped pooled target only for its exact source assessment. The
  # same drive can be reviewed again with fuller logs or a different result.
  compatible.sort(key=lambda row: (-row[0], row[1]))
  cut = {}
  for _, _, _, value in compatible:
    held_rows = value.get('combined_limit_held')
    provenance = value.get('recommendation_assessments', ())
    if type(held_rows) not in (list, tuple) or type(provenance) not in (list, tuple):
      continue
    try:
      routes = dict(value.get('recommendation_sources', ()))
    except (TypeError, ValueError):
      continue
    for held_row in held_rows:
      if type(held_row) not in (list, tuple) or len(held_row) not in (4, 6) or held_row[0] not in NAMES:
        continue
      name, baseline, target, offered = held_row[:4]
      low, high = route_bounds(name)
      if not all(type(number) in (int, float) and low <= number <= high for number in (baseline, target, offered)):
        continue
      if (offered - baseline) * (target - offered) <= 0:
        continue
      route = routes.get(name)
      if type(route) is not str or (len(held_row) == 6 and held_row[4] != route):
        continue
      links = [link for link in provenance if type(link) in (list, tuple) and len(link) == 3 and link[0] == name]
      if len(links) == 1 and all(type(digest) is str for digest in links[0][1:]):
        assessment, source_hash = links[0][1:]
        cut.setdefault((name, baseline, offered, route, assessment, source_hash), target)

  # candidates[route][source][name] stores a vote from a particular review.
  candidates, best, seen = {}, {}, set()  # best[route] = (rank, source_sha256): whole-drive review first, then newest
  # shown[name]: the newest suggestion a kept review showed for a setting (baseline, target, source drive), so a
  # suggestion that is gone now can say why (besttest, Dec 9). partial_source: which reviews were partial sections.
  shown, partial_source = {}, {}
  order = 0
  for checkpoint_stamp, _, checkpoint_partial, value in compatible:
    if value['source_sha256'] in seen:
      continue
    if len(seen) >= MAX_CHECKPOINTS:
      break
    seen.add(value['source_sha256'])
    try:
      shown_routes = dict(value.get('recommendation_sources', ()))
    except (TypeError, ValueError):
      shown_routes = {}
    for row in value.get('recommendations', ()) if type(value.get('recommendations')) in (list, tuple) else ():
      if (type(row) is dict and row.get('parameter') in NAMES and row['parameter'] not in latest.get('manual_locked_parameters', ())
          and all(type(row.get(key)) in (int, float) and -.25 <= row[key] <= .25 for key in ('baseline', 'target'))):
        route = shown_routes.get(row['parameter'], value['completed_route'])
        shown.setdefault(row['parameter'], (row['baseline'], row['target'], route if type(route) is str else ''))
    # A stored checkpoint's 'recommendations' is the pooled view: it carries older drives' findings
    # forward (with provenance) but drops coordinates its own drive disagreed on. The drive's own findings
    # vote first, then the carried ones; checkpoints written before this field use the pooled view only.
    groups = [('recommendations', 'recommendation_assessments', 'recommendation_sources')]
    if 'drive_recommendations' in value:
      groups.insert(0, ('drive_recommendations', 'drive_recommendation_assessments', 'drive_recommendation_sources'))
    rows_with_keys = []
    for row_key, link_key, source_key in groups:
      group = value.get(row_key, ())
      if type(group) in (list, tuple):
        rows_with_keys.extend((row, link_key, source_key) for row in group)
    sources = [(value['completed_route'], value['source_sha256'], checkpoint_partial, checkpoint_stamp)]
    for row, link_key, source_key in rows_with_keys:
      if type(row) is not dict:
        continue
      name = row.get('parameter')
      if (name not in NAMES or name in owned or name in latest.get('manual_locked_parameters', ())
          or type(row.get('baseline')) not in (int, float) or row['baseline'] != current[name]
          or type(row.get('reason')) is not str or len(row['reason']) > 240):
        continue
      try:
        provenance = value.get(link_key, ())
        links = [link for link in provenance if type(link) in (list, tuple) and len(link) == 3 and link[0] == name]
        if len(links) > 1:
          continue
        routes = dict(value.get(source_key, ()))
        origin = dict(value, assessment_sha256=links[0][1], source_sha256=links[0][2], completed_route=routes[name]) if links else value
        if links:
          origin['partial_drive'] = cache.get(links[0][1])['kind'] == 'partial_assessment'
        origin_scope, origin_partial, origin_stamp, origin_settings, origin_vehicle, origin_tail = source(origin)
        if not is_compatible(origin_scope, origin_settings, origin_vehicle):
          continue
        if automatic_calibration and origin_partial and (not origin_tail or origin_scope != current_scope):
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
      if link_key == 'recommendation_assessments' and links and type(target) in (int, float):
        target = cut.get((name, row['baseline'], target, origin_route, origin['assessment_sha256'], origin_source), target)
      if target is None or row.get('reason') in (
        'conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step', 'controller_checks_did_not_support_change'
      ):
        per_source[name] = (None, row, origin, origin_route, origin_partial)
        continue
      if automatic_calibration and name in SONATA_POOLED_NAMES:
        # Each calibration vote needs evidence from its own eligible recording.
        if type(target) not in (float, int):
          continue
        delta = target - current[name]
        support = drive_coordinate_support(cache.get(origin['assessment_sha256'])['assessment'], name, delta)
        if not support:
          continue
        target = current[name] + math.copysign(min(abs(delta), *(abs(candidate['delta']) for candidate in support)), delta)
      low, high = route_bounds(name)
      if (type(target) not in (int, float) or not math.isfinite(target) or not low <= target <= high
          or not 1e-12 < abs(target - current[name]) <= MAX_ROUTE_STEP + 1e-12
          or type(row.get('whole_windows')) is not int or not 0 < row['whole_windows'] < 2**63):
        continue
      per_source[name] = (target - current[name], row, origin, origin_route, origin_partial)
    for route, digest, partial, stamp in sources:
      partial_source[(route, digest)] = partial
      note(route, stamp)
      rank = (not partial, stamp, -order)
      if route not in best or rank > best[route][0]:
        best[route] = (rank, digest)
      order += 1
  note(latest['completed_route'], latest_stamp)
  # Every drive in the pool, newest first: the pooled reviews' routes and the routes their carried findings came
  # from (no age limit, as StarPilot; the owner saw 16 drives this way).
  pooled = sorted(reviewed, key=lambda route: (-reviewed[route], route))
  votes, contributing, counted_segments = {}, set(), set()
  for route in pooled:  # newest route first, so a name's first vote is the newest route's
    if route not in best:
      continue
    entries = candidates.get(route, {}).get(best[route][1], {})
    if automatic_calibration and entries:
      origin = next(iter(entries.values()))[2]
      receipt = cache.get(origin['assessment_sha256'])['assessment']['route']
      digests = assessment_segment_hashes(receipt)
      if counted_segments & digests:
        continue
      counted_segments.update(digests)
    for name, entry in entries.items():
      votes.setdefault(name, []).append(entry)
      if entry[0] is not None:
        contributing.add(route)
  from openpilot.starpilot.flm.combined_limit import within_combined_limit
  found, origins, assessments, support, held = {}, {}, {}, [], []
  refusals = {}  # name -> (route, reason) of the newest drive's refusal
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
      refusals[name] = (ordered[0][3], ordered[0][1].get('reason', '') if ordered[0][1].get('target') is not None else 'no_target')
      continue
    major, minor = (up, down) if len(up) >= len(down) else (down, up)
    if len(major) < 2 * len(minor):
      support.append([name, len(up), len(down), 'conflicting'])
      continue
    low, high = route_bounds(name)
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
    if all(entry[4] and not entry[2].get('truncated_tail') for entry in major):
      row['reason'] = 'partial_drive_provisional_only'
    found[name] = row
    origins[name] = newest[2]['completed_route']
    assessments[name] = [name, newest[2]['assessment_sha256'], newest[2]['source_sha256']]
    support.append([name, len(up), len(down), 'agreed'])
  if current_scope.controller_mode == 'sonata':
    owned = _superseded_sonata_settings(found)
    for name in owned:
      found.pop(name, None)
    support = [entry for entry in support if entry[0] not in owned]
    held = [entry for entry in held if entry[0] not in owned]
  rows = [found[name] for name in NAMES if name in found]
  # Suggestions a kept review showed that this review no longer shows, with why (besttest, Dec 9). A drive that was
  # reviewed in sections and then as a whole votes from the whole drive, so a section-only finding is replaced.
  superseded = {}
  for route, reviews in candidates.items():
    if route not in best or not best[route][0][0]:  # no whole-drive review of this route
      continue
    kept = reviews.get(best[route][1], {})
    for digest, names in reviews.items():
      if digest != best[route][1] and partial_source.get((route, digest)):
        for name, entry in names.items():
          if entry[0] is not None and name not in kept:
            superseded.setdefault(name, route)
  state_for = {row[0]: row for row in support}
  dropped, replaced = [], []  # settings now owned by the Sonata's by-speed points are listed last
  for name in NAMES:
    if name in found or name not in shown or state_for.get(name, [None] * 4)[3] == 'combined_limit':
      continue
    baseline, target, route = shown[name]
    if name in owned:
      replaced.append([name, 'replaced_by_speed_setting', 0, 0, route, ''])
      continue
    _, up, down, state = state_for.get(name, (name, 0, 0, None))
    if baseline != current[name]:
      dropped.append([name, 'saved' if abs(current[name] - target) <= 1e-9 else 'setting_changed', up, down, route, ''])
    elif state == 'refused':
      dropped.append([name, 'refused', up, down, *refusals[name]])
    elif state == 'conflicting':
      dropped.append([name, 'conflicting', up, down, '', ''])
    elif name in superseded:
      dropped.append([name, 'whole_drive_did_not_confirm', up, down, superseded[name], ''])
    else:
      dropped.append([name, 'no_longer_supported', up, down, route, ''])
  dropped += replaced
  # Drives reviewed: the current drive and every drive behind a pooled finding or refusal, so the summary is the
  # same whichever kept reviews a caller passes (a fresh review or a repeated poll of the same drive).
  voters = {latest['completed_route']} | {entry[3] for entries in votes.values() for entry in entries}
  listed = sorted(voters, key=lambda route: (-reviewed[route], route))
  own = 'drive_recommendations' in display
  return dict(display, recommendations=rows, recommendation_count=len(rows),
              drive_recommendations=list(display['drive_recommendations'] if own else display.get('recommendations', ())),
              drive_recommendation_assessments=list(display.get('drive_recommendation_assessments' if own else 'recommendation_assessments', ())),
              drive_recommendation_sources=list(display.get('drive_recommendation_sources' if own else 'recommendation_sources', ())),
              recommendation_sources=[[row['parameter'], origins[row['parameter']]] for row in rows],
              recommendation_assessments=[assessments[row['parameter']] for row in rows],
              combined_limit_held=held, dropped_findings=dropped[:MAX_DROPPED],
              overall_review={'drives_reviewed': len(listed), 'drives_with_findings': len(contributing), 'coordinates': support,
                              # newest first; bounded so the stored review stays small (Galaxy lists the newest 16)
                              'routes': [[route, reviewed[route], route in contributing] for route in listed[:MAX_LISTED_ROUTES]]})


POOLED_POLICY = 'pooled_agreement_v1'
POOLED_MIN_DRIVES = 2
POOLED_MAX_GUARD_COHORTS = 4
POOLED_REFUSALS = ('conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step',
                   'controller_checks_did_not_support_change', 'partial_drive_provisional_only')


def pooled_agreement_proposals(cache, display, results, current, locked, scope, step):
  """Changes that two or more independent reviewed drives agree on, this drive included, with none disagreeing.

  This is the overall review's own vote (recent_findings): a coordinate counts only when every drive that
  voted on it points the same way. The step is the agreed median, bounded by the per-drive step (Fast Auto
  Tune sets it) and the coordinate's envelope; on the Sonata controller the verified paired offset is added.
  A proposal is only a candidate: it still has to pass the controller/encoder checks on this drive's own
  windows and then the next-drive comparison, which rolls it back if tracking gets worse.
  """
  from openpilot.starpilot.flm.offroad_coordinate_policy import SONATA_SPEED_OWNED, offsets_for
  from openpilot.starpilot.flm.offroad_surface import route_bounds

  pooled = recent_findings(cache, results, display, automatic_calibration=True)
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
    if name == PREDICTOR_DELAY and any(point in rows for point in SONATA_DELAY_NAMES):
      continue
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
    rule = offsets.get(name, {}).get('+' if target > current[name] else '-')
    if rule is not None and rule[0] not in SONATA_SPEED_OWNED and rule[0] not in rows and rule[0] not in locked:
      other, ratio = rule
      other_low, other_high = route_bounds(other)
      values[other] = round(max(other_low, min(other_high, current[other] + max(-step, min(step, ratio * abs(target - current[name]))))), 12)
    found.append((-max(up, down), NAMES.index(name), {
      'values': values, 'parameter': 'stable:' + name, 'delta': target - current[name], 'policy': POOLED_POLICY, 'drives': max(up, down),
    }))
  return [proposal for *_, proposal in sorted(found, key=lambda item: item[:2])]


def coordinate_guard(assessment, name, witnesses, current, scope, params):
  """Freeze one matching current-drive cohort before inspecting native checks."""
  best = None
  rank = None
  for group in assessment.groups:
    metadata = group['original_metadata']
    if (_recorded_values(metadata) != current or metadata['controller_mode'] != scope.controller_mode
        or recorded_source_contract(assessment.cp, metadata, scope, params) is None):
      continue
    for cohort in group['cohorts']:
      phase_side = SONATA_TURN_PHASES.get(name)
      if name in SONATA_STEADY_SIDES and not cohort['cohort'].endswith(':' + SONATA_STEADY_SIDES[name] + ':steady'):
        continue
      if phase_side is not None:
        phase, side = phase_side
        if not cohort['cohort'].endswith(':' + side + (':turn_in' if phase == 'entry' else ':unwind')):
          continue
      roles = cohort.get('qualification_roles', cohort)
      if any(not 3 <= len(data.get(role, {}).get('windows', ())) <= 12
             for data in (cohort, roles) for role in ('training', 'heldout')):
        continue
      support = sum(len(witnesses.intersection(cohort[role]['windows'])) for role in ('training', 'heldout'))
      if not support:
        continue
      ids = tuple(wid for role in ('training', 'heldout') for wid in roles[role]['windows'])
      spans = _input_spans(group, cohort, ids)
      if len(spans) != len(ids) or {span[0] for span in spans} != {assessment.receipt.route_id}:
        continue
      priority = (-support, cohort['cohort'], group['original_context_sha256'])
      if rank is None or priority < rank:
        best, rank = (group, cohort), priority
  return best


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


class OffroadWorker:
  def __init__(
    self,
    params,
    log_root,
    cache,
    *,
    permitted,
    assessor=analyze_latest,
    checker=qualify,
    scope_for=_current_scope,
    on_analysis=None,
    on_assessment=None,
    on_recommendations=None,
    on_progress=None,
    prior_provider=None,
    stable_prior_provider=None,
  ):
    self.params, self.root = params, log_root
    self.cache = cache if isinstance(cache, AssessmentCache) else AssessmentCache(cache)
    self.permitted, self.assessor, self.checker, self.scope_for = permitted, assessor, checker, scope_for
    self.source_revision = _assessment_source_revision()
    self.pending_input = None
    self._refresh_recording = None
    self.pending_latest = None
    self.pending_logger = None
    self.skipped_routes = []
    self.pending_failure_data = None
    self.reviewed_inputs = {}
    self.backfill_input = False
    self.on_analysis = on_analysis
    self.on_assessment = on_assessment
    self.on_recommendations = on_recommendations
    self.on_progress = on_progress
    self.prior_provider = prior_provider
    self.stable_prior_provider = stable_prior_provider
    self.evidence_bank = None
    if assessor is RECORDED_ASSESSOR:
      from openpilot.starpilot.flm.offroad_history import EvidenceBank

      self.evidence_bank = EvidenceBank(self.cache.directory)

  def _history_identity(self, cp):
    try:
      scope = self.scope_for(cp, self.params)
    except VehicleIdentityUnavailable:
      return None
    settings = []
    for key in SETTINGS:
      if key == KEY:
        continue
      raw, okay = read_saved(self.params, key, MAX_BYTES)
      if not okay:
        raise ValueError('Unreadable evidence history setting')
      settings.append((key, None if raw is None else hashlib.sha256(raw).hexdigest()))
    return _digest((scope.document(), settings))

  def _review_settings(self, cp):
    from openpilot.starpilot.flm.review_settings import review_settings
    return review_settings(cp, self.params)

  def _snapshot(self, route):
    values = []
    for key in SETTINGS:
      raw, okay = read_saved(self.params, key, MAX_BYTES)
      if not okay:
        raise ValueError('Unreadable automatic tuning setting')
      values.append((key, None if raw is None else hashlib.sha256(raw).hexdigest()))
    # Registration recovery/change must invalidate an old review checkpoint,
    # without turning an unreadable optional identity into a corrupt recording.
    device, readable = read_saved(self.params, 'DongleId', 128)
    values.append(('device_registration', (readable, None if device is None else hashlib.sha256(device).hexdigest())))
    return _digest((POLICY, self.source_revision, route, source_revisions(self.root, route), values))

  def _skip_route(self, route_id, reason):
    fault = [route_id or 'Last local recording', str(reason)[:160]]
    if fault not in self.skipped_routes and len(self.skipped_routes) < 16:
      self.skipped_routes.append(fault)

  def _checkpoint(self, route, fingerprint, result):
    if not self.backfill_input:
      # dropped_findings is recomputed from the kept reviews whenever a report is built; keep checkpoints small.
      self.cache.checkpoint({'input_fingerprint': fingerprint, 'result': {k: v for k, v in result.items() if k != 'dropped_findings'}})
    route_id = route['routeId']
    if isinstance(route_id, str) and LOCAL_ID.fullmatch(route_id) and self.reviewed_inputs.get(route_id) != fingerprint:
      self.reviewed_inputs[route_id] = fingerprint
      self.cache.mark_reviewed(self.reviewed_inputs)

  def record_failure(self, error):
    # Preserve a failed immutable input without re-decoding it every poll.
    # Settings/source/code changes create a different fingerprint. Onroad
    # cancellation never marks a new drive completed or writes a tune.
    pending, self.pending_failure_data = self.pending_failure_data, None
    if self.pending_input is None or isinstance(error, (RouteInputCancelled, LogDecodeCancelled)) or not self.permitted():
      return
    route, fingerprint = self.pending_input
    if (self._snapshot(route) != fingerprint or logger_marker(self.params) != self.pending_logger
        or latest_route(self.params, self.root, permitted=self.permitted, inventory_only=True) != self.pending_latest):
      return
    if isinstance(error, RouteInputError):
      self._skip_route(error.route_id, error)
      if self.evidence_bank is not None:
        try:
          self.evidence_bank.exclude((error.route_id,), permitted=self.permitted)
        except RouteInputCancelled:
          return
        except (OSError, ValueError) as history_error:
          self._skip_route('Stored steering history', history_error)
      if error.route_id is not None and error.route_id != route['routeId']:
        return {'status': 'collecting', 'reason': 'skipped_unreadable_historical_drive', 'skipped_routes': list(self.skipped_routes),
                'configuration_changed': False, 'actual_application_proven': False}
    result = {
      'status': 'unavailable',
      'reason': str(error)[:300],
      'configuration_changed': False,
      'actual_application_proven': False,
      'road_improvement_confirmed': False,
      'source_is_latest': route == self.pending_latest,
      'route_skipped': isinstance(error, RouteInputError),
      'skipped_routes': list(self.skipped_routes),
    }
    if pending is not None and not isinstance(error, RouteInputError):
      authorized, recorded = pending
      if not authorized():
        return
      result.update(recorded)
    if self.evidence_bank is not None:
      result['evidence_revision'] = self.evidence_bank.revision()
    if 'assessment_sha256' not in result:
      from openpilot.starpilot.flm.offroad_daemon import REVIEW_FIELDS
      for checkpoint in reversed(self.cache.checkpoints()):
        previous = checkpoint['result']
        review = previous.get('pending_review', previous)
        if type(review) is dict and 'assessment_sha256' in review and review.get('recommendations'):
          result['pending_review'] = {key: review[key] for key in (*REVIEW_FIELDS, 'status', 'reason') if key in review}
          break
    self._checkpoint(route, fingerprint, result)
    return result

  def run_once(self):
    self.pending_failure_data = None
    self.pending_input = None
    self.skipped_routes = []
    if not self.permitted():
      raise ValueError('Offroad analysis not permitted')
    saved, readable = read_saved(self.params, KEY, MAX_BYTES)
    if not readable:
      raise ValueError('Unreadable automatic tuning history')
    protected = [row['analysis_sha256'] for row in decode(saved).get(NAMESPACE, {}).values()]
    self.cache.retire(protected, authorized=lambda: self.permitted() and read_saved(self.params, KEY, MAX_BYTES) == (saved, True))
    self.pending_logger = logger_marker(self.params)
    latest = latest_route(self.params, self.root, permitted=self.permitted, inventory_only=True, on_skip=self._skip_route)
    if logger_marker(self.params) != self.pending_logger:
      raise ValueError('Logger identity changed during route selection')
    self.pending_latest = latest
    checkpoints = {row['input_fingerprint']: row['result'] for row in self.cache.checkpoints()}
    queue = pending_routes(self.root, latest, on_skip=self._skip_route)
    reviewed = self.cache.reviewed_inputs()
    self.reviewed_inputs = {route['routeId']: reviewed[route['routeId']] for route in queue if route['routeId'] in reviewed}
    self.backfill_input = False
    fingerprints = []
    for position, route in enumerate(queue, start=1):
      fingerprint = self._snapshot(route)
      if position <= MAX_CHECKPOINTS:
        fingerprints.append(fingerprint)
        if fingerprint not in checkpoints:
          break
      elif self.reviewed_inputs.get(route['routeId']) != fingerprint and fingerprint not in checkpoints:
        self.backfill_input = True
        break
    else:
      # Finish discovering the backlog before refreshing the newest review with the pooled evidence.
      fingerprint = fingerprints[0]
      completed = checkpoints[fingerprint]
      if (self.evidence_bank is not None and not completed.get('route_skipped')
          and (not completed.get('partial_drive') or completed.get('truncated_tail') is True)
          and completed.get('analysis_counts', {}).get('active_lateral_request_rows') != 0
          and completed.get('evidence_revision') != self.evidence_bank.revision()):
        route, position = latest, 0
      else:
        self._refresh_recording = None
        result = reported_checkpoint(self.cache, [checkpoints[key] for key in fingerprints])
        source_is_latest = result['completed_route'] == latest['routeId'] if 'completed_route' in result else result.get('source_is_latest', True)
        return dict(result, source_is_latest=source_is_latest, skipped_routes=[*result.get('skipped_routes', ()), *self.skipped_routes][:16])
    if self._refresh_recording is not None and self._refresh_recording[0] != fingerprints[0]:
      self._refresh_recording = None
    retained_input = None
    self.pending_input = (route, fingerprint)
    revisions = source_revisions(self.root, route)
    state = {}

    def prior(cp):
      try:
        scope = self.scope_for(cp, self.params)
      except VehicleIdentityUnavailable as error:
        scope = None
        state['review_identity'] = error.review_key
      raw, okay = read_saved(self.params, KEY, MAX_BYTES)
      if not okay:
        raise ValueError('Unreadable automatic tuning history')
      row, route_status = (None, None) if scope is None else active_route_row(raw, scope)
      state.update(scope=scope, raw=raw, row=row, route_status=route_status)
      from openpilot.starpilot.flm.manual_coordinates import selected_manual
      manual = selected_manual(cp, self.params)
      locked = {} if manual is None else {name: value for name, value in manual.values if name in manual.locked}
      state['locked'] = locked
      state['starting'] = {} if manual is None else manual.starting_values
      current = dict(ZERO) | state['starting'] if row is None else route_values(row['values'])
      if any(current[name] != value for name, value in locked.items()):
        raise ValueError('Saved automatic map conflicts with manually locked coordinates')
      return current

    if self.on_analysis is not None:
      self.on_analysis()
    options: dict[str, Any] = {} if self.evidence_bank is None else {'evidence_bank': self.evidence_bank, 'history_identity': self._history_identity}
    def progress(value):
      if self.on_progress is not None:
        self.on_progress({**value, 'recording_position': position, 'recording_total': len(queue)})

    def retain_input(collected):
      nonlocal retained_input
      groups = (collected.windows, collected.stable_windows, collected.baseline_tracking, collected.raw_windows)
      if sum(len(window.points) for group in groups for rows in group.values() for window in rows) <= MAX_REFRESH_POINTS:
        retained_input = collected

    if self.assessor is RECORDED_ASSESSOR:
      if position == 1 and len(queue) > 1:
        options['on_inputs'] = retain_input
      elif position == 0 and self._refresh_recording is not None:
        options['refresh_inputs'] = self._refresh_recording[1]
        self._refresh_recording = None
      # The scheduler owns the backlog. The reader must not substitute an older route inside this attempt.
      options['selected_route'] = route
      if self.on_progress is not None:
        options['on_progress'] = progress
    elif route != latest:
      options['selected_route'] = route
    try:
      assessment = self.assessor(self.params, self.root, prior, permitted=self.permitted, **options)
    except RouteInputError as error:
      if self.assessor is not RECORDED_ASSESSOR or error.route_id != route['routeId']:
        raise
      from openpilot.starpilot.flm.offroad_partial import analyze_partial

      try:
        # A drive cut off at its end also shares the steering evidence history (owner, Dec 12).
        history = {name: options[name] for name in ('evidence_bank', 'history_identity') if name in options}
        assessment = analyze_partial(self.root, route['routeId'], prior, permitted=self.permitted, on_progress=options.get('on_progress'),
                                     **history)
      except RouteInputError:
        raise error from None
      if not assessment.receipt.truncated_tail:
        self._skip_route(route['routeId'], error)

    partial = type(assessment.receipt) is PartialRouteReceipt
    truncated_tail = partial and assessment.receipt.truncated_tail
    provisional_only = partial and not truncated_tail
    assessment_kind = 'partial_assessment' if partial else 'completed_assessment'
    partial_revisions = source_revisions(self.root, assessment.source_inventory) if partial else None
    if self.on_assessment is not None and not partial:
      self.on_assessment(assessment)
    if not state:
      prior(assessment.cp)
    scope, row, expected = state['scope'], state['row'], state['raw']

    def settings_current():
      try:
        current_scope = self.scope_for(assessment.cp, self.params)
        return scope is not None and current_scope == scope
      except VehicleIdentityUnavailable as error:
        return scope is None and error.review_key == state.get('review_identity')

    def authorized():
      if not (
        self.permitted() and settings_current()
        and logger_marker(self.params) == self.pending_logger and source_revisions(self.root, route) == revisions
        and latest_route(self.params, self.root, permitted=self.permitted, inventory_only=True) == latest
      ):
        return False
      if partial:
        from openpilot.starpilot.flm.offroad_partial import partial_inventory

        return (partial_revisions == source_revisions(self.root, assessment.source_inventory)
                and partial_inventory(self.root, route['routeId'], permitted=self.permitted) == assessment.source_inventory)
      if route == latest and assessment.source_inventory == route:
        return True
      inventory = route_inventory(self.root)
      return not inventory['scanIncomplete'] and sum(r == assessment.source_inventory for r in inventory['routes']) == 1

    if not authorized():
      raise ValueError('Source or settings changed after fitting')
    # A qualification failure must not erase completed, source-bound measurements.
    # Keep their original authority check; no suggestion, save or application is implied.
    recorded: dict[str, Any] = {
      'completed_route': assessment.receipt.route_id,
      'source_sha256': assessment.receipt.source_sha256,
      'vehicle': str(assessment.cp.carFingerprint),
      'analysis_counts': dict(assessment.counts),
      'recorded_tracking': assessment.recorded_tracking,
      'source_is_latest': assessment.receipt.route_id == latest['routeId'],
      'skipped_routes': [*self.skipped_routes, *getattr(assessment, 'route_skips', ())][:16],
    }
    self.pending_failure_data = (authorized, recorded)
    if partial:
      recorded.update(partial_drive=True,
                      partial_segments=[len(assessment.receipt.decoded_segments), len(assessment.receipt.segments)],
                      omitted_segments=[list(row) for row in assessment.receipt.omitted_segments[:MAX_LISTED_OMISSIONS]])
      if truncated_tail:
        recorded['truncated_tail'] = True
    report = assessment.report()
    report.update(policy=POLICY, road_improvement_confirmed=False, vehicle=recorded['vehicle'])
    if scope is not None:
      report['current_scope'] = scope.document()
    locked = state.get('locked', {})
    current = dict(ZERO) | state.get('starting', {}) if row is None else route_values(row['values'])
    recorded['review_values'] = current
    review_settings = self._review_settings(assessment.cp)
    if review_settings is not None:
      report['review_settings_sha256'] = review_settings
    recorded['recommendations'] = recorded_recommendations(assessment, current, report)

    if scope is None:
      recommendations = [r for r in recorded['recommendations'] if r['parameter'] not in locked]
      report['vehicle_identity'] = 'unavailable'
      result = {**recorded, 'status': 'collecting', 'reason': 'vehicle_identity_unavailable', 'vehicle_identity': 'unavailable',
                'configuration_changed': False, 'actual_application_proven': False, 'road_improvement_confirmed': False,
                'saved_adjustments': 0, 'manual_locked_parameters': list(locked), 'recommendations': recommendations,
                'recommendation_count': len(recommendations),
                'assessment_sha256': self.cache.put({'kind': 'identity_review', 'assessment': report})}
      if self.evidence_bank is not None:
        result['evidence_revision'] = self.evidence_bank.revision()  # else the newest review is redone every poll
      if not authorized() or read_saved(self.params, KEY, MAX_BYTES) != (expected, True):
        raise RouteInputCancelled('Recording or settings changed before identity-limited review')
      self._checkpoint(route, self._snapshot(route), result)
      self.pending_failure_data = None
      return result  # No fit, persistent evidence, trial resolution, profile load or Params write.

    choices = []
    for group in assessment.groups:
      metadata = group['original_metadata']
      if _recorded_values(metadata) != current or metadata['controller_mode'] != scope.controller_mode:
        continue
      contract = recorded_source_contract(assessment.cp, metadata, scope, self.params)
      if contract is None:
        continue
      report.setdefault('original_source_requalification', []).append(contract)
      for cohort in group['cohorts']:
        if 'qualification_roles' in cohort and any(len(cohort['qualification_roles'][role]['windows']) < 3 for role in ('training', 'heldout')):
          continue
        proposal = cohort.get('proposal')
        if proposal is not None:
          proposal = dict(proposal, values=dict(current, **proposal['values']))
          choices.append((group, cohort, proposal))
        coordinate_policy = {
          ('torque_pid', 'steering_angle'): 'angle_tracking_supported26_v1',
          ('torque', 'lateral_acceleration'): 'acceleration_center_deadbands_v1',
        }.get((scope.controller_domain, metadata.get('domain')))
        if coordinate_policy is not None:
          for candidate in cohort.get('coordinate_candidates', ()):
            if candidate.get('coordinate_policy') != coordinate_policy:
              continue
            name = candidate['parameter'].removeprefix('stable:')
            candidate_values = dict(current, **{name: current[name] + candidate['delta']})
            if proposal is None or candidate_values != proposal['values']:
              choices.append((group, cohort, dict(candidate, values=candidate_values)))
    # Freeze all proposal sources before any controller/native fit. One
    # marginal tracking proposal must not hide the Recommended profile.
    short_groups = tuple(
      group for group in assessment.groups
      if any(
        c['cohort'].rsplit(':', 1)[-1] in ('steady', 'turn_in', 'unwind')
        and all(3 <= len(c.get(role, {}).get('windows', ())) <= 12 for role in ('training', 'heldout'))
        for c in group['cohorts']
      )
    ) if type(assessment) is CompletedAssessment else ()
    raw_observed = [
      (group['original_tracking_context_sha256'], source)
      for group in assessment.diagnostic_groups for source in group.get('observed_sources', ())
      if source['metadata']['domain'] == 'lateral_acceleration'
      and recorded_source_contract(assessment.cp, source['metadata'], scope, self.params) is not None
    ]
    if (
      type(assessment) is CompletedAssessment and (
        assessment.stable_groups or short_groups or raw_observed or any(g.get('observed_original_windows') for g in assessment.groups)
      )
      and self.checker is qualify and scope.controller_domain == 'torque'
    ):
      from openpilot.starpilot.flm.offroad_stable_bridge import StableRouteSelector

      selector = StableRouteSelector(assessment, self.root, current, scope, permitted=self.permitted)
      report['observed_profile_reports'] = observed_profile_reports(
        assessment, self.root, current, scope, self.params, selector=selector, raw_observed=raw_observed, permitted=self.permitted,
      )
      report['stable_profile_reports'] = []
      for group in assessment.stable_groups:
        metadata = group['original_metadata']
        if _recorded_values(metadata) != current or metadata['controller_mode'] != scope.controller_mode:
          continue
        contract = recorded_source_contract(assessment.cp, metadata, scope, self.params)
        if contract is None:
          continue
        report.setdefault('original_source_requalification', []).append(contract)
        for cohort in group['cohorts']:
          if not all(3 <= len(cohort.get(role, {}).get('windows', ())) <= 12 for role in ('training', 'heldout')):
            continue
          proposal, proof = selector.propose(group, cohort)
          report['stable_profile_reports'].append({'context': group['original_context_sha256'], 'cohort': cohort['cohort'], **proof})
          if 'qualification_roles' in cohort and any(len(cohort['qualification_roles'][role]['windows']) < 3 for role in ('training', 'heldout')):
            continue  # Keep the observed suggestion; do not enqueue an automatic fit.
          if proposal is not None:
            choices.append((group, {**cohort, 'stable_profile_proof': proof}, proposal))
          for alternative in proof.get('coordinate_candidates', []):
            if proposal is None or alternative['values'] != proposal['values']:
              choices.append((group, {**cohort, 'stable_profile_proof': proof}, alternative))
      # Turn entry/exit need the existing short controller windows, not a
      # six-second steady interval. Keep their original partitions and all
      # native checks; legacy quieting profiles still use stable windows.
      report['short_turn_profile_reports'] = []
      for group in short_groups:
        metadata = group['original_metadata']
        if _recorded_values(metadata) != current or metadata['controller_mode'] != scope.controller_mode:
          continue
        contract = recorded_source_contract(assessment.cp, metadata, scope, self.params)
        if contract is None:
          continue
        for cohort in group['cohorts']:
          if cohort['cohort'].rsplit(':', 1)[-1] not in ('steady', 'turn_in', 'unwind'):
            continue
          if not all(3 <= len(cohort.get(role, {}).get('windows', ())) <= 12 for role in ('training', 'heldout')):
            continue
          _, proof = selector.propose(group, cohort)
          report['short_turn_profile_reports'].append({'context': group['original_context_sha256'], 'cohort': cohort['cohort'], **proof})
          roles = cohort.get('qualification_roles', cohort)
          if any(not 3 <= len(roles[role]['windows']) <= 12 for role in ('training', 'heldout')):
            continue
          for alternative in proof.get('coordinate_candidates', []):
            choices.append((group, {**cohort, 'stable_profile_proof': proof}, alternative))


    # A retired setting disqualifies the proposed change, not the original
    # windows for checking an independent, pooled adjustment.
    guard_choices = choices
    if scope.controller_mode == 'sonata':
      # Stable can also submit a multi-coordinate profile through the legacy path.
      # Reject the entire proposal if it changes a superseded knob. Never edit
      # a frozen training profile after it has received independent support.
      blocked_settings = _superseded_sonata_settings(p['parameter'].removeprefix('stable:') for _, _, p in choices)
      choices = [(g, c, p) for g, c, p in choices
                 if not any(p['values'].get(name, current[name]) != current[name] for name in blocked_settings)]

    def recommendations_ready():
      recorded['recommendations'] = [r for r in recorded_recommendations(assessment, current, report) if r['parameter'] not in locked]
      if scope.controller_mode == 'sonata':
        blocked_settings = _superseded_sonata_settings(r['parameter'] for r in recorded['recommendations'] if r['target'] is not None)
        recorded['recommendations'] = [r for r in recorded['recommendations'] if r['parameter'] not in blocked_settings]
      recorded['manual_locked_parameters'] = list(locked)
      if provisional_only:
        for recommendation in recorded['recommendations']:
          if recommendation['target'] is not None:
            recommendation['reason'] = 'partial_drive_provisional_only'
      if self.on_recommendations is not None:
        self.on_recommendations(dict(recorded))

    recommendations_ready()
    choices = [(group, cohort, proposal) for group, cohort, proposal in choices
               if all(proposal['values'][name] == value for name, value in locked.items())]
    if provisional_only:
      recommendations = recorded['recommendations']
      result = {**recorded, 'status': 'collecting', 'reason': 'partial_drive_provisional_only',
                'partial_drive': True, 'partial_segments': [len(assessment.receipt.decoded_segments), len(assessment.receipt.segments)],
                'omitted_segments': [list(row) for row in assessment.receipt.omitted_segments[:MAX_LISTED_OMISSIONS]],
                'configuration_changed': False, 'actual_application_proven': False, 'road_improvement_confirmed': False,
                'recommendations': recommendations, 'recommendation_count': len(recommendations),
                'assessment_sha256': self.cache.put({'kind': 'partial_assessment', 'assessment': report})}
      if row is not None:
        result.update(configured_values=dict(row['values']), configuration_state=row['state'],
                      saved_adjustments=sum(value != 0 for value in row['values'].values()))
      else:
        result['saved_adjustments'] = 0
      if not authorized() or read_saved(self.params, KEY, MAX_BYTES) != (expected, True):
        raise RouteInputCancelled('Partial source or settings changed before checkpoint')
      result = recent_findings(self.cache, [result, *[r['result'].get('pending_review', r['result']) for r in self.cache.checkpoints()]], result)
      self._checkpoint(route, self._snapshot(route), result)
      self.pending_failure_data = None
      return result  # No native fit, trial resolution, evidence-bank insertion or Params write.
    reason = 'more_independent_eligible_tracking_required'
    status = 'collecting'
    saved = False
    offered = None
    profile_suggestions = []
    selected_profile_windows = 0
    actual_drive = getattr(assessment, 'single_drive', None)
    actual_drive = actual_drive if type(actual_drive) is CompletedAssessment else assessment
    trial_row = None if state.get('route_status') == BOUNDED_HIGHWAY else row
    retained_comparison = None
    if trial_row is not None and trial_row['state'] == 'retained_after_drive':
      retained_comparison = assess_next_drive(
        trial_document(self.cache, row['analysis_sha256']), actual_drive, scope, recorded_backlog=route != latest,
        previous_segments=trial_segment_history(self.cache, row['analysis_sha256']),
      )
    def configure_trial(group, cohort, proposal, checked, independent_checks):
      """Save a qualified bounded change as the next-drive trial (shared by every automatic path)."""
      record = {
        'kind': 'next_drive_trial',
        'configured_after_route': latest['routeId'],
        'policy': POLICY,
        'assessment': report,
        'parameter': proposal['parameter'],
        'delta': proposal['delta'],
        'values': proposal['values'],
        'previous': current,
        'cohort': cohort['cohort'],
        'original_metadata': group['original_metadata'],
        'before': {role: cohort[role] for role in ('training', 'heldout')},
        'all_original_window_checks': checked,
        'confirmed_improvement': False,
        'proposal_policy': proposal.get('policy', 'observed_tracking_v1'),
        'stable_profile_proof': cohort.get('stable_profile_proof'),
        'native_training_feasibility': report.get('native_training_feasibility'),
        'gross_policy': 'fixed_input_matched_2s_v1' if cohort.get('stable_profile_proof') is not None else 'original_2s_v1',
        'gross_baseline': [
          (w.get('gross_reference') if cohort.get('stable_profile_proof') is not None else w)
          for w in group['selected_original_windows']
          if w['identity'] in set(cohort['training']['windows']) | set(cohort['heldout']['windows'])
        ],
      }
      if 'qualification_roles' in cohort:
        roles = cohort['qualification_roles']
        ids = set(roles['training']['windows']) | set(roles['heldout']['windows'])
        record.update(
          gross_policy='separate_original_2s_v1',
          gross_original_roles=roles,
          tracking_source_grade=group['tracking_source_grade'],
          gross_baseline=[w for w in group['qualification_original_windows'] if w['identity'] in ids],
        )
      from openpilot.starpilot.flm.offroad_quality import TrialGuard

      if TrialGuard(scope.key(), proposal['values'], record).stopped is not None:
        raise ValueError('Original onroad gross-guard baseline unavailable')
      digest = self.cache.put(record)
      new: dict[str, Any] = {
        'scope': scope.document(),
        'values': proposal['values'],
        'previous': current,
        'route_sha256s': sorted({w['source_sha256'] for w in checked['windows']})
        if assessment.evidence_sources else [assessment.receipt.source_sha256]
        + ([] if independent_checks is None else [independent_checks['source_partitions']['heldout']]),
        'source_start_ns': assessment.receipt.original_start_ns,
        'source_end_ns': assessment.receipt.original_end_ns,
        'completed_wall_ns': max(
          [trial_evidence_wall_ns(assessment.receipt)] + [trial_evidence_wall_ns(source.receipt) for source in assessment.evidence_sources.values()]
        ),
        'analysis_sha256': digest,
        'sequence': 1 if row is None else row['sequence'] + 1,
        'state': 'ready_for_next_drive',
      }
      if cut_off_sources_repeat(self.cache, row, assessment.evidence_sources, new['route_sha256s']):
        raise ValueError('Stale baseline, repeated drive or reordered route')
      def original_sources_current(new=new):
        return authorized() and evidence_sources_current(self.root, assessment.evidence_sources, new['route_sha256s'], permitted=self.permitted)

      if not _save_route_trial(self.params, assessment.cp, new, expected=expected, authorized=original_sources_current):
        raise ValueError('Next-drive tune compare-and-swap refused')
      return True

    if previously_assessed(self.cache, row, assessment.receipt):
      reason = 'this_completed_drive_already_assessed'
    elif trial_row is not None and (trial_row['state'] == 'ready_for_next_drive' or quality_withdrawn(actual_drive, scope, trial_row['values'])
                             or retained_comparison is not None and retained_comparison['outcome'] == 'rolled_back'):
      trial_sha256, trial = trial_origin(self.cache, row['analysis_sha256'])
      observed_checks = []
      if not quality_withdrawn(actual_drive, scope, row['values']):
        stable = trial['before']['training'].get('kind') == 'uncommanded_residual_v1'
        for group in actual_drive.stable_groups if stable else actual_drive.groups:
          if group['original_metadata']['route_scope'] != scope.key() or _recorded_values(group['original_metadata']) != current:
            continue
          for cohort in group['cohorts']:
            roles = cohort.get('qualification_roles', cohort)
            if (cohort['cohort'] == trial['cohort'] and 'training' in cohort and 'heldout' in cohort
                and (not truncated_tail or all(3 <= len(roles[role]['windows']) <= 12 for role in ('training', 'heldout')))):
              actual = self.checker(actual_drive, group, cohort, row['values'], self.root, permitted=self.permitted, require_change=False)
              contribution = self.checker(actual_drive, group, cohort, row['previous'], self.root, permitted=self.permitted, require_change=True)
              observed_checks.append(
                {'qualified': actual['qualified'] and contribution['qualified'], 'actual_recorded_map': actual, 'compared_with_prior_map': contribution}
              )
      started = os.path.lexists(self.cache.directory / ('trial-' + row['analysis_sha256'] + '.json'))
      previous_review = self.cache.get(row['analysis_sha256'])
      attempts = previous_review.get('inconclusive_drives', 0)
      if type(attempts) is not int or not 0 <= attempts <= 2**53 - 1:
        raise ValueError('Valid inconclusive trial count required')
      neutral_drives = previous_review.get('neutral_native_drives', 0)
      if type(neutral_drives) is not int or not 0 <= neutral_drives <= 2:
        raise ValueError('Valid verified neutral drive count required')
      neutral_reviews = previous_review.get('neutral_native_reviews', [])
      if (type(neutral_reviews) is not list or len(neutral_reviews) != neutral_drives
          or any(type(d) is not str for d in neutral_reviews) or len(set(neutral_reviews)) != len(neutral_reviews)):
        raise ValueError('Source-bound neutral review receipts required')
      neutral_reviews = list(neutral_reviews)
      neutral_routes = set()
      for digest in neutral_reviews:
        proof = self.cache.get(digest)
        if proof.get('kind') != 'neutral_native_drive_review' or proof.get('trial_analysis_sha256') != trial_sha256:
          raise ValueError('Neutral review belongs to another trial')
        reviewed_route = proof.get('source_receipt', {}).get('route_id')
        if type(reviewed_route) is not str or not reviewed_route or reviewed_route in neutral_routes:
          raise ValueError('Distinct original neutral drives required')
        neutral_routes.add(reviewed_route)
      segments, history_complete = trial_source_history(self.cache, row['analysis_sha256'])
      outcome = (retained_comparison if retained_comparison is not None else
                 assess_next_drive(trial, actual_drive, scope, trial_started=started, recorded_backlog=route != latest,
                                   previous_segments=segments))
      history_limited = not history_complete and outcome['outcome'] != 'rolled_back' and outcome.get('counts_as_new_drive', True)
      if history_limited:
        outcome = dict(outcome, outcome='pending', reason='trial_source_history_capacity_reached', counts_as_new_drive=False)
      counts_as_new_drive = outcome.get('counts_as_new_drive', True)
      if outcome['outcome'] == 'pending' and started and counts_as_new_drive:
        attempts = min(attempts + 1, 2**53 - 1)
      if outcome['outcome'] == 'accepted_after_drive' and (not observed_checks or not all(r['qualified'] for r in observed_checks)):
        outcome = {
          'outcome': 'rolled_back',
          'reason': 'actual_next_drive_controller_or_native_delivery_unproven',
          'observed_only': True,
          'causal_road_benefit_proven': False,
          'comparisons': outcome['comparisons'],
        }
      for receipt in (report['route'], *report.get('evidence_sources', ())):
        segments.update(assessment_segment_hashes(receipt))
      history_complete &= len(segments) <= MAX_TRIAL_SEGMENTS
      if (started and counts_as_new_drive and history_complete and len(actual_drive.evidence_sources) <= 1
          and actual_drive.receipt.route_id not in neutral_routes and original_segment_hashes(actual_drive.receipt.segments)
          and neutral_native_review(outcome, observed_checks)):
        neutral_reviews.append(self.cache.put({
          'kind': 'neutral_native_drive_review', 'trial_analysis_sha256': trial_sha256,
          'source_receipt': asdict(actual_drive.receipt), 'comparisons': outcome['comparisons'],
          'all_actual_next_drive_checks': observed_checks,
        }))
        neutral_drives = min(neutral_drives + 1, 2)
        if neutral_drives == 2:
          outcome = dict(outcome, outcome='retained_after_drive', reason='independent_actual_tracking_stable')
      if outcome['outcome'] == 'pending' and (not started or not counts_as_new_drive and not history_limited):
        status, reason = 'ready_for_next_drive', outcome['reason']
        report['unused_recording_review'] = outcome
        report['recorded_tracking'] = trial.get('assessment', {}).get('recorded_tracking')
      else:
        # shortcut: beyond 4096 source segments retain the tune; require a new trial before crediting more evidence.
        record = {
          'kind': 'next_drive_outcome',
          'policy': POLICY,
          'trial_analysis_sha256': trial_sha256,
          'trial_source_segments': sorted(segments)[:MAX_TRIAL_SEGMENTS],
          'trial_source_history_complete': history_complete,
          'assessment': report,
          'all_actual_next_drive_checks': observed_checks,
          'inconclusive_drives': attempts,
          'neutral_native_drives': neutral_drives,
          'neutral_native_reviews': neutral_reviews,
          **outcome,
        }
        digest = self.cache.put(record)
        saved = RouteStorage(self.params).resolve(
          scope=scope,
          expected=expected,
          outcome=outcome['outcome'],
          route_sha256=assessment.receipt.source_sha256,
          completed_wall_ns=trial_evidence_wall_ns(assessment.receipt),
          analysis_sha256=digest,
          authorized=authorized,
        )
        if not saved:
          raise ValueError('Next-drive outcome compare-and-swap refused')
        status = 'ready_for_next_drive' if outcome['outcome'] == 'pending' else outcome['outcome']
        reason = outcome['reason']
    else:
      # Freeze input-only ranking; training may select a candidate, validation may not.
      choices.sort(key=_candidate_order)
      recommendations_ready()
      training_seen = set()
      training_spans = set()
      for group, cohort, proposal in choices:
        selected_profile_windows = cohort['whole_windows']
        offered = {'values': proposal['values'], 'parameter': proposal['parameter'], 'delta': proposal['delta']}
        blocked = rejected_trial_change(self.cache, trial_row, proposal)
        if blocked:
          reason = 'same_rejected_change_requires_different_evidence_or_reset'
          continue
        else:
          feasible = True
          independent_checks = None
          if self.checker is qualify:
            from openpilot.starpilot.flm.offroad_checks import fit_training_step

            independent = None
            stable = proposal.get('policy') == 'original_stable_recommended_bounded_route_v1'
            provider = self.stable_prior_provider if stable else self.prior_provider
            independent = None if provider is None or truncated_tail else provider(assessment, group, cohort, self.root, permitted=self.permitted)
            if independent is not None and row is not None and independent.receipt.source_sha256 in row['route_sha256s']:
              independent = None
            roles = cohort.get('qualification_roles', cohort)
            training = tuple(roles['training']['windows'])
            validation = tuple(roles['heldout']['windows'])
            if independent is not None:
              training += validation
              validation = tuple(w['identity'] for w in independent.windows)
            validation_spans = _input_spans(group, cohort, validation) if independent is None else ()
            if training_seen.intersection(validation) or any(
              a[:2] == b[:2] and max(a[2], b[2]) <= min(a[3], b[3]) for a in training_spans for b in validation_spans
            ):
              reason = 'candidate_validation_already_used_for_training'
              continue
            training_seen.update(training)
            training_spans.update(_input_spans(group, cohort, training))
            if independent is None:
              fitted, fit_proof = fit_training_step(assessment, group, cohort, proposal, current, self.root, permitted=self.permitted)
            else:
              from openpilot.starpilot.flm.offroad_checks import fit_independent_route

              fitted, fit_proof, independent_checks = fit_independent_route(
                assessment, group, cohort, independent, proposal, current, self.root, permitted=self.permitted, scope=scope
              )
            report['native_training_feasibility'] = fit_proof
            report.setdefault('native_candidate_training', []).append(
              {'parameter': proposal['parameter'], 'cohort': cohort['cohort'], 'feasibility': fit_proof}
            )
            if fitted is None and (independent_checks is not None or fit_proof.get('validation_evaluations', 0)):
              raise ValueError('A validation result cannot select another candidate')
            feasible = fitted is not None
            if fitted is not None:
              proposal = fitted
              offered = {'values': proposal['values'], 'parameter': proposal['parameter'], 'delta': proposal['delta']}
              feasible = not rejected_trial_change(self.cache, trial_row, proposal)
          if not feasible:
            reason = 'no_new_native_feasible_training_step'
            if independent_checks is not None:
              break
            continue
          else:
            refusal = newer_original_refusal(self.cache, assessment.receipt, scope, proposal['values'])
            if refusal is not None:
              report['newer_original_refusal'] = refusal
              report['refused_parameters'] = [name for name in NAMES if proposal['values'][name] != current[name]]
              reason = 'newer_drive_refused_same_adjustment'
              break
            checked = (
              independent_checks
              if independent_checks is not None
              else self.checker(assessment, group, cohort, proposal['values'], self.root, permitted=self.permitted)
            )
            report['all_original_window_checks'] = checked
            if checked['qualified']:
              saved = configure_trial(group, cohort, proposal, checked, independent_checks)
              status = 'ready_for_next_drive'
              reason = 'bounded_trial_configured_for_next_drive'
            else:
              reason = checked.get('reason', 'original_controller_or_registered_encoder_check_refused')
              if any(name in ('candidate encoder clipping regression', 'candidate changed an actual limiter/support')
                     for name, _ in qualification_summary(checked)['refusals']):
                report['refused_parameters'] = [name for name in NAMES if proposal['values'][name] != current[name]]
            break
      calibration_proofs = any(p.get('drive_calibration_candidates') for p in report.get('observed_profile_reports', ()))
      if not saved and status == 'collecting' and (guard_choices or calibration_proofs):
        # Overall review: when two or more independent drives (this one included) agree on a change and none
        # disagrees, try it automatically. It still needs the controller/encoder checks on this drive's windows,
        # and the next drive compares the same windows and rolls it back if tracking got worse.
        from openpilot.starpilot.flm.fast_tune import rate as tune_rate

        guards, seen_guards = [], set()
        for group, cohort, _ in guard_choices:
          if (id(group), cohort['cohort']) not in seen_guards:
            seen_guards.add((id(group), cohort['cohort']))
            guards.append((group, cohort))
        display = {**recorded, 'status': 'collecting', 'manual_locked_parameters': list(locked),
                   'recommendations': [r for r in recorded['recommendations'] if r['parameter'] not in locked],
                   'assessment_sha256': self.cache.put({'kind': assessment_kind, 'assessment': report})}
        history = [r['result'].get('pending_review', r['result']) for r in self.cache.checkpoints()]
        for proposal in pooled_agreement_proposals(
          self.cache, display, [display, *history], current, locked, scope, tune_rate().route_step,
        ):
          if (rejected_trial_change(self.cache, trial_row, proposal)
              or newer_original_refusal(self.cache, assessment.receipt, scope, proposal['values']) is not None):
            continue
          name = proposal['parameter'].removeprefix('stable:')
          guard_assessment = actual_drive if name in SONATA_POOLED_NAMES else assessment
          if name in SONATA_POOLED_NAMES:
            support = drive_coordinate_support(report, name, proposal['delta'])
            witnesses = {wid for candidate in support for wid in candidate['original_windows']}
            guard = coordinate_guard(actual_drive, name, witnesses, current, scope, self.params)
            qualified_guards = () if guard is None else (guard,)
          else:
            qualified_guards = guards[:POOLED_MAX_GUARD_COHORTS]
          for group, cohort in qualified_guards:
            checked = self.checker(guard_assessment, group, cohort, proposal['values'], self.root, permitted=self.permitted)
            if not checked['qualified']:
              if name in SONATA_POOLED_NAMES:
                report['all_original_window_checks'] = checked
                report.setdefault('refused_parameters', []).append(name)
                offered = {'values': proposal['values'], 'parameter': proposal['parameter'], 'delta': proposal['delta']}
                reason = 'original_controller_or_registered_encoder_check_refused'
              continue
            report['all_original_window_checks'] = checked
            report['pooled_agreement'] = {'parameter': proposal['parameter'], 'drives': proposal['drives'], 'cohort': cohort['cohort']}
            saved = configure_trial(group, cohort, proposal, checked, None)
            status, reason = 'ready_for_next_drive', 'pooled_agreement_trial_configured_for_next_drive'
            offered = {'values': proposal['values'], 'parameter': proposal['parameter'], 'delta': proposal['delta']}
            break
          # A refused Sonata point keeps its refusal in the report, but the next agreed change is still tried.
          if saved:
            break
      parameter = offered['parameter'] if offered is not None else None
      if not saved and offered is not None and isinstance(parameter, str) and parameter.startswith('stable:'):
        profile_suggestions = [
          {'parameter': name, 'delta': value - current[name], 'whole_windows': selected_profile_windows, 'qualification': 'controller_native_checks_not_passed'}
          for name, value in offered['values'].items()
          if value != current[name]
        ]
    diagnostics = [(g, c, c['proposal']) for g in assessment.diagnostic_groups for c in g['cohorts'] if c.get('proposal') is not None]
    diagnostics.sort(key=lambda v: (-v[1]['whole_windows'], v[1]['cohort'], v[0]['original_tracking_context_sha256']))
    if offered is None:
      if diagnostics:
        _, c, v = diagnostics[0]
        offered = {
          'values': v['values'],
          'parameter': v['parameter'],
          'delta': v['delta'],
          'qualification': 'historical_starting_point_requires_controller_native_checks',
        }
        if status == 'collecting':
          reason = 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application'
    if status == 'collecting' and offered is None:
      proofs = report.get('stable_profile_reports', ())
      if any(p.get('coordinate_candidates') for p in report.get('observed_profile_reports', ())):
        reason = 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application'
      elif any(p.get('reason') == 'original_stable_input_fields_missing' for p in proofs):
        reason = 'recorded_steering_window_inputs_unavailable'
      elif proofs:
        reason = 'no_consistent_adjustment_in_completed_drive'
    result = {
      **{key: recorded[key] for key in ('partial_drive', 'partial_segments', 'omitted_segments', 'truncated_tail') if key in recorded},
      'status': status,
      'reason': reason,
      'configuration_changed': saved and status != 'retained_after_drive',
      'policy': POLICY,
      'completed_route': assessment.receipt.route_id,
      'source_is_latest': assessment.receipt.route_id == latest['routeId'],
      'analysis_counts': dict(assessment.counts),
      'actual_application_proven': False,
      'road_improvement_confirmed': False,
      'assessment_sha256': self.cache.put({'kind': assessment_kind, 'assessment': report}),
      'source_sha256': assessment.receipt.source_sha256,
      'vehicle': str(assessment.cp.carFingerprint),
      'recorded_tracking': report.get('recorded_tracking'),
      'skipped_routes': [*self.skipped_routes, *getattr(assessment, 'route_skips', ())][:16],
      'suggestion_count': len(diagnostics) + len(profile_suggestions),
      'recommendations': [r for r in recorded_recommendations(assessment, current, report) if r['parameter'] not in locked],
      'manual_locked_parameters': list(locked),
      'suggestions': profile_suggestions
      + [
        {'parameter': v['parameter'], 'delta': v['delta'], 'whole_windows': c['whole_windows'], 'qualification': 'controller_native_checks_not_passed'}
        for _, c, v in diagnostics[:16]
      ],
    }
    if offered is not None:
      result['suggestion'] = offered
    checks = report.get('all_original_window_checks')
    if checks is not None:
      result['qualification_summary'] = qualification_summary(checks)
    current_raw, readable = read_saved(self.params, KEY, MAX_BYTES)
    if not readable:
      raise ValueError('Saved route configuration unreadable after assessment')
    configured, _ = active_route_row(current_raw, scope)
    result['saved_adjustments'] = 0 if configured is None else sum(value != 0 for value in configured['values'].values())
    if configured is not None:
      result['configured_values'] = saved_values = route_values(configured['values'])
      result['configuration_state'] = configured['state']
      result['recommendations'] = [r for r in result['recommendations'] if r['target'] is None or r['target'] != saved_values[r['parameter']]]
    else:
      result['review_values'] = current
    result['recommendation_count'] = len(result['recommendations'])
    if not result['recommendation_count'] and result['reason'] == 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application':
      result['reason'] = 'no_consistent_adjustment_in_completed_drive'
    # A new started/changed source cannot be marked processed under its new ID.
    if not authorized():
      raise ValueError('Offroad source changed before checkpoint')
    if self.evidence_bank is not None:
      result['evidence_revision'] = self.evidence_bank.revision()
    result = recent_findings(self.cache, [result, *[r['result'].get('pending_review', r['result']) for r in self.cache.checkpoints()]], result)
    completed_fingerprint = self._snapshot(route)
    self._checkpoint(route, completed_fingerprint, result)
    if retained_input is not None and completed_fingerprint == fingerprint:
      self._refresh_recording = (fingerprint, retained_input)
    self.pending_failure_data = None
    return result

