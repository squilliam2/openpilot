"""Parked-drive analysis, bounded next-drive trial, then real-drive assessment.

A stored proposal is explicitly provisional. It never means live confirmation,
a native permission, physical causal proof, or a thirty-parameter identification.
"""

from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
import math
import os
import time
from pathlib import Path
from typing import Any

from openpilot.starpilot.flm import sonata_wander_review as wander_review
from openpilot.starpilot.flm import sonata_wheel_review as wheel_review
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES as NAMES
from openpilot.starpilot.flm.learned_lifecycle import decode
from openpilot.starpilot.flm.offroad_cache import AssessmentCache, MAX_CHECKPOINTS, trial_origin, trial_document
from openpilot.starpilot.flm.offroad_checks import qualify
from openpilot.starpilot.flm.offroad_findings import (
  MAX_LISTED_ROUTES as MAX_LISTED_ROUTES, POOLED_MAX_GUARD_COHORTS, POOLED_MIN_DRIVES as POOLED_MIN_DRIVES,
  MANUAL_SONATA, POOLED_POLICY, POOLED_REFUSALS as POOLED_REFUSALS, TRACKING_ONLY, WANDER_OPEN_MPS, ZERO,
  assessment_segment_hashes, calibration_phase, pooled_agreement_proposals, recent_findings, reported_checkpoint, wander_speeds,
)
from openpilot.starpilot.flm.offroad_processor import analyze_latest, CompletedAssessment, _recorded_values, sonata_fixed_baseline, usable_sonata_projection
from openpilot.starpilot.flm.offroad_route import (
  latest_route, logger_marker, original_segment_hashes, route_inventory, source_revisions, trial_evidence_wall_ns,
  PartialRouteReceipt, RouteInputError, LOCAL_ID,
)
from openpilot.starpilot.flm.offroad_runtime import current_configuration as _current_configuration, VehicleIdentityUnavailable
from openpilot.starpilot.flm.offroad_store import RouteScope, RouteStorage, KEY, MAX_BYTES, MAX_ROUTE_STEP, NAMESPACE, WANDER_MAX_OFFSET
from openpilot.starpilot.flm.sonata_archive import INACTIVE, retire_oldest, route_count
from openpilot.starpilot.flm.sonata_law import other_law, other_law_drive, recorded_law
from openpilot.starpilot.flm.offroad_surface import REVISION, revision_for_manual
from openpilot.starpilot.flm.offroad_tracking import TrackingEstimate, compare_observed
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.flm.log_decode import LogDecodeCancelled
from openpilot.starpilot.flm.offroad_route import RouteInputCancelled

POLICY = 'bounded_provisional_next_drive_v1'
RECORDED_ASSESSOR = analyze_latest
MAX_TRIAL_SEGMENTS = 4096
MAX_REFRESH_POINTS = 150_000
IDLE_RESCAN_SECONDS = 60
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


WHEEL_VETO = 'wheel_chatter_increased_after_drive'
WHEEL_INCOMPLETE = 'trial_wheel_evidence_incomplete'
EARLIER_LAW = 'recorded_with_other_sonata_steering'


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


def _hybrid_steering(cp, scope):
  return (scope.controller_mode == 'sonata' and scope.controller_domain == 'torque'
          and str(getattr(cp, 'carFingerprint', '')) == 'HYUNDAI_SONATA_HYBRID')


def _lost_sonata_projection(trial, scope, cp, params):
  """Recognize only the old double projection, without granting it a replacement baseline."""
  from openpilot.starpilot.flm.native_refinement_wire import FIELD

  before = trial['original_metadata']
  if (not _hybrid_steering(cp, scope)
      or before.get('controller_mode') != 'sonata' or before.get('domain') != 'lateral_acceleration'
      or before.get('sonata_live_torque') is not True or usable_sonata_projection(before)
      or before.get('route_scope') != scope.key() or before.get('controller_revision') != scope.controller_revision
      or before.get('baseline_revision') != scope.baseline_revision or before.get('cp_sha256') != scope.cp_sha256):
    return False
  current, _, numeric = _current_configuration(cp, params)
  if current != scope:
    raise ValueError('Controller/settings changed during pending trial review')
  if len(numeric) < 11:
    return False
  lost = sonata_fixed_baseline((FIELD, *sonata_fixed_baseline(numeric)))
  return _digest(before.get('baseline_values')) == _digest(lost)


def recorded_source_contract(cp, metadata, scope, params, *, diagnostic_only=False):
  """Diagnostic spans deliberately omit route values. They can never authorize a trial."""
  hybrid = _hybrid_steering(cp, scope)
  if hybrid and diagnostic_only and ('route_values' in metadata or 'route_revision' in metadata):
    return None
  if not usable_sonata_projection(metadata):
    return None
  from openpilot.starpilot.flm.manual_coordinates import selected_manual
  expected_revision = revision_for_manual(selected_manual(cp, params))
  recorded_revision = metadata.get('route_revision', '')
  if (recorded_revision and recorded_revision != expected_revision) or (not recorded_revision and expected_revision != REVISION):
    return None
  same = metadata.get('route_scope') == scope.key()
  live = metadata.get('sonata_live_torque')
  if same and (not hybrid or diagnostic_only):
    return {'kind': 'same_recorded_scope', 'current_scope': scope.key()}
  if not metadata.get('route_scope'):
    return None
  if hybrid and not diagnostic_only:
    if not same and metadata.get('controller_revision') == scope.controller_revision and metadata.get('baseline_revision') == scope.baseline_revision:
      return None  # Same controller and baseline but different vehicle settings.
    # The flag was absent on older, full numerical records. A false, lost
    # or non-boolean marker must never authorize a shortened PID table.
    if (('sonata_live_torque' in metadata and live is not True)
        or metadata.get('controller_mode') != scope.controller_mode or metadata.get('domain') != 'lateral_acceleration'
        or metadata.get('cp_sha256') != scope.cp_sha256 or recorded_revision != expected_revision
        or type(metadata.get('baseline_values')) not in (tuple, list)
        or type(metadata.get('controller_revision')) is not str or type(metadata.get('baseline_revision')) is not str):
      return None
  from openpilot.starpilot.flm.runtime_adapter_registry import baseline_revision

  current, descriptor, numeric = _current_configuration(cp, params)
  if current != scope:
    raise ValueError('Current controller/settings changed during source comparison')
  if same:
    expected = sonata_fixed_baseline(numeric) if live is True and len(numeric) >= 7 else numeric
    if (metadata['controller_revision'] != scope.controller_revision or metadata['baseline_revision'] != scope.baseline_revision
        or len(numeric) < 7 or _digest(metadata['baseline_values']) != _digest(expected)):
      return None
    return {'kind': 'same_recorded_scope', 'current_scope': scope.key()}
  revision = metadata['controller_revision']
  if type(revision) is not str or not 1 <= len(revision) <= 192:
    return None
  if scope.controller_mode == 'sonata' and recorded_law(revision) != recorded_law(scope.controller_revision):
    return None  # Steered by another Sonata law: no evidence for or against this one.
  if metadata['cp_sha256'] != scope.cp_sha256 or metadata['controller_mode'] != scope.controller_mode:
    return None

  live_sonata = hybrid and live is True and metadata.get('domain') == 'lateral_acceleration' and len(numeric) >= 7
  # replay_metadata groups live torque estimates by fixed PID terms. Compare like with
  # like here. The scope hash still has to match the FULL configured baseline below.
  expected = sonata_fixed_baseline(numeric) if live_sonata else numeric
  if tuple(metadata['baseline_values']) != expected or hybrid and _digest(metadata['baseline_values']) != _digest(expected):
    return None

  def original_scope(cp_digest):
    recorded_descriptor = replace(descriptor, cp_sha256=cp_digest, controller_revision=revision)
    return replace(scope, cp_sha256=cp_digest, controller_revision=revision,
                   baseline_revision=baseline_revision(recorded_descriptor, numeric))

  recorded_scope = original_scope(scope.cp_sha256)
  if live_sonata and metadata['baseline_revision'] != recorded_scope.baseline_revision:
    # Before the camera-SCC schema cleanup the classic Sonata serialized a zero
    # selector. Reconstruct that old digest only for reading original inputs.
    # Never substitute this identity for current Params, history or a live grant.
    from types import SimpleNamespace
    from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
    fields = cp.to_dict()
    if 'hyundaiCameraRadarTracks' in fields or car_params_digest(cp) != scope.cp_sha256:
      return None
    legacy = dict(fields, hyundaiCameraRadarTracks=0)
    recorded_scope = original_scope(car_params_digest(SimpleNamespace(to_dict=lambda: legacy)))
  if metadata['baseline_revision'] != recorded_scope.baseline_revision or metadata['route_scope'] != recorded_scope.key():
    return None
  # This admits original inputs for NEW reconstruction, never an old tune or permission.
  return {
    'kind': 'original_inputs_require_current_controller_native_requalification_v1',
    'original_scope': recorded_scope.document(),
    'current_scope': scope.document(),
    'original_numeric_baseline': numeric,
    'stored_tune_migrated': False,
  }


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
    and outcome.get('reason') in ('trial_inconclusive_drive_limit', 'steering_calibration_trial_expired', WHEEL_INCOMPLETE)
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
  vetoed = wheel_veto_vote(cache, row, trial)
  if vetoed is not None and vetoed not in trial.get('wander_ledger', {}).get('wheel', ()):
    return False  # One pair of drives can differ by chance: a first wheel-chatter veto allows one retry.
  return trial['parameter'] == proposal['parameter'] and trial['delta'] == proposal['delta']


def wheel_veto_vote(cache, row, trial):
  """[setting, direction, restored tune] of a trial the wheel-chatter comparison rolled back, else None."""
  if row['state'] != 'rolled_back' or cache.get(row['analysis_sha256']).get('reason') != WHEEL_VETO:
    return None
  changed = [name for name, value in trial['values'].items() if value != trial['previous'][name]]
  if len(changed) != 1:
    return None
  name = changed[0]
  return [name, 1 if trial['values'][name] > trial['previous'][name] else -1, _digest(sorted(row['values'].items()))]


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


def recovered_withdrawal(cache, row, assessment, scope):
  """A recovered ending can revoke a saved map, but can never add a second positive vote."""
  if (row is None or row['state'] not in ('ready_for_next_drive', 'accepted_after_drive', 'retained_after_drive')
      or not quality_withdrawn(assessment, scope, row['values'])):
    return False
  receipt = assessment.receipt
  if (receipt.source_sha256 in row['route_sha256s'] or trial_evidence_wall_ns(receipt) <= row['completed_wall_ns']):
    return False
  prior = cache.get(row['analysis_sha256']).get('assessment', {}).get('route', {})
  if prior.get('truncated_tail') is not True or prior.get('route_id') != receipt.route_id:
    return False
  # The route ID alone cannot bind a replacement. Require the original intact
  # sections in their original positions, plus at least one newly read section.
  old = prior.get('decoded_segments', ())
  new = set(getattr(receipt, 'decoded_segments', range(len(receipt.segments))))
  return bool(old and new.difference(old) and all(
    i in new and tuple(prior['segments'][i]) == tuple(receipt.segments[i]) for i in old
  ))


def _sonata_history_start(snapshot):
  """The first Dec 23 drive on this Sonata's local logger. File dates can change on copy."""
  from fastcapnp.lib.capnp import KjException
  from opendbc.car.structs import car
  from openpilot.starpilot.flm.sonata_calibration import HYBRID
  from openpilot.starpilot.schema_cache import inspect_cache

  raw, readable = snapshot
  if readable and raw is not None:
    try:
      payload = inspect_cache('CarParamsPersistent', raw).payload
      if payload is not None:
        with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
          if cp.brand == 'hyundai' and cp.carFingerprint == HYBRID and not (cp.notCar or cp.passive or cp.dashcamOnly):
            return 0x46
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, KjException):
      pass
  return None


def _logger_counter(route):
  name = route['routeId']
  if type(name) is str and LOCAL_ID.fullmatch(name):
    return int(name[:8], 16)
  return route.get('loggerCounter')


def pending_routes(root, latest, *, on_skip=None, history_start=None):
  """Newest first. Older local originals may contribute to manual review only."""
  counter = _logger_counter(latest)
  if type(counter) is not int or not 0 <= counter < 2**32:
    return [latest]
  depth = MAX_CHECKPOINTS
  if history_start is not None and 0 <= counter - history_start < 2**31:
    depth = max(depth, counter - history_start + 1)
  inventory = route_inventory(root)
  # Count all local identities before filtering missing rlogs. Even a qlog-only
  # duplicate means we cannot identify which original owns that counter.
  candidates = []
  for route in (*inventory['routes'], *inventory.get('routeErrors', ())):
    if not LOCAL_ID.fullmatch(route['routeId']):
      continue
    distance = (counter - _logger_counter(route)) % 2**32
    if distance >= depth:
      continue
    if 'reason' in route:
      if on_skip is not None:
        on_skip(route['routeId'], route['reason'])
      route = {'routeId': route['routeId'], 'segments': [], 'selection_error': route['reason']}
    if distance:
      candidates.append((distance, route))
  counts = Counter(distance for distance, _ in candidates)
  queue = [latest]
  for distance, route in sorted(candidates, key=lambda item: item[0]):
    if counts[distance] > 1:
      if on_skip is not None:
        on_skip(route['routeId'], 'Ambiguous logger counter')
    elif 'selection_error' in route or any(s['files']['rlog'] for s in route.get('segments', ())):
      queue.append(route)
    elif on_skip is not None:
      on_skip(route['routeId'], 'Original dense recording is incomplete')
  return queue


def _wander_curve_regression(trial, groups, scope_key):
  """Comparable turn tracking may veto a center change. It can never earn a straight-road confirmation."""
  prior = trial.get('assessment', {}).get('groups', ())
  for source in prior:
    metadata = source.get('original_metadata', {})
    if (metadata.get('route_scope') != scope_key or metadata.get('domain') != 'lateral_acceleration'
        or 'route_values' not in metadata or 'route_revision' not in metadata or _recorded_values(metadata) != trial['previous']):
      continue
    for target in groups:
      current = target['original_metadata']
      if (current.get('route_scope') != scope_key or 'route_values' not in current or 'route_revision' not in current
          or _recorded_values(current) != trial['values'] or
          any(_digest(metadata.get(k)) != _digest(current.get(k)) for k in
              ('controller_mode', 'cp_sha256', 'controller_revision', 'domain', 'baseline_values'))):
        continue
      by_name = {row['cohort']: row for row in target['cohorts']}
      for row in source['cohorts']:
        name = row['cohort']
        if not name.endswith((':turn_in', ':steady', ':unwind')) or name not in by_name:
          continue
        # Match side, speed, turn phase and comparable demand. Require a
        # regression in both independently selected partitions, not a single spike.
        for role in ('training', 'heldout'):
          if role not in row or role not in by_name[name]:
            break
          old, new = (_est(entry[role]) for entry in (row, by_name[name]))
          if (not isinstance(old, TrackingEstimate) or not isinstance(new, TrackingEstimate)
              or old.cohort != name or new.cohort != name or old.domain != new.domain
              or min(old.reference_rms, new.reference_rms) <= 0.
              or max(old.reference_rms, new.reference_rms) > 1.1 * min(old.reference_rms, new.reference_rms)
              or set(old.windows).intersection(new.windows)):
            break
          result = compare_observed(replace(old, context=scope_key), replace(new, context=scope_key))
          if not result['worse']:
            break
        else:
          return name
  return None


def _trial_projection_verified(metadata, scope, cp, params):
  if not _hybrid_steering(cp, scope):
    return True
  # Two truncated tuples can agree with each other. Require today's original
  # evidence to match every fixed field before a comparison or encoder check.
  return (params is not None and metadata.get('sonata_live_torque') is True
          and recorded_source_contract(cp, metadata, scope, params) is not None)


def _prior_projection_verified(trial, scope, cp, params):
  if not _hybrid_steering(cp, scope):
    return True
  prior = trial['original_metadata']
  recorded = trial.get('assessment', {})
  # The wheel guard was added after the transition to fixed PID fields.
  # An unmarked older baseline cannot describe a wheel-reviewed trial.
  if (params is None or ('sonata_live_torque' not in prior and recorded.get('wheel_review'))
      or 'route_values' not in prior or 'route_revision' not in prior or 'vehicle_model_anchor' not in prior
      or _recorded_values(prior) != trial['previous']):
    return False
  # A separately edited trial key must not sever the original wheel check.
  identity = _digest(prior)
  if not any(_digest(group.get('original_metadata')) == identity for key in ('groups', 'stable_groups') for group in recorded.get(key, ())):
    return False
  return recorded_source_contract(cp, prior, scope, params) is not None


def assess_next_drive(trial, assessment, scope, *, trial_started=True, recorded_backlog=False, previous_segments=(), params=None):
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
  whole = getattr(assessment, 'full_calibration_drive', None)
  if whole is not None:
    # Narrowing to one phase must never erase a rollback that the original
    # mixed drive would have triggered. A whole-drive check cannot grant credit.
    original = assess_next_drive(trial, whole, scope, trial_started=trial_started, recorded_backlog=recorded_backlog,
                                 previous_segments=previous_segments, params=params)
    if original['outcome'] == 'rolled_back':
      return original
  before = trial['original_metadata']
  # A learner restart, or the first handover to the fitted parameters, can change tracking by itself.
  # Do not infer a stable starting state from missing data, including older receipts.
  # Existing saved values remain intact. An unjudgeable pending step can expire.
  phases = trial.get('assessment', {}).get('steering_calibration')
  active = getattr(assessment, 'steering_calibration', None)
  start_phase = calibration_phase(phases)
  incomparable = (scope.controller_mode == 'sonata' and scope.controller_domain == 'torque'
                  and (start_phase is None or start_phase != calibration_phase(active)))
  comparisons = []
  stable = trial['before']['training'].get('kind') == 'uncommanded_residual_v1'
  groups = assessment.stable_groups if stable else assessment.groups
  if groups and not _prior_projection_verified(trial, scope, getattr(assessment, 'cp', None), params):
    groups = ()
  for group in groups:
    metadata = group['original_metadata']
    # Older pending Sonata trials stored the full torque tuple. Compare only
    # within the same recorded scope and keep the original trial receipt intact.
    if not usable_sonata_projection(before) or not usable_sonata_projection(metadata):
      continue
    prior_baseline = before['baseline_values']
    if (metadata.get('sonata_live_torque') and not before.get('sonata_live_torque')
        and scope.controller_mode == 'sonata' and before['route_scope'] == scope.key()
        and before['baseline_revision'] == metadata['baseline_revision'] and len(prior_baseline) >= 7):
      prior_baseline = sonata_fixed_baseline(prior_baseline)
    if (
      metadata.get('route_scope') != scope.key()
      or not _trial_projection_verified(metadata, scope, getattr(assessment, 'cp', None), params)
      or 'route_values' not in metadata or 'vehicle_model_anchor' not in metadata
      or _recorded_values(metadata) != trial['values']
      or any(metadata[key] != before[key] for key in ('cp_sha256', 'controller_mode', 'domain'))
      or _digest(metadata['baseline_values']) != _digest(prior_baseline)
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
  curve = None
  if trial.get('wander_trial') and not incomparable and scope.controller_mode == 'sonata':
    curve = _wander_curve_regression(trial, assessment.groups, scope.key())
  if worse or curve is not None:
    outcome, reason = 'rolled_back', 'next_drive_observed_tracking_worse'
  elif incomparable and (comparisons or trial_started and not partial):
    # Never bypass a quality withdrawal or measured regression above. Do not credit a different calibration.
    return {'outcome': 'pending', 'reason': 'steering_calibration_changed', 'counts_as_new_drive': True,
            'observed_only': True, 'causal_road_benefit_proven': False, 'comparisons': []}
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
    **({'counts_as_new_drive': bool(comparisons) or curve is not None} if partial else {}),
    **({'regressed_turn_cohort': curve} if curve is not None else {}),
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


# Wander trials: a pooled center-wander vote on the Sonata controller. Everything here applies to those trials only.
WANDER_MAX_STEPS = 2        # steps one setting may walk from its value before the first wander trial ...
WANDER_PENDING_DRIVES = 3   # counted drives a wander trial may stay without a verdict
WANDER_CHANCE = 0.1         # a step that changes nothing is kept less than 1 time in 10, over all its looks: ...
WANDER_LOOK_CHANCE = 0.08   # ... each of up to WANDER_PENDING_DRIVES looks at 0.08 (exact: at most 0.098 with 5 or more judged
                            # windows before). The trial exists because the voting drive showed wander, so with very few
                            # straights or very rare wander that drive overstates the rate and a kept step can be luck (the
                            # walk's 2 steps / WANDER_MAX_OFFSET bound it).
WANDER_RATIO = 0.5          # ... and the rate is at most half the before-rate
COHORT_BANDS = ((0.0, 10.0), (10.0, 20.0), (20.0, WANDER_OPEN_MPS))  # offroad_evidence.cohort


def wander_measure(report, values, zone, *, motion=False, name=None):
  """The drive's own events and eligible straight windows under this exact map."""
  return wander_review.combined(wander_review.counts(report, values, name, zone, motion=motion))


def wander_reduced(before, after):
  """True for a clear drop of the wander rate, False for none, None while the judged straights are too few to tell.

  The before count is a few events from one drive, not the true rate, so it is not taken as one. With the rate unchanged,
  each of all the events seen before and after falls after the step with the after share of the windows; the drop is
  clear when so few after-events or fewer happen that way at most WANDER_LOOK_CHANCE of the time."""
  (events, windows), (seen, exposure) = before, after
  if windows <= 0 or exposure <= 0:
    return None
  total, share = events + seen, exposure / (windows + exposure)
  chance = term = (1 - share) ** total
  if term > WANDER_LOOK_CHANCE:
    return None  # Even a drive without one event would not be a clear drop.
  for count in range(1, seen + 1):
    term *= (total - count + 1) / count * share / (1 - share)
    chance += term
  return chance <= WANDER_LOOK_CHANCE and seen * windows <= WANDER_RATIO * events * exposure


def wander_ledger(cache, row):
  """One scope's wander walk, read from its trial lineage: value before the first step, steps taken, votes not to repeat."""
  ledger: dict[str, Any] = {'baseline': {}, 'steps': {}, 'rejected': []}
  if row is None:
    return ledger
  trial = trial_document(cache, row['analysis_sha256'])
  saved = trial.get('wander_ledger', ledger)
  ledger = {'baseline': dict(saved['baseline']), 'steps': dict(saved['steps']), 'rejected': [list(vote) for vote in saved['rejected']]}
  # A wheel-chatter veto from one pair of drives is not a measured rejection by itself: remember it, and
  # reject the step only when a retry from the same tune is vetoed again.
  vetoed, wheel = wheel_veto_vote(cache, row, trial), [list(vote) for vote in saved.get('wheel', ())]
  if vetoed is not None and vetoed in wheel:
    wheel.remove(vetoed)
    ledger['rejected'] = ([old for old in ledger['rejected'] if old != vetoed] + [vetoed])[-16:]
  elif vetoed is not None:
    wheel = (wheel + [vetoed])[-16:]
  if wheel:
    ledger['wheel'] = wheel
  tag = trial.get('wander_trial')
  if tag is not None and row['state'] == 'rolled_back' and vetoed is None:
    # A change in the native learner cannot establish rejection of a route setting.
    result = cache.get(row['analysis_sha256'])
    # Older timeout receipts predate the distinction when no cohort matched.
    if (result.get('reason') in ('steering_calibration_trial_expired', WHEEL_INCOMPLETE) or (
        result.get('reason') == 'trial_inconclusive_drive_limit' and not result.get('comparisons')
        and (result.get('missing_original_torque_baseline') is True
             or calibration_phase(trial.get('assessment', {}).get('steering_calibration')) !=
                calibration_phase(result.get('assessment', {}).get('steering_calibration'))))):
      return ledger
    # The vote that led here is not repeated while the tune stays exactly as it is now.
    vote = [tag['parameter'], 1 if trial['delta'] > 0 else -1, _digest(sorted(row['values'].items()))]
    ledger['rejected'] = ([old for old in ledger['rejected'] if old != vote] + [vote])[-16:]
  elif tag is not None and row['state'] != 'rolled_back':
    ledger['baseline'].setdefault(tag['parameter'], trial['previous'][tag['parameter']])
    ledger['steps'][tag['parameter']] = ledger['steps'].get(tag['parameter'], 0) + 1
  for name, value in list(ledger['baseline'].items()):
    # An accepted non-wander adjustment to this setting supersedes the walk. A later withdrawal must
    # preserve that independent change, just as it preserves changes to unrelated settings.
    replaced = (tag is None and row['state'] in ('accepted_after_drive', 'retained_after_drive')
                and row['values'][name] != trial['previous'][name])
    if row['values'][name] == value or replaced:
      del ledger['baseline'][name]
      ledger['steps'].pop(name, None)
  return ledger


def _motion_conflicts(report, current):
  conflicts = {name for proof in report.get('observed_profile_reports', ())
               if not proof.get('unknown_recorded_tune') and proof.get('source_baseline') == current
               for name in proof.get('center_motion_conflicts', ()) if name in NAMES and wander_speeds(name) is not None}
  return conflicts | set(report.get('whole_drive_conflicts', ()))


def _weak_speeds(proofs, current):
  for proof in proofs:
    if not proof.get('unknown_recorded_tune') and proof.get('source_baseline') == current:
      events = Counter(proof.get('center_wander_speeds', ())) - Counter(proof.get('center_motion_speeds', ()))
      yield from events


def _wander_directions(proofs, current):
  """Settings a known-tune center-run review voted on for wander, each with the directions (+1/-1) it voted."""
  directions: dict[str, set[float]] = {}
  for proof in proofs:
    if proof.get('unknown_recorded_tune') or proof.get('source_baseline') != current:
      continue
    for candidate in proof.get('coordinate_candidates', ()):
      if any(tuple(row)[:1] == ('center_wander',) for row in candidate.get('symptoms', ())):
        values = candidate.get('values', {})
        for name in NAMES:
          if name in values and values[name] != current[name] and wander_speeds(name) is not None:
            directions.setdefault(name, set()).add(math.copysign(1., values[name] - current[name]))
  return directions


def _wander_names(proofs, current):
  """Settings a known-tune center-run review voted on for wander, in either direction."""
  yield from _wander_directions(proofs, current)


def hold_opposed_to_whole_drive_wander(recommendations, report, current):
  """On a drive narrowed to its final calibration, a later profile that moves a setting against the whole drive's
  wander vote is not offered as a supported change. The two parts of the drive disagree, so it is shown as conflicting
  and, being reserved for wander, held from every trial (straight_trial_controls)."""
  directions = report.get('whole_drive_wander_directions', {})
  for item in recommendations:
    signs = directions.get(item['parameter'], ()) if item['parameter'] in current else ()
    if item['target'] is not None and any((item['target'] - current[item['parameter']]) * sign < 0 for sign in signs):
      item.update(target=None, reason='conflicting_recorded_candidates')


def straight_trial_controls(report, current, recommendations, voted):
  """Prevent a generic profile from bypassing a straight-trial disagreement or follow-up."""
  reserved = {name for name, symptoms in voted.items() if 'center_wander' in symptoms and wander_speeds(name) is not None}
  # On a drive narrowed to its final calibration, a wander vote from the whole drive still
  # keeps the setting on the tagged wander-trial path. It never adds a vote or a trial.
  reserved |= {name for name in report.get('whole_drive_wander_names', ()) if name in NAMES and wander_speeds(name) is not None}
  conflicts = _motion_conflicts(report, current)
  for item in recommendations:
    name = item['parameter']
    zone = wander_speeds(name)
    if zone is None:
      continue
    if name in reserved and item['target'] is None:
      conflicts.add(name)
    # Chatter and slow under-response can coexist in one band. If the center
    # classifier withheld a mixed vote, a separate chatter profile must not
    # quietly soften that same band. Keep the finding available for review.
    if 'center_chatter' in voted.get(name, ()) and item['target'] is not None and item['target'] > current[name]:
      events = _weak_speeds(report.get('observed_profile_reports', ()), current)
      if any(zone[0] <= speed < zone[1] for speed in (*events, *report.get('whole_drive_weak_speeds', ()))):
        conflicts.add(name)
  return reserved, conflicts


def straight_guard_matches(name, cohort):
  zone = wander_speeds(name)
  return zone is not None and any(
    cohort == f'{band}:both:center' and low < zone[1] and high > zone[0]
    for band, (low, high) in enumerate(COHORT_BANDS)
  )


def center_windows_match(name, group, cohort, *, band=None):
  """Both partitions must include an affected straight. Choose by original input only."""
  if not straight_guard_matches(name, cohort['cohort']):
    return False
  zone = wander_speeds(name)
  if band is not None:
    zone = wander_review.band_zone(zone, band)
  roles = cohort.get('qualification_roles', cohort)
  source = 'qualification_original_windows' if 'qualification_roles' in cohort else 'selected_original_windows'
  matching = set()
  for window in group.get(source, ()):
    demand = window.get('demand', {})
    if not all(k in demand for k in ('speed_low', 'speed_high', 'goal_rms')):
      continue
    speed = (demand['speed_low'] + demand['speed_high']) / 2.
    if wander_review.affected(name, zone, speed, demand['goal_rms']):
      matching.add(window['identity'])
  return all(matching.intersection(roles.get(role, {}).get('windows', ())) for role in ('training', 'heldout'))


def sonata_guard_matches(name, cohort):
  """Use straight windows for center adjustments and the matching phase for side-specific turns."""
  if name.startswith('center_deadband_') or name in wander_review.TAPERS:
    return straight_guard_matches(name, cohort)
  if name.endswith(('_left', '_right')):
    side = name.rsplit('_', 1)[1]
    if 'unwind' in name:
      return cohort.endswith(f':{side}:unwind')
    if 'turn_in' in name:
      return cohort.endswith(f':{side}:turn_in')
  return True


def wander_plan(cache, row, report, current, proposal):
  """Tag (setting, straight cohort of the voted speed band, zone, before-rate) and ledger; None when it may not be tried."""
  name = proposal['parameter'].removeprefix('stable:')
  speeds, target = wander_speeds(name), proposal['values'][name]
  if speeds is None or any(proposal['values'][other] != current[other] for other in NAMES if other != name):
    return None
  ledger = wander_ledger(cache, row)
  if ([name, 1 if target > current[name] else -1, _digest(sorted(current.items()))] in ledger['rejected']
      or ledger['steps'].get(name, 0) >= WANDER_MAX_STEPS
      or abs(target - ledger['baseline'].get(name, current[name])) > WANDER_MAX_OFFSET + 1e-12):
    return None
  # The rate is judged over the setting's whole zone. Judging the band with the most events before would test the
  # largest of two noisy counts, and keep a step that changes nothing about 1 time in 3. The band only picks the guard.
  zone = list(speeds)
  if calibration_phase(report.get('steering_calibration')) is None:
    return None
  motion = target > current[name]
  before = wander_measure(report, current, zone, motion=motion, name=name)
  event_band = wander_review.event_band(report, current, name, zone, motion=motion)
  if event_band is None:
    return None
  speeds = wander_review.band_zone(zone, event_band)
  cohort, most = None, None
  for band, (low, high) in enumerate(COHORT_BANDS):
    part = [max(low, speeds[0]), min(high, speeds[1])]
    count = wander_measure(report, current, part, motion=motion, name=name) if part[0] < part[1] else (0, 0)
    if all(count) and (most is None or count > most):
      cohort, most = str(band) + ':both:center', count
  if cohort is None or not all(before):
    return None
  return {'parameter': name, 'cohort': cohort, 'zone': zone, 'before': list(before), **({'motion': True} if motion else {})}, ledger


def wander_progress(review):
  if 'wander_by_speed' in review:
    return dict(review['wander_by_speed'])
  # A trial already underway at upgrade has a cumulative rate but no speed
  # breakdown. Keep that test in addition to the new matched-speed comparison.
  if 'wander_after' in review:
    totals = review['wander_after']
    if type(totals) is not list or len(totals) != 2 or any(type(n) is not int or n < 0 for n in totals):
      raise ValueError('Valid prior wander counts required')
    return {'original_zone': totals}
  return {}


def wander_record(tag, progress):
  if tag is None or not progress:
    return {}
  after = progress.get('original_zone')
  if after is None:
    after = list(wander_review.combined(progress['motion' if tag.get('motion') else 'total']))
  return {'wander_by_speed': progress, 'wander_after': after}


def wander_outcome(trial, outcome, checks, previous_review, report, values, attempts):
  """Require a clear total drop. For a softening step require the same for verified overcorrection."""
  tag = trial['wander_trial']
  name = tag['parameter']
  zone = wander_speeds(name)
  progress = wander_progress(previous_review)
  if outcome['outcome'] == 'accepted_after_drive' or neutral_native_review(outcome, checks):
    verdicts = []
    # Reconstruct the starting counts from immutable source evidence. In particular,
    # pre-update trials did not store the total rate alongside the motion rate.
    for kind in (('total', 'motion') if tag.get('motion') else ('total',)):
      motion = kind == 'motion'
      # Keep the original all-model veto, then require improvement on each
      # driving model that actually produced events in the affected speed zone.
      # Old saved reports lack these arrays and keep their original comparison.
      models = wander_review.event_models(trial['assessment'], trial['previous'], name, zone, motion=motion)
      for model in [None, *models]:
        key = kind if model is None else f'{kind}:{model}'
        before = wander_review.counts(trial['assessment'], trial['previous'], name, zone, motion=motion, model=model)
        now = wander_review.counts(report, values, name, zone, motion=motion, model=model)
        progress[key] = wander_review.accumulate(progress.get(key, [[0, 0]] * len(now)), now)
        verdicts.append(wander_review.compare(before, progress[key], wander_reduced))
    if 'original_zone' in progress:
      # Continue using the original measurement definition for this extra guard.
      # Its observations must never be assigned to invented speed bands.
      measured = wander_measure(report, values, tag['zone'], motion=tag.get('motion', False))
      totals = [a + b for a, b in zip(progress['original_zone'], measured, strict=True)]
      progress['original_zone'] = totals
      verdicts.append(wander_review.compare([tag['before']], [totals], wander_reduced))
    if all(v == 'improved' for v in verdicts):
      return dict(outcome, outcome='accepted_after_drive', reason='wander_reduced_after_drive'), attempts - (outcome['outcome'] == 'pending'), progress
    if outcome['outcome'] == 'accepted_after_drive':
      attempts += 1
    if 'worse' in verdicts:
      return dict(outcome, outcome='rolled_back', reason='wander_not_reduced_after_drive'), attempts, progress
    outcome = dict(outcome, outcome='pending', reason='trial_measurement_inconclusive')
  if attempts >= WANDER_PENDING_DRIVES:
    outcome = dict(outcome, outcome='rolled_back', reason='trial_inconclusive_drive_limit')
  return outcome, attempts, progress


def unjudgeable_wander_trials(cache, rows, scope, route_id):
  """Scopes of pending wander trials saved for another CarParams digest or software revision: no later drive can judge them."""
  found = []
  for key, other in rows.items():
    theirs = other['scope']
    if (key == scope.key() or other['state'] != 'ready_for_next_drive'
        or (theirs['controller_mode'], theirs['controller_domain']) != (scope.controller_mode, scope.controller_domain)
        or (theirs['cp_sha256'], theirs['controller_revision']) == (scope.cp_sha256, scope.controller_revision)):
      continue
    try:
      trial = trial_document(cache, other['analysis_sha256'])
    except (ValueError, OSError):
      continue
    boundary = trial.get('configured_after_route')
    if (trial.get('wander_trial') is not None and type(boundary) is str and LOCAL_ID.fullmatch(boundary) and LOCAL_ID.fullmatch(route_id)
        and 0 < (int(route_id.split('--')[0], 16) - int(boundary.split('--')[0], 16)) % 2**32 < 2**31):
      found.append(RouteScope(**theirs).validate())
  return found


def wander_rollback_values(cache, row):
  """Complete values from before this scope's wander walk, for RouteStorage.rollback(baseline=...); None without a walk."""
  ledger = wander_ledger(cache, row)
  if not ledger['baseline']:
    return None
  return dict(row['previous'] if row['state'] == 'ready_for_next_drive' else row['values'], **ledger['baseline'])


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
  for group in assessment.diagnostic_groups:
    runs = group.get('tracking_center_runs')
    if not runs or scope.controller_mode != 'sonata':
      continue
    if 'tracking_center_scope' in group and (
        group['tracking_center_scope'] != scope.key() or dict(group['tracking_center_values']) != current):
      continue
    reader = StableRouteSelector(assessment, root, current, scope, permitted=permitted)
    reader.spans, reader.contexts = {}, {}
    reader.include_observations(group['original_tracking_context_sha256'], [w for run in runs for w in run])
    proof = reader.observe_center_runs(tuple(tuple(w['identity'] for w in run) for run in runs))
    if 'tracking_center_scope' in group:
      # Verified fixed setup, variable live estimate. These spans supply a
      # symptom vote only. They never substitute for controller replay.
      reports.append(dict(proof, diagnostic_tracking_only=True, source_baseline=dict(current)))
    else:
      reports.append(dict(proof, diagnostic_tracking_only=True, unknown_recorded_tune=True))
  for group in assessment.groups:
    metadata = group['original_metadata']
    baseline = _recorded_values(metadata)
    if baseline is None or recorded_source_contract(assessment.cp, metadata, scope, params) is None:
      continue
    observed = [w for w in group.get('observed_original_windows', ()) if not w.get('center_run')]
    runs = tuple(tuple(run) for run in group.get('observed_center_runs', ()))
    source_selector = selector
    if baseline != current:
      source_selector = StableRouteSelector(assessment, root, baseline, scope, permitted=permitted)
      source_selector.rows = selector.rows
      source_selector.signaled = selector.signaled
    if observed:
      proof = source_selector.observe(tuple(w['identity'] for w in observed))
      selector.rows = source_selector.rows
      reports.append(dict(proof, source_baseline=baseline))
    if runs:
      proof = source_selector.observe_center_runs(runs)
      selector.rows = source_selector.rows
      reports.append(dict(proof, source_baseline=baseline))
  return reports


def recorded_recommendations(assessment, previous, report, voted=None):
  """Publish original candidates independently of automatic qualification.

  These are read-only starting points, never an approval, Params write or a
  replacement profile. Disagreement retains a finding without inventing a
  single suggested setting. All original fitting/held-out/native gates remain.
  """
  from openpilot.starpilot.flm.offroad_surface import route_bounds

  found: dict[str, dict[str, Any]] = {}

  from openpilot.starpilot.flm.offroad_route import PartialRouteReceipt

  partial = isinstance(getattr(assessment, 'receipt', None), PartialRouteReceipt)

  def add(proposal, windows, reason, baseline=None, feedback=(), *, diagnostic=False):
    baseline = previous if baseline is None else baseline
    if type(proposal) is not dict or type(windows) is not int or windows <= 0:
      return
    symptoms = proposal.get('symptoms', ())
    if len(symptoms) == 1 and len(symptoms[0]) == 2 and reason not in ('heldout_profile_does_not_support_training_step', TRACKING_ONLY):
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
      if name not in values or (diagnostic or partial) and previous[name] != baseline[name]:
        continue
      base, target = previous[name], values[name]
      if type(target) not in (int, float) or not math.isfinite(target):
        continue
      if target == baseline[name]:
        continue
      if base != baseline[name] and (target - base) * (target - baseline[name]) <= 0:
        continue  # A change already taken past this old target is not a new recommendation.
      low, high = route_bounds(name)
      if not low <= target <= high or not 1e-12 < abs(target - base) <= MAX_ROUTE_STEP + 1e-12:
        continue
      if voted is not None:
        voted.setdefault(name, set()).update(row[0] for row in symptoms if len(row) == 2)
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

  # Historical inputs may help qualify a fit. Do not credit their observations
  # to another drive when recording that drive's vote for the next review.
  single = getattr(assessment, 'single_drive', None) if len(getattr(assessment, 'evidence_sources', {})) > 1 else None
  own = single or assessment
  for group in (*own.groups, *own.diagnostic_groups):
    if other_law(group, report.get('current_scope')):
      continue
    for cohort in group['cohorts']:
      diagnostic = 'original_tracking_context_sha256' in group
      baseline = (dict(ZERO, **group.get('diagnostic_baselines', {})) if diagnostic else
                  _recorded_values(group['original_metadata']) if 'original_metadata' in group else previous)
      if baseline is not None:
        add(cohort.get('proposal'), cohort.get('whole_windows', 0), 'recorded_candidate_requires_automatic_checks', baseline, diagnostic=diagnostic)
        add(cohort.get('provisional_proposal'), cohort.get('whole_windows', 0), 'recorded_provisional_suggestion', baseline, diagnostic=diagnostic)
        for candidate in cohort.get('provisional_coordinate_candidates', ()):
          add(candidate, len(candidate['original_windows']), 'recorded_provisional_suggestion', baseline, diagnostic=diagnostic)
  local_ids = {w['identity'] for g in (*own.groups, *own.stable_groups) for w in g.get('selected_original_windows', ())} if single else set()
  for proof in (*report.get('stable_profile_reports', ()), *report.get('short_turn_profile_reports', ())):
    roles = proof.get('roles', {})
    if single and any(wid not in local_ids for role in roles.values() for wid in role.get('original_windows', ())):
      continue
    windows = sum(len(roles.get(role, {}).get('original_windows', ())) for role in ('training', 'heldout'))
    feedback = proof.get('coordinate_review', ())
    add(proof.get('frozen_training_profile'), windows, proof.get('reason', 'recorded_candidate_requires_automatic_checks'), feedback=feedback)
    add(proof.get('observed_candidate'), windows, 'recorded_candidate_not_independently_confirmed')
    for proposal in roles.get('training', {}).get('coordinate_candidates', ()):
      add(proposal, windows, 'training_candidate_not_independently_confirmed', feedback=feedback)
  for proof in report.get('observed_profile_reports', ()):
    for frozen in proof.get('frozen_findings', ()):
      add({'values': {frozen['parameter']: frozen['target']}}, frozen['whole_windows'], TRACKING_ONLY)
    for proposal in proof.get('coordinate_candidates', ()):
      add(proposal, len(proposal.get('original_windows', proof['original_windows'])),
          TRACKING_ONLY if proof.get('unknown_recorded_tune') else 'recorded_candidate_not_independently_confirmed', proof.get('source_baseline'))
  for name in _motion_conflicts(report, previous):
    if name in found:
      found[name].update(target=None, reason='conflicting_recorded_candidates')
  for name in report.get('refused_parameters', ()):
    if name in found and found[name]['target'] is not None:
      found[name]['reason'] = 'controller_checks_did_not_support_change'
  rows = [found[name] for name in NAMES if name in found]
  if previous is not None:
    # Only a Sonata drive narrowed to its final calibration carries whole_drive_wander_directions.
    hold_opposed_to_whole_drive_wander(rows, report, previous)
  return rows


def matched_sonata_review(assessment, scope, params, current, accepted):
  """Recover original proposals for parked review only. No diagnostic guesses or cross-drive fits."""
  from openpilot.starpilot.flm.manual_coordinates import selected_manual
  from openpilot.starpilot.flm.runtime_adapter_registry import baseline_revision

  from openpilot.starpilot.flm.review_settings import compatible_review_values

  cp = assessment.cp
  if not _hybrid_steering(cp, scope) or not other_law_drive(assessment, scope.document()):
    return []
  own = assessment.single_drive or assessment
  contexts = own.receipt.original_controller_contexts
  if (not own.groups or own.quality_stop_markers or len(contexts) != 1 or len(contexts[0]) != 3
      or own.receipt.cp_sha256 != scope.cp_sha256 or len(own.evidence_sources) > 1):
    return []
  mode, revision, baseline = contexts[0]
  law = recorded_law(revision)
  if (mode != 'sonata' or len(law) != 16 or law.strip('0123456789abcdef')
      or not recorded_law(scope.controller_revision) or law == recorded_law(scope.controller_revision)):
    return []
  active, descriptor, numbers = _current_configuration(cp, params)
  if active != scope or len(numbers) < 7 or baseline_revision(replace(descriptor, controller_revision=revision), numbers) != baseline:
    return []
  expected = sonata_fixed_baseline(numbers)
  settings = revision_for_manual(selected_manual(cp, params))
  metadata = own.groups[0]['original_metadata']
  if not metadata.get('route_values'):
    return []
  recorded_values = _recorded_values(metadata)
  end = getattr(own.receipt, 'last_intact_wall_ns', None) or getattr(own.receipt, 'completed_wall_ns', None)
  if not compatible_review_values(recorded_values, current, accepted, end):
    return []
  original = metadata.get('route_scope')
  if type(original) is not str or len(original) != 64 or original.strip('0123456789abcdef'):
    return []
  for group in (*own.groups, *own.stable_groups):
    m = group['original_metadata']
    if (m.get('controller_mode') != mode or m.get('controller_revision') != revision or m.get('baseline_revision') != baseline
        or m.get('cp_sha256') != scope.cp_sha256 or m.get('domain') != 'lateral_acceleration' or m.get('sonata_live_torque') is not True
        or not usable_sonata_projection(m) or tuple(m['baseline_values']) != expected or m.get('route_scope') != original
        or m.get('route_revision') != settings or not m.get('route_values') or _recorded_values(m) != recorded_values):
      return []
  # Evaluate the group in its own context. A matching numeric setup is not a
  # matching law. Never pass this context to native qualification or a trial.
  recorded = {'controller_mode': mode, 'controller_revision': revision}
  rows = recorded_recommendations(replace(own, diagnostic_groups=()), recorded_values, {'current_scope': recorded})
  return [dict(row, reason=MANUAL_SONATA) if row['target'] is not None else row
          for row in rows if row['baseline'] == current[row['parameter']]]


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


def _wheel_rows(report, metadata, values, scope):
  """Exact original controller, calibration scope and map. Never rebind archived observations."""
  if (scope.controller_mode != 'sonata' or scope.controller_domain != 'torque'
      or metadata.get('route_scope') != scope.key() or not metadata.get('sonata_live_torque')
      or metadata.get('domain') != 'lateral_acceleration' or metadata.get('controller_mode') != 'sonata'):
    return ()
  def setup(source):
    return _digest({k: v for k, v in source.items() if k != 'route_values'})

  expected = setup(metadata)
  return [row for group in report.get('wheel_review', ()) if setup(group['metadata']) == expected
          and _recorded_values(group['metadata']) == values for row in group['rows']]


def prefer_wheel_trials(choices, report, current, scope):
  """Break ties inside the same center fit. Preserve group order and every qualification gate."""
  if not report.get('wheel_review'):
    return
  fits = {}
  for index, choice in enumerate(choices):
    group, cohort, proposal = choice
    if not cohort['cohort'].endswith(':both:center') or proposal.get('notchy_curve_quieting'):
      continue
    key = (id(group), _candidate_order(choice))
    support = 0
    changed = [k for k, v in proposal['values'].items() if v != current[k]]
    if len(changed) == 1 and any(tuple(s) == ('center_chatter', 'center') for s in proposal.get('symptoms', ())):
      name = changed[0]
      zone = wander_speeds(name)
      if zone and center_windows_match(name, group, cohort):
        rows = _wheel_rows(report, group['original_metadata'], current, scope)
        band = COHORT_BANDS[int(cohort['cohort'].split(':')[0])]
        support = wheel_review.training_support(rows, name, zone, group, cohort, report['route']['route_id'], band)
    fits.setdefault(key, []).append((index, support if support >= 2 else 0, choice))
  for members in fits.values():
    for (index, _, _), (_, _, choice) in zip(members, sorted(members, key=lambda m: -m[1]), strict=True):
      choices[index] = choice


def _independent_wheel_rows(rows):
  """Count a repeated observation only once. No credit for contradictory or overlapping evidence."""
  from openpilot.starpilot.flm.sonata_chatter import CHANGES, PERIOD_NS, SAMPLES, WINDOW_NS

  # The first and last samples must lie inside their original 50 ms bins.
  # Allow roundoff between the vector and sequential sums of absolute demand.
  max_demand = .35 + SAMPLES * math.ulp(.35)
  for row in rows:
    if (type(row) not in (tuple, list) or len(row) not in (7, 8)
        or not all(type(t) is int and 0 <= t < 2**63 for t in row[:3])
        or not WINDOW_NS - 2 * PERIOD_NS < row[2] - row[1] < WINDOW_NS
        or type(row[3]) not in (int, float) or not 30 * .44704 <= row[3] <= 80 * .44704
        or type(row[4]) not in (int, float) or not 0 <= row[4] <= max_demand
        or row[5] not in CHANGES or type(row[6]) is not bool):
      return ()
  ordered = sorted(rows, key=lambda row: (row[0], row[1], row[2]))
  checked = []
  for row in ordered:
    segment, start = row[:2]
    if checked and segment == checked[-1][0] and start <= checked[-1][2]:
      previous = checked[-1]
      if tuple(row) != tuple(previous):
        # Two copies of one physical check may have different Jetlink provenance. Keep only
        # their common anonymous family, just as an older recorder would have done.
        if tuple(row[:7]) != tuple(previous[:7]) or not all(wheel_review.big_family(r) for r in (row, previous)):
          return ()
        checked[-1] = (*row[:7], 'big')
      continue
    checked.append(row)
  return checked


def _reported_models(rows):
  """None means a broken row may have lost its identity. An empty set means no recorded model."""
  if any(type(row) not in (tuple, list) or len(row) not in (7, 8) for row in rows):
    return None
  return {model for row in rows if (model := wheel_review._model(row)) is not None}


def _sound_wheel_minutes(rows):
  """Preserve intact minutes for diagnosis, never for accepting or blacklisting a damaged comparison."""
  minutes = {}
  for row in rows:
    if type(row) in (tuple, list) and row and type(row[0]) is int:
      minutes.setdefault(row[0], []).append(row)
  return [row for minute in minutes.values() for row in _independent_wheel_rows(minute)]


def _matched_wheel_rows(trial, outcome, report, scope, actual_drive):
  """Join a single re-estimated vehicle model to the independently checked trial, for veto only."""
  from openpilot.starpilot.flm.runtime_adapter_registry import vm_regime

  if (not _hybrid_steering(actual_drive.cp, scope)
      or any(len({_digest(g['metadata']) for g in source['wheel_review']}) != 1 for source in (trial['assessment'], report))
      or actual_drive.receipt.route_id != report['route']['route_id'] or len(outcome['comparisons']) != 1):
    return ()
  # Use today's independently evaluated group, never a pooled or merely nearby
  # wheel record. Each drive must still match its own complete original metadata.
  stable = trial['before']['training'].get('kind') == 'uncommanded_residual_v1'
  groups = actual_drive.stable_groups if stable else actual_drive.groups
  key = outcome['comparisons'][0]['original_context_sha256']
  matched = [group['original_metadata'] for group in groups if group['original_context_sha256'] == key]
  if len(matched) != 1:
    return ()
  prior, current = trial['original_metadata'], matched[0]

  def fixed(source):
    return _digest({k: v for k, v in source.items() if k not in ('route_values', 'vehicle_model_anchor')})

  if fixed(prior) != fixed(current) or _recorded_values(current) != trial['values']:
    return ()
  for receipt, source in ((trial['assessment'], prior), (report, current)):
    identity = _digest(source)
    if not any(_digest(g.get('original_metadata')) == identity for role in ('groups', 'stable_groups') for g in receipt.get(role, ())):
      return ()
  # Control geometry drifts with the learned steer ratio and corner stiffness.
  # Require the existing learning boundary in both directions. Never chain anchors.
  old, new = prior['vehicle_model_anchor'], current['vehicle_model_anchor']
  if not all(type(a) in (list, tuple) and len(a) == 3 and all(type(x) is float and math.isfinite(x) and x > 0 for x in a) for a in (old, new)):
    return ()
  for values, reference in ((new, old), (old, new)):
    point = dict(zip(('vm.sR', 'vm.cF', 'vm.cR'), values, strict=True))
    if vm_regime(point, reference) != reference:
      return ()
  return _wheel_rows(report, current, trial['values'], scope)


def wheel_trial_outcome(trial, outcome, report, scope, *, actual_drive):
  """A physical regression can veto a favorable comparison, never grant acceptance.

  Only a rise beyond the spread between ordinary drives, on one recorded driving model, both in its whole rate
  and within matching conditions, vetoes (sonata_wheel_review.compare). A smaller rise is reported with the kept
  tune. A first veto of a step allows one retry (rejected_trial_change, wander_ledger); a second veto from the
  same tune rejects it.
  """
  if (outcome['outcome'] not in ('accepted_after_drive', 'retained_after_drive') or not report.get('wheel_review')
      or not trial.get('cohort', '').endswith(':both:center')):
    return outcome
  prior = trial.get('assessment', {})
  phase = calibration_phase(prior.get('steering_calibration'))
  if (not prior.get('wheel_review') or phase is None or phase != calibration_phase(report.get('steering_calibration'))
      or prior['route']['route_id'] == report['route']['route_id']):
    return outcome
  changed = [k for k, v in trial['values'].items() if v != trial['previous'][k]]
  if len(changed) != 1 or (zone := wander_speeds(changed[0])) is None:
    return outcome
  name = changed[0]
  metadata = trial['original_metadata']
  before = _wheel_rows(prior, metadata, trial['previous'], scope)
  after = _wheel_rows(report, metadata, trial['values'], scope)
  if before and not after:
    after = _matched_wheel_rows(trial, outcome, report, scope, actual_drive)
  if not before or not after:
    return outcome
  hybrid = _hybrid_steering(actual_drive.cp, scope)
  if hybrid:
    clean = _independent_wheel_rows(before), _independent_wheel_rows(after)
    if not all(clean):
      # Keep unsupported model comparisons optional, including older seven-field histories.
      old, new = _reported_models(before), _reported_models(after)
      if old == set() or new == set() or old is not None and new is not None and old.isdisjoint(new):
        return outcome
      # Removing even one minute can flip a marginal verdict in either direction.
      # Restore just the unconfirmed step, without recording a measured rejection.
      usable = [valid or _sound_wheel_minutes(raw) for raw, valid in zip((before, after), clean, strict=True)]
      diagnostic = wheel_review.compare(*usable, name, zone)
      return dict(outcome, outcome='rolled_back', reason=WHEEL_INCOMPLETE, intact_minute_diagnostic=diagnostic)
    before, after = clean
  comparison = wheel_review.compare(before, after, name, zone, include_jetlink=hybrid)
  if comparison['reject']:
    outcome = dict(outcome, outcome='rolled_back', reason=WHEEL_VETO)
  return dict(outcome, wheel_comparison=comparison)


def _candidate_order(choice):
  group, cohort, proposal = choice
  # Prefer a direct correction when independent sections both show notchy
  # curves. Use original coverage to order the remaining choices.
  return (proposal.get('notchy_curve_quieting') is not True, -input_coverage(cohort), -cohort['whole_windows'],
          cohort['cohort'], group['original_context_sha256'])


# Long drives may omit hundreds of unavailable segments; partial_segments carries the exact counts and
# the checkpoint document is size-bounded, so only the first omissions are listed (the UI shows 16).
MAX_LISTED_OMISSIONS = 64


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
  if route_count(document) >= MAX_SCOPES:
    from openpilot.starpilot.flm.offroad_saved_history import SavedHistory

    SavedHistory(params).preserve(expected)
    retire_oldest(document)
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
    self._idle_recording = None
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

  def _parked_cp_snapshot(self):
    return read_saved(self.params, 'CarParamsPersistent', 1024 * 1024)

  def _settings_snapshot(self):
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
    cp, readable = self._parked_cp_snapshot()
    values.append(('parked_car_params', (readable, None if cp is None else hashlib.sha256(cp).hexdigest())))
    return values

  def _snapshot(self, route):
    return _digest((POLICY, self.source_revision, route, source_revisions(self.root, route), self._settings_snapshot()))

  def _parked_marker(self):
    # Logger changes and atomic cache writes wake the worker without reading assessments.
    # A full rescan catches repairs within existing segment directories.
    def revision(path):
      info = Path(path).lstat()
      return info.st_dev, info.st_ino, info.st_ctime_ns, info.st_mtime_ns

    paths = [self.root, self.cache.directory]
    if self.evidence_bank is not None:
      directory = getattr(getattr(self.evidence_bank, 'cache', None), 'directory', None)
      if directory is None:
        # A history provider without a local cache marker cannot prove an idle hit.
        return None
      paths.append(directory)
    try:
      return logger_marker(self.params), self._settings_snapshot(), tuple(revision(path) for path in paths)
    except (OSError, ValueError):
      return None

  def parked_analysis_due(self):
    idle = self._idle_recording
    return idle is None or time.monotonic() >= idle[0] or self._parked_marker() != idle[1]

  def invalidate_parked_idle(self):
    self._idle_recording = None

  def _parked_review_issue(self, snapshot, assessment, scope, origin_settings):
    from fastcapnp.lib.capnp import KjException
    from opendbc.car.structs import car
    from openpilot.starpilot.flm.review_settings import review_configuration_issue
    from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
    from openpilot.starpilot.schema_cache import inspect_cache

    raw, readable = snapshot
    if raw is None and readable:
      return None  # The original route can be reviewed before a parked snapshot exists.
    if not readable or raw is None:
      return 'review_parked_configuration_unavailable'
    try:
      payload = inspect_cache('CarParamsPersistent', raw).payload
      if payload is None:
        return 'review_parked_configuration_unavailable'
      with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
        if str(cp.carFingerprint) != str(assessment.cp.carFingerprint):
          return 'review_vehicle_changed'
        if car_params_digest(cp) == assessment.receipt.cp_sha256:
          return None
        return review_configuration_issue(scope, origin_settings, self.scope_for(cp, self.params), self._review_settings(cp))
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, KjException):
      return 'review_parked_configuration_unavailable'

  def _skip_route(self, route_id, reason):
    fault = [route_id or 'Last local recording', str(reason)[:160]]
    if fault not in self.skipped_routes and len(self.skipped_routes) < 16:
      self.skipped_routes.append(fault)

  def _checkpoint(self, route, fingerprint, result):
    self.cache.remember_review(result)
    if not self.backfill_input:
      self.cache.checkpoint({'input_fingerprint': fingerprint, 'result': result})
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
      if self.evidence_bank is not None and not self.backfill_input:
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
      # An empty or refused review supersedes the previous suggestions.
      latest = self.cache.latest()
      if latest is not None:
        previous = latest['result']
        review = previous.get('pending_review', previous)
        if type(review) is dict and 'assessment_sha256' in review and review.get('recommendations'):
          result['pending_review'] = {key: review[key] for key in (*REVIEW_FIELDS, 'status', 'reason') if key in review}
    self._checkpoint(route, fingerprint, result)
    return result

  def run_once(self):
    self.invalidate_parked_idle()
    self.pending_failure_data = None
    self.pending_input = None
    self.skipped_routes = []
    if not self.permitted():
      raise ValueError('Offroad analysis not permitted')
    marker = self._parked_marker()
    parked_cp = self._parked_cp_snapshot()
    self.pending_logger = logger_marker(self.params)
    latest = latest_route(self.params, self.root, permitted=self.permitted, inventory_only=True, on_skip=self._skip_route)
    if logger_marker(self.params) != self.pending_logger:
      raise ValueError('Logger identity changed during route selection')
    self.pending_latest = latest
    checkpoints = {row['input_fingerprint']: row['result'] for row in self.cache.checkpoints()}
    queue = pending_routes(self.root, latest, on_skip=self._skip_route, history_start=_sonata_history_start(parked_cp))
    reviewed = self.cache.reviewed_inputs()
    self.reviewed_inputs = {route['routeId']: reviewed[route['routeId']] for route in queue if route['routeId'] in reviewed}
    self.backfill_input = False
    fingerprints = []
    for position, route in enumerate(queue, start=1):
      fingerprint = self._snapshot(route)
      # Missing counters must never promote an older recording into the automatic window.
      if position == 1 or (_logger_counter(latest) - _logger_counter(route)) % 2**32 < MAX_CHECKPOINTS:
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
      if (self.evidence_bank is not None and not completed.get('route_skipped') and not completed.get('partial_drive')
          and not completed['reason'].startswith('review_')
          and completed.get('analysis_counts', {}).get('active_lateral_request_rows') != 0
          and completed.get('evidence_revision') != self.evidence_bank.revision()):
        route, position = latest, 0
      else:
        self._refresh_recording = None
        result = reported_checkpoint(self.cache, [checkpoints[key] for key in fingerprints])
        source_is_latest = result['completed_route'] == latest['routeId'] if 'completed_route' in result else result.get('source_is_latest', True)
        if marker is not None and marker == self._parked_marker():
          self._idle_recording = (time.monotonic() + IDLE_RESCAN_SECONDS, marker)
        return dict(result, source_is_latest=source_is_latest, skipped_routes=[*result.get('skipped_routes', ()), *self.skipped_routes][:16])
    saved, readable = read_saved(self.params, KEY, MAX_BYTES)
    if not readable:
      raise ValueError('Unreadable automatic tuning history')
    document = decode(saved)
    protected = [row['analysis_sha256'] for group in (NAMESPACE, INACTIVE) for row in document.get(group, {}).values()]
    self.cache.retire(protected, authorized=lambda: self.permitted() and read_saved(self.params, KEY, MAX_BYTES) == (saved, True))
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
      row = None if scope is None else decode(raw).get(NAMESPACE, {}).get(scope.key())
      state.update(scope=scope, raw=raw, row=row)
      from openpilot.starpilot.flm.manual_coordinates import selected_manual
      from openpilot.starpilot.flm.review_settings import acceptance_cutoffs
      manual = selected_manual(cp, self.params)
      locked = {} if manual is None else {name: value for name, value in manual.values if name in manual.locked}
      state['locked'] = locked
      state['accepted_at_ns'] = acceptance_cutoffs(cp, self.params, manual)
      state['starting'] = {} if manual is None else manual.starting_values
      current = dict(ZERO) | state['starting'] if row is None else dict(row['values'])
      if any(current[name] != value for name, value in locked.items()):
        raise ValueError('Saved automatic map conflicts with manually locked coordinates')
      return current

    if self.on_analysis is not None:
      self.on_analysis()
    options: dict[str, Any] = {} if self.evidence_bank is None or self.backfill_input else {
      'evidence_bank': self.evidence_bank, 'history_identity': self._history_identity,
      'fresh_history_after': lambda: max(state.get('accepted_at_ns', {}).values(), default=0),
    }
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
        assessment = analyze_partial(self.root, route['routeId'], prior, permitted=self.permitted, on_progress=options.get('on_progress'))
      except RouteInputError:
        raise error from None
      if not assessment.receipt.truncated_tail:
        self._skip_route(route['routeId'], error)

    partial = type(assessment.receipt) is PartialRouteReceipt
    assessment_kind = 'partial_assessment' if partial else 'completed_assessment'
    partial_revisions = source_revisions(self.root, assessment.source_inventory) if partial else None
    if self.on_assessment is not None and not partial:
      self.on_assessment(assessment)
    if not state:
      prior(assessment.cp)
    scope, row, expected = state['scope'], state['row'], state['raw']
    truncated_tail = (partial and assessment.receipt.truncated_tail and scope is not None
                      and scope.controller_mode == 'sonata' and scope.controller_domain == 'torque')
    provisional_only = partial and not truncated_tail

    def settings_current():
      try:
        current_scope = self.scope_for(assessment.cp, self.params)
        return scope is not None and current_scope == scope
      except VehicleIdentityUnavailable as error:
        return scope is None and error.review_key == state.get('review_identity')

    def authorized():
      if not (
        self.permitted() and settings_current() and self._parked_cp_snapshot() == parked_cp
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
    report.update(policy=POLICY, recommendation_policy='recorded_baseline_v2', road_improvement_confirmed=False, vehicle=recorded['vehicle'])
    if scope is not None:
      report['current_scope'] = scope.document()
    locked = state.get('locked', {})
    current = dict(ZERO) | state.get('starting', {}) if row is None else dict(row['values'])
    recorded['review_values'] = current
    review_settings = self._review_settings(assessment.cp)
    if review_settings is not None:
      report['review_settings_sha256'] = review_settings
    if scope is not None:
      issue = self._parked_review_issue(parked_cp, assessment, scope, review_settings)
      if issue is not None:
        result = {**recorded, 'status': 'collecting', 'reason': issue, 'configuration_changed': False,
                  'actual_application_proven': False, 'road_improvement_confirmed': False, 'recommendations': [], 'recommendation_count': 0}
        if not authorized() or read_saved(self.params, KEY, MAX_BYTES) != (expected, True):
          raise RouteInputCancelled('Recording or settings changed before the parked configuration check')
        self._checkpoint(route, fingerprint, result)  # as every other result here: keeps the list of reviewed drives in step
        self.pending_failure_data = None
        return result

    from openpilot.starpilot.flm.review_settings import review_evidence_bounds, review_evidence_start, verified_start

    cutoffs = state.get('accepted_at_ns', {})
    recorded['accepted_at_ns'] = cutoffs
    started = review_evidence_start(report)
    waiting = {name for name, cutoff in cutoffs.items() if started <= cutoff}
    recorded['settings_waiting_for_a_new_drive'] = len(waiting)

    def available_recommendations(votes=None):
      return [r for r in recorded_recommendations(assessment, current, report, votes)
              if r['parameter'] not in locked and r['parameter'] not in waiting]

    recorded['recommendations'] = available_recommendations()

    if scope is None:
      recommendations = [r for r in recorded['recommendations'] if r['parameter'] not in locked]
      report['vehicle_identity'] = 'unavailable'
      result = {**recorded, 'status': 'collecting', 'reason': 'vehicle_identity_unavailable', 'vehicle_identity': 'unavailable',
                'configuration_changed': False, 'actual_application_proven': False, 'road_improvement_confirmed': False,
                'saved_adjustments': 0, 'manual_locked_parameters': list(locked), 'recommendations': recommendations,
                'recommendation_count': len(recommendations),
                'assessment_sha256': self.cache.put({'kind': 'identity_review', 'assessment': report})}
      if not authorized() or read_saved(self.params, KEY, MAX_BYTES) != (expected, True):
        raise RouteInputCancelled('Recording or settings changed before identity-limited review')
      self._checkpoint(route, self._snapshot(route), result)
      self.pending_failure_data = None
      return result  # No fit, persistent evidence, trial resolution, profile load or Params write.

    def proposal_source(metadata):
      if ('route_values' not in metadata or 'route_revision' not in metadata
          or _recorded_values(metadata) != current or metadata['controller_mode'] != scope.controller_mode):
        return None
      # Require the same generation of receipt as the eventual trial review.
      if (_hybrid_steering(assessment.cp, scope) and report.get('wheel_review') and metadata.get('sonata_live_torque') is not True):
        return None
      return recorded_source_contract(assessment.cp, metadata, scope, self.params)

    choices = []
    center_guards = []
    wheel_fits = []
    for group in assessment.groups:
      metadata = group['original_metadata']
      contract = proposal_source(metadata)
      if contract is None:
        continue
      report.setdefault('original_source_requalification', []).append(contract)
      if report.get('wheel_review') and _wheel_rows(report, metadata, current, scope):
        wheel_fits.append(group)
      for cohort in group['cohorts']:
        if 'qualification_roles' in cohort and any(len(cohort['qualification_roles'][role]['windows']) < 3 for role in ('training', 'heldout')):
          continue
        if (scope.controller_mode == 'sonata' and scope.controller_domain == 'torque'
            and cohort['cohort'].endswith(':both:center')
            and all(3 <= len(cohort.get(role, {}).get('windows', ())) <= 12 for role in ('training', 'heldout'))):
          center_guards.append((group, cohort))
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
    if len(wheel_fits) == 1:
      from openpilot.starpilot.flm.offroad_tracking import center_review

      recorded['analysis_counts'].update(center_review(wheel_fits[0]['cohorts']))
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
      and recorded_source_contract(assessment.cp, source['metadata'], scope, self.params, diagnostic_only=True) is not None
    ]
    if (
      type(assessment) is CompletedAssessment and (
        assessment.stable_groups or short_groups or raw_observed or any(g.get('observed_original_windows') for g in assessment.groups)
        or any(g.get('tracking_center_runs') for g in assessment.diagnostic_groups)
      )
      and self.checker is qualify and scope.controller_domain == 'torque'
    ):
      from openpilot.starpilot.flm.offroad_stable_bridge import StableRouteSelector

      selector = StableRouteSelector(assessment, self.root, current, scope, permitted=self.permitted)
      own = assessment.single_drive if len(assessment.evidence_sources) > 1 and assessment.single_drive else assessment
      observations = selector if own is assessment else StableRouteSelector(own, self.root, current, scope, permitted=self.permitted)
      report['observed_profile_reports'] = observed_profile_reports(
        own, self.root, current, scope, self.params, selector=observations, raw_observed=raw_observed, permitted=self.permitted,
      )
      if (whole := own.full_calibration_drive) is not None:
        # Recheck the original independent run selection. An opposite vote
        # before the handover may veto a setting but cannot count in its favor.
        whole_selector = StableRouteSelector(whole, self.root, current, scope, permitted=self.permitted)
        proofs = observed_profile_reports(whole, self.root, current, scope, self.params, selector=whole_selector,
                                          raw_observed=(), permitted=self.permitted)
        report['whole_drive_conflicts'] = sorted(_motion_conflicts({'observed_profile_reports': proofs}, current))
        report['whole_drive_weak_speeds'] = sorted(_weak_speeds(proofs, current))
        directions = _wander_directions(proofs, current)
        report['whole_drive_wander_names'] = sorted(directions)
        report['whole_drive_wander_directions'] = {name: sorted(signs) for name, signs in sorted(directions.items())}
      centers = [p for p in report['observed_profile_reports'] if p.get('center_runs')]
      if centers:
        counts = {'center_runs': sum(len(p['center_runs']) for p in centers),
                  'center_wander_events': sum(p['center_wander_events'] for p in centers),
                  'center_chatter_events': sum(p['center_chatter_events'] for p in centers)}
        if any('center_motion_counts' in p for p in centers):
          counts['center_motion_checked_windows'] = sum(len(p.get('center_motion_checked_speeds', ())) for p in centers)
          counts['center_settling_windows'] = sum(p.get('center_settling_windows', 0) for p in centers)
          for label, field in (('fast', 'fast_corrections'), ('drift', 'drift'), ('bias', 'persistent_bias'), ('overshoot', 'overcorrection')):
            counts[f'center_{label}_events'] = sum(p.get('center_motion_counts', {}).get(field, 0) for p in centers)
        recorded['analysis_counts'].update(counts)
        report['counts'].update(counts)
        # Reanalysis must not repeatedly step an unknown historical tune from newly accepted values.
        old = self.cache.route_reviews().get(recorded['completed_route'])
        if old and old['result']['source_sha256'] == recorded['source_sha256']:
          from openpilot.starpilot.flm.review_settings import same_review_controller
          binding = old['binding']['assessment']
          compatible = (review_settings is not None and review_settings == binding.get('review_settings_sha256')
                        and same_review_controller(RouteScope(**binding['current_scope']).validate(), scope, same_fingerprint=True))
          for proof in centers:
            if proof.get('unknown_recorded_tune'):
              proof['coordinate_candidates'] = []
              proof['frozen_findings'] = [r for r in old['result']['drive_recommendations']
                                         if compatible and r['reason'] == TRACKING_ONLY and r['baseline'] == current[r['parameter']]]
      report['stable_profile_reports'] = []
      for group in assessment.stable_groups:
        metadata = group['original_metadata']
        contract = proposal_source(metadata)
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
        contract = proposal_source(metadata)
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


    voted: dict[str, set[str]] = {}

    def recommendations_ready():
      voted.clear()
      recorded['recommendations'] = available_recommendations(voted)
      recorded['manual_locked_parameters'] = list(locked)
      if provisional_only:
        for recommendation in recorded['recommendations']:
          if recommendation['target'] is not None and recommendation['reason'] != TRACKING_ONLY:
            recommendation['reason'] = 'partial_drive_provisional_only'
      if self.on_recommendations is not None:
        self.on_recommendations(dict(recorded))

    recommendations_ready()
    protected = {**{name: current[name] for name in waiting}, **locked}

    def changed_cutoff(before, after):
      return max((cutoff for name, cutoff in cutoffs.items() if before[name] != after[name]), default=0)

    def allowed_change(change):
      return all(change['values'].get(name) == value for name, value in protected.items())

    choices = [(group, cohort, proposal) for group, cohort, proposal in choices if allowed_change(proposal)]
    reserved, conflicts = set(), set()
    if scope.controller_mode == 'sonata':
      reserved, conflicts = straight_trial_controls(report, current, recorded['recommendations'], voted)
      # Persist names even for an empty set. A count alone cannot disqualify an
      # individual setting when a later drive reuses this vote.
      report['straight_conflicts'] = sorted(conflicts)
      if reserved:
        report['wander_coordinates'] = sorted(reserved)
        # One deadband can be active across several review bands. Bind
        # supporting votes to the band that will be used for qualification.
        report['wander_bands'] = {
          name: wander_review.event_band(report, current, name, wander_speeds(name), motion=item['target'] > current[name])
          for item in recorded['recommendations'] if (name := item['parameter']) in reserved and item['target'] is not None
        }
      if conflicts:
        report['counts']['center_conflicting_settings'] = recorded['analysis_counts']['center_conflicting_settings'] = len(conflicts)
    # Keep older-version observations on their own receipt. Only the parked
    # review reads them, after the normal controller/trial decisions.
    if review_settings and not recorded['recommendations']:
      manual = [r for r in matched_sonata_review(assessment, scope, self.params, current, cutoffs) if r['parameter'] not in protected]
      if manual:
        report['manual_sonata_review'] = {'values': current, 'rows': manual}
    if provisional_only or self.backfill_input:
      # Keep the original receipt and votes, but never start or resolve a trial with an older drive.
      recommendations = recorded['recommendations']
      reason = ('recorded_tracking_suggestion_not_yet_qualified_for_automatic_application' if recommendations else
                EARLIER_LAW if other_law_drive(assessment, scope.document()) else 'no_consistent_adjustment_in_completed_drive')
      result = {**recorded, 'status': 'collecting', 'reason': 'partial_drive_provisional_only' if provisional_only else reason,
                'configuration_changed': False, 'actual_application_proven': False, 'road_improvement_confirmed': False,
                'recommendation_count': len(recommendations),
                'assessment_sha256': self.cache.put({'kind': assessment_kind, 'assessment': report})}
      if waiting and not recommendations:
        result['reason'] = 'waiting_for_new_drive_after_acceptance'
      if row is not None:
        result.update(configured_values=dict(row['values']), configuration_state=row['state'],
                      saved_adjustments=sum(value != 0 for value in row['values'].values()))
      else:
        result['saved_adjustments'] = 0
      if not authorized() or read_saved(self.params, KEY, MAX_BYTES) != (expected, True):
        raise RouteInputCancelled('Review source or settings changed before checkpoint')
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
    retained_comparison = None
    if row is not None and row['state'] == 'retained_after_drive':
      retained_comparison = assess_next_drive(
        trial_document(self.cache, row['analysis_sha256']), actual_drive, scope, recorded_backlog=route != latest,
        previous_segments=trial_segment_history(self.cache, row['analysis_sha256']), params=self.params,
      )
    def configure_trial(group, cohort, proposal, checked, independent_checks, wander=None):
      """Save a qualified bounded change as the next-drive trial (shared by every automatic path)."""
      if not allowed_change(proposal):
        raise ValueError('Trial changes a protected setting')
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
      if scope.controller_mode == 'sonata':
        # The tag a wander trial is judged by, and the walk so far (carried across this scope's other trials).
        try:
          tag, ledger = wander if wander is not None else (None, wander_ledger(self.cache, row))
        except (ValueError, OSError):
          tag, ledger = None, {}
        record.update({} if tag is None else {'wander_trial': tag}, **({'wander_ledger': ledger} if any(ledger.values()) else {}))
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
          [trial_evidence_wall_ns(assessment.receipt)] + [source.receipt.completed_wall_ns for source in assessment.evidence_sources.values()]
        ),
        'analysis_sha256': digest,
        'sequence': 1 if row is None else row['sequence'] + 1,
        'state': 'ready_for_next_drive',
      }
      cutoff = changed_cutoff(current, new['values'])
      # The clock may roll back during native checks, and the last pooled
      # contributor can finish later than the drive being processed.
      first, last = review_evidence_bounds(report) if cutoff else (0, 0)
      if cutoff and proposal.get('policy') == POOLED_POLICY:
        left, right = proposal.get('vote_bounds', (0, 0))
        first, last = min(first, left), max(last, right)

      def original_sources_current(new=new):
        if not authorized() or (cutoff and verified_start(first, last) <= cutoff):
          return False
        required = [s.source_inventory for s in assessment.evidence_sources.values() if s.receipt.source_sha256 in new['route_sha256s']]
        if not required:
          return True
        inventory = route_inventory(self.root)
        return not inventory['scanIncomplete'] and all(sum(r == source for r in inventory['routes']) == 1 for source in required)

      if not _save_route_trial(self.params, assessment.cp, new, expected=expected, authorized=original_sources_current):
        raise ValueError('Next-drive tune compare-and-swap refused')
      return True

    if scope.controller_mode == 'sonata':
      # A pending wander trial saved for another CarParams digest or software revision returns to its before value.
      for other in unjudgeable_wander_trials(self.cache, decode(expected).get(NAMESPACE, {}), scope, assessment.receipt.route_id):
        if not RouteStorage(self.params).rollback(scope=other, expected=expected, authorized=authorized):
          raise ValueError('Unjudgeable wander trial rollback refused')
        expected = read_saved(self.params, KEY, MAX_BYTES)[0]
    if (previously_assessed(self.cache, row, assessment.receipt)
        and not recovered_withdrawal(self.cache, row, actual_drive, scope)):
      reason = 'this_completed_drive_already_assessed'
    elif row is not None and (row['state'] == 'ready_for_next_drive' or quality_withdrawn(actual_drive, scope, row['values'])
                             or retained_comparison is not None and retained_comparison['outcome'] == 'rolled_back'):
      trial_sha256, trial = trial_origin(self.cache, row['analysis_sha256'])
      observed_checks = []
      if not quality_withdrawn(actual_drive, scope, row['values']):
        stable = trial['before']['training'].get('kind') == 'uncommanded_residual_v1'
        for group in actual_drive.stable_groups if stable else actual_drive.groups:
          metadata = group['original_metadata']
          if (metadata.get('route_scope') != scope.key() or not _trial_projection_verified(metadata, scope, actual_drive.cp, self.params)
              or 'route_values' not in metadata or _recorded_values(metadata) != row['values']):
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
                                   previous_segments=segments, params=self.params))
      history_limited = not history_complete and outcome['outcome'] != 'rolled_back' and outcome.get('counts_as_new_drive', True)
      if history_limited:
        outcome = dict(outcome, outcome='pending', reason='trial_source_history_capacity_reached', counts_as_new_drive=False)
      counts_as_new_drive = outcome.get('counts_as_new_drive', True)
      changes = previous_review.get('calibration_changes', 0)
      if type(changes) is not int or not 0 <= changes <= WANDER_PENDING_DRIVES:
        raise ValueError('Invalid calibration transition count')
      if outcome['outcome'] == 'pending' and started and counts_as_new_drive:
        if outcome['reason'] == 'steering_calibration_changed':
          # A completed handover may be permanent. Bound time on an unjudgeable trial
          # separately, then restore the previous map without blacklisting the vote.
          changes += 1
          if changes >= WANDER_PENDING_DRIVES:
            outcome = dict(outcome, outcome='rolled_back', reason='steering_calibration_trial_expired')
        else:
          attempts = min(attempts + 1, 2**53 - 1)
          # An unaccepted pre-fix trial with discarded controller fields cannot
          # be confirmed by more trips. Use the same bounded inconclusive limit,
          # recovering just the last confirmed values without blacklisting a retry.
          if (attempts >= WANDER_PENDING_DRIVES and row['state'] == 'ready_for_next_drive'
              and not outcome['comparisons'] and _lost_sonata_projection(trial, scope, assessment.cp, self.params)):
            outcome = dict(outcome, outcome='rolled_back', reason='trial_inconclusive_drive_limit', missing_original_torque_baseline=True)
      if outcome['outcome'] == 'accepted_after_drive' and (not observed_checks or not all(r['qualified'] for r in observed_checks)):
        outcome = {
          'outcome': 'rolled_back',
          'reason': 'actual_next_drive_controller_or_native_delivery_unproven',
          'observed_only': True,
          'causal_road_benefit_proven': False,
          'comparisons': outcome['comparisons'],
        }
      wander_tag = trial.get('wander_trial')
      progress_by_speed = wander_progress(previous_review) if wander_tag is not None else {}
      if (wander_tag is not None and outcome['reason'] != 'steering_calibration_changed'
          and (outcome['outcome'] == 'accepted_after_drive' or started and counts_as_new_drive and outcome['outcome'] == 'pending')):
        outcome, attempts, progress_by_speed = wander_outcome(trial, outcome, observed_checks, previous_review, report, row['values'], attempts)
      for receipt in (report['route'], *report.get('evidence_sources', ())):
        segments.update(assessment_segment_hashes(receipt))
      history_complete &= len(segments) <= MAX_TRIAL_SEGMENTS
      neutral_review = None
      if (started and counts_as_new_drive and history_complete and len(actual_drive.evidence_sources) <= 1
          and actual_drive.receipt.route_id not in neutral_routes and original_segment_hashes(actual_drive.receipt.segments)
          and wander_tag is None and neutral_native_review(outcome, observed_checks)):
        neutral_review = {
          'kind': 'neutral_native_drive_review', 'trial_analysis_sha256': trial_sha256,
          'source_receipt': asdict(actual_drive.receipt), 'comparisons': outcome['comparisons'],
          'all_actual_next_drive_checks': observed_checks,
        }
        neutral_drives = min(neutral_drives + 1, 2)
        if neutral_drives == 2:
          outcome = dict(outcome, outcome='retained_after_drive', reason='independent_actual_tracking_stable')
      if started and counts_as_new_drive and history_complete:
        outcome = wheel_trial_outcome(trial, outcome, report, scope, actual_drive=actual_drive)
        if 'wheel_comparison' in outcome:
          comparison = outcome['wheel_comparison']
          report['wheel_comparison'] = comparison
          recorded['analysis_counts'].update({f'wheel_trial_{k}': comparison[k] for k in (
            'before_checks', 'before_flags', 'after_checks', 'after_flags', 'before_minutes', 'after_minutes', 'verdict')})
      # Evaluate all vetoes first. A clock fault on the actual trial drive
      # cannot grant credit or advance an inconclusive trial.
      cutoff = changed_cutoff(row['previous'], row['values'])
      bounds = review_evidence_bounds(actual_drive.report()) if cutoff else (0, 0)

      def review_current():
        return not cutoff or (trial_evidence_wall_ns(assessment.receipt) > row['completed_wall_ns'] and verified_start(*bounds) > cutoff)

      # Expiry is evidence-counted, unlike a concrete veto or withdrawal.
      adverse = outcome['outcome'] == 'rolled_back' and outcome['reason'] not in ('trial_inconclusive_drive_limit', 'steering_calibration_trial_expired')
      if not adverse and (counts_as_new_drive or history_limited) and not review_current():
        counts_as_new_drive = history_limited = False
        outcome = dict(outcome, outcome='pending', reason='waiting_for_new_drive_after_acceptance', counts_as_new_drive=False)
      if outcome['outcome'] == 'pending' and (not started or not counts_as_new_drive and not history_limited):
        status, reason = 'ready_for_next_drive', outcome['reason']
        report['unused_recording_review'] = outcome
        report['recorded_tracking'] = trial.get('assessment', {}).get('recorded_tracking')
      else:
        if neutral_review is not None:
          neutral_reviews.append(self.cache.put(neutral_review))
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
          'calibration_changes': changes,
          'neutral_native_drives': neutral_drives,
          'neutral_native_reviews': neutral_reviews,
          **wander_record(wander_tag, progress_by_speed),
          **outcome,
        }
        # The trial's saved ledger is from immediately before this step. Restore that walk and undo
        # this step in one write, so no intermediate tune can survive interruption or a concurrent edit.
        withdraw_walk = wander_tag is not None and outcome['reason'] == 'onroad_quality_guard_withdrew_map'
        clock_refused = False

        def outcome_permitted():
          nonlocal clock_refused
          if not authorized():
            return False
          clock_refused = not review_current()
          return not clock_refused

        def resolve_review(permission):
          return RouteStorage(self.params).resolve(
            scope=scope,
            expected=expected,
            outcome=outcome['outcome'],
            route_sha256=assessment.receipt.source_sha256,
            completed_wall_ns=trial_evidence_wall_ns(assessment.receipt),
            analysis_sha256=self.cache.put(record),
            authorized=permission,
            wander_baseline=trial.get('wander_ledger', {}).get('baseline') if withdraw_walk else None,
          )

        clock_refused = adverse and not review_current()
        saved = not clock_refused and resolve_review(outcome_permitted)
        if clock_refused and adverse:
          # Withdraw against the same prior bytes without crediting the stale review.
          clock_refused = False
          record.pop('wander_by_speed', None)
          record.pop('wander_after', None)
          record.update(
            inconclusive_drives=previous_review.get('inconclusive_drives', 0),
            calibration_changes=previous_review.get('calibration_changes', 0),
            neutral_native_drives=previous_review.get('neutral_native_drives', 0),
            neutral_native_reviews=previous_review.get('neutral_native_reviews', []),
            **wander_record(wander_tag, wander_progress(previous_review) if wander_tag is not None else {}),
          )
          saved = resolve_review(authorized)
        if clock_refused:
          outcome = dict(outcome, outcome='pending', reason='waiting_for_new_drive_after_acceptance', counts_as_new_drive=False)
          report['unused_recording_review'] = outcome
          report['recorded_tracking'] = trial.get('assessment', {}).get('recorded_tracking')
        elif not saved:
          raise ValueError('Next-drive outcome compare-and-swap refused')
        status = 'ready_for_next_drive' if outcome['outcome'] == 'pending' else outcome['outcome']
        # The ledger keeps the normal inconclusive limit so this is never
        # blacklisted as a rejected driving change. Tell the owner why it expired.
        reason = 'sonata_trial_baseline_unavailable' if saved and outcome.get('missing_original_torque_baseline') else outcome['reason']
    else:
      # Freeze input-only ranking; training may select a candidate, validation may not.
      if (scope.controller_mode == 'sonata' and scope.controller_domain == 'torque'
          and calibration_phase(report.get('steering_calibration')) is None):
        # Display findings, but do not create a new trial from a moving native baseline.
        reason = ('no_active_steering' if recorded['analysis_counts'].get('active_lateral_request_rows') == 0
                  else 'steering_calibration_changed')
        choices, center_guards = [], []
      def center_eligible(proposal, group, cohort):
        if scope.controller_mode != 'sonata':
          return True
        for name, value in proposal['values'].items():
          if value == current[name]:
            continue
          if (name.startswith('center_deadband_') or name in wander_review.TAPERS
              or 'center_chatter' in voted.get(name, ())):
            if not center_windows_match(name, group, cohort):
              return False
        return True

      ordinary = [choice for choice in choices if center_eligible(choice[2], choice[0], choice[1])
                  and all(choice[2]['values'][name] == current[name] for name in reserved | conflicts)]
      ordinary.sort(key=_candidate_order)
      prefer_wheel_trials(ordinary, report, current, scope)
      recommendations_ready()
      # Rank an independently repeated, speed-matched wander vote before single-drive
      # fits. Otherwise a steady supply of turn suggestions can starve straight trials.
      priority, other_votes = [], []
      if choices or center_guards:
        from openpilot.starpilot.flm.fast_tune import rate as tune_rate

        display = {**recorded, 'status': 'collecting',
                   'assessment_sha256': self.cache.put({'kind': assessment_kind, 'assessment': report})}
        history = [r['result'].get('pending_review', r['result']) for r in self.cache.checkpoints()]
        for proposal in pooled_agreement_proposals(self.cache, display, [display, *history], current, protected, scope, tune_rate().route_step):
          if not allowed_change(proposal):
            continue
          name = proposal['parameter'].removeprefix('stable:')
          if any(proposal['values'][n] != current[n] for n in conflicts):
            continue
          if name not in reserved:
            if all(proposal['values'][n] == current[n] for n in reserved):
              other_votes.append(proposal)
            continue
          plan = wander_plan(self.cache, row, report, current, proposal)
          if (plan is None or rejected_trial_change(self.cache, row, proposal)
              or newer_original_refusal(self.cache, assessment.receipt, scope, proposal['values']) is not None):
            continue
          band = report.get('wander_bands', {}).get(name)
          if band is None:
            continue
          for group, cohort in center_guards:
            if cohort['cohort'] == plan[0]['cohort'] and center_windows_match(name, group, cohort, band=band):
              priority.append((group, cohort, proposal))
              break
      training_seen = set()
      training_spans = set()
      for group, cohort, proposal in [*priority[:1], *ordinary]:
        wander_vote = proposal.get('policy') == POOLED_POLICY
        selected_profile_windows = cohort['whole_windows']
        offered = {'values': proposal['values'], 'parameter': proposal['parameter'], 'delta': proposal['delta']}
        blocked = rejected_trial_change(self.cache, row, proposal)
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
            # The prior provider does not carry per-window learner state.
            # Preserve separate original roles wholly inside the selected phase.
            if provider is not None and not truncated_tail and not wander_vote and assessment.full_calibration_drive is None:
              independent = provider(assessment, group, cohort, self.root, permitted=self.permitted)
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
              feasible = allowed_change(proposal) and not rejected_trial_change(self.cache, row, proposal)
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
              plan = None
              if wander_vote:
                # Recheck the actual fitted step, including its walk limits and speed zone.
                plan = wander_plan(self.cache, row, report, current, proposal)
                if plan is None or plan[0]['cohort'] != cohort['cohort']:
                  reason = 'more_independent_eligible_tracking_required'
                  report['wander_refusal'] = {'reason': reason}
                  break
                report['pooled_agreement'] = {'parameter': proposal['parameter'], 'drives': proposal['drives'], 'cohort': cohort['cohort']}
              saved = configure_trial(group, cohort, proposal, checked, independent_checks, plan)
              status = 'ready_for_next_drive'
              reason = 'pooled_agreement_trial_configured_for_next_drive' if wander_vote else 'bounded_trial_configured_for_next_drive'
            else:
              if wander_vote:
                report['wander_refusal'] = qualification_summary(checked)
              reason = checked.get('reason', 'original_controller_or_registered_encoder_check_refused')
              if any(name in ('candidate encoder clipping regression', 'candidate changed an actual limiter/support')
                     for name, _ in qualification_summary(checked)['refusals']):
                report['refused_parameters'] = [name for name in NAMES if proposal['values'][name] != current[name]]
            break
      if not saved and status == 'collecting' and (choices or center_guards) and 'wander_refusal' not in report:
        # Other pooled changes keep their existing guards. A refused wander vote can never
        # fall through to a turn cohort or get another attempt on held-out data.
        guards, seen_guards = [], set()
        for group, cohort, _ in choices:
          if (id(group), cohort['cohort']) not in seen_guards:
            seen_guards.add((id(group), cohort['cohort']))
            guards.append((group, cohort))
        # An otherwise eligible straight need not have a proposal of its own.
        # Keep non-center proposals on their original guards.
        for proposal in other_votes:
          if (rejected_trial_change(self.cache, row, proposal)
              or newer_original_refusal(self.cache, assessment.receipt, scope, proposal['values']) is not None):
            continue
          name = proposal['parameter'].removeprefix('stable:')
          center = name.startswith('center_deadband_') or name in wander_review.TAPERS or 'center_chatter' in voted.get(name, ())
          available = center_guards if scope.controller_mode == 'sonata' and center else guards
          eligible = [g for g in available if scope.controller_mode != 'sonata'
                      or sonata_guard_matches(name, g[1]['cohort']) and center_eligible(proposal, *g)]
          for group, cohort in eligible[:POOLED_MAX_GUARD_COHORTS]:
            checked = self.checker(assessment, group, cohort, proposal['values'], self.root, permitted=self.permitted)
            if not checked['qualified']:
              continue
            report['all_original_window_checks'] = checked
            report['pooled_agreement'] = {'parameter': proposal['parameter'], 'drives': proposal['drives'], 'cohort': cohort['cohort']}
            saved = configure_trial(group, cohort, proposal, checked, None)
            status, reason = 'ready_for_next_drive', 'pooled_agreement_trial_configured_for_next_drive'
            offered = {'values': proposal['values'], 'parameter': proposal['parameter'], 'delta': proposal['delta']}
            break
          if saved:
            break
      parameter = offered['parameter'] if offered is not None else None
      if not saved and offered is not None and isinstance(parameter, str) and parameter.startswith('stable:'):
        profile_suggestions = [
          {'parameter': name, 'delta': value - current[name], 'whole_windows': selected_profile_windows, 'qualification': 'controller_native_checks_not_passed'}
          for name, value in offered['values'].items()
          if value != current[name]
        ]
    diagnostics = [(g, c, c['proposal']) for g in assessment.diagnostic_groups if not other_law(g, scope.document())
                   for c in g['cohorts'] if c.get('proposal') is not None]
    diagnostics.sort(key=lambda v: (-v[1]['whole_windows'], v[1]['cohort'], v[0]['original_tracking_context_sha256']))
    diagnostics = [row for row in diagnostics if row[2]['parameter'].removeprefix('stable:') not in waiting]
    if offered is None:
      if diagnostics:
        _, c, v = diagnostics[0]
        offered = {
          'values': v['values'],
          'parameter': v['parameter'],
          'delta': v['delta'],
          'qualification': 'historical_starting_point_requires_controller_native_checks',
        }
        if status == 'collecting' and reason == 'more_independent_eligible_tracking_required':
          reason = 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application'
    if offered is not None and (offered.get('parameter', '').removeprefix('stable:') in waiting or not allowed_change(offered)):
      offered = None
    profile_suggestions = [row for row in profile_suggestions if row.get('parameter', '').removeprefix('stable:') not in waiting]
    if status == 'collecting' and reason == 'more_independent_eligible_tracking_required' and offered is None:
      proofs = report.get('stable_profile_reports', ())
      if any(p.get('coordinate_candidates') for p in report.get('observed_profile_reports', ())):
        reason = 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application'
      elif any(p.get('reason') == 'original_stable_input_fields_missing' for p in proofs):
        reason = 'recorded_steering_window_inputs_unavailable'
      elif proofs:
        reason = 'no_consistent_adjustment_in_completed_drive'
      elif other_law_drive(assessment, scope.document()):
        reason = EARLIER_LAW
    result = {
      **{key: recorded[key] for key in ('partial_drive', 'partial_segments', 'omitted_segments', 'truncated_tail') if key in recorded},
      'status': status,
      'reason': reason,
      'configuration_changed': saved and status != 'retained_after_drive',
      'policy': POLICY,
      'completed_route': assessment.receipt.route_id,
      'source_is_latest': assessment.receipt.route_id == latest['routeId'],
      'analysis_counts': recorded['analysis_counts'],
      'actual_application_proven': False,
      'road_improvement_confirmed': False,
      'assessment_sha256': self.cache.put({'kind': assessment_kind, 'assessment': report}),
      'source_sha256': assessment.receipt.source_sha256,
      'vehicle': str(assessment.cp.carFingerprint),
      'recorded_tracking': report.get('recorded_tracking'),
      'skipped_routes': [*self.skipped_routes, *getattr(assessment, 'route_skips', ())][:16],
      'suggestion_count': len(diagnostics) + len(profile_suggestions),
      'recommendations': available_recommendations(),
      'review_values': current,
      'accepted_at_ns': cutoffs,
      'settings_waiting_for_a_new_drive': len(waiting),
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
    configured = decode(current_raw).get(NAMESPACE, {}).get(scope.key())
    result['saved_adjustments'] = 0 if configured is None else sum(value != 0 for value in configured['values'].values())
    if configured is not None:
      result['configured_values'] = dict(configured['values'])
      result['configuration_state'] = configured['state']
      result['recommendations'] = [r for r in result['recommendations'] if r['target'] is None or r['target'] != configured['values'][r['parameter']]]
    result['recommendation_count'] = len(result['recommendations'])
    if not result['recommendation_count'] and status == 'collecting':
      if waiting and result['reason'] in ('recorded_tracking_suggestion_not_yet_qualified_for_automatic_application',
                                           'more_independent_eligible_tracking_required', 'no_consistent_adjustment_in_completed_drive'):
        result['reason'] = 'waiting_for_new_drive_after_acceptance'
      elif result['reason'] == 'recorded_tracking_suggestion_not_yet_qualified_for_automatic_application':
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

