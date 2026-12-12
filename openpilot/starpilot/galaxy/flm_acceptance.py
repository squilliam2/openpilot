"""Explicit parked acceptance is a user starting value, never automatic qualification."""
from dataclasses import replace
import math
import re
from secrets import token_hex

from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, context, selected_manual
from openpilot.starpilot.flm.review_settings import review_settings, same_review_controller
from openpilot.starpilot.flm.offroad_cache import AssessmentCache, directory_for_params
from openpilot.starpilot.flm.offroad_store import KEY, MAX_BYTES, RouteScope, active_route_row
from openpilot.starpilot.flm.offroad_runtime import current_scope
from openpilot.starpilot.flm.offroad_surface import BASE_ROUTE_NAMES, ROUTE_NAMES, SONATA_CENTER_NAMES, SONATA_TURN_PHASES, SONATA_RESPONSE_NAMES, route_bounds
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.lateral.controller_selection import read_selection, DOCUMENT_KEY as CONTROLLER_KEY
from openpilot.starpilot.lateral.learning_preferences import read_preference, KEY as LEARNING_KEY
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES, FieldChoice, PlatformProfile, parse_document, serialize_document
from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.saved_source import read_saved


def _finding(report, parameter, target, assessment):
  current = report.get('current') or {}
  details = current.get('details') or {}
  rows = details.get('Recorded coordinate recommendations', ())
  matches = [row for row in rows if type(row) is list and len(row) == 5 and row[0] == parameter and row[2] == target
             and type(row[3]) is int and row[3] > 0 and row[4] not in (
               'conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step', 'controller_checks_did_not_support_change')]
  if len(matches) != 1:
    raise ValueError('This finding is no longer available. Refresh the drive review.')
  provenance = details.get('Recorded suggestion assessments', ())
  if type(provenance) not in (list, tuple):
    raise ValueError('The original finding source is unavailable.')
  links = [row for row in provenance if type(row) in (list, tuple) and len(row) == 3 and row[0] == parameter]
  if len(links) > 1 or links and (links[0][1] != assessment or type(links[0][2]) is not str
                               or re.fullmatch('[0-9a-f]{64}', links[0][2]) is None):
    raise ValueError('The original finding source changed. Refresh the review.')
  if not links and details.get('Offroad assessment hash') != assessment:
    raise ValueError('Refresh the drive findings before accepting this change.')
  return report.get('vehicle'), links[0][2] if links else details.get('Original completed route hash'), tuple(matches[0])


REVIEW_REFUSALS = {
  'vehicle_identity_unavailable': 'The vehicle must identify itself before a finding from this review can be accepted.',
  'unexpected_review_type': 'This drive review is unavailable for accepting findings. Refresh the findings.',
  'recording_mismatch': 'This finding’s recording no longer matches its drive review. Refresh the findings.',
  'vehicle_mismatch': 'This finding belongs to a different vehicle fingerprint. Review a drive from the current vehicle.',
  'review_fingerprint_unavailable': 'This older finding is missing its recorded vehicle fingerprint. Review a newer drive.',
}


def review_binding_issue(cache, assessment, cp, source_digest):
  document = cache.get(assessment)
  kind = document.get('kind')
  if kind == 'identity_review':
    return document, 'vehicle_identity_unavailable'
  if kind not in ('completed_assessment', 'partial_assessment'):
    return document, 'unexpected_review_type'
  route = document['assessment']['route']
  if route['source_sha256'] != source_digest:
    return document, 'recording_mismatch'
  fingerprint = document['assessment'].get('vehicle')
  if fingerprint is None and route['cp_sha256'] != car_params_digest(cp):
    # Older documents stored their vehicle in the checkpoint, not inside the
    # assessment. Only a checkpoint for this exact recording can supply it.
    vehicles = set()
    for checkpoint in cache.checkpoints():
      result = checkpoint['result']
      for review in (result, result.get('pending_review', {})):
        vehicle = review.get('vehicle')
        if (type(vehicle) is str and vehicle and review.get('assessment_sha256') == assessment
            and review.get('source_sha256') == source_digest and review.get('completed_route') == route.get('route_id')):
          vehicles.add(vehicle)
    if len(vehicles) != 1:
      return document, 'review_fingerprint_unavailable'
    fingerprint = next(iter(vehicles))
  return document, 'vehicle_mismatch' if fingerprint is not None and fingerprint != str(cp.carFingerprint) else None


ORPHANED_TUNE = ('Your learned tune was saved with different car parameters (a software update can change them), so it ' +
                 'is not in use right now, and this finding was measured against it. Nothing was changed.')
UNAVAILABLE_REASONS = ('conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step',
                       'controller_checks_did_not_support_change')


def _shown(parameter, value):
  from openpilot.starpilot.flm.offroad_surface import SONATA_UNITS
  factor, unit = SONATA_UNITS.get(parameter, (100, '%'))
  return f'{value * factor:.2f}{unit}' if unit == '%' else f'{value * factor:.1f} {unit}'


def _orphaned_learned_value(raw, scope, parameter, baseline):
  """A learned row for this controller and settings under other CarParams holds the finding's (nonzero) baseline."""
  from openpilot.starpilot.flm.learned_lifecycle import decode
  from openpilot.starpilot.flm.offroad_store import NAMESPACE
  if baseline == 0:  # a default value says nothing about which tune the finding was measured against
    return False
  try:
    rows = decode(raw).get(NAMESPACE, {}) if raw is not None else {}
    for row in rows.values():
      saved = RouteScope(**row['scope']).validate()
      if (saved.cp_sha256 != scope.cp_sha256 and row['state'] != 'rolled_back'
          and same_review_controller(saved, scope, same_fingerprint=True) and row['values'].get(parameter, 0.) == baseline):
        return True
  except (KeyError, TypeError, ValueError, OverflowError):
    pass
  return False


def finding_checks(settings, reports, *, authorized):
  """Run every offered finding through the exact Accept checks without saving, so Galaxy offers only what saves."""
  details = (reports.snapshot().get('current') or {}).get('details') or {}
  rows = details.get('Recorded coordinate recommendations', ())
  links = {row[0]: row[1] for row in details.get('Recorded suggestion assessments', ()) if type(row) in (list, tuple) and len(row) == 3}
  checks = []
  alternatives = []
  for row in rows if type(rows) in (list, tuple) else ():
    if (type(row) is not list or len(row) != 5 or row[0] not in ROUTE_NAMES or type(row[2]) not in (int, float)
        or not math.isfinite(row[2]) or row[4] in UNAVAILABLE_REASONS or len(checks) >= 128):
      continue
    assessment = links.get(row[0], details.get('Offroad assessment hash'))
    try:
      check = accept_finding(settings, reports, {'parameter': row[0], 'target': row[2], 'assessment': assessment},
                             authorized=authorized, dry_run=True)
      checks.append([row[0], row[2], check.get('refusal')])
      if check['status'] == 'limited':
        alternatives.append([row[0], row[2], assessment, check['value']])
    except ValueError as error:
      checks.append([row[0], row[2], str(error)])
    except (OSError, KeyError, TypeError):
      checks.append([row[0], row[2], 'The original drive review for this finding is no longer stored on the device.'])
  return {'checks': checks, **({'alternatives': alternatives} if alternatives else {})}


def accept_finding(settings, reports, payload, *, authorized, dry_run=False):
  fields = {'parameter', 'target', 'assessment'}
  if (type(payload) is not dict or set(payload) not in (fields, fields | {'originalTarget'}) or payload['parameter'] not in ROUTE_NAMES
      or type(payload['target']) not in (int, float) or not math.isfinite(payload['target']) or
      type(payload['assessment']) is not str or re.fullmatch('[0-9a-f]{64}', payload['assessment']) is None):
    raise ValueError('Select a current finding to accept.')
  parameter, target, assessment = payload['parameter'], payload['target'], payload['assessment']
  original = payload.get('originalTarget', target)
  if type(original) not in (int, float) or not math.isfinite(original):
    raise ValueError('Select a current finding to accept.')
  with settings.lock:
    ctx = settings.context.sample()
    owner = settings._owner(ctx, live=True, session_valid=authorized)
    if ctx.cp is None or not ctx.parked or ctx.editing_saved_vehicle or not owner.authority('torque') or not authorized():
      raise ValueError('Park with the current vehicle connected before accepting a finding.')
    cp = ctx.cp
    dependencies = {key: read_saved(settings.params, key, MAX_BYTES if key == KEY else MAX_DOCUMENT_BYTES)
                    for key in (CONTROLLER_KEY, LEARNING_KEY, 'ForceAutoTuneOff', KEY, DOCUMENT_KEY)}
    if not all(value[1] for value in dependencies.values()):
      raise ValueError('The saved learning settings are unreadable.')
    selection = read_selection(settings.params, cp)
    if selection.source == 'invalid':
      raise ValueError('The selected steering controller is unavailable.')
    identity = context(cp, selection.mode, recovered=True)
    preference = read_preference(settings.params, cp, preference_snapshot=dependencies[LEARNING_KEY], legacy_snapshot=dependencies['ForceAutoTuneOff'])
    if not preference.valid or not preference.enabled:
      raise ValueError('Enable Auto Learn before accepting a finding for continued learning.')
    snapshot = reports.snapshot()
    found = _finding(snapshot, parameter, original, assessment)
    if found[0] not in (None, str(cp.carFingerprint)):
      raise ValueError('This finding belongs to a different vehicle.')
    directory = directory_for_params(settings.params)
    if not directory.exists():
      raise ValueError('The original drive review is unavailable. Refresh the findings.')
    document, issue = review_binding_issue(AssessmentCache(directory), assessment, cp, found[1])
    if issue is not None:
      raise ValueError(REVIEW_REFUSALS[issue])
    scope = current_scope(cp, settings.params)
    origin_scope = document['assessment'].get('current_scope')
    origin_settings = document['assessment'].get('review_settings_sha256')
    settings_match = origin_settings is not None and origin_settings == review_settings(cp, settings.params)
    # A saved drive review can outlive the analyzer heartbeat. For an older
    # snapshot require the persisted controller and settings bindings.
    saved_review_bound = origin_scope is not None and settings_match
    if (snapshot.get('current') or {}).get('fresh') is not True and not saved_review_bound:
      raise ValueError('This saved finding needs to be reviewed again with the current steering settings.')
    if origin_scope is not None and not same_review_controller(RouteScope(**origin_scope).validate(), scope, same_fingerprint=settings_match):
      raise ValueError('This finding belongs to a different controller setup. Review its current findings.')
    if origin_settings is not None and not settings_match:
      raise ValueError('The steering settings changed since this finding. Review the current findings.')
    active, _ = active_route_row(dependencies[KEY][0], scope)
    pending = active is not None and active['state'] == 'ready_for_next_drive'
    raw = dependencies[DOCUMENT_KEY][0]
    baseline = cp.lateralTuning.torque
    basis = (float(baseline.latAccelFactor), float(baseline.latAccelOffset), float(baseline.friction))
    profiles = {} if raw is None else parse_document(raw)
    fingerprint = str(cp.carFingerprint)
    profile = profiles.get(fingerprint, PlatformProfile(basis, FieldChoice(), FieldChoice()))
    if profile.basis != basis or profile.active_legacy_flm:
      raise ValueError('Review the existing manual tune before accepting this finding.')
    previous = selected_manual(cp, settings.params)
    if previous is not None and previous.compatibility:
      from openpilot.starpilot.flm.offroad_runtime import current_compatibility
      from openpilot.starpilot.flm.runtime_adapter_registry import digest
      if previous.compatibility != digest(current_compatibility(cp, settings.params)):
        raise ValueError('Review the recovered tune before accepting this finding.')
    # A pending automatic change remains an experiment. Use its rollback
    # map as the base for the user's explicit acceptance.
    source_values = (active['previous' if pending else 'values'] if active is not None
                     else {} if previous is None else previous.active_values())
    names = ROUTE_NAMES if str(selection.mode) == 'sonata' else BASE_ROUTE_NAMES
    if parameter not in names:
      raise ValueError('This finding requires the Sonata controller.')
    values = {name: source_values.get(name, 0.) for name in names}
    if previous is not None and any(values[name] != dict(previous.values)[name] for name in previous.locked):
      raise ValueError('The saved automatic tune conflicts with a manual setting. Review the saved tune.')
    if previous is not None and parameter in previous.locked:
      raise ValueError('This setting is manually locked. Select Default before accepting a finding.')
    reviewed = found[2][1]
    trial = active if pending else None
    if values[parameter] not in (reviewed, target) and active is None and saved_review_bound and previous is not None and previous.acceptance_epoch:
      trial, _ = active_route_row(dependencies[KEY][0], RouteScope(**origin_scope))
    matches_trial = (trial is not None and trial['state'] == 'ready_for_next_drive'
                     and trial['values'].get(parameter, 0.) == reviewed
                     and trial['previous'].get(parameter, 0.) == values[parameter])
    if values[parameter] not in (reviewed, target) and not matches_trial:
      if active is None and _orphaned_learned_value(dependencies[KEY][0], scope, parameter, found[2][1]):
        raise ValueError(ORPHANED_TUNE)
      raise ValueError(f'This setting changed since the finding: it is now {_shown(parameter, values[parameter])}, and the ' +
                       f'finding was measured at {_shown(parameter, found[2][1])}. A newer drive will review it from the current value.')
    refusal = None
    if (str(selection.mode) == 'sonata' and parameter in (*SONATA_TURN_PHASES, *SONATA_CENTER_NAMES, *SONATA_RESPONSE_NAMES)
        and (dry_run or original != target) and values[parameter] == reviewed):
      from openpilot.starpilot.flm.combined_limit import within_combined_limit
      low, high = route_bounds(parameter)
      if low <= original <= high:
        limited = within_combined_limit(values, parameter, original, controller_mode='sonata')
        if limited is not None and limited != original:
          target = limited
          refusal = 'The full suggestion exceeds the combined limit. Review the smaller step that fits your saved tune.'
    if not dry_run and (target != payload['target'] or (original != target and refusal is None)):
      raise ValueError('The available step changed. Review this finding again.')
    values[parameter] = target
    automatic = set(() if previous is None else previous.automatic or ()) | {parameter}
    if active is not None:
      automatic.update(name for name, value in source_values.items() if value != 0 and (previous is None or name not in previous.locked))
    try:
      accepted = ManualCoordinates(identity, tuple(values.items()), '' if previous is None else previous.compatibility,
                                   tuple(name for name in names if name in automatic),
                                   '' if previous is None else previous.acceptance_epoch).validate()
    except ValueError as error:
      from openpilot.starpilot.flm.combined_limit import refusal_message
      message = refusal_message(str(error), parameter)
      if message is None:
        raise
      raise ValueError(message) from error
    profiles[fingerprint] = replace(profile, manual_coordinates=accepted)
    desired = serialize_document(profiles)
    if pending or desired != raw:
      # A fresh seed cannot resurrect an older trial with identical slider values.
      # Identical retries after a successful acceptance keep the existing bytes.
      profiles[fingerprint] = replace(profile, manual_coordinates=replace(accepted, acceptance_epoch=token_hex(16)))
      desired = serialize_document(profiles)

    def permitted():
      fresh = settings.context.sample()
      if not (authorized() and fresh.parked and fresh.cp_raw == ctx.cp_raw and owner.authority('parked_preferences') and owner.authority('torque')):
        return False
      current = reports.snapshot()
      return ((saved_review_bound or (current.get('current') or {}).get('fresh') is True)
              and _finding(current, parameter, original, assessment) == found
              and all(read_saved(settings.params, key, MAX_BYTES if key == KEY else MAX_DOCUMENT_BYTES) == value for key, value in dependencies.items()))

    if not permitted():
      raise ValueError('The vehicle or finding changed. Review it again.')
    if dry_run:
      if refusal:
        return {'status': 'limited', 'parameter': parameter, 'value': target, 'refusal': refusal}
      return {'status': 'acceptable', 'parameter': parameter, 'value': target}
    saved = commit_exact(settings.params, key=DOCUMENT_KEY, max_bytes=MAX_DOCUMENT_BYTES, raw=desired,
                         expected=raw, authorized=permitted, temp_prefix='.accepted-steering-')
    if not saved.committed or not saved.verified:
      raise ValueError('Could not confirm that the finding was saved. Refresh the saved settings.')
    return {'status': 'saved', 'parameter': parameter, 'value': target, 'learning': 'automatic', 'for_next_drive': True}
