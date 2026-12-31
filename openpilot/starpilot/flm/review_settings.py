"""Provisional review compatibility; never automatic tune qualification."""

import hashlib
import json
import time
from dataclasses import replace

from openpilot.starpilot.flm.manual_coordinates import baseline_settings


def same_review_controller(previous, current, *, same_fingerprint):
  # The numeric revision includes the full CarParams digest. Where a verified
  # fingerprint matches across different CarParams, callers must separately
  # check the review settings hash, which includes the active steering basis.
  if same_fingerprint and previous.cp_sha256 != current.cp_sha256:
    previous = replace(previous, cp_sha256=current.cp_sha256, baseline_revision=current.baseline_revision)
  return replace(previous, persistent_source_epoch=current.persistent_source_epoch) == current


def review_configuration_issue(previous, origin_settings, current, settings):
  settings_match = origin_settings is not None and origin_settings == settings
  if origin_settings is not None and not settings_match:
    return 'review_steering_settings_changed'
  if previous is not None and not same_review_controller(previous, current, same_fingerprint=settings_match):
    return 'review_controller_changed'
  return None


def review_settings(cp, params):
  from openpilot.starpilot.flm.vehicle_identity import identity_keys
  from openpilot.starpilot.lateral.torque_settings import LEGACY_KEYS, MAX_DOCUMENT_BYTES
  from openpilot.starpilot.saved_source import read_saved

  try:
    settings = []
    for key in ('SteeringLearningPreferences', 'ForceAutoTuneOff', 'AutoSteeringLearningReset', 'LateralControllerSelection',
                'OpenpilotEnabledToggle', 'SafeMode', 'TurnAssist', 'SteeringDelayPreferences', *LEGACY_KEYS, *identity_keys(cp)):
      raw, okay = read_saved(params, key, MAX_DOCUMENT_BYTES)
      if not okay:
        return None
      settings.append((key, None if raw is None else hashlib.sha256(raw).hexdigest()))
    return hashlib.sha256(json.dumps((baseline_settings(cp, params), settings), separators=(',', ':')).encode()).hexdigest()
  except (AttributeError, KeyError, OSError, TypeError, ValueError):
    return None


def acceptance_cutoffs(cp, params, manual, *, profile=None):
  """Returning the last adjustment to zero clears controller effects but keeps the drive cutoffs."""
  if manual is not None:
    return dict(manual.accepted_at_ns)
  from openpilot.starpilot.flm.manual_coordinates import context
  from openpilot.starpilot.lateral.controller_selection import read_selection
  from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES, parse_document
  from openpilot.starpilot.saved_source import read_saved

  if profile is None:
    raw, readable = read_saved(params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
    if not readable:
      raise ValueError('Unreadable manual coordinate settings')
    profile = None if raw is None else parse_document(raw).get(str(cp.carFingerprint))
  saved = None if profile is None else profile.manual_coordinates
  if saved is None or not saved.accepted_at_ns or any(value for _, value in saved.values):
    return {}
  choice = read_selection(params, cp)
  if choice.source == 'invalid' or profile.active_legacy_flm or cp.lateralTuning.which() != 'torque':
    return {}
  tune = cp.lateralTuning.torque
  if (profile.basis != (float(tune.latAccelFactor), float(tune.latAccelOffset), float(tune.friction))
      or not saved.matches_context(context(cp, choice.mode, recovered=True))):
    return {}
  return dict(saved.accepted_at_ns)


def compatible_review_values(recorded, current, accepted, end):
  """Keep unrelated pending suggestions after an explicit acceptance, never after an unrelated edit."""
  return (type(recorded) is dict and recorded.keys() == current.keys()
          and all(v == current[k] or (type(end) is int and type(accepted.get(k)) is int and 0 < end < accepted[k])
                  for k, v in recorded.items()))


def review_evidence_start(assessment):
  """Conservative first original wall timestamp across the recordings used in a review."""
  return verified_start(*review_evidence_bounds(assessment))


def wall_clock_ns(read):
  """An unavailable clock cannot establish that a recording is newer."""
  try:
    now = read()
  except (OSError, OverflowError, ValueError):
    return 0
  return now if type(now) is int and 0 < now < 2**63 else 0


def verified_start(start, end):
  # A clock rollback after acceptance must not make a recording from the
  # future look like new evidence for this setting.
  if type(start) is int and type(end) is int and 0 < start < end <= wall_clock_ns(time.time_ns):
    return start
  return 0


def review_evidence_bounds(assessment):
  """Oldest start and latest completion in the original evidence, never a checkpoint time."""
  starts, ends = [], []
  sources = assessment.get('evidence_sources', ())
  if not isinstance(sources, (list, tuple)):
    return 0, 0
  for route in (assessment.get('route'), *sources):
    if not isinstance(route, dict):
      return 0, 0
    first, last = route.get('original_start_ns'), route.get('original_end_ns')
    wall = route.get('last_intact_wall_ns', route.get('completed_wall_ns'))
    if (any(type(value) is not int for value in (first, last, wall))
        or not 0 < first < last < 2**63 or not last - first < wall < 2**63):
      return 0, 0
    starts.append(wall - (last - first))
    ends.append(wall)
  return min(starts), max(ends)
