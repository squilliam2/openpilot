"""A small parked display receipt. Never an input to review, fitting, acceptance, or Controls."""

import hashlib
import json
import os
import stat

from capnp.lib.capnp import KjException
from opendbc.car.structs import car
from openpilot.starpilot.flm.offroad_store import KEY, MAX_BYTES
from openpilot.starpilot.flm.review_settings import review_settings
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest, digest
from openpilot.starpilot.flm.sonata_law import current_law, recorded_law
from openpilot.starpilot.lateral.controller_selection import (
  ControllerMode, DOCUMENT_KEY as MODE, MAX_DOCUMENT_BYTES as MODE_BYTES, selection_from_bytes,
)
from openpilot.starpilot.lateral.learning_preferences import read_preference
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.schema_cache import inspect_cache

DISPLAY = 'last-display.json'
VEHICLE = 'HYUNDAI_SONATA_HYBRID'
DISPLAY_ERRORS = (OSError, RuntimeError, AttributeError, KeyError, TypeError, ValueError, OverflowError, RecursionError, KjException)
# A failure can carry a verbatim display copy. It cannot earn a new receipt.
FIELDS = ('status', 'reason', 'completed_route', 'vehicle', 'assessment_sha256', 'source_sha256', 'recommendations',
          'recommendation_assessments', 'recommendation_sources', 'overall_review', 'combined_limit_held',
          'partial_drive', 'truncated_tail', 'vehicle_identity', 'settings_waiting_for_a_new_drive')


def manual_snapshot(params):
  try:
    return read_saved(params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
  except DISPLAY_ERRORS:
    return None, False


def revision(cache, name):
  info = (cache.directory / name).lstat()
  if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o022:
    raise ValueError('Untrusted display input')
  return info.st_dev, info.st_ino, info.st_size, info.st_ctime_ns, info.st_mtime_ns


def _hash(raw):
  return hashlib.sha256(raw).hexdigest() if raw is not None else None


def _setup(params):
  raw, ok = read_saved(params, 'CarParamsPersistent', 1024 * 1024)
  payload = inspect_cache('CarParamsPersistent', raw).payload if ok and raw is not None else None
  reset, reset_ok = read_saved(params, 'AutoSteeringLearningReset', 64)
  choice_raw, mode_ok = read_saved(params, MODE, MODE_BYTES)
  manual, readable = manual_snapshot(params)
  saved, valid = read_saved(params, KEY, MAX_BYTES)
  if (not mode_ok or not readable or not valid or payload is None or not reset_ok
      or read_saved(params, 'IsOffroad', 1) != (b'1', True)):
    return None
  reset = '0' if reset is None else reset.decode('ascii')
  if not reset or reset.strip('0123456789abcdef'):
    return None
  with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
    choice, mode = read_preference(params, cp), selection_from_bytes(cp, choice_raw)
    settings = review_settings(cp, params)
    if (cp.notCar or str(cp.carFingerprint) != VEHICLE or cp.lateralTuning.which() != 'torque' or not settings
        or not choice.valid or not choice.enabled or mode.source == 'invalid' or mode.mode != ControllerMode.SONATA):
      return None
    return car_params_digest(cp), current_law(), reset, settings, _hash(raw), _hash(manual), _hash(saved)


def _receipt(result, setup, votes):
  fields = {key: result[key] for key in FIELDS if key in result}
  return json.dumps({'version': 1, 'sha256': digest(('parked_display_v1', setup, votes, fields))}, separators=(',', ':')).encode()


def remember_display(cache, params, result, scope, settings, parked_cp, saved, manual):
  """Only after a full or verified truncated-tail checkpoint. No extra reads of the assessment or vote ledger."""
  try:
    if (scope.controller_mode != 'sonata' or scope.controller_domain != 'torque' or not settings or not parked_cp[1]
        or not manual[1] or result.get('vehicle') != VEHICLE or not result.get('recommendations') or not result.get('overall_review')
        or (result.get('partial_drive') and result.get('truncated_tail') is not True)
        or result.get('vehicle_identity') == 'unavailable' or result.get('settings_waiting_for_a_new_drive')):
      return
    expected = (scope.cp_sha256, recorded_law(scope.controller_revision), scope.reset_generation, settings,
                _hash(parked_cp[0]), _hash(manual[0]), _hash(saved))
    if expected != _setup(params):
      return
    # Even a completed empty or opposing vote replaces this index. That retires an older display
    # before publishing the new checkpoint, including after an interrupted write.
    votes = revision(cache, 'route-reviews.json')
    raw = _receipt(result, expected, votes)
    if raw != _receipt(cache.latest()['result'], expected, votes):
      return
    try:
      if raw == cache._read(DISPLAY, 128):
        return
    except FileNotFoundError:
      pass
    cache._write(DISPLAY, raw, maximum=128)
  except DISPLAY_ERRORS:
    pass  # An unavailable optional display cannot turn a successful analysis into a failure.


def retained_checkpoint(cache, params, votes):
  result = cache.latest()['result']
  if result.get('status') == 'unavailable' and 'assessment_sha256' not in result:
    result = result['pending_review']
  setup = _setup(params)
  if setup and cache._read(DISPLAY, 128) == _receipt(result, setup, votes):
    return result
  return None
