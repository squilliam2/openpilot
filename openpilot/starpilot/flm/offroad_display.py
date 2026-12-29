"""A bounded index of recorded steering observations, isolated from votes, trials and settings."""
import hashlib
import json
import re

from openpilot.starpilot.flm.offroad_cache import MAX_HISTORICAL_BYTES, MAX_HISTORICAL_REVIEWS, _pairs
from openpilot.starpilot.flm.offroad_route import LOCAL_ID, PartialRouteReceipt
from openpilot.starpilot.flm.offroad_store import MAX_ROUTE_STEP
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds

OBSERVATIONS = 'steering-observations.json'
_SHA = re.compile('[a-f0-9]{64}')


def _encode(value):
  return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def _validate(route, record):
  if (not LOCAL_ID.fullmatch(route) or type(record) is not dict or set(record) != {
      'cp', 'source', 'settings', 'reset', 'law', 'time', 'partial', 'rows'}
      or any(not _SHA.fullmatch(record[k]) for k in ('cp', 'source', 'settings'))
      or not re.fullmatch('[a-f0-9]{1,64}', record['reset']) or not re.fullmatch('[a-f0-9]{16}', record['law'])
      or type(record['time']) is not int or not 0 < record['time'] < 2**63 or type(record['partial']) is not bool
      or type(record['rows']) is not list or len(record['rows']) > len(ROUTE_NAMES)):
    raise ValueError('Unverified steering observation')
  seen = set()
  for row in record['rows']:
    if type(row) is not dict or set(row) != {'parameter', 'baseline', 'target', 'whole_windows'}:
      raise ValueError('Unexpected steering measurement')
    name, base, target = row['parameter'], row['baseline'], row['target']
    if name not in ROUTE_NAMES or name in seen:
      raise ValueError('Unexpected steering setting')
    seen.add(name)
    low, high = route_bounds(name)
    if not (type(base) in (int, float) and type(target) in (int, float) and low <= base <= high and low <= target <= high
            and 1e-12 < abs(target - base) <= MAX_ROUTE_STEP + 1e-12
            and type(row['whole_windows']) is int and 0 < row['whole_windows'] < 2**53):
      raise ValueError('Invalid steering measurement')


def read_observations(cache):
  try:
    body = cache._read(OBSERVATIONS, MAX_HISTORICAL_BYTES)
  except FileNotFoundError:
    return {}
  wrapper = json.loads(body, object_pairs_hook=_pairs)
  entries = wrapper['entries']
  if (type(entries) is not dict or len(entries) > MAX_HISTORICAL_REVIEWS or set(wrapper) != {'entries', 'sha256'}
      or hashlib.sha256(_encode(entries)).hexdigest() != wrapper['sha256']):
    raise ValueError('Steering measurements changed')
  for route, record in entries.items():
    _validate(route, record)
  return entries


def _save(cache, route, record):
  _validate(route, record)
  entries = read_observations(cache)
  old = entries.get(route)
  if old == record:
    return
  if old and old['cp'] == record['cp'] and old['settings'] == record['settings'] and old['reset'] == record['reset']:
    if record['partial'] and (not old['partial'] or old['time'] > record['time']):
      return
  entries[route] = record
  kept = {}
  budget = MAX_HISTORICAL_BYTES - 128
  for name, entry in sorted(entries.items(), key=lambda item: (item[1]['time'], item[0]), reverse=True):
    size = len(_encode({name: entry}))
    if len(kept) == MAX_HISTORICAL_REVIEWS or size > budget:
      break
    kept[name] = entry
    budget -= size
  if route in kept:
    payload = _encode(kept)
    wrapper = b'{"sha256":"' + hashlib.sha256(payload).hexdigest().encode() + b'","entries":' + payload + b'}'
    cache._write(OBSERVATIONS, wrapper, maximum=MAX_HISTORICAL_BYTES)


def record_observation(cache, assessment, scope, settings, *, older=False):
  """No saved tune or review writes. Storage failure only defers optional historical work."""
  if scope is None or scope.controller_mode != 'sonata' or settings is None:
    return None
  try:
    from openpilot.starpilot.flm.offroad_observations import historical_observation

    view = historical_observation(assessment, scope, older=older)
    if view is None:
      return None
    receipt = assessment.receipt
    partial = type(receipt) is PartialRouteReceipt
    record = {'cp': receipt.cp_sha256, 'source': receipt.source_sha256, 'reset': scope.reset_generation, 'settings': settings,
              'law': view['law'], 'time': receipt.last_intact_wall_ns if partial else receipt.completed_wall_ns, 'partial': partial,
              'rows': [{k: row[k] for k in ('parameter', 'baseline', 'target', 'whole_windows')} for row in view['rows']]}
    _save(cache, receipt.route_id, record)
    return True
  except (AttributeError, OSError, KeyError, ValueError, TypeError, OverflowError, RuntimeError, RecursionError, ImportError):
    return False
