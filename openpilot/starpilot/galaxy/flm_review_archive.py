"""Read-only history for Galaxy. No route IDs, accepted settings, or evidence tokens leave here."""

from collections import defaultdict
import os
import re
import stat
import time

from capnp.lib.capnp import KjException
from opendbc.car.structs import car
from openpilot.starpilot.flm.offroad_cache import (
  AssessmentCache, MAX_HISTORICAL_BYTES, MAX_HISTORICAL_REVIEWS, _historical_review, directory_for_params,
)
from openpilot.starpilot.flm.offroad_display import INTERVALS, OBSERVATIONS, read_intervals, read_observations
from openpilot.starpilot.flm.review_settings import review_settings
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.sonata_law import current_law, recorded_law
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.schema_cache import inspect_cache

VEHICLE = 'HYUNDAI_SONATA_HYBRID'
MAX_GROUPS = 6
HISTORY_ERRORS = (OSError, RuntimeError, AttributeError, KeyError, TypeError, ValueError, OverflowError, RecursionError, KjException)


def _identity(params):
  raw, ok = read_saved(params, 'CarParamsPersistent', 1024 * 1024)
  payload = inspect_cache('CarParamsPersistent', raw).payload if ok and raw is not None else None
  reset, ok = read_saved(params, 'AutoSteeringLearningReset', 64)
  if not ok or payload is None:
    return None
  reset = '0' if reset is None else reset.decode('ascii')
  if not re.fullmatch('[0-9a-f]{1,64}', reset):
    return None
  with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
    if cp.notCar or str(cp.carFingerprint) != VEHICLE:
      return None
    settings = review_settings(cp, params)
    return (car_params_digest(cp), reset, settings) if settings else None


def _earlier_reviews(cache, identity):
  yield from _review_rows(cache.historical_reviews().values(), identity)


def _prior_index(cache, identity):
  # An upgrade can start before the first replacement vote. Read only compact,
  # independently checked per-drive rows from the previous worker. No scan of logs
  # or raw assessments on a request, even if the historical index doesn't yet exist.
  reviews = cache.route_reviews(maximum=MAX_HISTORICAL_BYTES)
  if len(reviews) > MAX_HISTORICAL_REVIEWS:
    return
  for route, entry in reviews.items():
    try:
      source = entry['binding']['assessment']['current_scope']
      if source['controller_mode'] != 'sonata' or recorded_law(source['controller_revision']) == current_law():
        continue
      clean = _historical_review(entry)
      if clean is not None and clean['result']['completed_route'] == route:
        yield from _review_rows((clean,), identity)
    except HISTORY_ERRORS:
      continue


def _review_rows(records, identity):
  active = current_law()
  for entry in records:
    record, result = entry['binding']['assessment'], entry['result']
    scope = record['current_scope']
    law = recorded_law(scope['controller_revision'])
    if (scope['controller_mode'] != 'sonata' or scope['controller_domain'] != 'torque'
        or record.get('vehicle', result.get('vehicle')) != VEHICLE or law == active or not re.fullmatch('[0-9a-f]{16}', law)
        or (scope['cp_sha256'], scope['reset_generation'], record.get('review_settings_sha256')) != identity):
      continue
    partial = result['partial_drive']
    when = record['route']['last_intact_wall_ns' if partial else 'completed_wall_ns']
    yield ('review', law, result['completed_route'], result['source_sha256'], when, partial, result['drive_recommendations'])


def _measurements(cache, identity):
  for route, record in read_observations(cache).items():
    if (record['cp'], record['reset'], record['settings']) == identity:
      yield ('measurement', record['law'], route, record['source'], record['time'], record['partial'], record['rows'])


def _summary(entries, now, intervals=None):
  # A past cumulative result cannot be inferred from individual votes. For each law,
  # show the last actual per-drive value for each dial, without pooling or averaging.
  groups, used = defaultdict(list), set()
  timeline = []
  intervals = intervals or {}
  active = current_law()
  for kind, law, route, source, when, partial, rows in sorted(entries, key=lambda x: (x[0] == 'review', x[4]), reverse=True):
    if not 0 < when <= now or (law, route) in used or (law, source) in used:
      continue
    used.update(((law, route), (law, source)))
    # Keep the dates and every dial on each drive, including a drive
    # that produced no suggestion. Never export a route key or token.
    start, end = intervals.get(source, (when, when))
    timeline.append([when // 1_000_000, (start if end == when else when) // 1_000_000, kind, law == active, partial,
                     [[r['parameter'], r['baseline'], r['target'], r['whole_windows']] for r in rows]])
    if len(groups[kind, law]) < MAX_HISTORICAL_REVIEWS:
      groups[kind, law].append((when // 1_000_000, partial, rows))
  # Keep previous suggestions ahead of reconstructed observations when space is
  # tight. Multiple steering versions with no settings must not crowd them out.
  def priority(group):
    (kind, _), drives = group
    return kind == 'review', any(rows for _, _, rows in drives), drives[0][0]

  result = []
  selected = sorted(groups.items(), key=priority, reverse=True)[:MAX_GROUPS]
  for (kind, law), drives in sorted(selected, key=lambda x: x[1][0][0], reverse=True):
    latest = {}
    for stamp, partial, rows in drives:
      for row in rows:
        name = row['parameter']
        latest.setdefault(name, [name, row['baseline'], row['target'], row['whole_windows'], stamp, partial])
    result.append({'kind': kind, 'sameLaw': law == current_law(), 'latest': drives[0][0], 'drives': len(drives),
                   'partial': sum(partial for _, partial, _ in drives), 'rows': list(latest.values())})
  timeline.sort(key=lambda drive: drive[0], reverse=True)
  return {'version': 1, 'groups': result, 'timeline': timeline[:MAX_HISTORICAL_REVIEWS]} if result else None


def _revision(cache):
  cache._owned()
  versions = []
  for name in ('historical-reviews.json', OBSERVATIONS, INTERVALS, 'route-reviews.json'):
    try:
      info = (cache.directory / name).lstat()
    except FileNotFoundError:
      versions.append(None)
      continue
    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o022:
      if name == INTERVALS:
        versions.append(None)
        continue
      raise ValueError('Untrusted historical display')
    versions.append((info.st_dev, info.st_ino, info.st_size, info.st_ctime_ns, info.st_mtime_ns))
  return tuple(versions)


class ReviewArchive:
  """One cached, projected view per Galaxy process. Cache hits still check file and profile identity."""

  def __init__(self):
    self._entry = None, None, 0, 0

  def read(self, params, preference, scope):
    if (not scope or preference.get('vehicle') != VEHICLE or not preference.get('sonataController')
        or preference.get('controller') != 'torque' or not all(preference.get(k) is True for k in ('valid', 'enabled', 'parked'))):
      return None
    try:
      cache = AssessmentCache(directory_for_params(params), create=False)
      version = _revision(cache)
      if not any(version):
        return None
      key = cache.directory, version, scope
      now = time.time_ns()
      previous, view, start, end = self._entry
      if key == previous and start <= now < end:
        return view
      identity = _identity(params)
      if not identity:
        return None
      entries = []
      for source in (_earlier_reviews, _measurements, _prior_index):
        try:
          entries.extend(list(source(cache, identity)))
        except HISTORY_ERRORS:
          continue  # One unavailable history must not hide the other.
      # A clock correction can hide or reveal a recording without any file
      # changing. Cache only while the same timestamps remain eligible.
      start = max((row[4] for row in entries if row[4] <= now), default=0)
      end = min((row[4] for row in entries if row[4] > now), default=2**63)
      view = _summary(entries, now, read_intervals(cache))
      if version != _revision(cache) or identity != _identity(params):
        return None
      self._entry = key, view, start, end
      return view
    except HISTORY_ERRORS:
      return None
