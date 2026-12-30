"""Parked history only. Read at most one older original after all active inputs settle."""

import hashlib
import json
import time
from collections import Counter

from capnp.lib.capnp import KjException
from opendbc.car.structs import car
from openpilot.starpilot.flm.log_decode import LogDecodeCancelled
from openpilot.starpilot.flm.offroad_cache import MAX_CHECKPOINTS
from openpilot.starpilot.flm.offroad_processor import analyze_latest
from openpilot.starpilot.flm.offroad_route import (
  LOCAL_ID, RouteInputCancelled, RouteInputError, latest_route, logger_marker, route_inventory, route_permission, source_revisions,
)
from openpilot.starpilot.flm.review_settings import review_configuration_issue
from openpilot.starpilot.flm.sonata_calibration import HYBRID
from openpilot.starpilot.flm.vehicle_identity import known_vin
from openpilot.starpilot.schema_cache import inspect_cache

MAX_OLDER_RECORDINGS = 512
RETRY_SECONDS = 5 * 60


def older_routes(root, latest, *, inventory=None):
  """Use the same logger order as the active queue. Never fill an eight-counter gap with an older drive."""
  name = latest.get('routeId')
  if name is None:
    # A power loss may leave RouteCount as the only logger-owned anchor.
    # Use it only for ordering. The newest drive keeps its own error and we
    # never select a recording from that counter, even if a hash reappears.
    counter = latest.get('loggerCounter')
    if type(counter) is not int or not 0 <= counter < 2**32:
      return []
  elif isinstance(name, str) and LOCAL_ID.fullmatch(name):
    counter = int(name[:8], 16)
  else:
    return []
  if inventory is None:
    inventory = route_inventory(root)
  positions = Counter()
  older = []
  for row in (*inventory['routes'], *inventory.get('routeErrors', ())):
    if not LOCAL_ID.fullmatch(row['routeId']):
      continue
    distance = (counter - int(row['routeId'][:8], 16)) % 2**32
    if MAX_CHECKPOINTS <= distance < 2**31:
      positions[distance] += 1
      if any(s['files']['rlog'] for s in row.get('segments', ())):
        older.append((distance, row))
  return [r for d, r in sorted(older, key=lambda item: item[0]) if positions[d] == 1][:MAX_OLDER_RECORDINGS]


def observe_older(worker, latest, active_count, parked_cp):
  """Keep all optional reads and failures separate from official reviews and automatic trials."""
  from openpilot.starpilot.flm.offroad_display import record_observation
  from openpilot.starpilot.flm.offroad_partial import analyze_partial

  try:
    raw, readable = parked_cp
    if not readable or not raw or not worker.permitted() or not worker.older_permitted():
      return
    payload = inspect_cache('CarParamsPersistent', raw).payload
    if payload is None:
      return
    setup = worker._settings_snapshot()
    with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
      if cp.notCar or cp.carFingerprint != HYBRID or cp.lateralTuning.which() != 'torque':
        return
      parked = worker.scope_for(cp, worker.params)
      settings = worker._review_settings(cp)
      vin = known_vin(cp)
    if not settings or parked.controller_mode != 'sonata' or parked.controller_domain != 'torque':
      return

    recent_source = source_revisions(worker.root, latest)
    deadline = 0.
    def permitted():
      nonlocal deadline
      if not worker.permitted() or not worker.older_permitted():
        return False
      now = time.monotonic()
      if now >= deadline:
        if (logger_marker(worker.params) != worker.pending_logger or setup != worker._settings_snapshot()
            or source_revisions(worker.root, latest) != recent_source):
          return False
        deadline = now + 1.
      return True

    allowed = route_permission(permitted)

    def identity(route):
      # Stable over restarts. A repaired source, changed implementation or setup gets another pass.
      parts = (worker.source_revision, route, source_revisions(worker.root, route), parked.document(), settings)
      return hashlib.sha256(json.dumps(parts, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()

    queue = older_routes(worker.root, latest)
    if not queue:
      return
    seen = worker.cache.reviewed_inputs(older=True)
    # A build or settings change invalidates prior fingerprints. Finish
    # discovering originals before refreshing old results, or frequent
    # updates can keep restarting history at the same ninth drive. Keep
    # the logger position for display and the same order within each pass.
    indexed = sorted(enumerate(queue, active_count + 1), key=lambda item: item[1]['routeId'] in seen)
    for scanned, (offset, route) in enumerate(indexed, 1):
      if not allowed():
        return
      digest = identity(route)
      route_id = route['routeId']
      if seen.get(route_id) != digest:
        position, more = offset, scanned < len(indexed)
        break
    else:
      return

    def progress(row):
      if worker.on_progress is not None:
        worker.on_progress({**row, 'historical': True, 'recording_position': position, 'recording_total': active_count + len(queue)})

    def unchanged():
      return (allowed() and logger_marker(worker.params) == worker.pending_logger and worker._parked_cp_snapshot() == parked_cp
              and setup == worker._settings_snapshot() and source_revisions(worker.root, latest) == recent_source
              and latest_route(worker.params, worker.root, permitted=allowed, inventory_only=True) == latest
              and route in older_routes(worker.root, latest) and identity(route) == digest and allowed())

    # No prior or old settings, no pooled history, no native trial and no active cache entry.
    try:
      try:
        assessment = analyze_latest(worker.params, worker.root, None, permitted=allowed, selected_route=route, on_progress=progress)
      except RouteInputError as error:
        if error.route_id != route_id or not allowed():
          return
        assessment = analyze_partial(worker.root, route_id, None, permitted=allowed, on_progress=progress)
    except RouteInputError as error:
      if error.route_id != route_id:
        return
      # Only a stable, unreadable historical source is skipped. Repairs change its fingerprint.
    else:
      cp = assessment.cp
      if (assessment.receipt.route_id == route_id and cp.carFingerprint == HYBRID and not cp.notCar and known_vin(cp) == vin
          and (vin or assessment.receipt.cp_sha256 == parked.cp_sha256)):
        scope, review_settings = worker.scope_for(cp, worker.params), worker._review_settings(cp)
        if (scope.cp_sha256 == assessment.receipt.cp_sha256 and review_settings == settings
            and review_configuration_issue(scope, review_settings, parked, settings) is None):
          if not unchanged():
            return
          if record_observation(worker.cache, assessment, scope, review_settings, older=True) is False:
            worker.older_retry_after = time.monotonic() + RETRY_SECONDS
            return
    if unchanged():
      seen[route_id] = digest
      worker.cache.mark_reviewed({r['routeId']: seen[r['routeId']] for r in queue if r['routeId'] in seen}, older=True)
      # Leave the ordinary daemon polling interval in force while older inputs
      # remain. The long idle delay belongs after the last recording.
      return more
  except (RouteInputCancelled, LogDecodeCancelled):
    return
  except (OSError, ValueError, TypeError, AttributeError, RuntimeError, KeyError, OverflowError, KjException):
    # A history fault must not replace the current report or retry an expensive read every poll.
    worker.older_retry_after = time.monotonic() + RETRY_SECONDS
