"""Display-only observations from one recording, independent of saved reviews and present steering."""

import re
from types import SimpleNamespace

from openpilot.starpilot.flm.offroad_analysis import MAX_LONG_HYBRID_WINDOWS
from openpilot.starpilot.flm.offroad_processor import _recorded_values, usable_sonata_projection
from openpilot.starpilot.flm.offroad_route import LOCAL_ID, PartialRouteReceipt, RouteReceipt
from openpilot.starpilot.flm.offroad_surface import revision_locks, route_values
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.sonata_calibration import HYBRID
from openpilot.starpilot.flm.sonata_law import other_law_drive
from openpilot.starpilot.flm.steering_compatibility import REVISION

_HASH = re.compile('[0-9a-f]{64}')
_NAMED = re.compile(re.escape(REVISION) + r':[0-9a-f]{64}:sonata-([0-9a-f]{16})')


def historical_observation(assessment, scope, *, older=False):
  """Read only this drive's own measured proposals. Never authorize, save, or vote.

  A retained original review takes precedence. The caller binds this optional
  display summary to the source receipt and keeps it out of current findings.
  """
  try:
    return _observation(assessment, scope, older)
  except Exception:
    # A display-only projection failure cannot invalidate a parked assessment.
    return None


def _observation(assessment, scope, older):
  from openpilot.starpilot.flm.offroad_worker import recorded_recommendations

  current = scope.document()
  if (type(older) is not bool or scope.controller_mode != 'sonata' or scope.controller_domain != 'torque'
      or not _NAMED.fullmatch(scope.controller_revision)):
    return None
  if not older and not other_law_drive(assessment, current):
    return None

  own = assessment.single_drive or assessment
  receipt = own.receipt
  if not own.groups or own.evidence_sources or own.quality_stop_markers:
    return None
  if (receipt != assessment.receipt or type(receipt) not in (RouteReceipt, PartialRouteReceipt)
      or str(own.cp.carFingerprint) != HYBRID or scope.cp_sha256 != receipt.cp_sha256
      or car_params_digest(own.cp) != receipt.cp_sha256 or not LOCAL_ID.fullmatch(receipt.route_id)
      or not _HASH.fullmatch(receipt.source_sha256) or len(receipt.original_controller_contexts) != 1):
    return None
  (mode, revision, baseline), = receipt.original_controller_contexts
  named = _NAMED.fullmatch(revision)
  if mode != 'sonata' or not named or not _HASH.fullmatch(baseline):
    return None
  law = named[1]
  if any(tuple(group.get('sonata_laws', ())) != (law,) for group in own.diagnostic_groups):
    return None

  # The active profile, diagnostic spans with missing settings, other drives
  # and re-fitted profiles are never starting values for an old observation.
  first = own.groups[0]['original_metadata']
  prior = route_values(_recorded_values(first))
  locked, _ = revision_locks(first['route_revision'])
  segments = set(receipt.decoded_segments) if type(receipt) is PartialRouteReceipt else range(len(receipt.segments))
  if not segments:
    return None
  for group in (*own.groups, *own.stable_groups):
    meta = group['original_metadata']
    if (meta['cp_sha256'] != receipt.cp_sha256 or meta['controller_mode'] != mode or meta['controller_revision'] != revision
        or meta['baseline_revision'] != baseline or meta['domain'] != 'lateral_acceleration'
        or meta['sonata_live_torque'] is not True or not usable_sonata_projection(meta)
        or not _HASH.fullmatch(meta['route_scope']) or meta['route_scope'] != first['route_scope']
        or meta['route_revision'] != first['route_revision'] or not meta['route_values'] or route_values(_recorded_values(meta)) != prior):
      return None
    for windows in (group['selected_original_windows'], group.get('observed_original_windows', ())):
      if any(w['route'] != receipt.route_id or type(w['segment']) is not int or w['segment'] not in segments for w in windows):
        return None

  original = SimpleNamespace(receipt=receipt, groups=own.groups, diagnostic_groups=())
  rows = [row for row in recorded_recommendations(original, prior, {})
          if row['parameter'] not in locked and row['target'] is not None]
  if any(not 0 < row['whole_windows'] <= MAX_LONG_HYBRID_WINDOWS or not 0 < len(row['reason']) <= 240 for row in rows):
    return None
  return {'law': law, 'rows': rows, 'groups': len(own.groups)}
