"""Display-only copy of the last consolidated review when its live report is absent."""

import re

from openpilot.starpilot.flm.offroad_cache import AssessmentCache, directory_for_params
from openpilot.starpilot.flm.offroad_store import MAX_ROUTE_STEP
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
from openpilot.starpilot.flm.review_display import DISPLAY, DISPLAY_ERRORS, VEHICLE, retained_checkpoint, revision


def _waiting(report):
  current = report.get('current')
  if current is None:
    return True
  details = current.get('details', {})
  if ('Completed drive analyzed' in details or 'Recorded coordinate recommendations' in details or details.get('Settings waiting for a new drive')
      or details.get('Recorded vehicle identity') == 'unavailable'):
    return False
  status, reason = current.get('status'), current.get('reason', '')
  return (status == 'fitting' or (status in ('collecting', 'unavailable') and reason.startswith('waiting_for_')
                                  and reason != 'waiting_for_new_drive_after_acceptance'))


def _view(result):
  if not result:
    return None
  rows = result['recommendations']
  if type(rows) is not list or not 0 < len(rows) <= len(ROUTE_NAMES):
    return None
  seen, display = set(), []
  for row in rows:
    name, base, target, count = row['parameter'], row['baseline'], row['target'], row['whole_windows']
    if name not in ROUTE_NAMES or name in seen:
      return None
    seen.add(name)
    low, high = route_bounds(name)
    if (type(base) not in (int, float) or type(target) not in (int, float) or not low <= base <= high or not low <= target <= high
        or not 1e-12 < abs(target - base) <= MAX_ROUTE_STEP + 1e-12 or type(count) is not int or not 0 < count < 2**53
        or row['reason'] in ('conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step',
                             'controller_checks_did_not_support_change')):
      return None
    display.append([name, base, target, count])
  return {'version': 1, 'rows': display, **({'truncated': True} if result.get('truncated_tail') else {})}


def _version(cache):
  return tuple(revision(cache, name) for name in (DISPLAY, 'latest.json', 'route-reviews.json'))


class RetainedReview:
  """The caller checks the opaque scope against current settings both before and after this read."""

  def __init__(self):
    self._entry = None, None

  def read(self, params, report):
    try:
      pref, scope = report['preference'], report['reviewScope']
      if (not re.fullmatch('[0-9a-f]{32}', scope) or pref.get('vehicle') != VEHICLE or report.get('vehicle') not in (None, VEHICLE)
          or pref.get('controller') != 'torque' or not all(pref.get(k) is True for k in ('valid', 'enabled', 'parked', 'sonataController'))
          or report['savedHistory']['status'] != 'readable' or not _waiting(report)):
        return None
      cache = AssessmentCache(directory_for_params(params), create=False)
      version = _version(cache)
      key = cache.directory, version, scope
      previous, view = self._entry
      if previous == key:
        return view
      view = _view(retained_checkpoint(cache, params, version[-1]))
      if version != _version(cache):
        return None
      self._entry = key, view
      return view
    except DISPLAY_ERRORS:
      return None
