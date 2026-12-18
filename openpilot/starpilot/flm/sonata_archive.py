"""Recognize older branch formats for preservation only. Never apply their extra settings."""

import math
from typing import TypeGuard

from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, ROUTE_MANIFEST_SHA256

INACTIVE = '_inactiveSonataRows'  # in memory only, never accepted as an on-disk field
_TURN = (1, 5, 10, 20, 35, 50, 65, 90)
_GROUPS = (
  {**{f'friction_threshold_{s}_mph': .12 for s in (65, 90)},
   **{f'center_response_{s}_mph': .10 for s in (1, 3, 5, 8, 10, 15, 20, 25, 35, 40, 45, 55, 65, 75, 85, 90)}},
  {f'sonata_{n}': .25 for n in ('predictor_delay', 'lane_bias', 'highway_midpoint', 'highway_width')},
  {f'sonata_{p}_{side}_{s}_mph': .06 for p in ('entry', 'exit') for side in ('left', 'right') for s in _TURN},
  {**{f'sonata_{n}': .25 for n in ('roll_gain', 'lane_change_gain', 'unwind_release', 'accel_coupling')},
   **{f'sonata_{n}_{s}_mph': .25 for n, speeds in (('curve_lead', (20, 35, 50, 65, 80)), ('lane_bias', (25, 45, 65, 80)),
                                                 ('integral', (10, 25, 45, 65, 80))) for s in speeds}},
  {**{f'sonata_steady_{side}_{s}_mph': .06 for side in ('left', 'right') for s in _TURN},
   **{f'sonata_delay_{s}_mph': .10 for s in (10, 15, 20)}},
)
# The local expanded-profile build appended two coordinates to the published
# 126-field schema. Preserve only the exact pair and never apply either one.
_EXTRA_DELAY = {'sonata_delay_1_mph': .10, 'sonata_delay_5_mph': .10}


def archived_names(values):
  if type(values) is not dict:
    raise ValueError('Expected saved coordinates')
  bounds = {}
  for group in (*_GROUPS, _EXTRA_DELAY):
    bounds.update(group)
    names = (*ROUTE_NAMES, *bounds)
    if values.keys() == set(names):
      if any(type(values[k]) not in (int, float) or not math.isfinite(values[k]) or abs(values[k]) > limit for k, limit in bounds.items()):
        raise ValueError('Invalid archived Sonata value')
      return names
  raise ValueError('Unrecognized Sonata settings')


def _json_object(value: object) -> TypeGuard[dict[str, object]]:
  return type(value) is dict


def split_rows(doc):
  """Validate metadata and shared coordinates, then isolate the entire row, including shared values."""
  from openpilot.starpilot.flm.offroad_store import MAX_ROUTE_STEP, MAX_SCOPES, NAMESPACE, validate_rows

  rows = doc[NAMESPACE]
  if type(rows) is not dict or len(rows) > MAX_SCOPES:
    raise ValueError('Bounded route tune history required')
  inactive = {}
  for key, row in rows.items():
    if not _json_object(row):
      continue
    scope = row.get('scope')
    if not _json_object(scope):
      continue
    # The chat branch writes all of its coordinates in every row, for every controller and car, not only the
    # Sonata's. Archive any such row on this manifest, or one of them would make the whole history unreadable.
    if scope.get('manifest_sha256') != ROUTE_MANIFEST_SHA256:
      continue
    current, previous = row.get('values'), row.get('previous')
    if not any(type(v) is dict and len(v) > len(ROUTE_NAMES) for v in (current, previous)):
      continue
    normalized = []
    if not _json_object(current) or not _json_object(previous):
      raise ValueError('Expected saved coordinates')
    for values in (current, previous):
      if values.keys() != set(ROUTE_NAMES):
        archived_names(values)
      normalized.append({k: values[k] for k in ROUTE_NAMES})
    validate_rows({key: dict(row, values=normalized[0], previous=normalized[1])})
    for name in current.keys() | previous.keys():
      a, b = current.get(name, 0.), previous.get(name, 0.)
      if not isinstance(a, (int, float)) or not isinstance(b, (int, float)) or abs(a - b) > MAX_ROUTE_STEP + 1e-12:
        raise ValueError('Invalid archived route step')
    inactive[key] = row
  # Leave the original document intact if any later row fails validation.
  active = validate_rows({key: row for key, row in rows.items() if key not in inactive})
  if inactive:
    doc[NAMESPACE] = active
    doc[INACTIVE] = inactive


def route_count(doc):
  return len(doc.get('routeSurfaces', {})) + len(doc.get(INACTIVE, {}))


def retire_oldest(doc):
  # Callers preserve the exact source document in SavedHistory before committing.
  rows = doc.get(INACTIVE) or doc['routeSurfaces']
  del rows[min(rows, key=lambda key: (rows[key]['completed_wall_ns'], key))]
