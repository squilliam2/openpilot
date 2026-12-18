"""Parked comparison of physical wheel oscillation for existing Sonata center trials."""

from collections import defaultdict, deque
import math

from openpilot.starpilot.flm.sonata_wander_review import affected


def training_support(rows, name, zone, group, cohort, route, band):
  """Assign extra eight-second checks to training only, on a training route."""
  # Two- and six-second fits subsample the recording on different grids.
  # A check need not contain a short fit. Reserve every validation interval
  # in this fit (including native replay) plus a two-second buffer either side.
  held = defaultdict(list)
  for field, roles in (('selected_original_windows', cohort), ('qualification_original_windows', cohort.get('qualification_roles'))):
    if roles is None:
      continue
    training_route = False
    by_id = {w['identity']: w for w in group.get(field, ())}
    for role in ('training', 'heldout'):
      ids = roles.get(role, {}).get('windows', ())
      if not ids:
        return 0
      for identity in ids:
        source = by_id.get(identity)
        if not source or not all(k in source for k in ('route', 'segment', 'start_ns', 'end_ns')):
          return 0
        if source['route'] == route:
          if role == 'heldout':
            held[source['segment']].append((source['start_ns'] - 2_000_000_000, source['end_ns'] + 2_000_000_000))
          else:
            training_route = True
    if not training_route:
      return 0
  support = set()
  for segment, start, end, speed, demand, _, flag in rows:
    if not band[0] <= speed < band[1] or any(start <= last and end >= first for first, last in held[segment]):
      continue
    if flag and affected(name, zone, speed, demand):
      support.add(segment)
  return len(support)


def _eligible(rows, name, zone):
  # Prefer the scarcer acceleration and braking checks, then source order.
  # Never use the presence or severity of a flag to choose a pair.
  for segment, _, _, speed, demand, change, flag in sorted(rows, key=lambda r: (r[5] == 'other', r[0], r[1])):
    if not affected(name, zone, speed, demand):
      continue
    yield (int(speed / (.44704 * 5)), change, int(demand >= .175)), segment, flag


def compare(before, after, name, zone):
  """One predeclared comparison across speed, acceleration and steering demand strata."""
  baseline = defaultdict(deque)
  for key, segment, flag in _eligible(before, name, zone):
    baseline[key].append((segment, flag))
  # At most one match from either original minute segment. Do not let
  # consecutive eight-second checks multiply one patch of road into votes.
  used_before, used_after = set(), set()
  worse = better = pairs = both = 0
  for key, segment, new in _eligible(after, name, zone):
    if segment in used_after:
      continue
    while baseline[key]:
      previous, old = baseline[key].popleft()
      if previous in used_before:
        continue
      used_before.add(previous)
      used_after.add(segment)
      pairs += 1
      both += int(old and new)
      worse += int(new and not old)
      better += int(old and not new)
      break
  # Exact one-sided sign-test cutoff as a conservative screen, not a claim
  # of independent road conditions. Also require a ten-point absolute rise.
  n = worse + better
  reject = (pairs >= 10 and 10 * (worse - better) >= pairs
            and 100 * sum(math.comb(n, i) for i in range(better + 1)) <= 2 ** n)
  return {'pairs': pairs, 'before': both + better, 'after': both + worse,
          'new_flags': worse, 'cleared_flags': better, 'reject': reject}
