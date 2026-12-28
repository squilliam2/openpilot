"""Parked comparison of physical wheel oscillation for existing Sonata center trials."""

from bisect import bisect_left, bisect_right
from collections import defaultdict
import json
import math
import re

from openpilot.starpilot.flm.sonata_wander_review import affected

POLICY = 'recorded_model_matched_rate_margin_v3'
FAMILIES = ('small', 'big')
MAX_PLAN_GAP_NS = 150_000_000  # three 20 Hz periods, including jitter
# modeld's own load receipt names the driving model exactly: '<variant>:<model id>:<artifact sha256 prefix>'.
# A server hello and the dashboard pick do not identify the model that ran. Newer modeld versions
# publish the actual remote artifact after handover. Keep it distinct from onboard and Chestnut loads.
IDENTITY = re.compile(r'(?:small|chestnut):[A-Za-z0-9._-]{1,64}:[0-9a-f]{16}')
JETLINK_IDENTITY = re.compile(r'jetlink:[0-9a-f]{64}')
JETLINK_POLICY = 'recorded_jetlink_matched_rate_margin_v1'
RECEIPT_STALE_NS = 10_000_000_000  # modeld republishes its receipt every 5 s
RECEIPT_MARKERS = ('"modeld.loaded', '"modeld.identity-unavailable"', '"modeld init"', '"jetlinkHandover"')  # skip other log lines unparsed
# The chatter rate belongs to the drive, its roads and the driving model as well as the tune. With the same code
# and tune, the owner's comma-model drives flagged 5% (route 38) and 16% (route 32) of near-straight highway checks,
# and Jetlink's big model 27% on route 38; halves of one drive differed by up to 40 points in a condition one half
# barely drove. So a trial is blamed only when, on one recorded driving model, both
#   - the model's whole rate in the setting's speeds, and
#   - the rate within matching conditions (speed band, speed change, steering demand), counting only conditions
#     that hold STRATUM_MINUTES minutes and STRATUM_SHARE of the model's checks on each drive,
# rose with a one-sided 95% lower bound (minutes as the unit) of at least MARGIN, each from MIN_MINUTES minutes a
# side. A different road mix moves only the first; a few unusual minutes of one condition only the second. These
# values were chosen on the owner's two drives alone, so a first veto only allows a retry (offroad_worker). The
# fast center deadband's speeds held only 6 comma-model checks on route 38 and 25 on route 32, so a veto there rests
# on few minutes: resampled with the tune unchanged, up to 5.7% of very unequal drive pairs (300 against 30 minutes)
# vetoed there, against at most 0.7% in the other zones.
MARGIN = .15
MIN_MINUTES = 10
STRATUM_MINUTES = 5
STRATUM_SHARE = .1
Z = 1.6448536269514722  # one-sided 95%
# Why a comparison did or did not veto (published to Galaxy).
TOO_FEW_MINUTES, NO_RISE, NO_MATCHED_RISE, WITHIN_DRIVE_SPREAD, VETO = range(5)


def model_receipt(raw):
  """What a recorded log line says about the driving model's identity.

  An identity string for modeld's load receipt (read by the models package's own reader), None for a line that
  ends the identity in effect (modeld restarting, a Jetlink handover, an unavailable, unreadable or laboratory-pair
  identity), False for anything else.
  """
  if len(raw) > 8192 or not any(marker in raw for marker in RECEIPT_MARKERS):
    return False
  from openpilot.starpilot.models.receipt import logged_model_load

  load = logged_model_load(raw)
  if load is not None:
    identity = f'{load.variant.value}:{load.model_id}:{load.artifact_sha256[:16]}'
    return identity if IDENTITY.fullmatch(identity) else None
  try:
    record = json.loads(raw)
  except (ValueError, RecursionError):
    return False
  message = record.get('msg') if isinstance(record, dict) else None
  if message == 'modeld init':
    return None
  if isinstance(message, dict) and message.get('event') in ('modeld.loaded', 'modeld.identity-unavailable', 'modeld.loaded_pair',
                                                            'modeld.loaded_jetlink', 'jetlinkHandover'):
    return None
  return False


def wheel_jetlink_receipt(raw, stamp, valid):
  """Separate segment-local record for the Hybrid wheel veto. Never seed a fitting context with it."""
  if len(raw) > 8192:
    return None  # An oversized message could conceal a restart or interruption.
  if not any(marker in raw for marker in RECEIPT_MARKERS):
    return False
  if not valid or '"modeld.loaded_jetlink"' not in raw:
    return None
  from openpilot.starpilot.models.receipt import logged_jetlink_load, recorded_jetlink_message

  load = logged_jetlink_load(raw)
  # Only modeld's actual heartbeat encoding. Ambiguous, invalid and future events break continuity.
  if load is None or load.loaded_mono_ns > stamp or recorded_jetlink_message(load) != raw:
    return None
  return load


def driving_model(stamps, bigs, first, last):
  """'big' or 'small' when one driving model family produced every recorded plan in a check, else None."""
  lo, hi = bisect_left(stamps, first), bisect_right(stamps, last)
  # Require half the usual 20 Hz rate AND local coverage. A full-rate burst
  # on either side of a link loss can hide a multi-second hole in the average.
  if hi <= lo or (hi - lo) * 100_000_000 < last - first:
    return None
  if stamps[lo] - first > MAX_PLAN_GAP_NS or last - stamps[hi - 1] > MAX_PLAN_GAP_NS:
    return None
  if any(not 0 < stamps[i] - stamps[i - 1] <= MAX_PLAN_GAP_NS for i in range(lo + 1, hi)):
    return None
  kinds = set(bigs[lo:hi])
  return FAMILIES[kinds.pop()] if len(kinds) == 1 and None not in kinds else None


def check_model(plans, receipts, first, last):
  """The recorded identity of the one model that planned a whole check; else only its family, or None.

  plans: (stamps, bigs) of drivingModelData. receipts: (stamps, identities) from model_receipt().
  """
  family = driving_model(*plans, first, last)
  stamps, identities = receipts
  at, end = bisect_right(stamps, first) - 1, bisect_right(stamps, last)
  # modeld republishes its receipt every 5 s: one must be in effect at the start and still fresh at the end.
  if family is None or at < 0 or first - stamps[at] > RECEIPT_STALE_NS or last - stamps[end - 1] > RECEIPT_STALE_NS:
    return family
  identity = identities[at]
  if (identity is None or identity.startswith('chestnut:') != (family == 'big')
      or any(stamps[i] - stamps[i - 1] > RECEIPT_STALE_NS or identities[i] != identity for i in range(at + 1, end))):
    return family
  return identity


def wheel_model(plans, receipts, jetlink, first, last):
  """Refine only anonymous big-model rows, with a matching heartbeat before and during the check."""
  model = check_model(plans, receipts, first, last)
  if model != 'big' or not jetlink:
    return model
  # A publication is evidence from its log time forward. Never backfill from a later claim.
  # Require two distinct records of the same load, including its start time. A reset or even a
  # reload of the same artifact inside a check must not bridge the two sessions.
  at = bisect_right(jetlink, first, key=lambda x: x[0]) - 1
  end = bisect_right(jetlink, last, key=lambda x: x[0])
  if at < 0 or end <= at + 1:
    return model
  stamp, load = jetlink[at]
  if (load is None or (at and jetlink[at - 1][0] == stamp) or first - stamp > RECEIPT_STALE_NS
      or last - jetlink[end - 1][0] > RECEIPT_STALE_NS or driving_model(*plans, stamp, last) != 'big'):
    return model
  # Even two matching heartbeats cannot revive a load superseded earlier in this section.
  if any(published >= load.loaded_mono_ns and earlier != load for published, earlier in jetlink[:at]):
    return model
  for i in range(at + 1, end):
    if jetlink[i][1] != load or not 0 < jetlink[i][0] - jetlink[i - 1][0] <= RECEIPT_STALE_NS:
      return model
  return f'jetlink:{load.sha256}'


def _model(row):
  # Rows saved before the driving model was recorded have seven fields. Only a recorded identity compares.
  return row[7] if len(row) > 7 and type(row[7]) is str and IDENTITY.fullmatch(row[7]) else None


def _jetlink_model(row):
  return row[7] if len(row) == 8 and type(row[7]) is str and JETLINK_IDENTITY.fullmatch(row[7]) else None


def big_family(row):
  return len(row) == 8 and (row[7] == 'big' or _jetlink_model(row) is not None)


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
  for row in rows:
    segment, start, end, speed, demand, _, flag = row[:7]
    if not band[0] <= speed < band[1] or any(start <= last and end >= first for first, last in held[segment]):
      continue
    if flag and affected(name, zone, speed, demand):
      support.add(segment)
  return len(support)


def _cells(rows, name, zone, *, remote=False):
  """Affected checks counted per one-minute segment, per recorded model and per stratum of one model.

  A stratum is one recorded driving model, speed band, speed-change class and steering demand. Braking,
  curves and highway cruising chatter differently, and drives mix them differently.
  """
  models = defaultdict(lambda: defaultdict(lambda: [0, 0]))
  strata = defaultdict(lambda: defaultdict(lambda: [0, 0]))
  for row in rows:
    segment, _, _, speed, demand, change, flag = row[:7]
    model = _jetlink_model(row) if remote else _model(row)
    if model is None or not affected(name, zone, speed, demand):
      continue
    mph = speed / .44704
    for cell in (models[model][segment], strata[model, int(mph >= 50) + int(mph >= 65), str(change), int(demand >= .175)][segment]):
      cell[0] += 1
      cell[1] += bool(flag)
  return models, strata


def _rate(segments):
  checks = sum(n for n, _ in segments.values())
  flags = sum(f for _, f in segments.values())
  rate = flags / checks
  # Checks inside one minute share road, wind and traffic. Use the minute as the unit, and
  # never claim more certainty than independent checks would give, even with no flags at all.
  spread = sum((f - rate * n) ** 2 for n, f in segments.values()) * len(segments) / (len(segments) - 1) / checks ** 2
  floor = (flags + .5) / (checks + 1)
  return checks, flags, rate, max(spread, floor * (1 - floor) / checks)


def _t95(df):
  """One-sided 95% Student t quantile (Cornish-Fisher; within .001 of the table for df >= 2). compare() has df >= 4."""
  z = Z
  return z + ((z ** 3 + z) / 4 + ((5 * z ** 5 + 16 * z ** 3 + 3 * z) / 96 + ((3 * z ** 7 + 19 * z ** 5 + 17 * z ** 3 - 15 * z) / 384
              + (79 * z ** 9 + 776 * z ** 7 + 1482 * z ** 5 - 1920 * z ** 3 - 945 * z) / 92160 / df) / df) / df) / df


def _rise(old, new, minutes, totals=None):
  """Mantel-Haenszel rise of the flag rate and its one-sided 95% lower bound, or None when too little compares.

  A cell votes with `minutes` one-minute segments on each side (and, given its model's check totals per side,
  STRATUM_SHARE of them); the voting cells together need MIN_MINUTES minutes on each side.
  """
  rise = weight = variance = spread = 0.
  used = set(), set()
  for key in sorted(old.keys() & new.keys()):
    if min(len(old[key]), len(new[key])) < minutes:
      continue
    n0, _, p0, v0 = _rate(old[key])
    n1, _, p1, v1 = _rate(new[key])
    if totals is not None and min(n0 / totals[0][key[0]], n1 / totals[1][key[0]]) < STRATUM_SHARE:
      continue  # A condition one drive barely drove is a few particular roads, not that drive's rate.
    w = n0 * n1 / (n0 + n1)
    rise += w * (p1 - p0)
    weight += w
    variance += w * w * (v0 + v1)
    # Welch-Satterthwaite: each side's variance comes from its minutes.
    spread += (w * w * v0) ** 2 / (len(old[key]) - 1) + (w * w * v1) ** 2 / (len(new[key]) - 1)
    used[0].update(old[key])
    used[1].update(new[key])
  if not weight or min(len(used[0]), len(used[1])) < MIN_MINUTES:
    return None
  return rise / weight, rise / weight - _t95(variance * variance / spread) * math.sqrt(variance) / weight


def _compare(before, after, name, zone, *, remote=False):
  """One predeclared comparison of a recorded model's flag rate before and with the trial (see the module notes).

  Checks never compare across driving models, so a complete model switch leaves nothing to compare and cannot
  veto a trial. A drop is never a veto, and a veto only ever restores the previous tune.
  """
  (models0, strata0), (models1, strata1) = _cells(before, name, zone, remote=remote), _cells(after, name, zone, remote=remote)
  shared = sorted(models0.keys() & models1.keys())
  whole = _rise(models0, models1, MIN_MINUTES)
  checks = tuple({model: sum(n for n, _ in side[model].values()) for model in shared} for side in (models0, models1))
  matched = _rise({k: v for k, v in strata0.items() if k[0] in shared}, {k: v for k, v in strata1.items() if k[0] in shared},
                  STRATUM_MINUTES, checks)
  if whole is None or matched is None:
    verdict = TOO_FEW_MINUTES
  elif whole[0] <= 0:
    verdict = NO_RISE
  elif matched[0] <= 0:
    verdict = NO_MATCHED_RISE
  else:
    verdict = VETO if min(whole[1], matched[1]) >= MARGIN else WITHIN_DRIVE_SPREAD
  # Galaxy shows these beside the verdict: once the whole-model test ran, count only the models it used, so the
  # rates shown are the ones it compared; with too few minutes, every recorded model both drives share.
  counted = shared if whole is None else [model for model in shared if min(len(models0[model]), len(models1[model])) >= MIN_MINUTES]
  totals = {}
  for side, models in (('before', models0), ('after', models1)):
    cells = [cell for model in counted for cell in models[model].values()]
    totals[f'{side}_checks'] = sum(n for n, _ in cells)
    totals[f'{side}_flags'] = sum(f for _, f in cells)
    totals[f'{side}_minutes'] = len({segment for model in counted for segment in models[model]})
  return {'policy': POLICY, **totals, 'rise': round(whole[0], 4) if whole else None, 'lower_bound': round(whole[1], 4) if whole else None,
          'matched_rise': round(matched[0], 4) if matched else None, 'matched_lower_bound': round(matched[1], 4) if matched else None,
          'margin': MARGIN, 'verdict': verdict, 'reject': verdict == VETO}


def compare(before, after, name, zone, *, include_jetlink=False):
  """Keep every supported original comparison. Never dilute a veto or mix backends.

  When the existing test lacks minutes, try the same two bounds on one independently supported
  Jetlink model. Pick by common exposure alone, before looking at any flag rates. No pooling of
  digests, repeated testing for a favorable verdict, or credit toward accepting a trial.
  """
  original = _compare(before, after, name, zone)
  if not include_jetlink or original['verdict'] != TOO_FEW_MINUTES:
    return original

  def remote_rows(rows):
    groups = defaultdict(list)
    for row in rows:
      identity = _jetlink_model(row)
      if identity is not None and affected(name, zone, row[3], row[4]):
        groups[identity].append(row)
    return groups

  prior, current = remote_rows(before), remote_rows(after)
  shared = prior.keys() & current.keys()
  if not shared:
    return original

  def minutes(identity):
    return min(len({row[0] for row in side[identity]}) for side in (prior, current))

  identity = min(shared, key=lambda key: (-minutes(key), key))
  result = _compare(prior[identity], current[identity], name, zone, remote=True)
  return dict(result, policy=JETLINK_POLICY)
