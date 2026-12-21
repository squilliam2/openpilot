"""Offroad evidence only. These speed ranges never change the steering command or the stored tune."""

from bisect import bisect_right
import math

# Keep the owner's 40 mph cruising range separate from slower roads and highway miles.
# Include all speeds, including both ends of the supported speed range.
SPEED_EDGES = tuple(mph * .44704 for mph in (20, 35, 45, 60, 80))
TAPERS = ('center_taper_max', 'highway_center_taper_max')
# Ignore the vanishing tails of the two sigmoids below 1% of the setting's full effect.
MIN_WEIGHT = .01


def taper_weights(name):
  from openpilot.starpilot.flm import torque_surface as m

  if name == 'center_taper_max':
    return (m._gm_IONIQ_6_CENTER_TAPER_SPEED, m._gm_IONIQ_6_CENTER_TAPER_SPEED_WIDTH,
            m._gm_IONIQ_6_CENTER_TAPER_LAT, m._gm_IONIQ_6_CENTER_TAPER_LAT_WIDTH)
  if name == 'highway_center_taper_max':
    return (m._gm_IONIQ_6_HIGHWAY_CENTER_TAPER_SPEED, m._gm_IONIQ_6_HIGHWAY_CENTER_TAPER_SPEED_WIDTH,
            m._gm_IONIQ_6_HIGHWAY_CENTER_TAPER_LAT, m._gm_IONIQ_6_HIGHWAY_CENTER_TAPER_LAT_WIDTH)
  raise ValueError('Expected a center taper')


def taper_start(name):
  speed, width, _, _ = taper_weights(name)
  return max(0., speed + width * math.log(MIN_WEIGHT / (1 - MIN_WEIGHT)))


def affected(name, zone, speed, demand):
  """Use the same speed and demand weights as RouteSurfaceEffects._scale for taper evidence."""
  if not zone[0] <= speed < zone[1]:
    return False
  if name not in TAPERS:
    return True
  from openpilot.starpilot.flm.torque_surface import _gm__sigmoid as sigmoid

  midpoint, width, lat, lat_width = taper_weights(name)
  return sigmoid(None, (speed - midpoint) / width) * sigmoid(None, (lat - abs(demand)) / lat_width) >= MIN_WEIGHT


def speeds(proof, field, name, zone, model=None):
  samples = proof.get(field + '_speeds', ())
  identities = proof.get(field + '_models', [None] * len(samples))
  # Earlier immutable trials only stored speeds. Never invent missing demand or model data.
  demands = proof.get(field + '_demands', [None] * len(samples))
  return [v for v, demand, identity in zip(samples, demands, identities, strict=True)
          if (model is None or model == identity) and zone[0] <= v < zone[1]
          and (demand is None or affected(name, zone, v, demand))]


def event_models(report, values, name, zone, *, motion):
  """Only models that observed a symptom in this setting's actual response range."""
  field = 'center_motion' if motion else 'center_wander'
  return sorted({identity for proof in report.get('observed_profile_reports', ())
                 if not proof.get('unknown_recorded_tune') and proof.get('source_baseline') == values
                 for identity in set(proof.get(field + '_models', ()))
                 if identity and speeds(proof, field, name, zone, identity)})


def counts(report, values, name, zone, *, motion=False, model=None):
  """Independent events and eligible windows by speed. Missing sensors supply no quiet exposure."""
  rows = [[0, 0] for _ in range(len(SPEED_EDGES) + 1)]
  for proof in report.get('observed_profile_reports', ()):
    if proof.get('unknown_recorded_tune') or proof.get('source_baseline') != values:
      continue
    exposure = speeds(proof, 'center_motion_checked' if motion else 'center_run', name, zone, model)
    if motion and not exposure:
      continue
    for v in exposure:
      rows[bisect_right(SPEED_EDGES, v)][1] += 1
    for v in speeds(proof, 'center_motion' if motion else 'center_wander', name, zone, model):
      rows[bisect_right(SPEED_EDGES, v)][0] += 1
  return rows


def event_band(report, values, name, zone, *, motion):
  """Choose an input speed band for replay. Keep the outcome over the full affected range."""
  rows = counts(report, values, name, zone, motion=motion)
  return max((i for i, (events, windows) in enumerate(rows) if events and windows), key=rows.__getitem__, default=None)


def band_zone(zone, band):
  edges = (0., *SPEED_EDGES, math.inf)
  return max(zone[0], edges[band]), min(zone[1], edges[band + 1])


def combined(rows):
  return tuple(map(sum, zip(*rows, strict=True)))


def accumulate(previous, current):
  result = []
  for old, new in zip(previous, current, strict=True):
    if type(old) is not list or len(old) != 2 or any(type(x) is not int or x < 0 for x in old):
      raise ValueError('Invalid previous straight counts')
    result.append([a + b for a, b in zip(old, new, strict=True)])
  return result


def compare(before, after, reduced):
  """Never let quiet miles elsewhere substitute for the roads that prompted the trial."""
  old, new = [], []
  missing = False
  for (events, windows), (seen, exposure) in zip(before, after, strict=True):
    if not events:
      # A newly affected range has no measured improvement to credit.
      if seen:
        if windows and exposure:
          return 'worse'
        missing = True
      continue
    if not exposure or not windows:
      missing = True
      continue
    if seen * windows > events * exposure:
      return 'worse'
    old.append([events, windows])
    new.append([seen, exposure])
  if missing or not old:
    return 'pending'
  start, end = combined(old), combined(new)
  clear = reduced(start, end)
  if clear is False and end[0] * start[1] >= start[0] * end[1]:
    return 'worse'
  # Standardize to the original speed mix. A long easy highway drive cannot
  # meet the half-rate requirement by diluting a still noisy daily commute.
  expected = sum(seen * windows / exposure for (_, windows), (seen, exposure) in zip(old, new, strict=True))
  if clear and expected <= .5 * start[0]:
    return 'improved'
  return 'pending'
