"""Source-bound provisional symptoms; these spans never supply native roles."""
from bisect import bisect_left, bisect_right
import hashlib
from statistics import median

from openpilot.starpilot.flm.offroad_surface import current_revision, ROUTE_NAMES


def sonata_center_sources(windows, timeline, metadata_for):
  """Advisory straights only. Keep the saved tune fixed while live torque estimates vary.

  Never provide native fit windows. Require actual controller observations throughout each
  span, including both ends. A limited tick must agree with the recorded setup
  but cannot establish coverage or bridge a gap in unrestricted observations.
  """
  from openpilot.starpilot.flm.offroad_processor import _control_source_current, near_straight, sonata_recorded_baseline

  times = tuple(stamp for stamp, _ in timeline)
  result = {}
  for window in windows:
    if window.domain != 'lateral_acceleration' or not near_straight(window):
      continue
    start, end = window.points[0].mono_ns, window.points[-1].mono_ns
    previous, setup = start, None
    for stamp, control in timeline[bisect_left(times, start):bisect_right(times, end)]:
      if control is None:
        continue
      if (stamp - previous > 200_000_000 or control.controller_mode != 'sonata' or
          not _control_source_current(control, stamp)):
        break
      if not control.limited:
        previous = stamp
      metadata = metadata_for(control, window.domain)
      fixed = sonata_recorded_baseline(control, metadata['baseline_values'])
      if (not fixed or not metadata['route_scope'] or not current_revision(metadata['route_revision'])
          or control.route_applied_coordinates != metadata['route_values']
          or tuple(k for k, _ in metadata['route_values']) != ROUTE_NAMES):
        break
      # Same immutable torque fields as original_context_receipts. The live factor,
      # offset, friction and derived PID limits are not fixed controller settings.
      metadata['baseline_values'] = fixed
      if setup is not None and setup != metadata:
        break
      setup = metadata
    else:
      if setup is not None and end - previous <= 200_000_000:
        result[window.identity] = setup
  return result


def observed_sources(windows, timeline, metadata_for):
  from openpilot.starpilot.flm.offroad_processor import _control_source_current

  times = tuple(stamp for stamp, _ in timeline)
  groups = {}
  for window in windows:
    start, end = window.points[0].mono_ns, window.points[-1].mono_ns
    rows = timeline[bisect_left(times, start):bisect_right(times, end)]
    known = [(stamp, control) for stamp, control in rows if control is not None]
    # Use actual source bookends, never synthesize metadata at missing ticks.
    # The complete continuous reader still owns every automatic/native role.
    if not known or known[0][0] - start > 200_000_000 or end - known[-1][0] > 200_000_000:
      continue
    context, baselines = None, {}
    for stamp, control in known:
      if not _control_source_current(control, stamp):
        break
      metadata = metadata_for(control, window.domain)
      values = metadata.pop('route_values')
      revision = metadata.pop('route_revision')
      if not current_revision(revision) or tuple(name for name, _ in values) != ROUTE_NAMES or context is not None and context != metadata:
        break
      context = metadata
      for name, value in values:
        baselines.setdefault(name, set()).add(value)
    else:
      key = hashlib.sha256(repr(context).encode()).hexdigest()
      group = groups.setdefault(key, {'metadata': context, 'windows': [], 'coordinate_baselines': {}, 'missing_metadata_rows': 0})
      group['windows'].append({
        'identity': window.identity, 'route': window.points[0].route, 'segment': window.points[0].segment,
        'start_ns': start, 'end_ns': end, 'original_metadata_bookends_ns': (known[0][0], known[-1][0]),
      })
      group['missing_metadata_rows'] += len(rows) - len(known)
      for name, values in baselines.items():
        group['coordinate_baselines'].setdefault(name, set()).update(values)
  for group in groups.values():
    group['coordinate_baselines'] = {name: next(iter(values)) for name, values in group['coordinate_baselines'].items() if len(values) == 1}
  return list(groups.values())


def merge_sources(sources):
  """Pool segments with the same recorded setup, preserving unknown coordinates."""
  groups = {}
  for source in sources:
    key = hashlib.sha256(repr(source['metadata']).encode()).hexdigest()
    if key not in groups:
      groups[key] = dict(source, windows=list(source['windows']), coordinate_baselines=dict(source['coordinate_baselines']))
      continue
    group = groups[key]
    if {window['identity'] for window in group['windows']} & {window['identity'] for window in source['windows']}:
      raise ValueError('Original advisory windows cannot be counted twice')
    windows, coordinates = group['windows'], group['coordinate_baselines']
    if not isinstance(windows, list) or not isinstance(coordinates, dict):
      raise ValueError('Invalid advisory source group')
    windows.extend(source['windows'])
    group['missing_metadata_rows'] += source['missing_metadata_rows']
    group['coordinate_baselines'] = {
      name: value for name, value in coordinates.items() if source['coordinate_baselines'].get(name) == value
    }
  return list(groups.values())


def curve_candidates(profiles, previous):
  """Keep the original policy's curve steps only at observed speed points."""
  from openpilot.starpilot.flm.offroad_surface import CURVE_NAMES, CURVE_SPEEDS, route_bounds
  from openpilot.starpilot.flm.offroad_store import MAX_ROUTE_STEP

  votes, symptoms = {}, {}
  # The under-delivery profile would increase center response. Do not apply
  # that step through any knot also controlling a corroborated overshoot.
  veto = set()
  for proposed, observations in profiles:
    for _, observation in observations:
      if observation.get('overcorrection'):
        speed = observation['speed_mps']
        veto.update(name for i, name in enumerate(CURVE_NAMES)
                    if (i == 0 or CURVE_SPEEDS[i - 1] < speed) and (i == len(CURVE_NAMES) - 1 or speed < CURVE_SPEEDS[i + 1]))
    if proposed is None:
      continue
    for index, name in enumerate(CURVE_NAMES):
      delta = proposed['values'][name] - previous[name]
      if not delta:
        continue
      for window, observation in observations:
        bucket, speed = observation['bucket'], observation['speed_mps']
        # A tracked weave never supports the weakened-response profile's negative threshold.
        if observation.get('overcorrection'):
          continue
        if (delta > 0 and bucket not in ('center_chatter', 'notchy_mid_curve')
            or delta < 0 and bucket not in ('low_speed_unwillingness', 'center_wander')):
          continue
        supported = (
          index == 0 and speed < CURVE_SPEEDS[1] or index == 4 and speed > CURVE_SPEEDS[3]
          or 0 < index < 4 and CURVE_SPEEDS[index - 1] < speed < CURVE_SPEEDS[index + 1]
        )
        if supported:
          votes.setdefault(name, {}).setdefault(window, []).append(delta)
          symptoms.setdefault(name, set()).add((bucket, observation['direction']))
  candidates = []
  for name, windows in votes.items():
    if name in veto:
      continue
    steps = [value for values in windows.values() for value in values]
    from openpilot.starpilot.flm.fast_tune import rate as tune_rate
    if len(windows) < tune_rate().min_windows or min(steps) * max(steps) <= 0:
      continue
    delta = median(median(values) for values in windows.values())
    target = round(previous[name] + delta, 12)
    low, high = route_bounds(name)
    if not low <= target <= high or not 1e-12 < abs(target - previous[name]) <= MAX_ROUTE_STEP + 1e-12:
      continue
    candidates.append({
      'parameter': 'stable:' + name, 'delta': target - previous[name], 'values': dict(previous, **{name: target}),
      'original_windows': sorted(windows), 'symptoms': [list(row) for row in sorted(symptoms[name])],
      'coordinate_policy': 'observed_original_threshold_curve_v1', 'automatic_application_allowed': False,
    })
  return candidates
