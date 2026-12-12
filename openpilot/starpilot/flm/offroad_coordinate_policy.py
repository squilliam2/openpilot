"""Symptom-bound candidates in the controller's existing 30-coordinate units."""

import math
from statistics import median

from openpilot.starpilot.flm.canonical_surface_adapter import NAMES, DEADBANDS, RAW_DOMAINS, WINDOWS
from openpilot.starpilot.flm.fast_tune import rate as tune_rate
from openpilot.starpilot.flm.offroad_surface import (
  HIGHWAY_MIDPOINT, HIGHWAY_WIDTH, LANE_BIAS, PREDICTOR_DELAY, SONATA_CALIBRATION, SONATA_EXTENSION, SONATA_EXTENSION_NAMES,
  SONATA_CENTER_NAMES, SONATA_CENTER_SPEEDS, SONATA_FRICTION_NAMES, SONATA_FRICTION_SPEEDS,
  SONATA_STEADY_CURVES, SONATA_RESPONSE_NAMES, SONATA_DELAY_NAMES,
  SONATA_TURN_CURVES, SONATA_TURN_NAMES, SONATA_TURN_PHASES, SONATA_TURN_SPEEDS, route_bounds, route_values,
)


def recorded_observation(bucket, direction, peak_score, speed_mps):
  """Put the pinned classifier's unlike score units on one severity scale.

  Turn/tracking scores are acceleration errors; chatter already uses ratios.
  These are the existing classifier thresholds, not new event acceptance
  limits. Classification, independent support and native checks are unchanged.
  """
  if (
    type(peak_score) not in (int, float) or not math.isfinite(peak_score) or peak_score < 0
    or type(speed_mps) not in (int, float) or not math.isfinite(speed_mps) or speed_mps < 0
  ):
    raise ValueError('Actual finite classifier score and speed required')
  from openpilot.starpilot.flm.offroad_stable_policy import (CURVE_SEVERITY_REFERENCE as CURVE, TURN_IN_SEVERITY_REFERENCE as TURN_IN,
                                                             UNWIND_SEVERITY_REFERENCE as UNWIND)
  scale = {
    'understeer': CURVE, 'oversteer': CURVE,
    'late_turn_in': TURN_IN, 'early_turn_in': TURN_IN,
    'unwind_too_slow': UNWIND, 'unwind_too_fast': UNWIND,
    'low_speed_unwillingness': 0.18,
  }.get(bucket, 1.0)
  return {'bucket': bucket, 'direction': direction, 'severity': peak_score / scale, 'speed_mps': speed_mps,
          'raw_peak_score': peak_score, 'score_scale': scale, 'severity_units': 'classifier_threshold_multiple'}


# On the Sonata, the turn-entry and curve-exit points by speed and the center response by speed own these
# feedforward effects. The older settings below scale the same feedforward in the same phase (turn-in boost is a
# uniform shift of all eight entry points; unwind taper of the exit points; the curvy trims, crawl boost and the two
# center tapers are speed-windowed copies), so one drive symptom used to step up to six of them at once and every copy
# spent the shared 25% feedforward room again (owner, Dec 11). Their saved values stay in use; Auto Learn no longer
# moves them on the Sonata. Friction thresholds, deadbands and the angle assist act on other terms and stay.
SONATA_SPEED_OWNED = frozenset((
  'turn_in_boost_left', 'turn_in_boost_right', 'crawl_turn_in_ff_boost_left', 'crawl_turn_in_ff_boost_right',
  'curvy_turn_in_trim_left', 'curvy_turn_in_trim_right', 'curvy_turn_in_trim_speed_min', 'curvy_turn_in_trim_speed_max',
  'unwind_taper_left', 'unwind_taper_right', 'curvy_unwind_floor_relief_left', 'curvy_unwind_floor_relief_right',
  'curvy_unwind_extra_reduction_left', 'curvy_unwind_extra_reduction_right', 'curvy_speed_min', 'curvy_speed_max',
  'center_taper_max', 'highway_center_taper_max',
  # The lane bias by speed owns the single lane bias the same way (Dec 11).
  LANE_BIAS,
))


def _symptom_steps(summary, previous, *, sonata=False):
  steps = _all_symptom_steps(summary, previous, sonata=sonata)
  return {name: step for name, step in steps.items() if name not in SONATA_SPEED_OWNED} if sonata else steps


def _all_symptom_steps(summary, previous, *, sonata=False):
  bucket, side = summary['bucket'], summary['direction']
  speed = summary.get('speed_mps')
  severity = summary['severity']
  if (
    type(speed) not in (int, float) or not math.isfinite(speed) or speed < 0
    or type(severity) not in (int, float) or not math.isfinite(severity) or severity <= 0
  ):
    return {}
  strength = tune_rate().vote_strength * min(severity, 1.2)
  steps = {}
  if sonata and (bucket in (PREDICTOR_DELAY, LANE_BIAS, *SONATA_DELAY_NAMES) or bucket in SONATA_EXTENSION):
    measured = summary.get('calibration_delta')
    if type(measured) in (float, int) and math.isfinite(measured) and measured:
      return {bucket: math.copysign(min(abs(measured), strength), measured)}
    return steps
  if sonata and bucket in ('center_chatter', 'center_wander'):
    from openpilot.starpilot.lateral.sonata_shaping import SONATA_CENTER_TAPER_SPEED, SONATA_CENTER_TAPER_SPEED_WIDTH
    distance = speed - (SONATA_CENTER_TAPER_SPEED + previous[HIGHWAY_MIDPOINT] * SONATA_CALIBRATION[HIGHWAY_MIDPOINT][0] * .44704)
    width = SONATA_CENTER_TAPER_SPEED_WIDTH + previous[HIGHWAY_WIDTH] * SONATA_CALIBRATION[HIGHWAY_WIDTH][0] * .44704
    if .5 * width <= abs(distance) <= 2.5 * width:
      midpoint_step = strength if bucket == 'center_wander' else -strength
      steps[HIGHWAY_MIDPOINT] = midpoint_step
      steps[HIGHWAY_WIDTH] = midpoint_step if distance > 0 else -midpoint_step
  if sonata and bucket in ('center_chatter', 'center_wander'):
    index = min(range(len(SONATA_CENTER_NAMES)), key=lambda i: abs(SONATA_CENTER_SPEEDS[i] - speed))
    steps[SONATA_CENTER_NAMES[index]] = strength if bucket == 'center_wander' else -strength
  if sonata and speed >= 60 * 0.44704 and bucket in ('center_chatter', 'center_wander', 'notchy_mid_curve'):
    index = min(range(len(SONATA_FRICTION_NAMES)), key=lambda i: abs(SONATA_FRICTION_SPEEDS[i + 1] - speed))
    steps[SONATA_FRICTION_NAMES[index]] = -strength if bucket == 'center_wander' else strength
  if bucket == 'center_chatter':
    steps['highway_center_taper_max' if speed >= 25 else 'center_taper_max'] = strength
    knots = (0, 5, 10, 15, 25)
    for index, name in enumerate(DEADBANDS):
      if (index == 0 and speed < knots[1] or index == 4 and speed > knots[3]
          or 0 < index < 4 and knots[index - 1] < speed < knots[index + 1]):
        steps[name] = strength
    return steps
  if bucket == 'center_wander':
    # The opposite of chatter: the car under-delivered slow corrections near center, so soften less.
    steps['highway_center_taper_max' if speed >= 25 else 'center_taper_max'] = -strength
    knots = (0, 5, 10, 15, 25)
    for index, name in enumerate(DEADBANDS):
      if (index == 0 and speed < knots[1] or index == 4 and speed > knots[3]
          or 0 < index < 4 and knots[index - 1] < speed < knots[index + 1]):
        steps[name] = -strength
    return steps
  if side not in ('left', 'right'):
    return steps
  if bucket in ('understeer', 'oversteer'):
    name = 'ff_gain_' + side
    if sonata:
      index = min(range(len(SONATA_TURN_SPEEDS)), key=lambda i: abs(SONATA_TURN_SPEEDS[i] - speed))
      name = SONATA_STEADY_CURVES[side][index]
    steps[name] = strength * (1 if bucket == 'understeer' else -1)
  if bucket in ('late_turn_in', 'early_turn_in', 'low_speed_unwillingness'):
    increase = 1 if bucket != 'early_turn_in' else -1
    steps['turn_in_threshold_reduction_' + side] = strength * increase
    steps['turn_in_boost_' + side] = strength * increase
    if sonata:
      index = min(range(len(SONATA_TURN_SPEEDS)), key=lambda i: abs(SONATA_TURN_SPEEDS[i] - speed))
      steps[SONATA_TURN_CURVES['entry', side][index]] = strength * increase
    if speed < 6:
      steps['crawl_turn_in_ff_boost_' + side] = strength * increase
      if bucket == 'low_speed_unwillingness':
        steps['low_speed_angle_assist_max_torque'] = strength
    steps['curvy_turn_in_trim_' + side] = -strength * increase
    if previous['curvy_turn_in_trim_' + side] > 0:
      _window_steps(steps, previous, 'curvy_turn_in_trim_speed', speed, -increase * strength)
  if bucket in ('unwind_too_slow', 'unwind_too_fast'):
    increase = 1 if bucket == 'unwind_too_slow' else -1
    if sonata:
      index = min(range(len(SONATA_TURN_SPEEDS)), key=lambda i: abs(SONATA_TURN_SPEEDS[i] - speed))
      steps[SONATA_TURN_CURVES['exit', side][index]] = strength * increase
    if speed >= 23.2:
      steps['unwind_threshold_increase_' + side] = strength * increase
    for prefix in ('unwind_taper', 'curvy_unwind_floor_relief', 'curvy_unwind_extra_reduction'):
      steps[prefix + '_' + side] = strength * increase
    if previous['curvy_unwind_floor_relief_' + side] > 0 or previous['curvy_unwind_extra_reduction_' + side] > 0:
      _window_steps(steps, previous, 'curvy_speed', speed, increase * strength)
  return steps


def _window_steps(steps, previous, prefix, speed, expansion):
  originals = {name: value for name, value, _ in RAW_DOMAINS}
  edges = {edge: originals[prefix + '_' + edge] * (1 + previous[prefix + '_' + edge]) for edge in ('min', 'max')}
  edge = min(edges, key=lambda key: abs(speed - edges[key]))
  if abs(speed - edges[edge]) <= 3:
    steps[prefix + '_' + edge] = expansion * (-1 if edge == 'min' else 1)


# Sonata controller side-effect offsets, from the closed-loop study on the identified Sonata Hybrid plant
# (closed-loop study in SONATA.md: every coordinate moved alone across 7 speeds x straight/left/right/S roads; an offset is
# kept only if moving both together was re-simulated and removed >=40% of the harm while keeping >=70% of
# the intended benefit). name -> primary direction -> (offset coordinate, signed offset per unit of primary step size).
SONATA_OFFSETS: dict[str, dict[str, tuple[str, float]]] = {
  # Raising left feedforward over-drives left curve entry; cutting left turn-in boost 1:1 removed 69 % of the harm.
  'ff_gain_left': {'+': ('turn_in_boost_left', -1.0)},
  # Lowering right feedforward / right turn-in boost loosens S-bend exits into left curves; cutting left
  # turn-in boost 1:1 removed 55-57 % of that harm and kept all of the intended benefit.
  'ff_gain_right': {'-': ('turn_in_boost_left', -1.0)},
  'turn_in_boost_right': {'-': ('turn_in_boost_left', -1.0)},
}


def offsets_for(scope):
  """Offsets apply only to chains of the controller they were derived for."""
  return SONATA_OFFSETS if getattr(scope, 'controller_mode', None) == 'sonata' else None


def coordinate_candidates(observations, previous, *, offsets=None, sonata=False):
  """Freeze one-coordinate alternatives from at least three original windows.

  Deadbands/assist remain physical-normalized coordinates, and speed-window
  steps remain relative coordinates. Only the actual replay hooks convert them
  to vehicle degrees/torque/m/s and enforce the unchanged original hard limits.
  """
  previous = route_values(previous)
  current_rate = tune_rate()
  max_step, min_windows = current_rate.route_step, current_rate.min_windows
  votes = {}
  symptoms = {}
  transition_sides = {}
  for window, summary in observations:
    for name, step in _symptom_steps(summary, previous, sonata=sonata).items():
      votes.setdefault(name, {}).setdefault(window, []).append(step)
      symptoms.setdefault(name, set()).add((summary['bucket'], summary['direction']))
      if name in (HIGHWAY_MIDPOINT, HIGHWAY_WIDTH):
        from openpilot.starpilot.lateral.sonata_shaping import SONATA_CENTER_TAPER_SPEED
        midpoint = SONATA_CENTER_TAPER_SPEED + previous[HIGHWAY_MIDPOINT] * SONATA_CALIBRATION[HIGHWAY_MIDPOINT][0] * .44704
        transition_sides.setdefault(name, {}).setdefault(window, set()).add(summary['speed_mps'] > midpoint)
  candidates = []
  if sonata and any(name in votes for name in SONATA_DELAY_NAMES):
    votes.pop(PREDICTOR_DELAY, None)
  for name in ((*SONATA_CALIBRATION, *SONATA_RESPONSE_NAMES, *SONATA_TURN_NAMES, *SONATA_EXTENSION_NAMES, *SONATA_CENTER_NAMES, *SONATA_FRICTION_NAMES, *NAMES)
               if sonata else NAMES):
    windows = votes.get(name, {})
    all_steps = [step for steps in windows.values() for step in steps]
    if len(windows) < min_windows or not all_steps or min(all_steps) * max(all_steps) <= 0:
      continue
    if name in transition_sides:
      sides = transition_sides[name]
      # A speed-window knob needs distinct evidence on both sides of its transition.
      if not any(a != b and True in sides[a] and False in sides[b] for a in sides for b in sides):
        continue
    step = median(median(steps) for steps in windows.values())
    low, high = route_bounds(name)
    if name in SONATA_DELAY_NAMES:
      low, high = max(low, -.25 - previous[PREDICTOR_DELAY]), min(high, .25 - previous[PREDICTOR_DELAY])
    elif name == PREDICTOR_DELAY:
      low = max(low, -.25 - min(previous[point] for point in SONATA_DELAY_NAMES))
      high = min(high, .25 - max(previous[point] for point in SONATA_DELAY_NAMES))
    target = round(max(low, min(high, previous[name] + max(-max_step, min(max_step, step)))), 12)
    if target == previous[name]:
      continue
    changed = dict(previous, **{name: target})
    applied_offsets = {}
    rule = (offsets or {}).get(name, {}).get('+' if target > previous[name] else '-')
    if rule is not None and sonata and rule[0] in SONATA_SPEED_OWNED:
      rule = None
    if rule is not None and rule[0] not in votes:  # a coordinate with its own evidence in this drive follows that evidence
      other, ratio = rule
      other_low, other_high = route_bounds(other)
      # The ratio carries the offset's own direction (as verified in the study): scale by the step's size only.
      step_other = max(-max_step, min(max_step, ratio * abs(target - previous[name])))
      other_target = round(max(other_low, min(other_high, previous[other] + step_other)), 12)
      if other_target != previous[other]:
        changed[other] = other_target
        applied_offsets[other] = other_target - previous[other]
    speed_coordinate = (name in SONATA_CENTER_NAMES or name in SONATA_FRICTION_NAMES or name in SONATA_CALIBRATION
                        or name in SONATA_TURN_PHASES or name in SONATA_EXTENSION or name in SONATA_RESPONSE_NAMES)
    candidates.append({
      **({'offsets': applied_offsets} if applied_offsets else {}),
      'values': changed,
      'parameter': 'stable:' + name,
      'delta': target - previous[name],
      'policy': ('original_stable_recommended_bounded_route_v1' if speed_coordinate or not current_rate.fast
                 else 'fast_auto_tune_bounded_route_v1'),
      'coordinate_policy': 'sonata_speed_response_v1' if speed_coordinate else 'symptom_bound_all30_v1',
      'original_windows': sorted(windows),
      'symptoms': [list(row) for row in sorted(symptoms[name])],
      'coordinate_units': (
        'relative_speed_window' if name in WINDOWS else
        'physical_normalized' if name in DEADBANDS or name == 'low_speed_angle_assist_max_torque' else 'amplitude'
      ),
    })
  return candidates


def angle_coordinate_candidates(estimate, windows, previous, *, side, phase):
  """Extend an identified PID angle symptom to its actual supported hooks.

  Use the existing angle gain/lag/chatter decision, not acceleration thresholds
  or an invented PID friction model. Each vote represents one source window
  in that estimate; automatic use still needs independent and native checks.
  """
  from openpilot.starpilot.flm.offroad_tracking import TrackingEstimate, suggest, route_side
  from openpilot.starpilot.flm.pid_stages import SUPPORTED

  if type(estimate) is not TrackingEstimate or estimate.domain != 'steering_angle':
    return []
  if tuple(w.identity for w in windows) != estimate.windows or any(w.domain != 'steering_angle' for w in windows):
    raise ValueError('The original PID estimate windows are required')
  # Only identify the existing symptom here. A capped primary knob must not
  # hide other useful hooks; all recipe targets below use the actual prior.
  primary = suggest(estimate, dict.fromkeys(previous, 0.0), side=side, phase=phase)
  if primary is None:
    return []
  bucket = {'center': 'center_chatter', 'turn_in': 'late_turn_in', 'unwind': 'unwind_too_slow'}.get(phase)
  if phase == 'steady':
    bucket = 'understeer' if primary['delta'] > 0 else 'oversteer'
  observations = []
  for window in windows:
    speed = sum(p.speed_mps for p in window.points) / len(window.points)
    row = {'bucket': bucket, 'direction': route_side(estimate.domain, side), 'severity': 1.0, 'speed_mps': speed}
    observations.append((window.identity, row))
    if phase == 'turn_in' and estimate.gain_interval[1] < .98 and speed < 6:
      # Existing identified lag plus deficient crawl-speed angle response.
      # No new score threshold; each source window still counts only once.
      observations.append((window.identity, dict(row, bucket='low_speed_unwillingness')))
  result = []
  # PID has no five-point friction curve. Expand the explicit 30-coordinate
  # prior with only those inapplicable zero fields for the shared recipe code.
  for candidate in coordinate_candidates(observations, route_values(previous, legacy_allowed=True)):
    if candidate['parameter'].removeprefix('stable:') in SUPPORTED:
      result.append(dict(candidate, policy='observed_angle_tracking_v1', coordinate_policy='angle_tracking_supported26_v1',
                         evidence_domain='steering_angle'))
  return result


def tracking_coordinate_candidates(estimate, windows, previous, *, side, phase):
  """Offer the applicable hooks for an already identified tracking symptom.

  Small repeated center oscillations can be identified below the separate
  absolute-angle chatter classifier's threshold. Use the existing estimate's
  residual/reversal checks, and each original window's speed, for deadbands.
  This supplies alternatives, never a physical normalizer or save permission.
  """
  from openpilot.starpilot.flm.offroad_tracking import TrackingEstimate, suggest

  if type(estimate) is not TrackingEstimate:
    return []
  if estimate.domain == 'steering_angle':
    return angle_coordinate_candidates(estimate, windows, previous, side=side, phase=phase)
  if estimate.domain != 'lateral_acceleration' or phase != 'center':
    return []
  if tuple(w.identity for w in windows) != estimate.windows or any(w.domain != estimate.domain for w in windows):
    raise ValueError('The original acceleration estimate windows are required')
  if suggest(estimate, dict.fromkeys(previous, 0.), side=side, phase=phase) is None:
    return []
  observations = [(w.identity, {'bucket': 'center_chatter', 'direction': 'center', 'severity': 1.,
                               'speed_mps': sum(p.speed_mps for p in w.points) / len(w.points)}) for w in windows]
  return [dict(candidate, policy='observed_center_tracking_v1', coordinate_policy='acceleration_center_deadbands_v1',
               evidence_domain=estimate.domain)
          for candidate in coordinate_candidates(observations, route_values(previous, legacy_allowed=True))
          if candidate['parameter'].removeprefix('stable:') in DEADBANDS]
