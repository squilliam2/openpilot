"""Versioned automatic route effects relative to the selected native baseline.

Legacy/manual surfaces keep their existing composition. Here relative FF and
transition knobs act on actual native FF. Original phase/speed shapes,
per-coordinate bounds, sign and 25% stage envelopes remain authoritative.
"""

from bisect import bisect_right
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import math
import re
from openpilot.starpilot.flm.canonical_surface_adapter import CanonicalSurfaceEffects, MANIFEST_SHA256, NAMES

LEGACY_REVISION = 'route-reference-relative-v2'
REVISION = 'route-reference-relative-v3'
SONATA_REVISION = 'route-sonata-speed-v1'
SONATA_CALIBRATION_REVISION = 'route-sonata-calibration-v1'
SONATA_TURN_REVISION = 'route-sonata-turn-speed-v1'
SONATA_RESPONSE_REVISION = 'route-sonata-response-v1'
CURVE_NAMES = ('friction_threshold_crawl', 'friction_threshold_low', 'friction_threshold_mid', 'friction_threshold_fast', 'friction_threshold_highway')
CURVE_SPEEDS = (0.0, 5.0, 10.0, 15.0, 25.0)
BASE_ROUTE_NAMES = NAMES + CURVE_NAMES
SONATA_FRICTION_NAMES = ('friction_threshold_65_mph', 'friction_threshold_90_mph')
SONATA_FRICTION_SPEEDS = (CURVE_SPEEDS[-1], 65 * 0.44704, 90 * 0.44704)
SONATA_CENTER_MPH = (1, 3, 5, 8, 10, 15, 20, 25, 35, 40, 45, 55, 65, 75, 85, 90)
SONATA_CENTER_SPEEDS = tuple(speed * 0.44704 for speed in SONATA_CENTER_MPH)
SONATA_CENTER_NAMES = tuple(f'center_response_{speed}_mph' for speed in SONATA_CENTER_MPH)
SONATA_SPEED_NAMES = SONATA_FRICTION_NAMES + SONATA_CENTER_NAMES
THRESHOLD_NAMES = CURVE_NAMES + SONATA_FRICTION_NAMES
SONATA_SPEED_ROUTE_NAMES = BASE_ROUTE_NAMES + SONATA_SPEED_NAMES
PREDICTOR_DELAY = 'sonata_predictor_delay'
LANE_BIAS = 'sonata_lane_bias'
HIGHWAY_MIDPOINT = 'sonata_highway_midpoint'
HIGHWAY_WIDTH = 'sonata_highway_width'
# Physical display units per normalized coordinate. All four have an exact zero baseline.
SONATA_CALIBRATION = {
  PREDICTOR_DELAY: (200.0, 'ms'),
  LANE_BIAS: (40.0, 'cm'),
  HIGHWAY_MIDPOINT: (32.0, 'mph'),
  HIGHWAY_WIDTH: (12.0, 'mph'),
}
SONATA_CALIBRATION_ROUTE_NAMES = SONATA_SPEED_ROUTE_NAMES + tuple(SONATA_CALIBRATION)
SONATA_TURN_MPH = (1, 5, 10, 20, 35, 50, 65, 90)
SONATA_TURN_SPEEDS = tuple(speed * 0.44704 for speed in SONATA_TURN_MPH)
SONATA_TURN_CURVES = {
  (phase, side): tuple(f'sonata_{phase}_{side}_{speed}_mph' for speed in SONATA_TURN_MPH)
  for phase in ('entry', 'exit') for side in ('left', 'right')
}
SONATA_TURN_PHASES = {name: (phase, side) for (phase, side), curve in SONATA_TURN_CURVES.items() for name in curve}
SONATA_TURN_NAMES = tuple(SONATA_TURN_PHASES)
SONATA_TURN_LIMIT = 0.06
SONATA_TURN_ROUTE_NAMES = SONATA_CALIBRATION_ROUTE_NAMES + SONATA_TURN_NAMES
# Sonata-only extensions (owner, Dec 11). Each scales or offsets an existing controller term and is exactly neutral at
# zero: road tilt compensation, lane changes, the integral release on curve exit, longitudinal-acceleration coupling,
# curve lead, lane bias and integral gain by speed. Physical display units per normalized coordinate.
SONATA_EXTENSION_REVISION = 'route-sonata-extension-v1'
ROLL_GAIN = 'sonata_roll_gain'
LANE_CHANGE_GAIN = 'sonata_lane_change_gain'
UNWIND_RELEASE = 'sonata_unwind_release'
ACCEL_COUPLING = 'sonata_accel_coupling'
SONATA_LEAD_MPH = (20, 35, 50, 65, 80)
SONATA_LEAD_SPEEDS = tuple(speed * 0.44704 for speed in SONATA_LEAD_MPH)
SONATA_LEAD_NAMES = tuple(f'sonata_curve_lead_{speed}_mph' for speed in SONATA_LEAD_MPH)
SONATA_LANE_BIAS_MPH = (25, 45, 65, 80)
SONATA_LANE_BIAS_SPEEDS = tuple(speed * 0.44704 for speed in SONATA_LANE_BIAS_MPH)
SONATA_LANE_BIAS_NAMES = tuple(f'sonata_lane_bias_{speed}_mph' for speed in SONATA_LANE_BIAS_MPH)
SONATA_INTEGRAL_MPH = (10, 25, 45, 65, 80)
SONATA_INTEGRAL_SPEEDS = tuple(speed * 0.44704 for speed in SONATA_INTEGRAL_MPH)
SONATA_INTEGRAL_NAMES = tuple(f'sonata_integral_{speed}_mph' for speed in SONATA_INTEGRAL_MPH)
SONATA_EXTENSION = {
  ROLL_GAIN: (100.0, '%'),
  LANE_CHANGE_GAIN: (100.0, '%'),
  UNWIND_RELEASE: (200.0, '%'),
  ACCEL_COUPLING: (40.0, '%/(m/s²)'),
  **dict.fromkeys(SONATA_LEAD_NAMES, (200.0, 'ms')),
  **dict.fromkeys(SONATA_LANE_BIAS_NAMES, (40.0, 'cm')),
  **dict.fromkeys(SONATA_INTEGRAL_NAMES, (200.0, '%')),
}
SONATA_EXTENSION_NAMES = tuple(SONATA_EXTENSION)
SONATA_EXTENSION_ROUTE_NAMES = SONATA_TURN_ROUTE_NAMES + SONATA_EXTENSION_NAMES
SONATA_STEADY_MPH = SONATA_TURN_MPH
SONATA_STEADY_CURVES = {
  side: tuple(f'sonata_steady_{side}_{speed}_mph' for speed in SONATA_STEADY_MPH)
  for side in ('left', 'right')
}
SONATA_STEADY_SIDES = {name: side for side, curve in SONATA_STEADY_CURVES.items() for name in curve}
SONATA_STEADY_NAMES = tuple(SONATA_STEADY_SIDES)
SONATA_STEADY_LIMIT = .06
SONATA_DELAY_MPH = (10, 15, 20)
SONATA_DELAY_SPEEDS = tuple(speed * .44704 for speed in SONATA_DELAY_MPH)
SONATA_DELAY_NAMES = tuple(f'sonata_delay_{speed}_mph' for speed in SONATA_DELAY_MPH)
SONATA_DELAY_SCALE = 200.
SONATA_DELAY_LIMIT = .1
SONATA_UNITS = SONATA_CALIBRATION | SONATA_EXTENSION | dict.fromkeys(SONATA_DELAY_NAMES, (SONATA_DELAY_SCALE, 'ms'))
SONATA_RESPONSE_NAMES = SONATA_STEADY_NAMES + SONATA_DELAY_NAMES
ROUTE_NAMES = SONATA_EXTENSION_ROUTE_NAMES + SONATA_RESPONSE_NAMES
ROUTE_FIELD_SETS = (BASE_ROUTE_NAMES, SONATA_SPEED_ROUTE_NAMES, SONATA_CALIBRATION_ROUTE_NAMES, SONATA_TURN_ROUTE_NAMES,
                    SONATA_EXTENSION_ROUTE_NAMES, ROUTE_NAMES)


def timing_weights(speed):
  """Keep local EPS delay and curve lead disjoint across the predictor handoff."""
  from openpilot.starpilot.lateral.sonata_shaping import predictor_weight
  weight = predictor_weight(speed)
  # Do not extrapolate the first timing trim into crawl-speed steering.
  delay = min(1.0, max(0.0, (weight - .02) / .005), max(0.0, (speed / .44704 - 8.5) / 1.5))
  lead = min(1.0, max(0.0, (.02 - weight) / .01))
  return delay * delay * (3 - 2 * delay), lead * lead * (3 - 2 * lead)


def steady_curve_weight(setpoint, jerk):
  """Fade in after center corrections end and out before entry or unwind."""
  demand = min(1.0, max(0.0, (abs(setpoint) - .35) / .15))
  stable = min(1.0, max(0.0, (.18 - abs(jerk)) / .10))
  return demand * demand * (3 - 2 * demand) * stable * stable * (3 - 2 * stable)


def compact_route_values(values):
  """Omit neutral fields added by newer route profiles without dropping saved settings."""
  for fields in ROUTE_FIELD_SETS:
    if not any(values.get(name, 0.0) for name in ROUTE_NAMES[len(fields):]):
      return {name: values[name] for name in fields}
  raise ValueError('Unknown saved route coordinates')


def interpolate_curve(speed, knots, values):
  index = bisect_right(knots, speed)
  if index == 0:
    return values[0]
  if index == len(knots):
    return values[-1]
  weight = (speed - knots[index - 1]) / (knots[index] - knots[index - 1])
  return values[index - 1] * (1.0 - weight) + values[index] * weight


LEGACY_MANIFEST_SHA256 = hashlib.sha256((MANIFEST_SHA256 + ':' + LEGACY_REVISION).encode()).hexdigest()
ROUTE_MANIFEST_SHA256 = hashlib.sha256(
  repr((MANIFEST_SHA256, REVISION, CURVE_NAMES, CURVE_SPEEDS, 'fraction_of_actual_selected_threshold', (-0.25, 0.25))).encode()
).hexdigest()


def revision_for_manual(manual):
  if manual is None or not manual.locked:
    return REVISION
  mask = sum(1 << ROUTE_NAMES.index(name) for name in manual.locked)
  return f'route-coordinate-locks-v1-{"r" if manual.compatibility else "c"}-{mask:09x}'


def revision_locks(revision):
  if revision in (REVISION, SONATA_REVISION, SONATA_CALIBRATION_REVISION, SONATA_TURN_REVISION, SONATA_EXTENSION_REVISION, SONATA_RESPONSE_REVISION):
    return (), False
  matched = re.fullmatch(r'route-coordinate-locks-v1-([cr])-([0-9a-f]{9})', revision) if type(revision) is str else None
  if matched is None or not 0 < int(matched[2], 16) < 1 << len(BASE_ROUTE_NAMES):
    raise ValueError('Unknown route coordinate-lock revision')
  names = tuple(name for i, name in enumerate(ROUTE_NAMES) if int(matched[2], 16) & (1 << i))
  if matched[1] == 'c' and any(name not in NAMES for name in names):
    raise ValueError('Canonical manual settings have thirty coordinates')
  return names, matched[1] == 'c'


def current_revision(revision):
  try:
    revision_locks(revision)
    return True
  except ValueError:
    return False


def route_bounds(name):
  if name in SONATA_STEADY_SIDES:
    return -SONATA_STEADY_LIMIT, SONATA_STEADY_LIMIT
  if name in SONATA_DELAY_NAMES:
    return -SONATA_DELAY_LIMIT, SONATA_DELAY_LIMIT
  if name in SONATA_TURN_PHASES:
    return -SONATA_TURN_LIMIT, SONATA_TURN_LIMIT
  if name in SONATA_CALIBRATION or name in SONATA_EXTENSION:
    return -0.25, 0.25
  if name in CURVE_NAMES:
    return -0.25, 0.25
  if name in SONATA_FRICTION_NAMES:
    return -0.12, 0.12
  if name in SONATA_CENTER_NAMES:
    return -0.10, 0.10
  from openpilot.starpilot.flm.canonical_surface_adapter import coordinate_bounds

  return coordinate_bounds(name)


_ROUTE_INPUT_SETS = tuple(frozenset(names) for names in (*ROUTE_FIELD_SETS, NAMES))


def route_values(values, *, legacy_allowed=False):
  if type(values) is not dict or set(values) not in _ROUTE_INPUT_SETS:
    raise ValueError('Complete explicit route profile required')
  if set(values) == set(NAMES) and not legacy_allowed:
    raise ValueError('Explicit route curve fields required')
  result = {name: values.get(name, 0.0) for name in ROUTE_NAMES}
  for name, value in result.items():
    low, high = route_bounds(name)
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
      raise ValueError('Finite bounded route field required')
  return result


SONATA_ENVELOPE_STEP = 0.1  # m/s between the speeds the highway centering factor is sampled at
SONATA_ENVELOPE_SAMPLES = 451  # 0 to 45 m/s


@lru_cache(maxsize=64)
def _sonata_taper_samples(midpoint_mph, width_mph):
  """At each sampled speed, the smallest and largest highway centering factor on Sonata FF (1.0 included)."""
  from openpilot.starpilot.lateral.sonata_shaping import get_center_taper_scale
  samples = []
  for i in range(SONATA_ENVELOPE_SAMPLES):
    speed = i * SONATA_ENVELOPE_STEP
    low = high = 1.0
    for j in range(41):  # the taper only acts near center; it is gone well before 0.4 m/s^2
      accel = j * 0.01
      ratio = get_center_taper_scale(accel, speed, midpoint_mph * 0.44704, width_mph * 0.44704) / get_center_taper_scale(accel, speed)
      low, high = min(low, ratio * ratio), max(high, ratio * ratio)
    samples.append((low, high))
  return tuple(samples)


def _taper_margin(low, high):
  return low * 0.999 if low < 1.0 else 1.0, high * 1.001 if high > 1.0 else 1.0


@lru_cache(maxsize=64)
def sonata_taper_ff_range(midpoint_mph, width_mph):
  """Smallest and largest factor the highway centering calibration puts on Sonata FF anywhere.

  The policy scales FF and then the whole output by the same taper ratio, so FF sees the ratio squared.
  Checked on a fine speed and lateral-acceleration grid, with a 0.1% margin on each side.
  """
  if not midpoint_mph and not width_mph:
    return 1.0, 1.0
  samples = _sonata_taper_samples(midpoint_mph, width_mph)
  return _taper_margin(min(low for low, _ in samples), max(high for _, high in samples))


@lru_cache(maxsize=64)
def sonata_taper_ff_bands(midpoint_mph, width_mph):
  """The highway centering factor range in each speed band between two samples (the last band: all faster speeds)."""
  if not midpoint_mph and not width_mph:
    return ((1.0, 1.0),) * SONATA_ENVELOPE_SAMPLES
  samples = _sonata_taper_samples(midpoint_mph, width_mph)
  pairs = [*zip(samples, samples[1:], strict=False), (samples[-1], samples[-1])]
  return tuple(_taper_margin(min(a[0], b[0]), max(a[1], b[1])) for a, b in pairs)


def _curve_range(knots, values, low, high):
  """Smallest and largest value of a piecewise-linear speed curve between two speeds."""
  points = [interpolate_curve(low, knots, values), interpolate_curve(high, knots, values)]
  points += [value for knot, value in zip(knots, values, strict=True) if low < knot < high]
  return min(points), max(points)


def _within_sonata_ff_envelope_by_speed(values, side, speed_center, taper_bands, *, entry=(), exit_release=(), steady=()):
  """The phase envelope checked one speed band at a time.

  Every speed-dependent term (turn points, center response, highway centering, crawl boost) is bounded by its own
  range inside the band, so a 1 mph turn point is no longer added to the highway centering peak near 52 mph or a
  90 mph point to the crawl boost below 12 mph. Each band's bound still covers every frame at those speeds.
  """
  from openpilot.starpilot.flm.torque_surface import _gm_IONIQ_6_CRAWL_TURN_IN_FF_SPEED, _gm_IONIQ_6_CRAWL_TURN_IN_FF_SPEED_WIDTH
  crawl_name = 'crawl_turn_in_ff_boost_' + side
  for index, (taper_low, taper_high) in enumerate(taper_bands):
    low = index * SONATA_ENVELOPE_STEP
    high = low + SONATA_ENVELOPE_STEP if index + 1 < len(taper_bands) else math.inf
    center_low, center_high = _curve_range(SONATA_CENTER_SPEEDS, speed_center, low, high)
    # The crawl boost's speed weight only falls with speed, so the band's slowest speed bounds it.
    crawl_weight = 1.0 / (1.0 + math.exp(-(_gm_IONIQ_6_CRAWL_TURN_IN_FF_SPEED - low) / _gm_IONIQ_6_CRAWL_TURN_IN_FF_SPEED_WIDTH))
    band = dict(values, **{crawl_name: values[crawl_name] * crawl_weight})
    if not _within_sonata_ff_envelope(band, side, (1 + min(0.0, center_low)) * taper_low, (1 + max(0.0, center_high)) * taper_high,
                                      entry=_curve_range(SONATA_TURN_SPEEDS, entry, low, high) if entry else (),
                                      steady=_curve_range(SONATA_TURN_SPEEDS, steady, low, high) if steady else (),
                                      exit_release=_curve_range(SONATA_TURN_SPEEDS, exit_release, low, high) if exit_release else ()):
      return False
  return True


def _within_sonata_ff_envelope(values, side, center_min=1.0, center_max=1.0, *, entry=(), exit_release=(), steady=()):
  # Entry and exit use disjoint signed phase weights in _scale. Bound each
  # phase with weights in [0, 1], including the multiplicative composition.
  gain = values['ff_gain_' + side]
  boost = values['turn_in_boost_' + side]
  trim = values['curvy_turn_in_trim_' + side]
  crawl = values['crawl_turn_in_ff_boost_' + side]
  taper = values['unwind_taper_' + side]
  relief = values['curvy_unwind_floor_relief_' + side] + values['curvy_unwind_extra_reduction_' + side]
  center = 1.0 - min(0.20, values['center_taper_max'] + values['highway_center_taper_max'])
  turn_in_trim = max(0.55, 1.0 - trim)
  boost_up = max(0.0, boost)
  # Linear interpolation cannot exceed the bounds at the speed knots.
  boost_min = boost + min((0.0, *entry))
  boost_max = boost + max((0.0, *entry))
  release_min = taper + min((0.0, *exit_release))
  release_max = taper + max((0.0, *exit_release))
  entry_min = (1.0 + gain + min(0.0, boost_min, *steady)) * turn_in_trim * center
  entry_max = (1.0 + gain + max(0.0, boost_max, *steady)) * (1.0 + crawl)
  exit_min = (1.0 + gain + min(0.0, -release_max, *steady)) * max(0.55, 1.0 - relief) * center
  exit_max = 1.0 + gain + max(0.0, -release_min, *steady)
  # selected_stage also runs the canonical stage guard before composing route FF.
  # Its FF gain and entry boost are multiplied, and both are speed/accel weighted.
  canonical_min = (1.0 + min(0.0, gain) * (1.0 + boost_up)) * turn_in_trim * center
  canonical_max = 1.0 + max(0.0, gain) * (1.0 + boost_up) + crawl
  high = max(entry_max * center_max, canonical_max)
  if exit_release or steady:
    high = max(high, exit_max * center_max)
  return min(entry_min * center_min, exit_min * center_min, canonical_min) >= 0.75 and high <= 1.25


class SonataHighwayEnvelopeError(ValueError):
  pass


SONATA_HIGHWAY_COORDINATES = (HIGHWAY_MIDPOINT, HIGHWAY_WIDTH)


def saved_route_surface(values, baseline_revision, *, controller_mode='', revision=REVISION):
  """Load old authored values and bound only the newly restricted highway adjustment."""

  def build(candidate):
    return RouteSurfaceEffects({NAMES[0]: candidate[NAMES[0]]}, baseline_revision, accumulated=candidate,
                               controller_mode=controller_mode, revision=revision)

  try:
    return build(values)
  except SonataHighwayEnvelopeError:
    # The old surface with neutral highway offsets must still pass every check.
    safe = build(dict(values, **dict.fromkeys(SONATA_HIGHWAY_COORDINATES, 0.0)))
    low, high = 0.0, 1.0
    # At a fixed speed the sigmoid argument is linear-fractional along this
    # segment, so every frame's ratio moves monotonically away from neutral.
    for _ in range(7):
      midpoint = (low + high) / 2
      candidate = dict(values, **{name: values[name] * midpoint for name in SONATA_HIGHWAY_COORDINATES})
      try:
        safe = build(candidate)
      except SonataHighwayEnvelopeError:
        high = midpoint
      else:
        low = midpoint
    return safe


@dataclass(frozen=True)
class SonataExtension:
  """The Sonata extension coordinates in the controller's own units; None when every one is zero."""
  roll_gain: float          # fraction added to the road-tilt compensation
  lane_change_gain: float   # fraction added to feedforward while the model is changing lanes
  unwind_release: float     # fraction added to the integral release rate on curve exit
  accel_coupling: float     # feedforward fraction per m/s² of longitudinal acceleration
  curve_lead: tuple         # seconds of extra setpoint lead at SONATA_LEAD_SPEEDS
  lane_bias: tuple          # cm added to the lane bias at SONATA_LANE_BIAS_SPEEDS
  integral: tuple           # fraction added to the integral gain at SONATA_INTEGRAL_SPEEDS

  @staticmethod
  def from_values(values):
    if not any(values[name] for name in SONATA_EXTENSION_NAMES):
      return None
    physical = {name: values[name] * scale for name, (scale, _) in SONATA_EXTENSION.items()}
    return SonataExtension(
      physical[ROLL_GAIN] / 100.0, physical[LANE_CHANGE_GAIN] / 100.0, physical[UNWIND_RELEASE] / 100.0,
      physical[ACCEL_COUPLING] / 100.0, tuple(physical[name] / 1000.0 for name in SONATA_LEAD_NAMES),
      tuple(physical[name] for name in SONATA_LANE_BIAS_NAMES), tuple(physical[name] / 100.0 for name in SONATA_INTEGRAL_NAMES))

  def at(self, speed, weight):
    """Values for this frame, faded in with the calibration weight. Speed points blend linearly between knots."""
    return (self.roll_gain * weight, self.lane_change_gain * weight, self.unwind_release * weight, self.accel_coupling * weight,
            interpolate_curve(speed, SONATA_LEAD_SPEEDS, self.curve_lead) * weight * timing_weights(speed)[1],
            interpolate_curve(speed, SONATA_LANE_BIAS_SPEEDS, self.lane_bias) * weight,
            interpolate_curve(speed, SONATA_INTEGRAL_SPEEDS, self.integral) * weight)


class RouteSurfaceEffects(CanonicalSurfaceEffects):
  def __init__(self, coordinates, baseline_revision, *, accumulated, revision=REVISION, controller_mode=''):
    self.revision = revision
    locks, canonical_manual = revision_locks(revision)
    values = route_values(accumulated, legacy_allowed=True)
    if type(coordinates) is not dict or any(name not in NAMES for name in coordinates):
      raise ValueError('Original canonical frame anchor required')
    super().__init__(coordinates, baseline_revision, accumulated={name: values[name] for name in NAMES})
    self.route_values = {name: self.values[name] if name in NAMES else values[name] for name in ROUTE_NAMES}
    self.curve_values = tuple(values[name] for name in CURVE_NAMES)
    self.speed_center = tuple(values[name] for name in SONATA_CENTER_NAMES)
    self.speed_friction = (0.0, *(values[name] for name in SONATA_FRICTION_NAMES))
    self.sonata_calibration = tuple(values[name] * scale for name, (scale, _) in SONATA_CALIBRATION.items())
    self.sonata_delay = tuple(values[name] * SONATA_DELAY_SCALE for name in SONATA_DELAY_NAMES)
    if any(abs(self.sonata_calibration[0] + offset) > 50.0 + 1e-12 for offset in self.sonata_delay):
      raise ValueError('The global delay and speed adjustment together must stay within ±50 ms.')
    self.steady_curves = {
      side: curve for side, names in SONATA_STEADY_CURVES.items()
      if any(curve := tuple(values[name] for name in names))
    }
    has_response = bool(self.steady_curves) or any(self.sonata_delay)
    self.turn_curves = {
      key: curve for key, names in SONATA_TURN_CURVES.items()
      if any(curve := tuple(values[name] for name in names))
    }
    self.sonata_extension = SonataExtension.from_values(values)
    has_calibration = any(self.sonata_calibration)
    self.has_speed_center = any(self.speed_center)
    self.has_speed_friction = any(self.speed_friction)
    if (self.has_speed_center or self.has_speed_friction or has_calibration or self.turn_curves
        or has_response or self.sonata_extension is not None) and (controller_mode != 'sonata' or locks):
      raise ValueError('Extended speed settings require the Sonata controller')
    if self.has_speed_center or self.has_speed_friction:
      self.revision = SONATA_REVISION
    self.full_profile_sha256 = hashlib.sha256(repr((ROUTE_MANIFEST_SHA256, self.full_profile_sha256, self.curve_values)).encode()).hexdigest()
    if self.has_speed_center or self.has_speed_friction:
      self.full_profile_sha256 = hashlib.sha256(repr((self.full_profile_sha256, self.speed_center, self.speed_friction)).encode()).hexdigest()
    if has_calibration:
      self.revision = SONATA_CALIBRATION_REVISION
      self.full_profile_sha256 = hashlib.sha256(repr((self.full_profile_sha256, self.sonata_calibration)).encode()).hexdigest()
    if self.turn_curves:
      self.revision = SONATA_TURN_REVISION
      self.full_profile_sha256 = hashlib.sha256(repr((self.full_profile_sha256, tuple(self.turn_curves.items()))).encode()).hexdigest()
    if self.sonata_extension is not None:
      self.revision = SONATA_EXTENSION_REVISION
      self.full_profile_sha256 = hashlib.sha256(repr((self.full_profile_sha256, tuple(values[name] for name in SONATA_EXTENSION_NAMES))).encode()).hexdigest()
    if has_response:
      self.revision = SONATA_RESPONSE_REVISION
      response = tuple(values[name] for name in SONATA_RESPONSE_NAMES)
      self.full_profile_sha256 = hashlib.sha256(repr((self.full_profile_sha256, response)).encode()).hexdigest()
    self.manual_surface = None
    self.automatic_surface = self.surface
    self.relative_values = self.values
    if locks:
      if any(values[name] == 0 for name in locks):
        raise ValueError('A locked coordinate must have an explicit nondefault value')
      self.full_profile_sha256 = hashlib.sha256(repr((revision, self.full_profile_sha256)).encode()).hexdigest()
    if canonical_manual:
      from openpilot.starpilot.flm.canonical_surface_adapter import WINDOWS
      raw = dict(self.math._GM_NEUTRAL)
      for name in WINDOWS:
        raw[name] *= 1 + self.values[name]
      manual, automatic = dict(raw), dict(raw)
      for name in NAMES:
        if name not in WINDOWS:
          (manual if name in locks else automatic)[name] = self.values[name]
      self.manual_surface = self.math.GmSurface('torque_universal', manual)
      self.automatic_surface = self.math.GmSurface('torque_universal', automatic)
      self.relative_values = {name: 0.0 if name in locks else value for name, value in self.values.items()}
    # Original threshold phase weights are in [0,1], with an existing .82..1.18
    # clamp. Refuse a profile whose curve could breach the composed 25% bound
    # at ANY phase, before admitting it to a real controller.
    reduction = max(self.values['turn_in_threshold_reduction_' + side] for side in ('left', 'right'))
    increase = max(self.values['unwind_threshold_increase_' + side] for side in ('left', 'right'))
    threshold_values = self.curve_values + tuple(self.curve_values[-1] + value for value in self.speed_friction[1:])
    if (1.0 + max(threshold_values)) * (1.0 + min(0.18, increase)) > 1.25 + 1e-12 or (1.0 + min(threshold_values)) * (
      1.0 - min(0.18, reduction)
    ) < 0.75 - 1e-12:
      raise ValueError('Composed route threshold profile exceeds original 25% envelope')
    taper_low, taper_high = sonata_taper_ff_range(*self.sonata_calibration[2:])
    for side in ('left', 'right'):
      # Keep profiles admitted by the original sum check compatible.
      bound = (
        abs(self.values['ff_gain_' + side])
        + abs(self.values['turn_in_boost_' + side])
        + self.values['unwind_taper_' + side]
        + self.values['center_taper_max']
        + self.values['highway_center_taper_max']
        + self.values['curvy_turn_in_trim_' + side]
        + self.values['curvy_unwind_floor_relief_' + side]
        + self.values['curvy_unwind_extra_reduction_' + side]
        + self.values['crawl_turn_in_ff_boost_' + side]
      )
      # The highway centering calibration scales FF outside the route effects, so it counts here too.
      entry = self.turn_curves.get(('entry', side), ())
      exit_release = self.turn_curves.get(('exit', side), ())
      steady = self.steady_curves.get(side, ())
      if bound <= 0.25 and not (self.has_speed_center or entry or exit_release or steady) and taper_low == taper_high == 1.0:
        continue
      if controller_mode != 'sonata' or locks:
        raise ValueError('Composed route FF envelope exceeds 25%')
      # The all-speed bound first (every profile it admits is unchanged), then speed band by speed band.
      if not _within_sonata_ff_envelope(self.values, side, (1 + min(0.0, *self.speed_center)) * taper_low,
                                        (1 + max(0.0, *self.speed_center)) * taper_high,
                                        entry=entry, exit_release=exit_release, steady=steady) and not _within_sonata_ff_envelope_by_speed(
                                          self.values, side, self.speed_center, sonata_taper_ff_bands(*self.sonata_calibration[2:]),
                                          entry=entry, exit_release=exit_release, steady=steady):
        error = SonataHighwayEnvelopeError if taper_low != 1.0 or taper_high != 1.0 else ValueError
        raise error('Sonata route FF phase envelope exceeds 25%')

  def _scale(self, frame):
    if frame.setpoint == 0.0:
      if self.manual_surface is None:
        return 1.0
      return self.math._gm_get_flm_full_surface_center_taper_scale(self.manual_surface, self.manual_surface.profile, 0.0, frame.speed, True)
    m = self.math
    phase = m._gm__flm_full_surface_transition_phase(self.surface, frame.setpoint, frame.jerk)
    side = 'left' if frame.setpoint >= 0 else 'right'
    # These are relative settings of the ACTUAL selected FF, not an added
    # legacy FF term gated by an unrelated amplitude's onset/cutoff.
    relative = (
      1.0 + self.relative_values['ff_gain_' + side] + self.relative_values['turn_in_boost_' + side] * max(phase, 0.0)
      - self.relative_values['unwind_taper_' + side] * max(-phase, 0.0)
    )
    if self.turn_curves and phase:
      curve = self.turn_curves.get(('entry' if phase > 0 else 'exit', side))
      if curve is not None:
        relative += phase * interpolate_curve(frame.speed, SONATA_TURN_SPEEDS, curve)
    if side in self.steady_curves:
      weight = steady_curve_weight(frame.setpoint, frame.jerk) * (1.0 - abs(phase))
      relative += weight * interpolate_curve(frame.speed, SONATA_TURN_SPEEDS, self.steady_curves[side])
    automatic = self.automatic_surface
    remaining = m._gm_get_flm_full_surface_ff_scale(automatic, automatic.profile, frame.setpoint, frame.jerk, frame.speed, False)
    if self.manual_surface is not None:
      manual = self.manual_surface
      remaining *= m._gm_get_flm_full_surface_ff_scale(manual, manual.profile, frame.setpoint, frame.jerk, frame.speed, True)
    center = m._gm_get_flm_full_surface_center_taper_scale(self.surface, self.surface.profile, frame.setpoint, frame.speed, True)
    if self.has_speed_center:
      # Fade the straight-road correction smoothly before full turn demand.
      weight = min(1.0, max(0.0, (0.35 - abs(frame.setpoint)) / 0.25))
      center *= 1.0 + weight * weight * (3.0 - 2.0 * weight) * interpolate_curve(frame.speed, SONATA_CENTER_SPEEDS, self.speed_center)
    return relative * remaining * center

  def _ff(self, frame):
    value = frame.baseline_ff * self._scale(frame)
    if not math.isfinite(value) or value * frame.baseline_ff < 0 or abs(value - frame.baseline_ff) > 0.25 * abs(frame.baseline_ff) + 1e-12:
      raise ValueError('Route effect outside original stage envelope')
    return value

  def _threshold(self, frame, threshold):
    if not any(self.curve_values) and not self.has_speed_friction:
      return threshold
    fraction = interpolate_curve(frame.speed, CURVE_SPEEDS, self.curve_values)
    if self.has_speed_friction:
      fraction += interpolate_curve(frame.speed, SONATA_FRICTION_SPEEDS, self.speed_friction)
    result = threshold * (1.0 + fraction)
    if not math.isfinite(result) or result <= 0 or abs(result - frame.baseline_threshold) > 0.25 * frame.baseline_threshold + 1e-12:
      raise ValueError('Composed route threshold exceeds original 25% stage envelope')
    return result

  def selected_stage(self, frame, *, original_anchor):
    # Retain original once-per-frame validation, threshold math and guards.
    baseline, threshold = super().selected_stage(frame, original_anchor=original_anchor)
    if not frame.valid() or not frame.active or frame.driver_override or frame.limited:
      return frame.baseline_ff, frame.baseline_threshold
    return self._ff(frame), self._threshold(frame, threshold)

  def selected_pid_stage(self, frame, *, original_anchor):
    # PID has no fabricated friction baseline; its own CI FF is the normalizer.
    if any(self.curve_values) or self.has_speed_friction:
      raise ValueError('Torque-PID has no fabricated friction threshold')
    super().selected_pid_stage(frame, original_anchor=original_anchor)
    if not frame.valid() or not frame.active or frame.driver_override or frame.limited:
      return frame.baseline_ff
    return self._ff(frame)


def replay_source(values, baseline_revision, *, revision=REVISION, controller_mode=''):
  """Child-only numeric probe; never builds a live envelope or authority."""
  from openpilot.starpilot.flm.selected_effects import EffectReplaySource

  complete = route_values(values, legacy_allowed=True)
  obj = EffectReplaySource.from_coordinates({NAMES[0]: complete[NAMES[0]]}, baseline_revision, accumulated={name: complete[name] for name in NAMES})
  obj.source = RouteSurfaceEffects({NAMES[0]: complete[NAMES[0]]}, baseline_revision, accumulated=complete, revision=revision,
                                   controller_mode=controller_mode)
  obj.original_effect_anchor = obj.source.original_effect_anchor
  obj.applied_coordinates = obj.source.applied_coordinates
  return obj


STOP_REASONS = ('gross_tracking_or_oscillation_worse', 'oscillation_batch_worse', 'baseline_unavailable')


def stop_marker(scope_key, values, reason):
  import json
  import hashlib

  if reason not in STOP_REASONS:
    raise ValueError('Known route withdrawal reason required')
  if all(name in values for name in BASE_ROUTE_NAMES):
    values = compact_route_values(values)
  digest = hashlib.sha256(json.dumps(values, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()
  return 'route_quality_stop:' + scope_key + ':' + digest + ':' + reason
