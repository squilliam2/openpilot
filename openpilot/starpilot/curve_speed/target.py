"""Curve envelope and bounded target dynamics, without actuator authority."""

from dataclasses import dataclass
import math

from openpilot.starpilot.curve_speed.learning import LearnedCurve, MAX_CURVATURE, finite_number
from openpilot.starpilot.model_geometry import normalized_origin


MIN_SPEED = 25 * 0.44704
APPROACH_DECEL = 0.3
TARGET_UP_RATE = 3.0
TARGET_DOWN_RATE = 2.5
FILTER_RC = 0.4
EGO_HEADROOM = 2.0
RELEASE_DEBOUNCE = 0.25
MAX_LATERAL_ACCEL = 4.0
MAX_PROFILE_POINTS = 129
MAX_STEP_SECONDS = 0.2
RUNAWAY_MARGIN = 3.0


@dataclass(frozen=True)
class ComfortShape:
  """Vehicle-owned comfort level that replaces the learned one."""
  curvatures: tuple[float, ...]
  lateral_accel: tuple[float, ...]

  def __post_init__(self):
    points = self.curvatures
    if (type(points) is not tuple or type(self.lateral_accel) is not tuple or not 0 < len(points) == len(self.lateral_accel) or
        any(not finite_number(k) or k < 0 for k in points) or any(b <= a for a, b in zip(points, points[1:], strict=False)) or
        any(not finite_number(a) or not 0 < a <= MAX_LATERAL_ACCEL for a in self.lateral_accel)):
      raise ValueError("invalid comfort shape")

  def comfort(self, curvature: float) -> float:
    points, values = self.curvatures, self.lateral_accel
    if curvature <= points[0]:
      return values[0]
    for low, high, start, end in zip(points, points[1:], values, values[1:], strict=False):
      if curvature <= high:
        return start + (end - start) * (curvature - low) / (high - low)
    return values[-1]


@dataclass(frozen=True)
class CurveProfile:
  curvatures: tuple[float, ...]
  distances: tuple[float, ...]
  observed_ns: int
  speeds: tuple[float, ...] = ()

  def __post_init__(self):
    if (type(self.curvatures) is not tuple or type(self.distances) is not tuple or type(self.speeds) is not tuple or
        not 0 < len(self.curvatures) == len(self.distances) <= MAX_PROFILE_POINTS or
        len(self.speeds) not in (0, len(self.curvatures)) or
        type(self.observed_ns) is not int or self.observed_ns < 0):
      raise ValueError("invalid profile shape or timestamp")
    if (any(not finite_number(k) for k in self.curvatures) or
        any(not finite_number(d) or d < 0 for d in self.distances) or
        any(not finite_number(v) or v < 0 for v in self.speeds) or
        any(b < a for a, b in zip(self.distances, self.distances[1:], strict=False))):
      raise ValueError("invalid curvature or distance")

  @classmethod
  def from_model(cls, model, observed_ns: int, *, sonata: bool = False) -> 'CurveProfile | None':
    try:
      rates = tuple(model.orientationRate.z)
      velocities = tuple(model.velocity.x)
      distances = tuple(model.position.x)
      if (not len(rates) == len(velocities) == len(distances) or
          any(not finite_number(v) or v < 0 for v in velocities) or any(not finite_number(rate) for rate in rates)):
        return None
      # The predicted origin can round slightly below zero (observed around
      # -7e-11 meters). Accept only sub-micrometer origin roundoff; the typed
      # profile rejects negative future points and unverified backtracking.
      distances = normalized_origin(distances)
      # Generic profiles retain the usable prefix of a turn. The Sonata requires all
      # stations for the signed, consistency-checked arc below.
      end = next((i for i in range(1, len(distances)) if distances[i] < distances[i - 1]), len(distances))
      if not sonata and 2 * end >= len(distances) and all(finite_number(d) for d in distances):
        rates, velocities, distances = rates[:end], velocities[:end], distances[:end]
      curvatures = tuple(min(abs(rate) / v, 0.1) if v >= 3.0 else 0.0 for rate, v in zip(rates, velocities, strict=True))
      if sonata:
        # Keep turn direction so adjacent points can confirm a sustained turn.
        curvatures = tuple(math.copysign(k, r) for k, r in zip(curvatures, rates, strict=True))
        if any(b < a for a, b in zip(distances, distances[1:], strict=False)):
          distances = _sonata_turn_distances(model, distances, velocities, rates)
      return cls(curvatures, distances, observed_ns, velocities)
    except (AttributeError, TypeError, ValueError, OverflowError):
      return None


def _sonata_turn_distances(model, x, speeds, rates) -> tuple[float, ...]:
  """Measure a coherent forward arc whose projection folds after a quarter turn.

  On the Sonata's 46/302 cloverleaf forward speed stayed positive, but x peaked
  at ~70 m. Treating x as distance discarded 16 s of the curve. Do not sort,
  clamp or truncate a bad path. Require the entire timed 2-D path, headings and
  yaw rates to agree on forward motion through a sustained turn.
  """
  from openpilot.selfdrive.modeld.constants import ModelConstants

  times = ModelConstants.T_IDXS
  y = normalized_origin(tuple(model.position.y))
  yaw = tuple(model.orientation.z)
  if (not len(x) == len(y) == len(yaw) == len(times) or x[0] != 0.0 or y[0] != 0.0 or
      not all(finite_number(v) and v >= 0.0 for v in x) or not all(finite_number(v) for v in y) or
      not all(finite_number(v) and abs(v) < math.pi for v in yaw) or abs(yaw[0]) > 0.03 or
      not all(5.0 <= v <= 45.0 for v in speeds) or
      any(abs(r) > 0.04 * v for r, v in zip(rates, speeds, strict=True))):
    raise ValueError("invalid turn geometry")
  for series in (model.position, model.velocity, model.orientation, model.orientationRate):
    stamps = tuple(series.t)
    if len(stamps) != len(times) or any(not finite_number(t) or abs(t - expected) > 1e-5
                                       for t, expected in zip(stamps, times, strict=True)):
      raise ValueError("misaligned turn prediction")
  distance = [0.0]
  for i in range(1, len(x)):
    dt = times[i] - times[i-1]
    dx, dy = x[i] - x[i-1], y[i] - y[i-1]
    step = math.hypot(dx, dy)
    expected_step = 0.5 * (speeds[i] + speeds[i-1]) * dt
    heading = 0.5 * (yaw[i] + yaw[i-1])
    expected_turn = 0.5 * (rates[i] + rates[i-1]) * dt
    # The far end of the model path stretches in tight turns. Require each
    # chord to point along the car's predicted heading, even beyond 90 degrees.
    if (not 0.65 * expected_step <= step <= 1.7 * expected_step or
        abs(math.atan2(dy, dx) - heading) > 0.35 or
        abs(yaw[i] - yaw[i-1] - expected_turn) > 0.02 or
        (dx < 0.0 and (abs(heading) < 1.45 or heading * dy <= 0.0))):
      raise ValueError("inconsistent turn prediction")
    distance.append(distance[-1] + step)
  if max(map(abs, yaw)) < math.pi / 2:
    raise ValueError("backtrack without a quarter turn")
  return tuple(distance)


@dataclass(frozen=True)
class Envelope:
  speed_mps: float
  binding_distance_m: float


FAR_TIGHT_CURVATURE = 0.004  # 1/m: a radius under 250 m
FAR_TIGHT_DISTANCE = 30.0


@dataclass(frozen=True)
class CurveShape:
  """Per-car corrections to the approach envelope.

  far_tight_scale: a tight curve (FAR_TIGHT_CURVATURE or more) at least FAR_TIGHT_DISTANCE ahead is taken as this much
  tighter than the model predicts.
  comfort_floor: (curvature, lateral accel) knots, increasing curvature. The learned comfort is raised to at least the
  interpolated value; past the last knot there is no floor. Empty: no floor."""
  far_tight_scale: float = 1.23
  comfort_floor: tuple[tuple[float, float], ...] = ()

  def floor(self, curvature: float) -> float:
    knots = self.comfort_floor
    if not knots or curvature > knots[-1][0]:
      return 0.0
    if curvature <= knots[0][0]:
      return knots[0][1]
    for (k0, a0), (k1, a1) in zip(knots, knots[1:], strict=False):
      if curvature <= k1:
        return a0 + (a1 - a0) * (curvature - k0) / (k1 - k0)
    return 0.0


DEFAULT_SHAPE = CurveShape()
# 2022 Sonata Hybrid (routes 00000032 and 00000038, owner: "braking excessively for some curves where it can still
# comfortably handle the curve at the set speed"). In gentle highway curves the learned comfort was still the
# 1.5-1.8 m/s^2 prior: on route 32's 476 m sweeper at a 73 mph set speed the target dipped to 64.7-65.5 mph and the
# car slowed to 66.5. Gentle curves now allow at least 2.2 m/s^2 (a 500 m radius at 74 mph), fading out by a 133 m
# radius, where the learned value is used. The 15-25 mph slowdowns were on tight curves (radius 93-161 m, 4.3 m/s^2
# or more at the set speed), which still slow the car. The 1.23 margin (any curve tighter than a 250 m radius at
# least 30 m ahead is taken as 23 % tighter) is off: measured against the curvature the car then drove, neither model
# under-predicted those curves by anything near that (route 32's means reach 1.10 at most). Replayed, the tight curves
# are taken 0.8-2.4 mph faster.
SONATA_HYBRID_SHAPE = CurveShape(far_tight_scale=1.0, comfort_floor=((0.003, 2.2), (0.006, 2.0), (0.0075, 0.0)))


def evaluate(profile: CurveProfile, comfort: LearnedCurve | ComfortShape, cruise_mps: float, *, weather_reduction: float = 0.0,
             shape: CurveShape = DEFAULT_SHAPE) -> Envelope:
  """Approach envelope only. The caller must qualify freshness and ownership."""
  if not finite_number(cruise_mps) or cruise_mps <= 0 or not finite_number(weather_reduction) or not 0 <= weather_reduction <= 1:
    raise ValueError("invalid cruise or weather input")
  # Use the generic speed screen for vehicles with the upstream envelope.
  # The Hybrid retains its complete, signed curve and sustained-turn reserve.
  runaway = max(cruise_mps, profile.speeds[0]) + RUNAWAY_MARGIN if profile.speeds else math.inf
  result = Envelope(float(cruise_mps), 0.0)
  for i, (curvature, distance) in enumerate(zip(profile.curvatures, profile.distances, strict=True)):
    if shape is not SONATA_HYBRID_SHAPE and profile.speeds and profile.speeds[i] > runaway:
      continue
    magnitude = abs(curvature)
    if magnitude >= FAR_TIGHT_CURVATURE and distance >= FAR_TIGHT_DISTANCE:
      magnitude *= shape.far_tight_scale
    magnitude = min(magnitude, MAX_CURVATURE)
    denominator = max(magnitude, 1e-4)
    lateral = max(comfort.comfort(magnitude), shape.floor(magnitude)) * (1 - weather_reduction)
    apex_speed = min(max(math.sqrt(lateral / denominator), MIN_SPEED), math.sqrt(MAX_LATERAL_ACCEL / denominator))
    approach = distance
    if (shape is SONATA_HYBRID_SHAPE and magnitude > 0.009 and 0 < i < len(profile.curvatures) - 1
        and profile.distances[i+1] - profile.distances[i-1] >= 8.0):
      # A radius below ~110 m sustained over three same-direction samples.
      # Reserve up to 25 m for approach lag without changing
      # the learned apex speed, gentle bends or filter/authority limits.
      support = min(math.copysign(1.0, curvature) * k for k in profile.curvatures[i-1:i+2])
      reserve = 25.0 * min(1.0, max(0.0, (support - 0.009) / 0.004))
      approach = max(0.0, distance - reserve)
    allowed = math.sqrt(apex_speed**2 + (2 * APPROACH_DECEL) * approach)
    if allowed < result.speed_mps:
      result = Envelope(allowed, float(distance))
  return result


class TargetFilter:
  """Reset after a frame gap; never integrate a pause as control progress."""

  def __init__(self):
    self.target: float | None = None
    self._filtered = 0.0
    self._release_seconds = 0.0

  def reset(self) -> None:
    self.target = None
    self._filtered = 0.0
    self._release_seconds = 0.0

  def step(self, envelope: Envelope, *, ego_mps: float, cruise_mps: float, dt: float) -> float:
    if (not finite_number(ego_mps) or ego_mps < 0 or not finite_number(cruise_mps) or cruise_mps <= 0 or
        not finite_number(dt) or not 0 < dt <= MAX_STEP_SECONDS or
        not finite_number(envelope.speed_mps) or envelope.speed_mps <= 0 or envelope.speed_mps > cruise_mps):
      self.reset()
      raise ValueError("invalid target input or discontinuous time")
    raw = envelope.speed_mps
    if self.target is None:
      self.target = min(cruise_mps, max(raw, ego_mps + EGO_HEADROOM))
      self._filtered = self.target
    self._release_seconds = self._release_seconds + dt if raw >= ego_mps else 0.0
    alpha = dt / (FILTER_RC + dt)
    self._filtered = (1 - alpha) * self._filtered + alpha * raw
    desired = max(self._filtered, min(raw, ego_mps + EGO_HEADROOM))
    self.target = min(max(desired, self.target - TARGET_DOWN_RATE * dt), self.target + TARGET_UP_RATE * dt)
    if self._release_seconds >= RELEASE_DEBOUNCE:
      self.target = max(self.target, min(raw, ego_mps))
    # Driver lowering cruise is an immediate cap, independent of filter history.
    self.target = min(self.target, cruise_mps)
    return self.target
