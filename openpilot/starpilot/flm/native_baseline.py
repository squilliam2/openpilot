"""Trusted native parameter refinement; no fitting or control authority."""
from dataclasses import dataclass
import math
import struct


def _f32(value):
  # Both lateralTorqueParameters and CarParams.Torque store Float32.
  return struct.unpack('<f', struct.pack('<f', float(value)))[0]


@dataclass(frozen=True)
class NativeRefinement:
  anchor: tuple[float, ...]
  before: tuple[float, ...]
  after: tuple[float, ...]
  static_before: tuple[float, ...]
  source_ns: int
  applied_ns: int
  source_values: tuple[float, float, float]


def static_values(controller):
  values = [float(controller.steer_max), float(controller.torque_params.steeringAngleDeadzoneDeg)]
  values.extend(float(getattr(controller, name)) for name in ('ff_factor', 'kf') if hasattr(controller, name))
  for name in ('_k_p', '_k_i'):
    for row in getattr(controller.pid, name):
      values.extend(float(value) for value in row)
  if not values or not all(math.isfinite(value) for value in values):
    raise ValueError('native refinement fixed configuration')
  return tuple(values)


def effective_native_valid(controller, cp):
  """Same CP-relative envelope as the existing scalar owner, after one transform."""
  try:
    factor = float(cp.lateralTuning.torque.latAccelFactor)
    friction = float(cp.lateralTuning.torque.friction)
    extension = getattr(controller, 'starpilot_extension', None)
    multiplier = float(getattr(extension, 'parameter_factor', None) or 1.0)
    tune = controller.torque_params
    actual = (float(tune.latAccelFactor), float(tune.latAccelOffset), float(tune.friction))
    if (not all(math.isfinite(value) for value in actual + (factor, friction, multiplier)) or factor <= 0 or multiplier <= 0 or
        not _f32(_f32(.7 * factor) * multiplier) <= actual[0] <= _f32(_f32(1.3 * factor) * multiplier) or
        abs(actual[1]) > _f32(min(.5, .5 * factor)) or
        not _f32(.5 * friction) <= actual[2] <= _f32(max(.1, 1.5 * friction))):
      return False
    positive = controller.lateral_accel_from_torque(controller.steer_max, tune)
    negative = controller.lateral_accel_from_torque(-controller.steer_max, tune)
    return controller.pid.pos_limit == positive and controller.pid.neg_limit == negative
  except (AttributeError, TypeError, ValueError, OverflowError):
    return False


def native_source(sm, cp, now_ns):
  try:
    name = 'lateralTorqueParameters'
    if type(now_ns) is not int or now_ns <= 0 or not sm.all_checks([name]):
      return None
    stamp, received = int(sm.logMonoTime[name]), int(round(sm.recv_time[name] * 1e9))
    row = sm[name]
    values = (float(row.latAccelFactorFiltered), float(row.latAccelOffsetFiltered), float(row.frictionCoefficientFiltered))
    base = cp.lateralTuning.torque
    if (not row.useParams or not row.valid or int(row.version) != 1 or
        not 0 < stamp <= now_ns <= stamp + 500_000_000 or
        not 0 < stamp <= received <= now_ns <= received + 500_000_000 or
        not all(math.isfinite(value) for value in values) or
        not _f32(.7 * float(base.latAccelFactor)) <= values[0] <= _f32(1.3 * float(base.latAccelFactor)) or
        abs(values[1]) > _f32(min(.5, .5 * float(base.latAccelFactor))) or
        not _f32(.5 * float(base.friction)) <= values[2] <= _f32(max(.1, 1.5 * float(base.friction)))):
      return None
    return stamp, values
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return None


def _sonata_snapshot(controller):
  """Take both torque and fixed-state snapshots from the same actual values.

  These two projections must remain identical to baseline_values and static_values.
  Every PID row is read on both sides of the writer even if the preceding tick
  had the same source. Nothing is cached between reads or control cycles.
  """
  from openpilot.starpilot.flm.runtime_adapter_registry import BASELINE_MAX
  t, pid = controller.torque_params, controller.pid
  steer, dead = float(controller.steer_max), float(t.steeringAngleDeadzoneDeg)
  gains = []
  if hasattr(controller, 'ff_factor'):
    gains.append(float(controller.ff_factor))
  if hasattr(controller, 'kf'):
    gains.append(float(controller.kf))
  rows = []
  for points in (pid._k_p, pid._k_i):
    for row in points:
      rows.extend(map(float, row))
  control = (steer, float(t.latAccelFactor), float(t.latAccelOffset), float(t.friction), dead,
             *gains, float(pid.neg_limit), float(pid.pos_limit), *rows)
  if len(control) > BASELINE_MAX or not all(map(math.isfinite, control)):
    raise ValueError('actual baseline envelope')
  return control, (steer, dead, *gains, *rows)


def _fixed_sonata_gains(controller):
  """Check shape and derivative values that the flat native receipt cannot represent."""
  from openpilot.starpilot.lateral.controller_selection import SONATA_POLICY
  if getattr(controller, 'controller_policy', None) != SONATA_POLICY:
    return True
  from openpilot.starpilot.lateral.sonata_shaping import SONATA_GAIN_SPEEDS, SONATA_KD, SONATA_KI

  try:
    p, i, d = controller.pid._k_p, controller.pid._k_i, controller.pid._k_d
    n = len(SONATA_GAIN_SPEEDS)
    # A supported manual Kp is already scaled in the constructor baseline.
    return (len(p) == len(i) == len(d) == 2 and p[0] == i[0] == d[0] == SONATA_GAIN_SPEEDS and
            i[1] == SONATA_KI and d[1] == SONATA_KD and len(p[1]) == n and
            tuple(p[1]) == tuple(controller.native_learning_baseline[-3 * n:-2 * n]))
  except (AttributeError, IndexError, KeyError, TypeError, ValueError):
    return False


def apply_native_refinement(controller, cp, sm, *, now_ns, apply, host=False):
  """Run the selected writer once; return whether it ran, not receipt validity.

  Only an exact validated mutation gets a NativeRefinement. An unexpected
  writer result remains unreceipted and therefore invalidates optional FLM.
  """
  from openpilot.starpilot.flm.runtime_adapter_registry import baseline_values
  source = native_source(sm, cp, now_ns)
  if source is None:
    return False
  stamp, values = source
  previous_source = getattr(controller, 'native_learning_source', None)
  if previous_source is not None and (stamp < previous_source[0] or
      stamp == previous_source[0] and values != previous_source[1]):
    return False
  controller.native_learning_source = (stamp, values)
  anchor = tuple(controller.native_learning_baseline)
  last_tick = getattr(controller, 'native_learning_last_tick', 0)
  dt = (now_ns - last_tick) / 1e9 if last_tick else .01
  controller.native_learning_last_tick = now_ns
  sonata = getattr(cp, 'carFingerprint', None) == 'HYUNDAI_SONATA_HYBRID'
  before, fixed = _sonata_snapshot(controller) if sonata else (baseline_values(controller), static_values(controller))
  apply()
  after, final = _sonata_snapshot(controller) if sonata else (baseline_values(controller), static_values(controller))
  if (final != fixed or not effective_native_valid(controller, cp) or
      not _valid_transition(controller, cp, before, after, values, host, dt)):
    # The selected writer ran once; an unreceipted change invalidates FLM.
    return True
  if before != after and (not sonata or _fixed_sonata_gains(controller)):
    controller.native_learning_refinement = NativeRefinement(anchor, before, after, fixed, stamp, now_ns, values)
    controller.native_learning_provenance = (1., *_words(stamp), *_words(now_ns), float(host), dt, float(len(before)), *values, *before, *after)
  return True


def accepts_refinement(controller, receipt, *, before, after, now_ns):
  return bool(isinstance(receipt, NativeRefinement) and receipt.anchor == tuple(controller.native_learning_baseline) and
              receipt.before == before and receipt.after == after and _fixed_sonata_gains(controller) and
              receipt.static_before == static_values(controller) and
              0 < receipt.applied_ns <= now_ns <= receipt.applied_ns + 50_000_000 and
              0 < receipt.source_ns <= receipt.applied_ns <= receipt.source_ns + 500_000_000)


def _raw_effective(controller, values):
  extension = getattr(controller, 'starpilot_extension', None)
  transformed = values if extension is None else extension.transform_torque_parameters(*values)
  return tuple(_f32(value) for value in transformed)


def _valid_transition(controller, cp, before, after, target, host, dt):
  if len(before) != len(after) or len(before) < 5 or not 0 < dt or host and dt > .05:
    return False
  expected = _raw_effective(controller, target)
  if not host:
    return tuple(after[1:4]) == tuple(expected)
  base = cp.lateralTuning.torque
  multiplier = float(getattr(getattr(controller, 'starpilot_extension', None), 'parameter_factor', None) or 1.)
  caps = (.5 * float(base.latAccelFactor) * multiplier * dt, .1 * dt, max(.05, float(base.friction)) * dt)
  for old, new, wanted, cap in zip(before[1:4], after[1:4], expected, caps, strict=True):
    if not min(old, wanted) <= new <= max(old, wanted) or abs(new - old) > cap + 1e-12:
      return False
  return True


def _words(ns):
  return float(ns >> 32), float(ns & 0xffffffff)


def _sonata_native_values(controller, cp, before, after, target, host):
  """Validate the full Sonata checkpoint, including entries outside the compact proof."""
  from openpilot.starpilot.lateral.sonata_shaping import SONATA_GAIN_SPEEDS

  anchor = tuple(controller.native_learning_baseline)
  base = cp.lateralTuning.torque
  # This policy uses linear torque conversion and no separate feedforward coefficient.
  # A startup Kp selection is already in the anchor. Only three torque parameters
  # and their two derived PID limits may move during native learning.
  if (len(anchor) != 7 + 4 * len(SONATA_GAIN_SPEEDS) or len(before) != len(anchor) or len(after) != len(anchor) or
      before == after or not before[0] == after[0] == anchor[0] == controller.steer_max or
      not before[4] == after[4] == anchor[4] == base.steeringAngleDeadzoneDeg or
      not before[7:] == after[7:] == anchor[7:] or
      anchor[1:4] != _raw_effective(controller, (base.latAccelFactor, base.latAccelOffset, base.friction)) or
      any(_f32(value) != value for value in (*target, *before[1:4], *after[1:4]))):
    return False
  # A previous token must be a possible controller configuration even on the
  # first replay row, where there is no earlier complete checkpoint to compare.
  for state in (anchor, before):
    limit = state[0] * state[1]
    if state[5:7] != (-limit, limit):
      return False
  low_factor, high_factor = _f32(.7 * base.latAccelFactor), _f32(1.3 * base.latAccelFactor)
  low_friction, high_friction = .5 * base.friction, max(.1, 1.5 * base.friction)
  if host:
    # Removing a manual selection can cross into the native envelope in one
    # bounded host step. The applied value and the rate still require proof.
    from openpilot.starpilot.lateral.torque_settings import bounds
    basis = (base.latAccelFactor, base.latAccelOffset, base.friction)
    low_factor, high_factor = bounds(basis, 'factor', fingerprint=cp.carFingerprint)
    low_friction, ceiling = bounds(basis, 'friction', fingerprint=cp.carFingerprint)
    high_friction = max(high_friction, ceiling)
  lower = _raw_effective(controller, (low_factor, 0., low_friction))
  upper = _raw_effective(controller, (high_factor, min(.5, .5 * base.latAccelFactor), high_friction))
  return lower[0] <= before[1] <= upper[0] and abs(before[2]) <= upper[1] and lower[2] <= before[3] <= upper[2]


def _sonata_writer_clock(source_ns, applied_ns, dt, target, previous, state_ns=None):
  """Require a clock the selected writer could emit. Previous is the last verified receipt."""
  if previous:
    earlier = (int(previous[1]) << 32) | int(previous[2])
    if source_ns < earlier or (source_ns == earlier and target != previous[8:11]):
      return False
    # No-op refreshes and re-entry can consume more ticks than there are receipts.
    # Even during replay, a consumed tick cannot predate its accepted source.
    # A newly changed receipt applied strictly after its own carState
    # used the live monotonic writer. Replayed writers use carState itself
    # and can rewind a no-op tick without changing the saved receipt.
    if state_ns is not None and applied_ns > state_ns:
      earlier = (int(previous[3]) << 32) | int(previous[4])
    maximum = applied_ns - earlier
  elif dt == .01:
    return True  # First writer call has no previous tick.
  else:
    maximum = applied_ns - 1
  if not 0 < dt <= maximum / 1e9:
    return False
  interval = round(dt * 1e9)
  if 0 < interval <= maximum and interval / 1e9 == dt:
    return True
  # At long intervals the Float64 product may round away from the source
  # nanosecond. Match the writer's monotone division exactly, within 64 probes.
  low, high = 1, maximum
  while low <= high:
    mid = (low + high) // 2
    value = mid / 1e9
    if value == dt:
      return True
    if value < dt:
      low = mid + 1
    else:
      high = mid - 1
  return False


def checkpoint_native_valid(controller, cp, *, now_ns, previous=(), state_ns=None):
  """A changed checkpoint requires its exact source-to-applied receipt."""
  from openpilot.starpilot.flm.runtime_adapter_registry import baseline_values
  from openpilot.starpilot.lateral.controller_selection import SONATA_POLICY
  try:
    if not _fixed_sonata_gains(controller):
      return False
    values = tuple(controller.native_learning_provenance)
    if not values:
      return baseline_values(controller) == tuple(controller.native_learning_baseline)
    if len(values) < 14 or values[0] != 1. or any(not math.isfinite(value) for value in values):
      return False
    source_ns = (int(values[1]) << 32) | int(values[2])
    applied_ns = (int(values[3]) << 32) | int(values[4])
    host, dt, count = int(values[5]), values[6], int(values[7])
    if host not in (0, 1) or values[5] != host or count < 5 or count > 32 or values[7] != count or len(values) != 11 + 2 * count:
      return False
    if any(value < 0 or value > 0xffffffff or int(value) != value for value in values[1:5]):
      return False
    target = values[8:11]
    before, after = values[11:11 + count], values[11 + count:]
    if getattr(controller, 'controller_policy', None) == SONATA_POLICY:
      if (not _sonata_native_values(controller, cp, before, after, target, host) or
          not _sonata_writer_clock(source_ns, applied_ns, dt, target, previous, state_ns)):
        return False
    base = cp.lateralTuning.torque
    if (not _f32(.7 * float(base.latAccelFactor)) <= target[0] <= _f32(1.3 * float(base.latAccelFactor)) or
        abs(target[1]) > _f32(min(.5, .5 * float(base.latAccelFactor))) or
        not _f32(.5 * float(base.friction)) <= target[2] <= _f32(max(.1, 1.5 * float(base.friction)))):
      return False
    return bool(0 < source_ns <= applied_ns <= source_ns + 500_000_000 and
                0 < applied_ns <= now_ns and baseline_values(controller) == after and
                effective_native_valid(controller, cp) and _valid_transition(controller, cp, before, after, target, bool(host), dt))
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return False
