import math
import random
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import lateral
from opendbc.car.hyundai.values import CarControllerParams
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR


def reference_limits(apply_torque, apply_torque_last, driver_torque, LIMITS, steer_max=None):
  # The numpy implementation this module used before the scalar fast path.
  if steer_max is None:
    steer_max = LIMITS.STEER_MAX
  driver_max_torque = steer_max + (LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  driver_min_torque = -steer_max + (-LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  max_steer_allowed = max(min(steer_max, driver_max_torque), 0)
  min_steer_allowed = min(max(-steer_max, driver_min_torque), 0)
  apply_torque = np.clip(apply_torque, min_steer_allowed, max_steer_allowed)
  if apply_torque_last > 0:
    apply_torque = np.clip(apply_torque, max(apply_torque_last - LIMITS.STEER_DELTA_DOWN, -LIMITS.STEER_DELTA_UP),
                           apply_torque_last + LIMITS.STEER_DELTA_UP)
  else:
    apply_torque = np.clip(apply_torque, apply_torque_last - LIMITS.STEER_DELTA_UP,
                           min(apply_torque_last + LIMITS.STEER_DELTA_DOWN, LIMITS.STEER_DELTA_UP))
  return int(round(float(apply_torque)))


def same(a, b):
  if isinstance(a, float) and math.isnan(a):
    return isinstance(b, float) and math.isnan(b)
  return a == b and math.copysign(1, a) == math.copysign(1, b)


SPECIAL = (0, 1, -1, 0.0, -0.0, 0.5, -0.5, 2.5, 1e-300, -1e-300, 2**53 - 1, -(2**53 - 1), 2**53, -(2**53), 2**53 + 1, 2**63 - 1,
           1e16, -1e16, math.inf, -math.inf, math.nan, np.float64(1.5), np.int64(3), np.float32(-2.25), True, False)


def test_clip_matches_numpy_for_special_and_random_operands():
  rng = random.Random(0)
  values = list(SPECIAL)
  for _ in range(300):
    values.append(rng.randint(-600, 600))
    values.append(rng.uniform(-600, 600))
    values.append(float(rng.randint(-600, 600)))
  triples = [(rng.choice(values), rng.choice(values), rng.choice(values)) for _ in range(20000)]
  triples += [(v, lo, hi) for v in SPECIAL for lo in SPECIAL[:12] for hi in SPECIAL[:12]]
  for value, lower, upper in triples:
    try:
      expected = float(np.clip(value, lower, upper))
    except (OverflowError, TypeError) as error:
      with pytest.raises(type(error)):
        lateral._clip(value, lower, upper)
      continue
    actual = float(lateral._clip(value, lower, upper))
    assert same(actual, expected), (value, lower, upper, actual, expected)


@pytest.mark.parametrize('car', (CAR.HYUNDAI_SONATA_HYBRID, CAR.HYUNDAI_SONATA, CAR.KIA_EV6))
def test_driver_limits_match_numpy_reference(car):
  from opendbc.car import gen_empty_fingerprint
  CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
  params = CarControllerParams(CP)
  rng = random.Random(1)
  for _ in range(20000):
    steer_max = rng.choice((None, params.STEER_MAX, rng.randint(1, 600)))
    new = rng.randint(-700, 700)
    last = rng.randint(-450, 450)
    driver = rng.choice((rng.uniform(-400, 400), float(rng.randint(-400, 400)), 0.0, -0.0))
    assert lateral.apply_driver_steer_torque_limits(new, last, driver, params, steer_max) == \
      reference_limits(new, last, driver, params, steer_max)


def test_driver_limits_keep_numpy_refusals():
  params = SimpleNamespace(STEER_MAX=384, STEER_DELTA_UP=3, STEER_DELTA_DOWN=7, STEER_DRIVER_ALLOWANCE=50,
                           STEER_DRIVER_MULTIPLIER=2, STEER_DRIVER_FACTOR=1)
  for driver in (math.nan, math.inf, -math.inf):
    for new, last in ((10, 0), (-10, 5), (0, 0)):
      try:
        expected = reference_limits(new, last, driver, params)
      except (ValueError, OverflowError) as error:
        with pytest.raises(type(error)):
          lateral.apply_driver_steer_torque_limits(new, last, driver, params)
        continue
      assert lateral.apply_driver_steer_torque_limits(new, last, driver, params) == expected


def test_scalar_clip_module_is_the_lateral_clip():
  from opendbc.car.common import scalar_clip
  assert lateral._clip is scalar_clip.clip


def test_steering_pressed_filter_matches_numpy_counter():
  from opendbc.car.interfaces import CarStateBase
  rng = random.Random(2)
  for min_count in (0, 1, 5, 7):
    state = SimpleNamespace(steering_pressed_cnt=0)
    reference = 0
    for _ in range(4000):
      pressed = rng.random() < 0.55
      reference += 1 if pressed else -1
      reference = int(np.clip(reference, 0, min_count * 2 + 1))
      assert CarStateBase.update_steering_pressed(state, pressed, min_count) == (reference > min_count)
      assert type(state.steering_pressed_cnt) is int and state.steering_pressed_cnt == reference


def test_accel_clip_matches_numpy():
  from opendbc.car import ACCEL_MAX_TAKEOFF
  from opendbc.car.common.scalar_clip import clip
  rng = random.Random(3)
  values = [0.0, -0.0, -3.5, 2.0, ACCEL_MAX_TAKEOFF, -4.0, 9.0, math.nan, math.inf, -math.inf, 1e-320]
  values += [float(np.float32(rng.uniform(-6, 6))) for _ in range(5000)]
  for lower in (-3.5, -4.0, CarControllerParams.ACCEL_MIN):
    for value in values:
      expected = float(np.clip(value, lower, ACCEL_MAX_TAKEOFF))
      assert same(float(clip(value, lower, ACCEL_MAX_TAKEOFF)), expected), (value, lower)
