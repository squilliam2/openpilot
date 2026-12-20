"""Card per-cycle caches must return exactly what the uncached code returns."""
import enum
import math
import random
import sys

import pytest

from opendbc.car import steering_projection as sp
from opendbc.car.steering_projection import TorqueProjection, projection_to_dict, projection_from_dict
from openpilot.starpilot.flm import physical_input_observation as physical
from openpilot.starpilot.flm.feedback_observation import applied_digest
from openpilot.starpilot.flm.fullrate_collector import AppliedEvidence

LIMITS = (('STEER_DELTA_UP', 3.0), ('STEER_DELTA_DOWN', 7.0), ('STEER_DRIVER_ALLOWANCE', 50.0),
          ('STEER_DRIVER_MULTIPLIER', 2.0), ('STEER_DRIVER_FACTOR', 1.0))


def witness(frame=103, torque=0.08727696537971497, **changes):
  fields = {'version': 1, 'family': 'hyundai', 'fingerprint': 'HYUNDAI_SONATA_HYBRID', 'flags': 16848256,
            'codec_id': 'hyundai.LKAS11', 'mapping_kind': 'round', 'frame': frame, 'requested_torque': torque,
            'codec_input_torque': torque, 'unlimited_raw': 34, 'final_raw': 34, 'effective_max': 384.0, 'lookup_x': (),
            'lookup_y': (), 'limiter_kind': 'driver', 'previous_torque': 34.0, 'measured_torque': -68.0, 'limits': LIMITS,
            'shape': (), 'steer_requested': True, 'can_address': 832, 'can_bus': 0, 'can_data': b'\x13\x00",vA\xc5\x12',
            'reported_torque': 0.0885416641831398}
  fields.update(changes)
  return TorqueProjection(**fields)


def uncached(value):
  return sp._projection_values(value._asdict(), normalize=False) if isinstance(value, TorqueProjection) else None


@pytest.fixture(autouse=True)
def fresh_projection_cache():
  sp._last_projection = (None, None)
  yield
  sp._last_projection = (None, None)


def test_projection_memo_returns_equal_independent_copies():
  w = witness()
  first = projection_to_dict(w)
  assert first == uncached(w) and sp._last_projection[0] is w
  first['frame'] = -1  # a caller's edit never leaks into the next caller
  second = projection_to_dict(w)
  assert second == uncached(w) and second is not first
  assert projection_from_dict(second) == w


def test_projection_memo_follows_a_new_witness_and_keeps_rejections_uncached():
  a, b = witness(103), witness(104, torque=0.1)
  assert projection_to_dict(a) == uncached(a)
  assert projection_to_dict(b) == uncached(b) and projection_to_dict(b)['frame'] == 104
  bad = witness(effective_max=0.0)
  assert projection_to_dict(bad) is None and sp._last_projection[0] is b
  assert projection_to_dict('not a projection') is None and sp._last_projection[0] is b


def test_projection_memo_never_holds_mutable_rows_or_subclasses():
  rows = [['STEER_DELTA_UP', 3.0], ['STEER_DELTA_DOWN', 7.0], ['STEER_DRIVER_ALLOWANCE', 50.0],
          ['STEER_DRIVER_MULTIPLIER', 2.0], ['STEER_DRIVER_FACTOR', 1.0]]
  mutable = witness(limits=rows)
  assert projection_to_dict(mutable) == uncached(mutable) and sp._last_projection[0] is None
  rows[0][1] = -1.0  # now invalid: the uncached validation must see it
  assert projection_to_dict(mutable) is None
  listed = witness(lookup_x=[], lookup_y=[])
  assert projection_to_dict(listed) == uncached(listed) and sp._last_projection[0] is None

  class Sub(TorqueProjection):
    pass
  sub = Sub(*witness())
  assert projection_to_dict(sub) == uncached(sub) and sp._last_projection[0] is None

  class Name(str):
    pass
  named = witness(limits=tuple((Name(n), v) for n, v in LIMITS))
  assert projection_to_dict(named) == uncached(named) and sp._last_projection[0] is None


def test_applied_digest_is_unchanged_by_the_memo():
  w = witness()
  evidence = AppliedEvidence(1, 2, 3, 'normalized_torque', 0.0885416641831398, True, True, False, False, False, True, w,
                             carrier_frame=104, carrier_observed_ns=3)
  sp._last_projection = (None, None)
  cold = applied_digest(evidence)
  warm = applied_digest(evidence)
  body = {name: getattr(evidence, name) for name in AppliedEvidence.__dataclass_fields__ if name != 'projection'}
  body['projection'] = uncached(w)
  assert cold == warm == physical._body_digest_original(body)


class Color(enum.IntEnum):
  RED = 1


class S(str):
  pass


class IntSub(int):
  pass


class F(float):
  pass


@pytest.mark.parametrize('value', [
  {'a': Color.RED}, {'a': S('x')}, {'a': IntSub(3)}, {'a': F(1.5)}, (Color.RED,), [S('x')], {S('k'): 1},
  {'a': True, 'b': False, 'c': None, 'd': 0, 'e': -0.0, 'f': 2**70, 'g': -2**70, 'h': b'\x00\xff', 'i': 'ü🙂"\\\n'},
  {'nested': {'t': (1, 2.5, 'x', None), 'l': [[], (), {}]}}, 0.1, -0.0, 7, 'x', None, True, b'', (), [], {},
])
def test_direct_typed_json_matches_original_or_refuses_identically(value):
  try:
    expected = physical._body_digest_original(value)
  except Exception as error:
    with pytest.raises(type(error), match=str(error)):
      physical._body_digest_python(value)
    return
  assert physical._body_digest_python(value) == expected


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, {'a': math.nan}, [math.inf], {1: 2}, {'a': object()},
                                   {'a': bytearray(b'x')}, {'a': {'b': {2: 1}}}])
def test_direct_typed_json_refusals_are_the_original_errors(value):
  with pytest.raises(ValueError) as original:
    physical._body_digest_original(value)
  with pytest.raises(type(original.value), match=str(original.value)):
    physical._body_digest_python(value)


@pytest.mark.parametrize('depth', (physical._DIRECT_MAX_DEPTH - 1, physical._DIRECT_MAX_DEPTH, physical._DIRECT_MAX_DEPTH + 1, 200))
@pytest.mark.parametrize('container', ('dict', 'list', 'tuple'))
def test_deep_bodies_beyond_the_direct_bound_use_the_original_transform(depth, container):
  value = 1.5
  for i in range(depth):
    value = {str(i): value} if container == 'dict' else [value] if container == 'list' else (value,)
  assert physical._body_digest_python(value) == physical._body_digest_original(value)


def test_recursion_limit_behaviour_is_the_original():
  value = 0
  for _ in range(sys.getrecursionlimit() + 50):
    value = [value]
  with pytest.raises(RecursionError):
    physical._body_digest_original(value)
  with pytest.raises(RecursionError):
    physical._body_digest_python(value)


def test_random_card_like_bodies_match_the_original():
  rng = random.Random(7)
  for _ in range(3000):
    w = witness(frame=rng.randrange(2**32), torque=rng.uniform(-1, 1), measured_torque=rng.choice((rng.uniform(-500, 500), -0.0, 0.0)),
                unlimited_raw=rng.choice((None, rng.randrange(-384, 385))), final_raw=rng.randrange(-384, 385),
                can_data=bytes(rng.randrange(256) for _ in range(8)))
    body = {'control_ns': rng.randrange(2**63), 'domain': 'normalized_torque', 'applied': rng.uniform(-1, 1),
            'valid': rng.random() < .5, 'projection': uncached(w),
            'actuators': {'gas': 0.0, 'torque': rng.uniform(-1, 1), 'longControlState': rng.choice(('off', 'pid', 'stopping'))}}
    assert physical._body_digest_python(body) == physical._body_digest_original(body)
