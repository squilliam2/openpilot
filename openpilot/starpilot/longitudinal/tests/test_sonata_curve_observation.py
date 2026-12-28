import math
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.starpilot.conditional_mode import curve
from openpilot.starpilot.longitudinal import enhanced_stop_runtime as runtime
from openpilot.starpilot.model_geometry import road_curvature


def _inputs(speed=15., curvature=.01, blinker=False):
  model = log.ModelDataV2.new_message()
  model.orientationRate.z = [0., -.125, .125] + [0.] * 30
  model.orientationRate.t = [i * .1 for i in range(33)]
  model.velocity.x = [15.] * 33
  car = structs.CarState.new_message()
  car.vEgo, car.leftBlinker = speed, blinker
  return model, car, {'controlsState': SimpleNamespace(curvature=curvature)}


def _both(model, car, sm):
  original = road_curvature(model, car.vEgo), curve.frozen_raw_curve(
    model, car.vEgo, sm['controlsState'].curvature, car.leftBlinker, car.rightBlinker)
  return original, runtime._stop_curve_inputs('HYUNDAI_SONATA_HYBRID', model, car, sm)


@pytest.mark.parametrize('speed', [0., 5., 5.01, 15., 80., 80.1, math.inf, math.nan])
@pytest.mark.parametrize('measured', [-.1, 0., .1, math.nan, True])
@pytest.mark.parametrize('blinker', [False, True])
def test_sonata_single_packet_keeps_geometry_independent_from_curve_validity(speed, measured, blinker):
  m, c, sm = _inputs(speed, measured, blinker)
  expected, actual = _both(m.as_reader(), c.as_reader(), sm)
  assert actual == expected
  if math.isfinite(speed) and speed <= 80. and type(measured) is bool:
    assert actual[0] is not None and actual[1] is None


@pytest.mark.parametrize('speed_count', [0, 1, 32, 33, 34])
@pytest.mark.parametrize('last', [0., 100., -1., math.nan, math.inf])
def test_sonata_single_packet_preserves_shape_and_value_checks(speed_count, last):
  model, car, sm = _inputs()
  model.velocity.x = [15.] * (speed_count - 1) + [last] if speed_count else []
  expected, actual = _both(model.as_reader(), car.as_reader(), sm)
  assert actual == expected
  if speed_count != 33 or not 0. <= last <= 100.:
    assert actual == (None, None)


def test_only_typed_immutable_sonata_hybrid_packets_share_a_geometry_read():
  model, car, sm = _inputs()
  frozen, cs = model.as_reader(), car.as_reader()
  shared = 'HYUNDAI_SONATA_HYBRID'
  with patch.object(runtime, 'frozen_curve_observation', wraps=curve.frozen_curve_observation) as both, \
       patch.object(curve, 'frozen_road_curvature', wraps=road_curvature) as observed, \
       patch.object(runtime, 'road_curvature', wraps=road_curvature) as separate:
    expected = runtime._stop_curve_inputs(shared, frozen, cs, sm)
    assert (both.call_count, observed.call_count, separate.call_count) == (1, 1, 0)
    for owner, m, c in [(shared, model, cs), (shared, frozen, car), ('HYUNDAI_SONATA', frozen, cs)]:
      assert runtime._stop_curve_inputs(owner, m, c, sm) == expected
    assert (both.call_count, observed.call_count, separate.call_count) == (1, 4, 3)


def test_partial_external_payload_cannot_reuse_the_first_read_as_a_valid_second_observation():
  _, cs, sm = _inputs()
  model = SimpleNamespace(orientationRate=SimpleNamespace(z=iter([0.] * 33), t=iter([0.] * 33)), velocity=SimpleNamespace(x=iter([15.] * 33)))
  geometry, flags = runtime._stop_curve_inputs('HYUNDAI_SONATA_HYBRID', model, cs.as_reader(), sm)
  assert geometry == (0., 1.) and flags is None
