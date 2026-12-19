import math
from types import SimpleNamespace
import unittest

from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
from openpilot.starpilot.curve_speed.host import CurveHost, curve_shape
from openpilot.starpilot.curve_speed.learning import LearnedCurve
from openpilot.starpilot.curve_speed.target import DEFAULT_SHAPE, SONATA_HYBRID_SHAPE, CurveProfile, evaluate

MPH = 0.44704


class TestCarShape(unittest.TestCase):
  def test_default_shape_keeps_the_far_tight_margin(self):
    curve = LearnedCurve()
    profile = CurveProfile((0.004,), (30.0,), 100)
    assert evaluate(profile, curve, 35.0) == evaluate(profile, curve, 35.0, shape=DEFAULT_SHAPE)
    expected = math.sqrt(curve.comfort(0.004 * 1.23) / (0.004 * 1.23) + 0.6 * 30)
    self.assertAlmostEqual(evaluate(profile, curve, 35.0).speed_mps, expected)

  def test_sonata_takes_tight_curves_as_predicted(self):
    curve = LearnedCurve()
    profile = CurveProfile((0.01,), (60.0,), 100)  # 100 m radius, past every comfort floor
    expected = math.sqrt(curve.comfort(0.01) / 0.01 + 0.6 * 60)
    self.assertAlmostEqual(evaluate(profile, curve, 35.0, shape=SONATA_HYBRID_SHAPE).speed_mps, expected)
    assert evaluate(profile, curve, 35.0, shape=SONATA_HYBRID_SHAPE).speed_mps > evaluate(profile, curve, 35.0).speed_mps

  def test_sonata_holds_a_highway_set_speed_through_a_500_m_sweeper(self):
    curve = LearnedCurve()
    apex = CurveProfile((0.002,), (0.0,), 100)
    stock = evaluate(apex, curve, 74 * MPH).speed_mps
    sonata = evaluate(apex, curve, 74 * MPH, shape=SONATA_HYBRID_SHAPE).speed_mps
    assert stock < 65.5 * MPH  # the 1.65 m/s^2 prior: route 32 slowed from 73 to 64.7 mph here
    self.assertAlmostEqual(sonata, min(74 * MPH, math.sqrt(2.2 / 0.002)))
    assert sonata > 73.5 * MPH

  def test_comfort_floor_fades_out_and_never_lowers_learned_comfort(self):
    shape = SONATA_HYBRID_SHAPE
    assert shape.floor(0.001) == 2.2 and shape.floor(0.003) == 2.2
    self.assertAlmostEqual(shape.floor(0.0045), 2.1)
    assert shape.floor(0.0076) == 0.0 and shape.floor(0.02) == 0.0
    curve = LearnedCurve()
    previous = math.inf
    for k in [0.0005 * 1.1 ** i for i in range(40)]:
      speed = evaluate(CurveProfile((k,), (0.0,), 100), curve, 60.0, shape=shape).speed_mps
      stock = evaluate(CurveProfile((k,), (0.0,), 100), curve, 60.0).speed_mps
      assert speed >= stock - 1e-9  # only ever allows more speed than the stock envelope
      assert speed <= previous + 1e-9  # still slower for every tighter curve
      previous = speed
    assert DEFAULT_SHAPE.floor(0.001) == 0.0

  def test_host_selects_shape_by_car(self):
    assert curve_shape(SimpleNamespace(carFingerprint=HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID)) is SONATA_HYBRID_SHAPE
    assert curve_shape(SimpleNamespace(carFingerprint='HYUNDAI_SONATA')) is DEFAULT_SHAPE
    assert curve_shape(SimpleNamespace()) is DEFAULT_SHAPE
    host = CurveHost(replay=True)
    assert host.runtime.shape is DEFAULT_SHAPE
    sm = SimpleNamespace(logMonoTime={}, valid={}, alive={})
    host.sample(sm, SimpleNamespace(carFingerprint=HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID, openpilotLongitudinalControl=True), 1)
    assert host.runtime.shape is SONATA_HYBRID_SHAPE


if __name__ == '__main__':
  unittest.main()
