"""A forward cloverleaf projects backwards on camera x after a quarter turn."""
from dataclasses import replace
import math
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.curve_speed.learning import LearnedCurve
from openpilot.starpilot.curve_speed.runtime import Frame, Runtime
from openpilot.starpilot.curve_speed.target import CurveProfile, DEFAULT_SHAPE, SONATA_HYBRID_SHAPE, evaluate


def arc(sign=1.0):
  t = list(ModelConstants.T_IDXS)
  heading = [sign * 0.2 * v for v in t]
  return SimpleNamespace(
    position=SimpleNamespace(t=t.copy(), x=[sign * 75. * math.sin(a) for a in heading],
                             y=[sign * 75. * (1. - math.cos(a)) for a in heading]),
    orientation=SimpleNamespace(t=t.copy(), z=heading),
    orientationRate=SimpleNamespace(t=t.copy(), z=[sign * .2] * len(t)),
    velocity=SimpleNamespace(t=t.copy(), x=[15.] * len(t)))


@pytest.mark.parametrize('sign', [-1., 1.])
def test_forward_arc_requires_sonata_and_preserves_every_point(sign):
  model = arc(sign)
  assert model.position.x[-1] < model.position.x[-2]
  # Upstream accepts the monotone prefix. Only this Hybrid can verify the full signed arc.
  prefix = CurveProfile.from_model(model, 10)
  count = next(i for i in range(1, 33) if model.position.x[i] < model.position.x[i-1])
  assert prefix is not None and len(prefix.distances) == count < 33
  assert prefix.distances == tuple(model.position.x[:count])
  assert prefix.speeds == tuple(model.velocity.x[:count])
  profile = CurveProfile.from_model(model, 10, sonata=True)
  assert profile is not None and len(profile.distances) == 33
  assert profile.distances[-1] == pytest.approx(150., abs=.15)
  assert all(b > a for a, b in zip(profile.distances, profile.distances[1:], strict=False))
  assert all(math.isclose(k, sign / 75.) for k in profile.curvatures)


@pytest.mark.parametrize('field,axis,index,value', [
  ('position', 'x', 3, -1.), ('position', 'x', 4, 0.), ('position', 'y', 31, math.nan),
  ('position', 'y', 31, -1.), ('position', 'x', 32, 0.), ('orientation', 'z', 26, 0.),
  ('velocity', 'x', 30, 0.), ('velocity', 'x', 32, -1.), ('velocity', 'x', 10, math.inf),
  ('orientationRate', 'z', 30, -.2), ('orientationRate', 'z', 30, math.nan),
  ('position', 't', 7, 0.), ('velocity', 't', 6, .01), ('orientation', 't', 32, 7.),
  ('orientationRate', 't', 32, math.nan)])
def test_bad_path_is_never_sorted_clamped_or_truncated(field, axis, index, value):
  model = arc()
  getattr(getattr(model, field), axis)[index] = value
  assert CurveProfile.from_model(model, 10, sonata=True) is None


def test_incomplete_arc_rejected():
  model = arc()
  del model.position.y[-1]
  assert CurveProfile.from_model(model, 10, sonata=True) is None
  del model.position.y
  assert CurveProfile.from_model(model, 10, sonata=True) is None


@pytest.mark.parametrize('sign', [-1., 1.])
def test_approach_reserve_requires_a_sustained_tight_bend(sign):
  comfort = LearnedCurve()
  k = sign * .014
  distances = (50., 60., 70.)
  curve = CurveProfile((k, k, k), distances, 1)
  result = evaluate(curve, comfort, 35., shape=SONATA_HYBRID_SHAPE)
  single = evaluate(CurveProfile((k,), (50.,), 1), comfort, 35., shape=SONATA_HYBRID_SHAPE)
  assert result.speed_mps < single.speed_mps
  assert result.binding_distance_m == 60.  # actual physical point
  assert result.speed_mps**2 == pytest.approx(comfort.comfort(abs(k)) / abs(k) + .6 * 35)
  for other in (replace(curve, curvatures=(k, -k, k)), replace(curve, distances=(50., 52., 54.))):
    assert evaluate(other, comfort, 35., shape=SONATA_HYBRID_SHAPE) == single
  for shape, curvature in ((SONATA_HYBRID_SHAPE, .003), (DEFAULT_SHAPE, k)):
    assert evaluate(replace(curve, curvatures=(curvature,) * 3), comfort, 35., shape=shape) == evaluate(
      CurveProfile((curvature,), (50.,), 1), comfort, 35., shape=shape)


@pytest.mark.parametrize('change', [
  {'long_active': False}, {'enabled': False}, {'system_longitudinal': False}, {'force_decel': True},
  {'gas_pressed': True}, {'brake_pressed': True}, {'blinker': True}, {'inputs_fresh': False},
  {'now_ns': 1_500_000_000}, {'following_lead': True}, {'following_lead': None}])
def test_arc_does_not_bypass_authority_or_freshness(change):
  t = 1_000_000_000
  profile = CurveProfile.from_model(arc(), t, sonata=True)
  frame = Frame(t, t, True, profile, True, True, True, False, 30., 20., 0., False, False, False, False, following_lead=False)
  runtime = Runtime(enabled=True, no_lead=True)
  runtime.shape = SONATA_HYBRID_SHAPE
  assert runtime.step(replace(frame, **change)).ceiling_mps is None
  runtime.reset()
  assert runtime.step(frame).ceiling_mps is not None
  assert runtime.step(replace(frame, now_ns=t + 50_000_000)).ceiling_mps is None  # repeated model
