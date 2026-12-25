"""Check exact point storage without changing parked evidence or identity."""
from dataclasses import fields, replace
import math
import pytest

from openpilot.starpilot.flm import offroad_processor as processor
from openpilot.starpilot.flm.offroad_evidence import compact_segment, compare_same_windows, RoutePoint, RouteWindow, window_identity
from openpilot.starpilot.flm.tests.test_uncalibrated_evidence import collect, sonata_baseline


def test_storage_preserves_all_fields_and_does_not_fold_independent_samples():
  samples = tuple(
    RoutePoint('route', 8, 2**62 + i, 'lateral_acceleration', 'a'*64,
               -0. if i == 0 else -.123, +.123, 20., None if i % 2 else -.0, None if i % 3 else .058,
               2**63 + i, 2**64 - i - 1, bool(i&1), bool(i&2), bool(i&4), bool(i&8))
    for i in range(24)
  )
  w = RouteWindow(window_identity(samples), samples)
  independent = replace(w, points=tuple(replace(p) for p in samples))
  rows = {'a': [w, independent], 'b': [w]}
  compact_segment(8, rows)
  first, duplicate = rows['a']
  assert first.valid() and first.identity == w.identity
  assert first.points[0] is rows['b'][0].points[0]
  assert first.points[0] is not duplicate.points[0]
  for before, after in zip(samples, first.points, strict=True):
    assert before == after.original()
    for field in fields(RoutePoint):
      old, new = getattr(before, field.name), getattr(after, field.name)
      assert old == new and type(old) is type(new)
      if type(old) is float:
        assert math.copysign(1, old) == math.copysign(1, new)
  bad = {'x': [replace(w, points=(replace(samples[0], output_header_ns=2**64),))]}
  with pytest.raises(ValueError, match='Invalid source point'):
    compact_segment(8, bad)


def test_compact_grids_preserve_shared_identity_metrics_and_held_out_estimates(monkeypatch):
  inputs = collect(('calibrated', 'calibrated'), live_baseline=sonata_baseline)
  route = {'routeId': 'calibration-fixture', 'segments': [{}] * 334}
  previous = dict.fromkeys(processor.AMPLITUDE_NAMES, 0.)
  expected = processor.assess_recording(route, inputs, previous, permitted=lambda: True).report()
  rows, = inputs.windows.values()
  predicted = {w.identity: tuple(p.desired for p in w.points) for w in rows}
  metrics = compare_same_windows(tuple(rows), predicted)
  grids = inputs.windows, inputs.stable_windows, inputs.raw_windows
  first, second = rows[0], rows[-1]
  compact_segment(1, *grids)
  assert rows[0] is first and rows[-1] is not second
  assert compare_same_windows(tuple(rows), predicted) == metrics
  assert processor.assess_recording(route, inputs, previous, permitted=lambda: True).report() == expected
  monkeypatch.setattr(processor, 'MAX_LONG_HYBRID_WINDOWS', 6)
  assert processor._window_credit(inputs.state['cp'], inputs.windows, inputs.stable_windows, {}, inputs.raw_windows, long_hybrid=True) == 2


def test_only_long_eligible_recordings_use_compact_storage(monkeypatch):
  inputs = collect(('calibrated',), samples=(600,), live_baseline=sonata_baseline)
  original = processor._long_hybrid
  monkeypatch.setattr(processor, '_long_hybrid', lambda cp, route, baseline: original(cp, {'segments': [{}]*334}, baseline))
  packed = collect(('calibrated',), samples=(600,), live_baseline=sonata_baseline)
  assert packed.counts == inputs.counts
  for name in ('windows', 'stable_windows', 'raw_windows'):
    old, new = (next(iter(getattr(item, name).values())) for item in (inputs, packed))
    assert old and new
    for expected, stored in zip(old, new, strict=True):
      assert stored.identity == expected.identity
      assert tuple(p.original() for p in stored.points) == expected.points
