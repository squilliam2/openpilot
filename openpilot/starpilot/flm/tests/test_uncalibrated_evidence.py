"""Driving recorded before camera calibration completes is never Auto Learn evidence."""
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.starpilot.flm import offroad_processor as processor
from openpilot.starpilot.flm.offroad_route import RouteReceipt


def collect(calibration_by_segment, samples=(600, 600), *, service='liveCalibration', valid=True, live_baseline=None, missing=None, plans=None,
            receipts=None, phases=None):
  route = {'routeId': 'calibration-fixture'}
  receipt = RouteReceipt(route['routeId'], 'd' * 64, (), 'a' * 64, 1, 2, 3, ())
  cp = structs.CarParams.new_message(carFingerprint='HYUNDAI_SONATA_HYBRID' if live_baseline else '').as_reader()

  def event(kind, stamp, value):
    return SimpleNamespace(which=lambda: kind, logMonoTime=stamp, valid=True, **{kind: value})

  def read_control(row):
    return SimpleNamespace(
      control_ns=row.logMonoTime, state_ns=row.logMonoTime, source_receipt_ns=row.logMonoTime,
      controller_mode='sonata', controller_revision='fixture', baseline_revision='fixture',
      baseline_values=live_baseline(row.logMonoTime) if live_baseline else (), vehicle_model_anchor=(),
      route_configuration_scope='a' * 64 if live_baseline else '', enabled=True, active=True, valid=True,
      manual=False, override=False, fault=False, saturated=False, limited=False, native_required=False,
    )

  def tracking_events(stamp, segment, i):
    def row(**payload):
      return log.Event.new_message(valid=True, logMonoTime=stamp, **payload).as_reader()

    if missing != 'carState':
      yield row(carState={'vEgo': 25., 'canValid': True})
    if missing != 'carControl':
      yield row(carControl={'enabled': True, 'latActive': True, 'actuators': {'torque': .1, 'curvature': .1 / 25**2}})
    yield row(carOutput={'actuatorsOutput': {'torque': .1}})
    state = {'learningEvidence': {'version': 1}}
    if phases:
      torque, delay = phases[segment].split('_')
      if i % 25 == 0:
        yield row(lateralDelay={'status': 'estimated' if delay == 'estimated' else 'unestimated'})
      state['torqueTuning'] = {'version': 1, 'learned': torque == 'learned'}
    yield row(starpilotLateralState=state)
    torque = {'active': True, 'desiredLateralAccel': .1, 'actualLateralAccel': .09}
    if phases:
      import math
      torque.update(desiredLateralAccel=.12 * math.sin(i * .04), actualLateralAccel=.10 * math.sin((i - 12) * .04))
    yield row(controlsState={'lateralControlState': {'torqueState': torque}})

  def walk(root, selected, *, permitted, consume):
    for segment, count in enumerate(samples):
      start = 1_000_000_000 + 10_000_000_000 * segment
      events = [event('carParams', start, cp)]
      for i in range(count):
        stamp = start + 10_000_000 * i
        status = calibration_by_segment[segment]
        if callable(status):
          status = status(i)
        if status is not None and i % 25 == 0:
          row = event(service, stamp, SimpleNamespace(calStatus=status))
          row.valid = valid
          events.append(row)
        events.extend(tracking_events(stamp, segment, i))
        if plans is not None and i % 5 == 0 and plans(stamp) is not None:  # modeld's 20 Hz drivingModelData
          events.append(log.Event.new_message(valid=True, logMonoTime=stamp, drivingModelData={'big': plans(stamp)}).as_reader())
        if receipts is not None and i % 500 == 0 and receipts(stamp) is not None:  # modeld's load receipt, every 5 s
          events.append(log.Event.new_message(valid=True, logMonoTime=stamp, logMessage=receipts(stamp)).as_reader())
      consume(segment, events)
    return receipt

  with patch('openpilot.starpilot.flm.offroad_control_metadata.read_control_metadata', side_effect=read_control):
    return processor.collect_route_inputs(None, route, permitted=lambda: True, walker=walk)


def windows(inputs):
  return [w for rows in inputs.windows.values() for w in rows]


def test_calibrated_drive_keeps_every_window():
  baseline = collect(('calibrated', 'calibrated'))
  unknown = collect((None, None))  # Logs without calibration messages keep the original behavior.
  assert windows(baseline)
  assert [w.identity for w in windows(unknown)] == [w.identity for w in windows(baseline)]
  assert baseline.counts['uncalibrated_tracking_rows'] == 0


def test_fresh_install_calibration_produces_no_evidence():
  inputs = collect(('uncalibrated', 'uncalibrated'))
  assert windows(inputs) == []
  assert inputs.counts['uncalibrated_tracking_rows'] == 1200


def test_actual_logged_calibration_is_retained_and_excludes_recalibration_and_invalid_status():
  from openpilot.starpilot.flm.offroad_route import RETAIN

  assert {'extrinsicsCalibration', 'liveCalibration'} <= RETAIN
  inputs = collect(('recalibrating', 'calibrated'), service='extrinsicsCalibration')
  assert windows(inputs) and {w.points[0].segment for w in windows(inputs)} == {1}
  assert inputs.counts['uncalibrated_tracking_rows'] == 600
  invalid = collect(('calibrated', 'calibrated'), service='extrinsicsCalibration', valid=False)
  assert windows(invalid) == []


def test_only_calibrated_part_of_a_drive_is_used_and_windows_never_span_the_gap():
  inputs = collect(('uncalibrated', 'calibrated'))
  kept = windows(inputs)
  assert kept and {w.points[0].segment for w in kept} == {1}
  recalibrating_drive = collect(('calibrated', lambda i: 'recalibrating' if 200 <= i < 300 else 'calibrated'), samples=(0, 600))
  assert recalibrating_drive.counts['uncalibrated_tracking_rows'] == 100
  kept = windows(recalibrating_drive)
  assert any(w.points[-1].mono_ns < 13_000_000_000 for w in kept) and any(w.points[0].mono_ns >= 14_000_000_000 for w in kept)
  for window in kept:
    stamps = [p.mono_ns for p in window.points]
    gap_start, gap_end = 11_000_000_000 + 2_000_000_000, 11_000_000_000 + 3_000_000_000
    assert not any(gap_start <= stamp < gap_end for stamp in stamps)
    assert stamps[-1] < gap_start or stamps[0] >= gap_end


def sonata_baseline(stamp):
  factor = 2.7 + stamp / 1e12
  return (1., factor, 0., .1, 0., -factor, factor, 1.2)


@pytest.mark.parametrize('missing', ('carState', 'carControl'))
def test_sonata_incomplete_joins_cannot_count_as_evidence(missing):
  inputs = collect(('calibrated',), samples=(600,), live_baseline=sonata_baseline, missing=missing)
  assert inputs.counts['recorded_tracking'] == inputs.counts['missing_join'] == 600
  assert inputs.counts['joined_tracking'] == 0
  assert windows(inputs) == []


def test_hybrid_shared_views_survive_collection_and_proposal(monkeypatch):
  monkeypatch.setattr(processor, 'MAX_WINDOWS', 3)
  inputs = collect(('calibrated',), samples=(600,), live_baseline=sonata_baseline)
  result = processor._assess_inputs({'routeId': 'calibration-fixture'}, inputs, dict.fromkeys(processor.AMPLITUDE_NAMES, 0.), permitted=lambda: True)
  assert result.counts['qualified_whole_windows'] == result.counts['proposal_tracking_whole_windows'] == 3
  assert result.counts['diagnostic_whole_windows'] == 3
  assert result.counts['stable_qualified_whole_windows'] == 1
  with pytest.raises(ValueError, match='tracking window bound'):
    collect(('calibrated', 'calibrated'), samples=(600, 600), live_baseline=sonata_baseline)
  with pytest.raises(ValueError, match='tracking window bound'):
    collect(('calibrated',), samples=(600,))


def test_hybrid_shared_views_cannot_credit_independent_evidence(monkeypatch):
  from dataclasses import replace

  inputs = collect(('calibrated',), samples=(600,), live_baseline=sonata_baseline)
  cp, tracking, stable, raw = inputs.state['cp'], inputs.windows, inputs.stable_windows, inputs.raw_windows
  context, = stable
  parent, = stable[context]
  clone = replace(parent, points=tuple(replace(p) for p in parent.points))
  assert clone == parent
  monkeypatch.setattr(processor, 'MAX_WINDOWS', 3)
  assert processor._window_credit(cp, tracking, stable, {}, raw) == 1
  with pytest.raises(ValueError, match='proposal window bound'):
    processor._assess_inputs({'routeId': 'calibration-fixture'}, replace(inputs, stable_windows={context: [clone]}),
                             dict.fromkeys(processor.AMPLITUDE_NAMES, 0.), permitted=lambda: True)
  other = SimpleNamespace(carFingerprint='HYUNDAI_SONATA')
  for vehicle, short, long, baseline, diagnostic in (
    (other, tracking, stable, {}, raw),
    (cp, tracking, {'other': [parent]}, {}, raw),
    (cp, tracking, {context: [parent, parent]}, {}, raw),
    (cp, tracking, stable, {}, dict(raw, extra=[parent])),
    (cp, tracking, stable, stable, raw),
    (cp, {context: list(reversed(tracking[context]))}, stable, {}, raw),
  ):
    with pytest.raises(ValueError, match='window bound'):
      processor._window_credit(vehicle, short, long, baseline, diagnostic)


def test_hybrid_shared_views_cannot_double_count_or_reuse_mistimed_points(monkeypatch):
  from dataclasses import replace

  inputs = collect(('calibrated', 'calibrated'), samples=(600, 600), live_baseline=sonata_baseline)
  cp, tracking, stable, raw = inputs.state['cp'], inputs.windows, inputs.stable_windows, inputs.raw_windows
  context, = stable
  first, second = stable[context]
  monkeypatch.setattr(processor, 'MAX_WINDOWS', 6)
  assert processor._window_credit(cp, tracking, stable, {}, raw) == 2
  with pytest.raises(ValueError, match='window bound'):
    processor._window_credit(cp, tracking, {context: [first, first]}, {}, raw)
  # Exact identity alone does not allow a long final child.
  children = list(tracking[context])
  last = children[-1]
  late = replace(last.points[-1], mono_ns=last.points[-1].mono_ns + 30_000_000)
  children[-1] = replace(last, points=(*last.points[:-1], late))
  mistimed = replace(second, points=(*second.points[:-1], late))
  with pytest.raises(ValueError, match='window bound'):
    processor._window_credit(cp, {context: children}, {context: [first, mistimed]}, {}, raw)


def test_sonata_live_factor_changes_preserve_windows_but_pid_changes_split_them():
  def changed(stamp):
    return (*sonata_baseline(stamp)[:-1], 1.2 if stamp < 2_000_000_000 else 1.5)

  inputs = collect(('calibrated',), samples=(600,), live_baseline=sonata_baseline)
  assert inputs.counts['joined_tracking'] == 600
  assert inputs.counts['invalid_control_metadata'] == 0
  steady = windows(inputs)
  split = windows(collect(('calibrated',), samples=(600,), live_baseline=changed))
  assert steady and split
  assert any(w.points[0].mono_ns < 2_000_000_000 <= w.points[-1].mono_ns for w in steady)
  assert all(w.points[0].mono_ns >= 2_000_000_000 for w in split)
