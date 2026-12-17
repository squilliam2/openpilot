"""Driving recorded before camera calibration completes is never Auto Learn evidence."""
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car import structs
from openpilot.starpilot.flm import offroad_processor as processor
from openpilot.starpilot.flm.offroad_evidence import RoutePoint
from openpilot.starpilot.flm.offroad_route import RouteReceipt


def collect(calibration_by_segment, samples=(600, 600), *, service='liveCalibration', valid=True, live_baseline=None):
  route = {'routeId': 'calibration-fixture'}
  receipt = RouteReceipt(route['routeId'], 'd' * 64, (), 'a' * 64, 1, 2, 3, ())
  cp = structs.CarParams.new_message(carFingerprint='HYUNDAI_SONATA_HYBRID' if live_baseline else '').as_reader()
  lateral = SimpleNamespace(lateralControlState=SimpleNamespace(which=lambda: 'torqueState'))
  metadata = SimpleNamespace(learningEvidence=SimpleNamespace(version=1))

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

  def read_point(row, unused_companions, *, route, segment, context_key):
    stamp = row.logMonoTime
    return RoutePoint(route, segment, stamp, 'lateral_acceleration', context_key,
                      0.1, 0.09, 25.0, 0.1, 0.1, stamp, stamp, True, False, False, True)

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
        events.extend((event('starpilotLateralState', stamp, metadata), event('controlsState', stamp, lateral)))
      consume(segment, events)
    return receipt

  with (
    patch('openpilot.starpilot.flm.offroad_control_metadata.read_control_metadata', side_effect=read_control),
    patch.object(processor, 'read_point', side_effect=read_point),
  ):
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


def test_sonata_live_factor_changes_preserve_windows_but_pid_changes_split_them():
  def baseline(stamp):
    factor = 2.7 + stamp / 1e12
    return (1., factor, 0., .1, 0., -factor, factor, 1.2)

  def changed(stamp):
    return (*baseline(stamp)[:-1], 1.2 if stamp < 2_000_000_000 else 1.5)

  steady = windows(collect(('calibrated',), samples=(600,), live_baseline=baseline))
  split = windows(collect(('calibrated',), samples=(600,), live_baseline=changed))
  assert steady and split
  assert any(w.points[0].mono_ns < 2_000_000_000 <= w.points[-1].mono_ns for w in steady)
  assert all(w.points[0].mono_ns >= 2_000_000_000 for w in split)
