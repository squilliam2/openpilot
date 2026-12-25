"""Preserve eligibility and source identity on long parked reviews."""
from dataclasses import replace
import json
from types import SimpleNamespace

import pytest
import zstandard as zstd

from openpilot.cereal import log
from openpilot.starpilot.flm import offroad_analysis as analysis, offroad_processor as processor
from openpilot.starpilot.flm.offroad_daemon import StatusReport, _device_status_snapshot
from openpilot.starpilot.flm.offroad_partial import analyze_partial, partial_inventory, walk_partial_route
from openpilot.starpilot.flm.tests import test_offroad_fault_isolation as recordings
from openpilot.starpilot.flm.tests.test_uncalibrated_evidence import collect, sonata_baseline
from openpilot.starpilot.galaxy.drive_history import MAX_ROOT_ENTRIES


def test_hybrid_extended_grid_keeps_all_original_windows(monkeypatch):
  inputs = collect(('calibrated', 'calibrated'), live_baseline=sonata_baseline)
  route = {'routeId': 'calibration-fixture', 'segments': [{}] * 334}
  previous = dict.fromkeys(processor.AMPLITUDE_NAMES, 0.)
  original = processor.assess_recording(route, inputs, previous, permitted=lambda: True).report()
  assert original['counts']['qualified_whole_windows'] == 6
  monkeypatch.setattr(processor, 'MAX_WINDOWS', 3)
  monkeypatch.setattr(analysis, 'MAX_WINDOWS', 3)
  with pytest.raises(ValueError, match='proposal window bound'):
    processor.assess_recording({'routeId': route['routeId']}, inputs, previous, permitted=lambda: True)
  recovered = processor.assess_recording(route, inputs, previous, permitted=lambda: True).report()
  assert recovered == original
  assert not recovered['automatically_saved']
  assert not recovered['road_improvement_confirmed']
  monkeypatch.setattr(processor, 'MAX_LONG_HYBRID_WINDOWS', 5)
  with pytest.raises(ValueError, match='proposal window bound'):
    processor.assess_recording(route, inputs, previous, permitted=lambda: True)


def test_hybrid_extension_never_admits_other_vehicle_oversized_rows_or_baseline():
  inputs = collect(('calibrated',), samples=(600,), live_baseline=sonata_baseline)
  cp, raw = inputs.state['cp'], inputs.raw_windows
  route = {'segments': [{}] * 334}
  assert processor._long_hybrid(cp, route, {})
  assert not processor._long_hybrid(cp, route, inputs.stable_windows)
  assert not processor._long_hybrid(cp, {'segments': [{}] * 32}, {})
  gas = SimpleNamespace(carFingerprint='HYUNDAI_SONATA')
  assert not processor._long_hybrid(gas, route, {})
  window = next(iter(raw.values()))[0]
  dense = {'key': [replace(window, points=window.points * 2)]}
  for vehicle, baseline, diagnostic in ((gas, {}, raw), (cp, inputs.stable_windows, raw), (cp, {}, dense)):
    with pytest.raises(ValueError, match='tracking window bound'):
      processor._window_credit(vehicle, inputs.windows, inputs.stable_windows, baseline, diagnostic, long_hybrid=True)


@pytest.mark.parametrize('total', (181, 334, MAX_ROOT_ENTRIES, MAX_ROOT_ENTRIES + 1))
def test_progress_survives_long_drive_and_permission_loss(tmp_path, total):
  progress = {'phase': 'reading', 'completed': 166, 'total': total}
  report = StatusReport(path=tmp_path / 'review.json')
  report.analyzing({'status': 'fitting', 'reason': 'analyzing_last_completed_drive', 'analysis_progress': progress})
  report.publish()
  details = json.loads(report.path.read_text())['current']['details']
  valid = total <= MAX_ROOT_ENTRIES
  assert details['Parked analysis progress'] == ['reading', *([166, total] if valid else [None, None])]
  snapshot = _device_status_snapshot(SimpleNamespace(seen={}, recv_time={}), None, progress)
  assert snapshot == ({'original_segments_reviewed': 166, 'original_segments_available': total} if valid else {})


def test_clock_gaps_stay_excluded_and_source_receipt_does_not_change(tmp_path):
  maker = recordings.TestPartialDriveReview()
  root = tmp_path / 'logs'
  name, _, _ = maker.segment(root, 18, 0)
  for segment in (1, 2):
    _, path, _ = maker.segment(root, 18, segment)
    rows = []
    for event in log.Event.read_multiple_bytes(zstd.ZstdDecompressor().decompress(path.read_bytes())):
      message = event.as_builder()
      if message.which() == 'clocks':
        if segment == 1:
          continue
      else:
        message.logMonoTime += 10_100_000_000
      rows.append(message.to_bytes())
    path.write_bytes(zstd.ZstdCompressor().compress(b''.join(rows)))
  maker.segment(root, 18, 3, fault='truncated')
  route = partial_inventory(root, name, permitted=lambda: True)
  consumed = []
  receipt = walk_partial_route(root, route, permitted=lambda: True, consume=lambda num, events: consumed.append(num))
  assert consumed == [0]
  assert [n for n, reason in receipt.omitted_segments] == [1, 2, 3]
  result = analyze_partial(root, name, recordings.values(), permitted=lambda: True)
  assert result.receipt == receipt
  assert result.counts['excluded_clock_segments'] == 2
  assert result.counts['original_segments_reviewed'] == 1
  assert not receipt.truncated_tail
  report = StatusReport(path=tmp_path / 'report.json')
  report.set({'status': 'collecting', 'reason': 'partial_drive_provisional_only', 'analysis_counts': result.counts,
              'partial_drive': True, 'partial_segments': [1, 4], 'omitted_segments': [list(row) for row in receipt.omitted_segments]})
  report.publish()
  details = json.loads(report.path.read_text())['current']['details']
  assert details['Sections excluded for clock timing'] == 2
