"""Long recordings are reviewed whole regardless of length."""

from pathlib import Path
from unittest.mock import patch

import pytest

from openpilot.starpilot.flm.offroad_partial import partial_inventory, walk_partial_route
from openpilot.starpilot.flm.offroad_route import MAX_SEGMENTS, PartialRouteReceipt, RouteInputError, latest_route, source_revisions
from openpilot.starpilot.flm.offroad_store import RouteStorage
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as fixtures
from openpilot.starpilot.flm.tests import test_offroad_fault_isolation as recordings


OLD_SEGMENT_CAP = 360
LONG = OLD_SEGMENT_CAP + 15  # longer than the old six-hour cap


def test_drives_longer_than_the_old_cap_are_reviewed_whole(tmp_path):
  assert MAX_SEGMENTS >= 16384
  root = tmp_path / 'logs'
  maker = recordings.TestPartialDriveReview()
  for number in range(LONG):
    name, path, _ = maker.segment(root, 18, number, ending='endOfRoute' if number == LONG - 1 else 'endOfSegment')
  params, worker = recordings.TestRouteFaultIsolation().setup_worker(str(tmp_path), name)
  saved = fixtures.TestSavedSetupCapacity.row(1)
  assert RouteStorage(params).save(saved, expected=None, authorized=lambda: True)
  inventory = latest_route(params, root, permitted=lambda: True, inventory_only=True)
  assert inventory.get('selection_error') is None, inventory.get('selection_error')
  assert len(inventory['segments']) == LONG
  result = worker.run_once()
  assert not result.get('partial_drive'), result
  assert result['analysis_counts']['recorded_lateral_request_rows'] == LONG * 50
  # One damaged late segment costs only that segment: every other segment is still reviewed (no sub-sampling).
  revisions = source_revisions(root, inventory)
  path.write_bytes(b'damaged late segment')
  assert source_revisions(root, inventory) != revisions
  later = worker.run_once()
  assert later['partial_drive'] and later['partial_segments'] == [LONG - 1, LONG]
  assert later['analysis_counts']['recorded_lateral_request_rows'] == (LONG - 1) * 50


def test_byte_limit_retains_only_already_decoded_complete_segments(tmp_path):
  maker = recordings.TestPartialDriveReview()
  name, first, _ = maker.segment(tmp_path, 18, 0)
  maker.segment(tmp_path, 18, 1, ending='endOfRoute')
  route = partial_inventory(tmp_path, name, permitted=lambda: True)
  consumed = []
  with patch('openpilot.starpilot.flm.offroad_partial.MAX_TOTAL_BYTES', first.stat().st_size):
    receipt = walk_partial_route(tmp_path, route, permitted=lambda: True, consume=lambda n, rows: consumed.append(n))
  assert type(receipt) is PartialRouteReceipt and consumed == [0]
  assert receipt.omitted_segments == ((1, 'Partial input byte bound reached'),)
  assert receipt.completed_wall_ns == 0


def test_real_duplicate_segment_numbers_still_refuse(tmp_path):
  name, first, _ = recordings.TestPartialDriveReview().segment(tmp_path, 18, 0)
  alias = Path(str(first.parent)[:-1] + '00')
  alias.mkdir()
  (alias / first.name).write_bytes(first.read_bytes())
  with pytest.raises(RouteInputError, match='Duplicate original segment number'):
    partial_inventory(tmp_path, name, permitted=lambda: True)


def test_many_missing_segments_still_record_the_review(tmp_path):
  from openpilot.starpilot.flm.offroad_worker import MAX_LISTED_OMISSIONS
  root = tmp_path / 'logs'
  maker = recordings.TestPartialDriveReview()
  total, missing = 1300, 1250  # far more omissions than one 32 KB checkpoint document could list
  paths = []
  for number in range(total):
    name, path, _ = maker.segment(root, 18, number, ending='endOfRoute' if number == total - 1 else 'endOfSegment')
    paths.append(path)
  for path in paths[20:20 + missing]:
    path.write_bytes(b'damaged')
  params, worker = recordings.TestRouteFaultIsolation().setup_worker(str(tmp_path), name)
  result = worker.run_once()
  assert result['partial_drive'] and result['partial_segments'] == [total - missing, total]
  assert len(result['omitted_segments']) == MAX_LISTED_OMISSIONS
  assert worker.cache.latest()['result']['partial_segments'] == [total - missing, total]


def test_long_drive_without_its_end_marker_is_still_reviewed_whole(tmp_path):
  # Upstream (Nov 30) recovers a drive whose end marker never arrived. On best that recovery must still
  # read every segment of a long drive (no 32-segment sample, no 180-segment cap).
  root = tmp_path / 'logs'
  maker = recordings.TestPartialDriveReview()
  for number in range(LONG):
    name, _, _ = maker.segment(root, 18, number, ending='endOfSegment')
  params, worker = recordings.TestRouteFaultIsolation().setup_worker(str(tmp_path), name)
  saved = fixtures.TestSavedSetupCapacity.row(1)
  assert RouteStorage(params).save(saved, expected=None, authorized=lambda: True)
  result = worker.run_once()
  assert result['partial_drive'] and result['partial_segments'] == [LONG, LONG], result
  assert result['analysis_counts']['recorded_lateral_request_rows'] == LONG * 50


@pytest.mark.parametrize('uploaded', ['qlog.zst', 'qlog.bz2', 'rlog.zst'])
def test_upload_during_fit_preserves_full_log_review_only_for_unused_qlog(tmp_path, uploaded):
  from openpilot.system.loggerd.xattr_cache import setxattr

  root = tmp_path / 'logs'
  name, path, _ = recordings.TestPartialDriveReview().segment(root, 18, 0, ending='endOfRoute')
  target = path.with_name(uploaded)
  if target != path:
    target.write_bytes(b'companion')
  _, worker = recordings.TestRouteFaultIsolation().setup_worker(str(tmp_path), name)
  assess = worker.assessor

  def upload(*args, **kwargs):
    result = assess(*args, **kwargs)
    before = target.stat()
    setxattr(str(target), 'user.upload', b'1')
    after = target.stat()
    assert before.st_ctime_ns != after.st_ctime_ns and before.st_mtime_ns == after.st_mtime_ns
    return result

  worker.assessor = upload
  if target == path:
    with pytest.raises(ValueError, match='Source or settings changed after fitting'):
      worker.run_once()
  else:
    assert worker.run_once()['completed_route'] == name
    route = partial_inventory(root, name, permitted=lambda: True)
    before = source_revisions(root, route)
    target.write_bytes(b'changed size')
    assert source_revisions(root, route) != before
