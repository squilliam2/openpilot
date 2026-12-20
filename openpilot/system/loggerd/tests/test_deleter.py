import os
from collections import namedtuple
from pathlib import Path
from collections.abc import Sequence
from unittest.mock import patch

from openpilot.common.params import Params
import openpilot.system.loggerd.deleter as deleter
from openpilot.system.loggerd.tests.loggerd_tests_common import UploaderTestCase

Stats = namedtuple("Stats", ['f_bavail', 'f_blocks', 'f_frsize'])


class TestDeleter(UploaderTestCase):
  # Deletion behavior is independent of file size; use smaller files to keep these tests fast.
  def make_file_with_data(self, f_dir: str, fn: str, size_mb: float = .001, lock: bool = False,
                          upload_xattr: bytes | None = None, preserve_xattr: bytes | None = None) -> Path:
    return super().make_file_with_data(f_dir, fn, size_mb, lock, upload_xattr, preserve_xattr)

  def fake_statvfs(self, d):
    return self.fake_stats

  def setup_method(self):
    self.f_type = "fcamera.hevc"
    super().openpilot_setup_method()
    self.fake_stats = Stats(f_bavail=0, f_blocks=10, f_frsize=4096)
    deleter.os.statvfs = self.fake_statvfs  # ty: ignore[invalid-assignment]  # test double

  def test_delete(self):
    f_path = self.make_file_with_data(self.seg_dir, self.f_type)
    assert deleter.deleter_step() == (True, str(f_path.parent))
    assert not f_path.exists()

  def assertDeleteOrder(self, f_paths: Sequence[Path]) -> None:
    deleted_order = []
    for _ in f_paths:
      out_of_space, deleted_path = deleter.deleter_step()
      assert out_of_space and deleted_path is not None
      deleted_order.append(next(f for f in f_paths if f.parent == Path(deleted_path)))

    assert deleted_order == f_paths, "Files not deleted in expected order"

  def test_delete_order(self):
    self.assertDeleteOrder([
      self.make_file_with_data(self.seg_format.format(0), self.f_type),
      self.make_file_with_data(self.seg_format.format(1), self.f_type),
      self.make_file_with_data(self.seg_format2.format(0), self.f_type),
    ])

  def test_delete_many_preserved(self):
    self.assertDeleteOrder([
      self.make_file_with_data(self.seg_format.format(0), self.f_type),
      self.make_file_with_data(self.seg_format.format(1), self.f_type, preserve_xattr=deleter.PRESERVE_ATTR_VALUE),
      self.make_file_with_data(self.seg_format.format(2), self.f_type),
    ] + [
      self.make_file_with_data(self.seg_format2.format(i), self.f_type, preserve_xattr=deleter.PRESERVE_ATTR_VALUE)
      for i in range(5)
    ])

  def test_delete_last(self):
    preserved = self.make_file_with_data(self.seg_format.format(0), self.f_type, preserve_xattr=deleter.PRESERVE_ATTR_VALUE)
    self.assertDeleteOrder([
      self.make_file_with_data(self.seg_format.format(1), self.f_type),
      self.make_file_with_data(self.seg_format2.format(0), self.f_type),
      preserved,
      self.make_file_with_data("boot", self.seg_format[:-4]),
      self.make_file_with_data("crash", self.seg_format2[:-4]),
    ])

  def test_delete_order_after_route_count_reset(self):
    old = [self.make_file_with_data(f"000000e8--dcc621904d--{i}", "qlog.zst") for i in range(2)]
    new = [self.make_file_with_data(f"00000007--29d39f1644--{i}", "qlog.zst") for i in range(2)]
    for n, f in enumerate(old + new):
      os.utime(f, (1_700_000_000 + n, 1_700_000_000 + n))
    self.assertDeleteOrder(old + new)

  def test_delete_order_ignores_video_deletion_and_unsynced_clock(self):
    old = self.make_file_with_data("000000e8--dcc621904d--0", "qlog.zst")
    unsynced = self.make_file_with_data("00000007--29d39f1644--0", "qlog.zst")
    synced = self.make_file_with_data("00000007--29d39f1644--1", "qlog.zst")
    for f, t in ((old, 1_700_000_000), (unsynced, 1_600_000_000), (synced, 1_800_000_000)):
      os.utime(f, (t, t))
    os.utime(old.parent, (1_900_000_000, 1_900_000_000))
    self.assertDeleteOrder([old, unsynced, synced])

  def test_no_delete_when_available_space(self):
    f_path = self.make_file_with_data(self.seg_dir, self.f_type)

    block_size = 4096
    available = (10 * 1024 * 1024 * 1024) / block_size  # 10GB free
    self.fake_stats = Stats(f_bavail=available, f_blocks=10, f_frsize=block_size)

    assert deleter.deleter_step() == (False, None)
    assert f_path.exists(), "File deleted with available space"

  def test_no_delete_with_lock_file(self):
    f_path = self.make_file_with_data(self.seg_dir, self.f_type, lock=True)

    assert deleter.deleter_step() == (True, None)
    assert f_path.exists(), "File deleted when locked"

  def test_clock_rollback_does_not_evict_current_drive_between_locks(self):
    route = "000000aa--0123456789"
    old = self.make_file_with_data("000000a9--9876543210--0", "qlog.zst")
    current = [self.make_file_with_data(f"{route}--{n}", "qlog.zst") for n in range(8)]
    for f in current:
      os.utime(f, (1_600_000_000, 1_600_000_000))
    params = Params()
    params.put("CurrentRoute", route, block=True)
    try:
      assert deleter._current_route() == route
      self.delete_one(old)
      assert deleter.deleter_step() == (True, None)
      assert all(f.is_file() for f in current)
    finally:
      params.remove("CurrentRoute")
    self.delete_one(current[0])

  def delete_one(self, f: Path):
    assert deleter.deleter_step() == (True, str(f.parent))
    assert not f.exists()

  def test_lock_protects_closed_siblings_if_params_unavailable(self):
    first = self.make_file_with_data(self.seg_format.format(0), "qlog.zst")
    last = self.make_file_with_data(self.seg_format.format(1), "qlog.zst")
    lock = last.parent / "rlog.lock"
    lock.touch()
    old = self.make_file_with_data(self.seg_format2.format(0), "qlog.zst")
    with patch.object(deleter, "Params", side_effect=OSError):
      self.delete_one(old)
      assert deleter.deleter_step() == (True, None)
      assert first.exists() and last.exists()
      lock.unlink()
      self.delete_one(first)

  def test_logger_rotation_while_scanning(self):
    a = self.make_file_with_data(self.seg_format.format(0), "qlog.zst")
    b = self.make_file_with_data(self.seg_format2.format(0), "qlog.zst")
    with patch.object(deleter, "_current_route", side_effect=[p.parent.name.rpartition('--')[0] for p in (a, b)]):
      assert deleter.deleter_step() == (True, None)
      assert a.exists() and b.exists()
