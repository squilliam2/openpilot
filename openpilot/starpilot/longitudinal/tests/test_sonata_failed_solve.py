"""Fault handling with real native returns and finite controller inputs."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import cut_in, road, sonata


class CountingReader:
  """Count optimizer output reads. Keep the native solver, return code and timers intact."""
  def __init__(self, native):
    self.native = native
    self.reads = 0
    self.elapsed = None

  def __getattr__(self, key):
    return getattr(self.native, key)

  def get(self, *args):
    self.reads += 1
    return self.native.get(*args)

  def get_stats(self, key):
    value = self.native.get_stats(key)
    if key == 'time_tot':
      self.elapsed = float(value[0])
    return value


def test_failed_result_is_not_read_and_diagnostic_throttle_resets(monkeypatch):
  mpc = LongitudinalPlanner(sonata()).mpc
  reader = CountingReader(mpc.solver)
  mpc.solver = reader
  warnings = []
  monkeypatch.setattr(long_mpc, 'cloudlog', SimpleNamespace(warning=warnings.append))
  clock = SimpleNamespace(monotonic=lambda: clock.now)
  monkeypatch.setattr(long_mpc, 'time', clock)
  sm, _ = road(0)
  cut_in(sm, 25., -3.5, 34)
  # Errors at 1 s and after explicit reset must both log immediately. An uninterrupted
  # duplicate logs again only after five seconds. Intervening success starts a new episode.
  for now, bad, reset, count in [(0., False, False, 0), (1., True, False, 1), (1.05, True, False, 1),
                                 (6., True, False, 1), (6.01, True, False, 2), (6.02, False, False, 2),
                                 (6.03, True, False, 3), (6.04, True, True, 4), (6.05, False, False, 4)]:
    clock.now = now
    if reset:
      mpc.reset()
      assert mpc.last_cloudlog_t == 0 and mpc.failed_solve is None
    reader.reads, reader.elapsed = 0, None
    mpc.set_cur_state(20., .4)
    previous = (mpc.x_sol, mpc.u_sol, mpc.v_solution, mpc.a_solution, mpc.j_solution)
    frozen = tuple(x.tobytes() for x in previous)
    if bad:
      # Only the internal warm-start guess is corrupted. The cost denominator v + 10
      # vanishes, exercising native optimizer failure without changing its return value.
      mpc.solver.set(5, 'x', np.array([1., -10., .2]))
    mpc.update(sm['radarState'], follow_seconds=1.55)
    assert len(warnings) == count and mpc.solution_status == 0
    assert reader.elapsed is not None
    if bad:
      assert mpc.failed_solve is not None and mpc.failed_solve.status != 0
      assert mpc.failed_solve.follow_seconds == pytest.approx(1.55)
      assert mpc.failed_solve.duration == reader.elapsed
      assert not reader.reads and not np.any(mpc.params)
      assert not np.any(mpc.x_sol) and not np.any(mpc.u_sol)
      assert tuple(x.tobytes() for x in previous) == frozen
      assert not any(np.shares_memory(old, new) for old in previous for new in (mpc.x_sol, mpc.u_sol))
    else:
      assert mpc.failed_solve is None and mpc.solve_time == reader.elapsed
      assert reader.reads == 2 * long_mpc.N + 1 and mpc.v_solution[0] > 19.


@pytest.mark.parametrize("configuration", ["normal", "gas", "no_radar", "stock_long", "standalone"])
def test_failure_reporting_scope_and_new_code(monkeypatch, configuration):
  cp = sonata()
  if configuration == "gas":
    cp.carFingerprint = "HYUNDAI_SONATA"
  if configuration == "no_radar":
    cp.radarUnavailable = True
  if configuration == "stock_long":
    cp.openpilotLongitudinalControl = False
  mpc = long_mpc.LongitudinalMpc() if configuration == "standalone" else LongitudinalPlanner(cp).mpc
  isolated = configuration == "normal"
  assert mpc.isolate_failed_iterate is isolated
  warnings = []
  monkeypatch.setattr(long_mpc, "cloudlog", SimpleNamespace(warning=warnings.append))
  clock = SimpleNamespace(monotonic=lambda: clock.now)
  monkeypatch.setattr(long_mpc, "time", clock)
  reader = CountingReader(mpc.solver)
  mpc.solver = reader
  sm, _ = road(0)

  def solve():
    assert reader.native.solve() == 0
    return status

  monkeypatch.setattr(reader, "solve", solve)
  for i, status in enumerate((4, 4, 1, 1, 0, 1)):
    clock.now = 100. + i * .05
    reader.reads = 0
    mpc.set_cur_state(20., .4)
    mpc.update(sm["radarState"], follow_seconds=1.6)
    assert reader.reads == (0 if status and isolated else 2 * long_mpc.N + 1)
    if status:
      assert mpc.failed_solve.status == status
      assert mpc.solve_time == 0 and not np.any(mpc.a_solution)
    else:
      assert mpc.failed_solve is None
  codes = (4, 1, 1) if isolated else (4, 4, 1, 1, 1)
  assert warnings == [f"Long mpc reset, solution_status: {code}" for code in codes]
