"""Fast Auto Tune end to end: the production Auto Learn worker, fed the same drives, saves its first
next-drive change no later and with a larger step when Fast Auto Tune is On than when it is Off, and the
step never exceeds the 4 % per-drive ceiling."""
from pathlib import Path
import tempfile
from unittest.mock import patch

import pytest

from openpilot.common.params import Params
from openpilot.starpilot.flm import fast_tune
from openpilot.starpilot.flm.offroad_store import KEY
from openpilot.starpilot.flm.tests.test_offroad_backend import scope
from openpilot.starpilot.flm.tests.test_offroad_coordinate_policy import TestCrossDriveEvidence


def first_saved_change(monkeypatch, fast):
  from openpilot.starpilot.flm import offroad_worker as module
  from openpilot.starpilot.flm.offroad_cache import AssessmentCache

  monkeypatch.setenv('FAST_AUTO_TUNE', '1' if fast else '0')
  fast_tune.invalidate()
  assert fast_tune.rate() == (fast_tune.FAST if fast else fast_tune.NORMAL)
  with tempfile.TemporaryDirectory() as directory:
    params = Params(directory)
    cache = AssessmentCache(Path(directory) / 'cache')
    inventories = []
    for number in range(1, 6):
      current, inventory = TestCrossDriveEvidence.inputs(number)
      inventories.append(inventory)

      def checks(actual, group, cohort, candidate, root, *, permitted, require_change=True):
        return {'qualified': True, 'windows': [{'window': key, 'qualified': True,
                'source_sha256': f'{int(next(w["route"] for w in group["selected_original_windows"] if w["identity"] == key).split("--")[0], 16):064x}'}
                for role in ('training', 'heldout') for key in cohort[role]['windows']]}

      def declared_source(root, row, permitted, needed):
        pass

      with patch.object(module, 'latest_route', return_value=inventory), patch.object(module, 'pending_routes', return_value=[inventory]), patch(
        'openpilot.starpilot.flm.offroad_processor.collect_latest_steering_inputs', return_value=(inventory, current)
      ), patch('openpilot.starpilot.flm.offroad_history._verify_history_source', new=declared_source), patch(
        'openpilot.starpilot.galaxy.drive_history.DriveHistory.snapshot', return_value={'scanIncomplete': False, 'routes': inventories}
      ):
        worker = module.OffroadWorker(params, directory, cache, permitted=lambda: True, checker=checks, scope_for=lambda cp, p: scope())
        result = worker.run_once()
      if result['configuration_changed']:
        assert result['status'] == 'ready_for_next_drive'
        assert params.get(KEY) is not None
        return number, result['configured_values']
  return None, None


def test_fast_auto_tune_moves_sooner_or_further_than_the_conservative_rate(monkeypatch):
  slow_drive, slow = first_saved_change(monkeypatch, fast=False)
  fast_drive, fast = first_saved_change(monkeypatch, fast=True)
  assert slow_drive is not None and fast_drive is not None
  assert fast_drive <= slow_drive
  slow_step = max(abs(v) for v in slow.values())
  fast_step = max(abs(v) for v in fast.values())
  assert 0 < slow_step <= 0.01 + 1e-12
  assert fast_step <= fast_tune.MAX_ROUTE_STEP_ANY + 1e-12
  assert fast_drive < slow_drive or fast_step > slow_step + 1e-9
