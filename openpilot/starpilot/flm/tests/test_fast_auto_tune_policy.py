"""Fast Auto Tune: larger, earlier steps; every envelope still holds."""
import pytest

from openpilot.starpilot.flm import fast_tune
from openpilot.starpilot.flm.offroad_coordinate_policy import coordinate_candidates, recorded_observation
from openpilot.starpilot.flm.tests.test_offroad_backend import values


def candidates(windows, score=0.25):
  observed = recorded_observation('understeer', 'left', score, 20.0)
  return coordinate_candidates([(str(i), observed) for i in range(windows)], values())


def test_conservative_rate_matches_upstream():
  assert fast_tune.rate() == fast_tune.NORMAL
  assert candidates(2) == []
  (only,) = candidates(3)
  assert only['parameter'] == 'stable:ff_gain_left' and only['delta'] == pytest.approx(0.006)


@pytest.mark.fast_auto_tune
def test_fast_rate_takes_larger_earlier_steps_within_the_bound():
  assert fast_tune.rate() == fast_tune.FAST and fast_tune.rate().route_step == fast_tune.MAX_ROUTE_STEP_ANY == 0.04
  (two,) = candidates(2)  # two agreeing windows are enough
  assert two['parameter'] == 'stable:ff_gain_left' and two['policy'] == 'fast_auto_tune_bounded_route_v1'
  (three,) = candidates(3)
  assert three['delta'] == pytest.approx(0.024)  # 4x the conservative 0.006 for the same evidence
  for windows in (2, 3, 8, 30):
    for row in candidates(windows, score=5.0):
      assert 0 < abs(row['delta']) <= fast_tune.MAX_ROUTE_STEP_ANY + 1e-12


@pytest.mark.parametrize('step,ok', ((0.04, True), (0.0401, False)))
def test_stored_rows_are_bounded_by_the_fast_ceiling_even_when_off(step, ok):
  from openpilot.starpilot.flm.offroad_store import validate_row
  from openpilot.starpilot.flm.tests.test_offroad_backend import scope
  row = {'scope': scope().document(), 'previous': values(), 'values': dict(values(), ff_gain_left=step),
         'route_sha256s': ['c' * 64], 'source_start_ns': 1, 'source_end_ns': 2, 'completed_wall_ns': 3,
         'analysis_sha256': 'd' * 64, 'sequence': 1, 'state': 'ready_for_next_drive'}
  if ok:
    validate_row(row)
  else:
    with pytest.raises(ValueError):
      validate_row(row)
