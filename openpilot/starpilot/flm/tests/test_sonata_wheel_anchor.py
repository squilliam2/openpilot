"""Two observed vehicle-model anchors. Tracking and physical flags are declared fixtures."""
import pytest

from openpilot.starpilot.flm.tests import test_wander_trials as fx
from openpilot.starpilot.flm.tests.test_sonata_missing_trial import recorded_hybrid

FIRST = (14.32847785949707, 140872.765625, 148460.75)
SECOND = (14.425638198852539, 140872.656468275, 148460.63496364653)


def paired(*, wandering=True, change='speeding_up', before=FIRST, **extra):
  first = dict(fx.LOUD if wandering else fx.QUIET, speed=14., wheel=0, change=change, anchor=before)
  if not wandering:
    first.update(ordinary_center=True, turn_feasible=True)
  last = dict(fx.QUIET, speed=14., wheel=9, change=change, tracking='better', anchor=SECOND)
  last.update(extra)
  decisions = []
  history = recorded_hybrid([first] * (2 if wandering else 1) + [last], decisions=decisions)
  assert history[-2][0] == 'ready_for_next_drive'
  return history[-1], decisions[-1].get('wheel_comparison')


@pytest.mark.parametrize('change', ['speeding_up', 'slowing_down', 'mixed', 'other'])
@pytest.mark.parametrize('wandering', [False, True])
def test_small_vehicle_model_drift_keeps_the_physical_veto(wandering, change):
  result, comparison = paired(wandering=wandering, change=change)
  assert result == ('rolled_back', 'wheel_chatter_increased_after_drive', 0.)
  assert comparison['before_checks'] == comparison['after_checks'] == 12
  assert (comparison['before_flags'], comparison['after_flags']) == (0, 9)


@pytest.mark.parametrize('coordinate', range(3))
@pytest.mark.parametrize('factor, veto', [(1.02, True), (1.020001, False), (.98, False), (.981, True)])
def test_both_vehicle_models_must_remain_in_the_same_regime(coordinate, factor, veto):
  anchor = list(FIRST)
  anchor[coordinate] *= factor
  result, comparison = paired(anchor=anchor)
  assert (result[1] == 'wheel_chatter_increased_after_drive') == veto
  assert (comparison is not None) == veto


@pytest.mark.parametrize('extra', [
  {'wheel_metadata': {'route_scope': 'other'}},
  {'wheel_metadata': {'vehicle_model_anchor': [SECOND[0] + .001, *SECOND[1:]]}},
  {'wheel_metadata': {'baseline_values': [0., 0.]}},
  {'wheel_metadata': {'controller_revision': 'other'}},
  {'wheel_metadata': {'route_values': ()}},
  {'anchor': ()},
])
def test_near_match_never_assigns_unverified_wheel_checks(extra):
  _, comparison = paired(**extra)
  assert comparison is None


@pytest.mark.parametrize('extra', [{'model': 'small:ch3:1234567890abcdef'}, {'model': False}, {'wheel': 0}, {'wheel': 3}])
def test_near_match_keeps_model_and_statistical_requirements(extra):
  result, comparison = paired(**extra)
  assert result[0] == 'accepted_after_drive'
  assert not comparison['reject']
  assert comparison['after_checks'] == (0 if 'model' in extra else 12)


def test_calibration_change_does_not_credit_a_better_tracking_score():
  result, comparison = paired(calibration={'learned_estimated': 150})
  assert result[1] == 'steering_calibration_changed' and comparison is None


@pytest.mark.parametrize('anchor', (FIRST, SECOND))
@pytest.mark.parametrize('flags, expected', [(3, 'accepted_after_drive'), (9, 'rolled_back')])
def test_duplicates_are_idempotent_even_when_they_repeat_a_flag(monkeypatch, anchor, flags, expected):
  from openpilot.starpilot.flm import offroad_worker as worker
  rows = worker._wheel_rows

  def repeated(*args):
    result = rows(*args)
    return [*result, *([list(result[0])] * 10)] if result and result[0][6] else result

  monkeypatch.setattr(worker, '_wheel_rows', repeated)
  result, comparison = paired(anchor=anchor, wheel=flags)
  assert result[0] == expected
  assert comparison['after_flags'] == flags and comparison['after_checks'] == 12


def test_overlaps_and_contradictions_cannot_increase_wheel_evidence():
  from openpilot.starpilot.flm.offroad_worker import _independent_wheel_rows

  first = (3, 0, 7_950_000_000, 14., .06, 'other', True, fx.COMMA)
  assert _independent_wheel_rows([first, list(first)]) == [first]
  assert not _independent_wheel_rows([first, (*first[:6], False, fx.COMMA)])
  assert not _independent_wheel_rows([first, (3, 100, 7_950_000_100, *first[3:])])
  second = (3, 8_000_000_000, 15_950_000_000, *first[3:])
  assert _independent_wheel_rows([second, first]) == [first, second]


@pytest.mark.parametrize('change', [
  {2: 1}, {2: 7_900_000_000}, {2: 8_000_000_000}, {3: 29.99 * .44704}, {3: 81. * .44704}, {4: .351},
  {0: None}, {0: -1}, {1: 10.}, {2: '100'}, {3: float('nan')}, {3: '14'}, {4: None}, {4: -1}, {5: 'unknown'}, {6: 1},
])
def test_malformed_cached_checks_never_supply_a_vote_or_interrupt_review(change):
  from openpilot.starpilot.flm.offroad_worker import _independent_wheel_rows

  valid = (3, 0, 7_950_000_000, 14., .06, 'other', True, fx.COMMA)
  damaged = [change.get(index, value) for index, value in enumerate(valid)]
  assert not _independent_wheel_rows([valid, damaged])
  assert not _independent_wheel_rows([valid[:2]])
  assert _independent_wheel_rows([valid[:-1]]) == [valid[:-1]]


@pytest.mark.parametrize('duration, mph', [(7_900_000_001, 30.), (7_999_999_999, 80.)])
def test_first_and_last_native_bin_edges_still_qualify(duration, mph):
  from openpilot.starpilot.flm.offroad_worker import _independent_wheel_rows

  row = (3, 0, duration, mph * .44704, .35, 'other', True, fx.COMMA)
  assert _independent_wheel_rows([row]) == [row]
