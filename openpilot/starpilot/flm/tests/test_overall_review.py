"""Overall review pools every compatible reviewed drive with a two-thirds majority and a median step."""
import pytest

from openpilot.starpilot.flm.offroad_store import MAX_ROUTE_STEP
from openpilot.starpilot.flm.offroad_worker import recent_findings
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy_tests


@pytest.fixture
def review():
  fixture = policy_tests.TestLatestUsefulDriveReport()
  fixture.setUp()
  yield fixture
  fixture.doCleanups()


def drive(review, number, targets):
  value = review.result(number, windows=6, findings=0, drives=1)
  value['recommendations'] = [{'parameter': name, 'baseline': 0, 'target': target, 'whole_windows': 6, 'reason': 'unconfirmed'}
                              for name, target in targets.items()]
  return value


def coordinates(result):
  return {name: (up, down, state) for name, up, down, state in result['overall_review']['coordinates']}


def test_two_thirds_majority_uses_the_median_step(review):
  drives = [drive(review, 6, {'ff_gain_left': .006}), drive(review, 5, {'ff_gain_left': .002}),
            drive(review, 4, {'ff_gain_left': -.003})]
  result = recent_findings(review.cache, drives, drives[0])
  assert result['overall_review']['drives_reviewed'] == 3 and result['overall_review']['drives_with_findings'] == 3
  assert coordinates(result)['ff_gain_left'] == (2, 1, 'agreed')
  row = next(r for r in result['recommendations'] if r['parameter'] == 'ff_gain_left')
  assert row['target'] == pytest.approx(.004)  # median of the agreeing +.006 and +.002
  assert row['whole_windows'] == 6  # evidence is never summed across drives


def test_split_drives_are_reported_as_conflicting_not_applied(review):
  drives = [drive(review, 6, {'friction_threshold_low': .004}), drive(review, 5, {'friction_threshold_low': -.004})]
  result = recent_findings(review.cache, drives, drives[0])
  assert coordinates(result)['friction_threshold_low'] == (1, 1, 'conflicting')
  assert all(r['parameter'] != 'friction_threshold_low' for r in result['recommendations'])


def test_one_vote_per_drive_and_step_stays_bounded(review):
  same = drive(review, 6, {'friction_threshold_mid': MAX_ROUTE_STEP})
  result = recent_findings(review.cache, [same, same, drive(review, 5, {'friction_threshold_mid': -.001})], same)
  assert result['overall_review']['drives_reviewed'] == 2  # the repeated drive counts once
  assert coordinates(result)['friction_threshold_mid'] == (1, 1, 'conflicting')
  result = recent_findings(review.cache, [same, drive(review, 5, {'friction_threshold_mid': MAX_ROUTE_STEP})], same)
  row = next(r for r in result['recommendations'] if r['parameter'] == 'friction_threshold_mid')
  assert abs(row['target']) <= MAX_ROUTE_STEP + 1e-12


def test_a_single_drive_still_produces_its_findings(review):
  only = drive(review, 6, {'friction_threshold_fast': .003})
  result = recent_findings(review.cache, [only], only)
  assert coordinates(result)['friction_threshold_fast'] == (1, 0, 'agreed')
  assert [r['parameter'] for r in result['recommendations']] == ['friction_threshold_fast']


def test_newest_refusal_blocks_older_suggestions(review):
  newest = drive(review, 7, {})
  newest['recommendations'] = [{'parameter': 'unwind_taper_right', 'baseline': 0, 'target': None, 'whole_windows': 6,
                                'reason': 'controller_checks_did_not_support_change'}]
  older = [drive(review, 6, {'unwind_taper_right': .004}), drive(review, 5, {'unwind_taper_right': .004})]
  result = recent_findings(review.cache, [newest, *older], newest)
  assert coordinates(result)['unwind_taper_right'] == (2, 0, 'refused')
  assert all(r['parameter'] != 'unwind_taper_right' for r in result['recommendations'])


def test_a_carried_finding_is_one_vote_for_its_original_drive(review):
  first = drive(review, 5, {'friction_threshold_low': .004})
  carried = recent_findings(review.cache, [first], first)  # what the next checkpoint stores and carries forward
  later = drive(review, 6, {'friction_threshold_low': -.004})
  later_carrying = recent_findings(review.cache, [later, carried], later)
  # later (down) + first (up, directly and via the carried checkpoint) must be one vote each: a tie, not 2-to-1.
  result = recent_findings(review.cache, [later_carrying, carried, first], later_carrying)
  assert coordinates(result)['friction_threshold_low'] == (1, 1, 'conflicting')
