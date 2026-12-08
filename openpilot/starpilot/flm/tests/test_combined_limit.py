"""Findings stay inside StarPilot's combined 25% route envelope, so an offered finding can be accepted (besttest)."""
import pytest

from openpilot.starpilot.flm.combined_limit import STEP, limit_issue, refusal_message, within_combined_limit
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.offroad_worker import recent_findings
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy_tests

ZERO = dict.fromkeys(ROUTE_NAMES, 0.0)
FF_ERROR = 'Composed route FF envelope exceeds 25%'


def test_the_reported_refusal_is_starpilots_combined_ff_check():
  # The owner's Dec 8 case: Left turn-in boost 6.3% -> 8.7% refused with this message when the left side was nearly full.
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063}
  assert limit_issue(current) is None
  assert limit_issue(current | {'turn_in_boost_left': .087}) == FF_ERROR


def test_a_finding_that_fits_is_unchanged():
  current = ZERO | {'turn_in_boost_left': .063}
  assert within_combined_limit(current, 'turn_in_boost_left', .087) == .087
  assert within_combined_limit(current, 'turn_in_boost_left', .05) == .05


def test_a_finding_past_the_limit_is_held_to_the_largest_step_that_fits():
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063}
  offered = within_combined_limit(current, 'turn_in_boost_left', .087)
  assert offered is not None and .063 < offered < .087
  assert limit_issue(current | {'turn_in_boost_left': offered}) is None
  assert limit_issue(current | {'turn_in_boost_left': round(offered + STEP, 12)}) == FF_ERROR
  assert offered == pytest.approx(.08, abs=STEP + 1e-12)  # .17 + .08 is the 25% total


def test_no_room_holds_the_finding_back():
  current = ZERO | {'ff_gain_left': .185, 'turn_in_boost_left': .0645}
  assert limit_issue(current) is None
  assert within_combined_limit(current, 'turn_in_boost_left', .087) is None


def test_the_other_side_and_lowering_a_setting_are_not_affected():
  current = ZERO | {'ff_gain_left': .185, 'turn_in_boost_left': .0645}
  assert within_combined_limit(current, 'turn_in_boost_right', .04) == .04
  assert within_combined_limit(current, 'ff_gain_left', .15) == .15


def test_the_threshold_curve_check_is_applied_too():
  current = ZERO | {'unwind_threshold_increase_left': .1, 'friction_threshold_low': .1}
  assert limit_issue(current) is None
  assert limit_issue(current | {'friction_threshold_low': .14}).startswith('Composed route threshold profile')
  offered = within_combined_limit(current, 'friction_threshold_low', .14)
  assert offered is not None and .1 < offered < .14 and limit_issue(current | {'friction_threshold_low': offered}) is None


def test_an_already_refused_profile_is_left_for_the_accept_check():
  current = ZERO | {'ff_gain_left': .2, 'turn_in_boost_left': .1}
  assert limit_issue(current) == FF_ERROR
  assert within_combined_limit(current, 'turn_in_boost_left', .11) == .11


def test_refusal_messages_say_what_to_do():
  message = refusal_message(FF_ERROR, 'turn_in_boost_left')
  assert 'left-side' in message and '25%' in message and 'nothing was changed' in message
  assert 'right-side' in refusal_message(FF_ERROR, 'ff_gain_right')
  assert 'left or right-side' in refusal_message(FF_ERROR, 'center_taper_max')
  assert 'threshold' in refusal_message('Composed route threshold profile exceeds original 25% envelope', 'friction_threshold_low')
  assert refusal_message('Exactly thirty ordered manual coordinates required', 'ff_gain_left') is None


@pytest.fixture
def review():
  fixture = policy_tests.TestLatestUsefulDriveReport()
  fixture.setUp()
  yield fixture
  fixture.doCleanups()


def drive(review, number, current, targets):
  value = review.result(number, windows=6, findings=0, drives=1)
  value['review_values'] = dict(current)
  value['recommendations'] = [{'parameter': name, 'baseline': current[name], 'target': target, 'whole_windows': 6,
                               'reason': 'partial_drive_provisional_only'} for name, target in targets.items()]
  return value


def test_overall_review_offers_only_findings_that_fit(review):
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063}
  drives = [drive(review, 6, current, {'turn_in_boost_left': .087, 'turn_in_boost_right': .02}),
            drive(review, 5, current, {'turn_in_boost_left': .087, 'turn_in_boost_right': .02})]
  result = recent_findings(review.cache, drives, drives[0])
  rows = {row['parameter']: row for row in result['recommendations']}
  left = rows['turn_in_boost_left']['target']
  assert .063 < left < .087 and limit_issue(current | {'turn_in_boost_left': left}) is None
  assert rows['turn_in_boost_right']['target'] == pytest.approx(.02)
  assert result['combined_limit_held'] == [['turn_in_boost_left', .063, .087, left, 6, 'partial_drive_provisional_only', drives[0]['completed_route']]]
  assert {name: state for name, _, _, state in result['overall_review']['coordinates']}['turn_in_boost_left'] == 'agreed'


def test_overall_review_holds_back_a_finding_with_no_room(review):
  current = ZERO | {'ff_gain_left': .185, 'turn_in_boost_left': .0645}
  drives = [drive(review, 6, current, {'turn_in_boost_left': .087}), drive(review, 5, current, {'turn_in_boost_left': .087})]
  result = recent_findings(review.cache, drives, drives[0])
  assert all(row['parameter'] != 'turn_in_boost_left' for row in result['recommendations'])
  assert result['combined_limit_held'] == [['turn_in_boost_left', .0645, .087, None, 6, 'partial_drive_provisional_only', drives[0]['completed_route']]]
  assert ['turn_in_boost_left', 2, 0, 'combined_limit'] in result['overall_review']['coordinates']


def test_every_offered_finding_passes_the_combined_check(review):
  current = ZERO | {'ff_gain_left': .17, 'turn_in_boost_left': .063, 'unwind_threshold_increase_right': .1, 'friction_threshold_low': .1}
  targets = {'turn_in_boost_left': .1, 'friction_threshold_low': .14, 'ff_gain_right': .03, 'crawl_turn_in_ff_boost_left': .02}
  drives = [drive(review, 6, current, targets), drive(review, 5, current, targets)]
  result = recent_findings(review.cache, drives, drives[0])
  assert result['recommendations']
  for row in result['recommendations']:
    assert limit_issue(current | {row['parameter']: row['target']}) is None, row


def test_a_held_finding_is_published_with_its_evidence_for_review(review, tmp_path):
  # Owner, Dec 8: a finding with no room vanished from the review. The device report keeps it, with what the drives pointed
  # to, the evidence windows, the reason and the source drive, so Galaxy can still list it (it cannot be accepted).
  import json
  from openpilot.starpilot.flm.offroad_daemon import StatusReport

  current = ZERO | {'ff_gain_left': .185, 'turn_in_boost_left': .0645}
  drives = [drive(review, 6, current, {'turn_in_boost_left': .087, 'turn_in_boost_right': .02}),
            drive(review, 5, current, {'turn_in_boost_left': .087, 'turn_in_boost_right': .02})]
  result = recent_findings(review.cache, drives, drives[0])
  status = StatusReport(path=tmp_path / 'report.json', clock_ns=lambda: 1_000_000_000)
  status.set(result)
  status.publish()
  details = json.loads((tmp_path / 'report.json').read_bytes())['current']['details']
  assert details['Suggestions held to the combined steering limit'] == [
    ['turn_in_boost_left', .0645, .087, None, 6, 'partial_drive_provisional_only', drives[0]['completed_route']]]
  assert [row[0] for row in details['Recorded coordinate recommendations']] == ['turn_in_boost_right']
  assert 'turn_in_boost_left:2:0:combined_limit' in details['Overall review coordinates']
  (tmp_path / 'published.json').write_text(json.dumps(details))
