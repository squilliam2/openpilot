"""A suggestion an earlier review showed, and the newest review does not, says why (besttest, Dec 9)."""
import json
import tempfile
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm.offroad_daemon import StatusReport
from openpilot.starpilot.flm.offroad_worker import OffroadWorker, _digest, recent_findings
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy_tests
from openpilot.starpilot.flm.tests.test_combined_limit import ZERO

NAME = 'turn_in_boost_left'
CURRENT = ZERO | {NAME: .063}


@pytest.fixture
def review():
  fixture = policy_tests.TestLatestUsefulDriveReport()
  fixture.setUp()
  yield fixture
  fixture.doCleanups()


def drive(review, number, rows, current=CURRENT):
  value = review.result(number, windows=6, findings=0, drives=1)
  value['review_values'] = dict(current)
  value['recommendations'] = [{'parameter': name, 'baseline': current[name], 'target': target, 'whole_windows': 6, 'reason': reason}
                              for name, target, reason in rows]
  return value


def reviewed(review, value, *history):
  return recent_findings(review.cache, [value, *history], value)


def suggestion(target=.07):
  return (NAME, target, 'recorded_provisional_suggestion')


def test_a_suggestion_that_is_still_shown_is_not_listed(review):
  five = reviewed(review, drive(review, 5, [suggestion()]))
  six = reviewed(review, drive(review, 6, [suggestion()]), five)
  assert [row['parameter'] for row in six['recommendations']] == [NAME]
  assert six['dropped_findings'] == []


def test_newest_drive_refusing_the_change_says_which_drive_and_why(review):
  five = reviewed(review, drive(review, 5, [suggestion()]))
  six = drive(review, 6, [(NAME, .07, 'heldout_profile_does_not_support_training_step')])
  result = reviewed(review, six, five)
  assert result['recommendations'] == []
  assert result['dropped_findings'] == [[NAME, 'refused', 1, 0, six['completed_route'], 'heldout_profile_does_not_support_training_step']]


def test_drives_that_disagree_give_their_counts(review):
  five = reviewed(review, drive(review, 5, [suggestion(.07)]))
  result = reviewed(review, drive(review, 6, [suggestion(.055)]), five)
  assert result['recommendations'] == []
  assert result['dropped_findings'] == [[NAME, 'conflicting', 1, 1, '', '']]


@pytest.mark.parametrize('saved, state', [(.07, 'saved'), (.065, 'setting_changed')])
def test_a_changed_saved_value_says_whether_the_suggestion_was_saved(review, saved, state):
  five = reviewed(review, drive(review, 5, [suggestion(.07)]))
  result = reviewed(review, drive(review, 6, [], current=CURRENT | {NAME: saved}), five)
  assert result['dropped_findings'] == [[NAME, state, 0, 0, five['completed_route'], '']]


def test_a_section_only_finding_that_the_whole_drive_did_not_confirm_says_so(review):
  # Drive 5 was first reviewed from its intact sections while still recording, then as a whole drive.
  whole = drive(review, 5, [])
  route = whole['completed_route']
  source = _digest(('partial-source', route))
  document = review.cache.get(whole['assessment_sha256'])
  receipt = dict(document['assessment']['route'], source_sha256=source, last_intact_wall_ns=4_000_000_000)
  partial = dict(drive(review, 5, [suggestion()]), source_sha256=source, partial_drive=True,
                 assessment_sha256=review.cache.put(dict(document, kind='partial_assessment', assessment=dict(document['assessment'], route=receipt))))
  partial = reviewed(review, partial)
  assert [row['parameter'] for row in partial['recommendations']] == [NAME]
  result = reviewed(review, whole, partial)
  assert result['recommendations'] == []
  assert result['dropped_findings'] == [[NAME, 'whole_drive_did_not_confirm', 0, 0, route, '']]


def test_a_finding_held_by_the_combined_limit_is_shown_there_not_listed_as_dropped(review):
  current = CURRENT | {'ff_gain_left': .185, NAME: .0645}
  five = reviewed(review, drive(review, 5, [suggestion(.0645 + .005)], current=current), )
  six = reviewed(review, drive(review, 6, [suggestion(.087)], current=current), five)
  assert [row[0] for row in six['combined_limit_held']] == [NAME]
  assert six['dropped_findings'] == []


def test_reasons_are_published_for_galaxy_and_never_stored_in_a_checkpoint(review):
  five = reviewed(review, drive(review, 5, [suggestion(.07)]))
  result = reviewed(review, drive(review, 6, [suggestion(.055)]), five)
  with tempfile.TemporaryDirectory() as directory:
    status = StatusReport(path=Path(directory) / 'report.json', clock_ns=lambda: 1_000_000_000)
    status.set(result)
    status.publish()
    details = json.loads((Path(directory) / 'report.json').read_bytes())['current']['details']
  assert details['Suggestions no longer shown'] == [[NAME, 'conflicting', 1, 1, '', '']]
  stored = []
  worker = SimpleNamespace(backfill_input=False, cache=SimpleNamespace(checkpoint=stored.append), reviewed_inputs={})
  OffroadWorker._checkpoint(worker, {'routeId': 'not-a-local-route'}, 'f' * 64, result)
  assert 'dropped_findings' not in stored[0]['result'] and stored[0]['result']['recommendations'] == result['recommendations']
