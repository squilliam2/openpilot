"""Sonata Hybrid owner (Dec 5): the overall review covers the newest 8 drives (routes), and says which ones.

A route can be reviewed more than once: sections are reviewed while a drive is still partial, then the whole drive.
Those are one drive: the device keeps one review per drive (the newest), so the kept reviews are 8 drives, and each
drive takes one place among the newest eight and casts one vote per setting.

Each step below runs as the analysis worker does: pool the new review with the kept ones, then keep the result.
"""
import pytest

from openpilot.starpilot.flm.offroad_cache import MAX_CHECKPOINTS
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
from openpilot.starpilot.flm.offroad_worker import _digest, recent_findings
from openpilot.starpilot.flm.tests.test_overall_review import drive, review  # noqa: F401  (fixture)

NAME = 'friction_threshold_low'


def section(review, number, part, targets):  # noqa: F811
  """A partial (section) review of drive `number`: its own source and assessment, the same route."""
  value = drive(review, number, targets)
  assessment = review.cache.get(value['assessment_sha256'])['assessment']
  digest = _digest(('declared-section', value['completed_route'], part))
  receipt = {key: item for key, item in assessment['route'].items() if key != 'completed_wall_ns'}
  receipt.update(source_sha256=digest, last_intact_wall_ns=number * 1_000_000_000 - (10 - part) * 1_000)
  stored = review.cache.put({'kind': 'partial_assessment', 'assessment': dict(assessment, route=receipt)})
  return dict(value, source_sha256=digest, assessment_sha256=stored, partial_drive=True)


def pool(review, latest):  # noqa: F811
  """The worker's step: pool with the kept reviews (offroad_worker.py run_once), then keep the pooled result."""
  kept = [row['result'].get('pending_review', row['result']) for row in review.cache.checkpoints()]
  result = recent_findings(review.cache, [latest, *kept], latest)
  review.cache.checkpoint({'input_fingerprint': _digest(('input', latest['source_sha256'])), 'result': result})
  return result


def failure(review, number):  # noqa: F811
  """A drive that could not be analyzed: kept like a review (so it is not decoded again), but reviews no route."""
  review.cache.checkpoint({'input_fingerprint': _digest(('failed-input', number)),
                           'result': {'status': 'unavailable', 'reason': 'declared unreadable drive'}})


def routes(result):
  return [row[0] for row in result['overall_review']['routes']]


def route(number):
  return f'{number:08x}--aaaaaaaaaa'


def kept_routes(review):  # noqa: F811
  return [row['result'].get('completed_route') for row in review.cache.checkpoints()]


def coordinates(result):
  return {name: (up, down, state) for name, up, down, state in result['overall_review']['coordinates']}


def test_sections_of_one_drive_count_as_one_drive(review):  # noqa: F811
  for number in range(1, 5):
    for part in range(1, 4):  # three section reviews of each drive, then the whole drive
      result = pool(review, section(review, number, part, {NAME: .004}))
      assert kept_routes(review) == [route(n) for n in range(1, number + 1)], 'one kept review per drive'
    result = pool(review, drive(review, number, {NAME: .004}))
  overall = result['overall_review']
  assert overall['drives_reviewed'] == 4 and overall['drives_with_findings'] == 4
  assert routes(result) == [route(n) for n in (4, 3, 2, 1)]
  assert coordinates(result)[NAME] == (4, 0, 'agreed'), 'one vote per drive, not per section'
  assert all(row['result'].get('partial_drive') is not True for row in review.cache.checkpoints()), 'whole drives kept'


def test_the_whole_drive_review_replaces_its_sections(review):  # noqa: F811
  # The sections of drive 2 suggested a change that the review of the whole drive did not find.
  pool(review, drive(review, 1, {NAME: -.004}))
  for part in (1, 2):
    pool(review, section(review, 2, part, {NAME: .004}))
  whole = pool(review, drive(review, 2, {}))
  assert whole['overall_review']['drives_reviewed'] == 2
  assert coordinates(whole)[NAME] == (0, 1, 'agreed'), 'only drive 1 still votes; drive 2 found nothing as a whole'
  assert whole['overall_review']['routes'] == [[route(2), 2_000_000_000, False], [route(1), 1_000_000_000, True]]
  assert kept_routes(review) == [route(1), route(2)]


@pytest.mark.parametrize('distinct', [False, True])
def test_only_the_newest_eight_drives_vote(review, distinct):  # noqa: F811
  # distinct: each drive finds a different setting, so every carried-forward finding keeps its own older drive.
  names = [n for n in ROUTE_NAMES if route_bounds(n)[0] <= .004 <= route_bounds(n)[1]][:16]
  assert len(names) == 16
  for number in range(1, 17):
    pool(review, section(review, number, 1, {names[number - 1] if distinct else NAME: .004}))
    result = pool(review, drive(review, number, {names[number - 1] if distinct else NAME: .004}))
    assert result['overall_review']['drives_reviewed'] == min(number, MAX_CHECKPOINTS)
  overall = result['overall_review']
  assert overall['drives_reviewed'] == MAX_CHECKPOINTS == 8 and overall['drives_with_findings'] == 8
  assert routes(result) == [route(n) for n in range(16, 8, -1)]
  assert kept_routes(review) == [route(n) for n in range(9, 17)]
  found = {row['parameter'] for row in result['recommendations']}
  assert found == (set(names[8:]) if distinct else {NAME}), 'only the newest eight drives vote'
  if not distinct:
    assert coordinates(result)[NAME] == (8, 0, 'agreed')


def test_drives_that_found_nothing_keep_their_place(review):  # noqa: F811
  # Eight drives found something, then eight newer drives found nothing. The older findings are carried forward,
  # but those drives are no longer among the newest eight, so they must not vote.
  for number in range(1, 17):
    result = pool(review, drive(review, number, {NAME: .004} if number <= 8 else {}))
  overall = result['overall_review']
  assert overall['drives_reviewed'] == 8 and overall['drives_with_findings'] == 0
  assert routes(result) == [route(n) for n in range(16, 8, -1)]
  assert result['recommendations'] == [], 'a finding from drive 8 is not one of the last eight drives (9-16)'


def test_a_drive_that_found_nothing_stays_counted_after_its_review_is_gone(review):  # noqa: F811
  # Drives that could not be analyzed also use kept places. A newer drive that found nothing must still push an older
  # drive's finding out of the newest eight after its own kept review has been dropped.
  for number in range(1, 9):
    pool(review, drive(review, number, {NAME: .004}))
  pool(review, drive(review, 9, {}))  # drive 9: nothing found
  for number in range(1, 8):  # seven drives that could not be analyzed: only drive 9's review is still kept
    failure(review, number)
  assert [r for r in kept_routes(review) if r is not None] == [route(9)]
  result = pool(review, drive(review, 10, {}))
  assert routes(result) == [route(n) for n in range(10, 2, -1)], 'drive 9 still counts; drives 1 and 2 dropped out'
  assert result['overall_review']['drives_reviewed'] == 8
  assert [row['parameter'] for row in result['recommendations']] == [NAME], 'drives 3-8 still agree'
  # Known limit: with their own reviews gone, drives 3-8 vote only through the finding carried forward with drive 9's
  # review, which names one drive (the newest that found it), so this counts 1 drive with findings, not 6.
  assert result['overall_review']['drives_with_findings'] == 1


def test_a_repeated_review_of_the_same_drive_reports_the_same_routes(review):  # noqa: F811
  for number in range(1, 4):
    first = pool(review, drive(review, number, {NAME: .004} if number != 2 else {}))
  again = pool(review, drive(review, 3, {NAME: .004}))
  assert again['overall_review'] == first['overall_review']
  assert again['overall_review']['routes'] == [[route(3), 3_000_000_000, True], [route(2), 2_000_000_000, False],
                                               [route(1), 1_000_000_000, True]]
  assert kept_routes(review) == [route(1), route(2), route(3)]


def test_failures_and_other_results_are_not_merged_by_route(review):  # noqa: F811
  # Only reviews replace a drive's older review; results that review nothing keep their own place.
  pool(review, drive(review, 1, {NAME: .004}))
  failure(review, 1)
  failure(review, 2)
  assert kept_routes(review) == [route(1), None, None]


def test_report_details_list_the_reviewed_drives(review):  # noqa: F811
  from pathlib import Path
  from openpilot.starpilot.flm.offroad_daemon import StatusReport
  from openpilot.starpilot.flm.training_report import read_report
  for number in range(1, 4):
    result = pool(review, drive(review, number, {NAME: .004} if number != 2 else {}))
  status = StatusReport(path=Path(review.directory) / 'report.json', clock_ns=lambda: 1_000_000_000)
  status.set(result)
  status.publish()
  details = read_report(status.path, now_ns=1_000_000_000)['current']['details']
  assert details['Overall review'] == [3, 2]
  assert details['Overall review routes'] == [[route(3), True], [route(2), False], [route(1), True]]
