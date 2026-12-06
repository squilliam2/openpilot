"""Sonata Hybrid owner (Dec 5): the overall review pools drives the way StarPilot does, and says which drives.

StarPilot pools the newest 8 kept reviews, and each carries older drives' findings forward with no age limit until a
newer drive disagrees (the owner saw 16 drives this way). besttest votes on top of that: every drive (route) behind
a pooled finding votes once per setting, and a drive reviewed in sections while still partial, then as a whole, is
one drive (its whole-drive review votes once there is one). "Drives reviewed" lists the current drive and every
drive behind a pooled finding or refusal, so a repeated poll of the same drive reports the same drives.

Each step below runs as the analysis worker does: pool the new review with the kept ones, then keep the result.
"""
import pytest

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


def routes(result):
  return [row[0] for row in result['overall_review']['routes']]


def route(number):
  return f'{number:08x}--aaaaaaaaaa'


def coordinates(result):
  return {name: (up, down, state) for name, up, down, state in result['overall_review']['coordinates']}


def test_sections_of_one_drive_count_as_one_drive(review):  # noqa: F811
  for number in (1, 2):
    for part in (1, 2):  # two section reviews of each drive, then the whole drive: six kept reviews in all
      pool(review, section(review, number, part, {NAME: .004}))
    result = pool(review, drive(review, number, {NAME: .004}))
  overall = result['overall_review']
  assert overall['drives_reviewed'] == 2 and overall['drives_with_findings'] == 2
  assert routes(result) == [route(2), route(1)]
  assert coordinates(result)[NAME] == (2, 0, 'agreed'), 'one vote per drive, not per section'


def test_the_whole_drive_review_replaces_its_sections(review):  # noqa: F811
  # The sections of drive 2 suggested a change that the review of the whole drive did not find.
  pool(review, drive(review, 1, {NAME: -.004}))
  for part in (1, 2):
    pool(review, section(review, 2, part, {NAME: .004}))
  whole = pool(review, drive(review, 2, {}))
  assert whole['overall_review']['drives_reviewed'] == 2
  assert coordinates(whole)[NAME] == (0, 1, 'agreed'), 'only drive 1 still votes; drive 2 found nothing as a whole'
  assert whole['overall_review']['routes'] == [[route(2), 2_000_000_000, False], [route(1), 1_000_000_000, True]]


def test_sixteen_drives_all_count_with_no_eight_drive_cap(review):  # noqa: F811
  # Each drive finds a different setting, so each carried-forward finding keeps naming its own drive. Only 8 reviews
  # are kept, but the findings of drives 1-8 are carried forward, so all 16 drives vote (as on StarPilot).
  names = [n for n in ROUTE_NAMES if route_bounds(n)[0] <= .004 <= route_bounds(n)[1]][:16]
  assert len(names) == 16
  for number in range(1, 17):
    result = pool(review, drive(review, number, {names[number - 1]: .004}))
    assert result['overall_review']['drives_reviewed'] == number
  assert len(review.cache.checkpoints()) == 8
  overall = result['overall_review']
  assert overall['drives_reviewed'] == 16 and overall['drives_with_findings'] == 16
  assert routes(result) == [route(n) for n in range(16, 0, -1)]
  assert {row['parameter'] for row in result['recommendations']} == set(names)


def test_a_finding_outlives_eight_drives_that_found_nothing_until_a_drive_disagrees(review):  # noqa: F811
  for number in range(1, 17):
    result = pool(review, drive(review, number, {NAME: .004} if number <= 8 else {}))
  # StarPilot carries the finding forward with its newest drive (8); drives 9-16 found nothing and do not vote.
  assert [row['parameter'] for row in result['recommendations']] == [NAME]
  assert result['recommendation_sources'] == [[NAME, route(8)]]
  assert result['overall_review']['routes'] == [[route(16), 16_000_000_000, False], [route(8), 8_000_000_000, True]]
  assert result['overall_review']['drives_reviewed'] == 2 and result['overall_review']['drives_with_findings'] == 1
  # A newer drive that disagrees ends it: one drive each way is not a two-thirds majority.
  result = pool(review, drive(review, 17, {NAME: -.004}))
  assert result['recommendations'] == []
  assert coordinates(result)[NAME] == (1, 1, 'conflicting')


def test_a_repeated_review_of_the_same_drive_reports_the_same_routes(review):  # noqa: F811
  for number in range(1, 4):
    first = pool(review, drive(review, number, {NAME: .004} if number != 2 else {}))
  again = pool(review, drive(review, 3, {NAME: .004}))
  assert again['overall_review'] == first['overall_review']
  # Drive 2 found nothing and is not the current drive, so it is not listed.
  assert again['overall_review']['routes'] == [[route(3), 3_000_000_000, True], [route(1), 1_000_000_000, True]]


def test_report_details_list_the_reviewed_drives(review):  # noqa: F811
  from pathlib import Path
  from openpilot.starpilot.flm.offroad_daemon import StatusReport
  from openpilot.starpilot.flm.training_report import read_report
  for number in range(1, 4):
    result = pool(review, drive(review, number, {NAME: .004} if number != 3 else {}))
  status = StatusReport(path=Path(review.directory) / 'report.json', clock_ns=lambda: 1_000_000_000)
  status.set(result)
  status.publish()
  details = read_report(status.path, now_ns=1_000_000_000)['current']['details']
  assert details['Overall review'] == [3, 2]
  assert details['Overall review routes'] == [[route(3), False], [route(2), True], [route(1), True]]


@pytest.mark.parametrize('count', [1, 8, 9])
def test_the_pooled_reviews_are_the_newest_eight_kept_ones(review, count):  # noqa: F811
  # As StarPilot: at most 8 kept reviews are read, plus the current one; each drive found the same setting, so only
  # drives whose own review is read (or the newest one a carried finding names) vote.
  for number in range(1, count + 1):
    result = pool(review, drive(review, number, {NAME: .004}))
  assert coordinates(result)[NAME][0] == min(count, 8)
