"""Each compatible drive votes once per setting. Whole reviews supersede partial ones."""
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
  review.worker._checkpoint({'routeId': latest['completed_route']}, _digest(('input', latest['source_sha256'])), result)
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


def test_manual_review_keeps_sixteen_drives_after_automatic_votes_age_out(review):  # noqa: F811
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

  automatic = recent_findings(review.cache, [result], result, automatic=True)
  assert routes(automatic) == [route(n) for n in range(16, 8, -1)]
  assert {row['parameter'] for row in automatic['recommendations']} == set(names[8:])
  assert len(review.cache.route_reviews()) == 16


def test_old_vote_across_logger_gap_cannot_confirm_automatic_trial(review):  # noqa: F811
  first = pool(review, drive(review, 1, {NAME: .004}))
  latest = pool(review, drive(review, 9, {NAME: .004}))
  assert coordinates(latest)[NAME] == (2, 0, 'agreed')
  for inputs in ([latest], [first, latest]):
    automatic = recent_findings(review.cache, inputs, inputs[0], automatic=True)
    assert routes(automatic) == [route(9)]
    assert coordinates(automatic)[NAME] == (1, 0, 'agreed')


def test_older_independent_votes_survive_eight_abstentions_and_a_disagreement(review):  # noqa: F811
  for number in range(1, 17):
    result = pool(review, drive(review, number, {NAME: .004} if number <= 8 else {}))
  # StarPilot carries the finding forward with its newest drive (8); drives 9-16 found nothing and do not vote.
  assert [row['parameter'] for row in result['recommendations']] == [NAME]
  assert result['recommendation_sources'] == [[NAME, route(8)]]
  assert result['overall_review']['drives_reviewed'] == 16 and result['overall_review']['drives_with_findings'] == 8
  result = pool(review, drive(review, 17, {NAME: -.004}))
  assert result['recommendations'][0]['target'] == .004
  assert coordinates(result)[NAME] == (8, 1, 'agreed')


def test_a_repeated_review_of_the_same_drive_reports_the_same_routes(review):  # noqa: F811
  for number in range(1, 4):
    first = pool(review, drive(review, number, {NAME: .004} if number != 2 else {}))
  again = pool(review, drive(review, 3, {NAME: .004}))
  assert again['overall_review'] == first['overall_review']
  assert again['overall_review']['routes'] == [[route(3), 3_000_000_000, True], [route(2), 2_000_000_000, False], [route(1), 1_000_000_000, True]]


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


@pytest.mark.parametrize('count', [1, 8, 9, 22])
def test_original_votes_survive_checkpoint_rotation(review, count):  # noqa: F811
  for number in range(1, count + 1):
    result = pool(review, drive(review, number, {NAME: .004}))
  assert coordinates(result)[NAME][0] == count
  assert len(review.cache.checkpoints()) == min(count, 8)


def test_backfill_survives_retirement_and_does_not_cast_the_pooled_median(review):  # noqa: F811
  from openpilot.starpilot.flm.offroad_cache import AssessmentCache
  for n in range(10, 18):
    pool(review, drive(review, n, {NAME: .001 if n < 14 else .006}))
  review.worker.backfill_input = True
  old = drive(review, 1, {NAME: .002})
  pool(review, old)
  assert len(review.cache.checkpoints()) == 8
  (review.cache.directory / (old['assessment_sha256'] + '.json')).unlink()
  reopened = AssessmentCache(review.cache.directory)
  latest = reopened.latest()['result']
  result = recent_findings(reopened, [latest], latest)
  assert coordinates(result)[NAME] == (9, 0, 'agreed')
  assert result['recommendations'][0]['target'] == .002
  assert reopened.review_document(old['assessment_sha256'])['assessment']['route']['source_sha256'] == old['source_sha256']
  with pytest.raises(FileNotFoundError):
    reopened.get(old['assessment_sha256'])


def test_only_whole_verified_votes_can_support_automatic_agreement(review):  # noqa: F811
  from openpilot.starpilot.flm.offroad_worker import TRACKING_ONLY
  unknown = drive(review, 1, {NAME: .003})
  unknown['recommendations'][0]['reason'] = TRACKING_ONLY
  pool(review, unknown)
  pool(review, section(review, 2, 1, {NAME: .004}))
  latest = pool(review, drive(review, 3, {NAME: .006}))
  assert coordinates(latest)[NAME] == (3, 0, 'agreed')
  assert latest['recommendations'][0]['reason'] == TRACKING_ONLY
  qualified = recent_findings(review.cache, [latest], latest, automatic=True)
  assert coordinates(qualified)[NAME] == (1, 0, 'agreed')
  assert qualified['recommendations'][0]['target'] == .006


def test_partial_cannot_resurrect_earlier_votes_after_a_whole_review(review):  # noqa: F811
  pool(review, section(review, 3, 1, {NAME: .004}))
  pool(review, drive(review, 3, {}))
  pool(review, section(review, 3, 2, {NAME: .004}))
  for n in range(4, 14):
    result = pool(review, drive(review, n, {}))
  assert not result['recommendations']
  assert result['overall_review']['drives_reviewed'] == 11


def test_each_checkpoint_is_reviewable_during_a_long_queue(review):  # noqa: F811
  from pathlib import Path

  from openpilot.starpilot.flm.offroad_daemon import StatusReport
  from openpilot.starpilot.flm.training_report import read_report
  from openpilot.starpilot.galaxy.flm_acceptance import _finding

  # One fixed timestamp also exercises two successive durable writes inside the progress throttle.
  status = StatusReport(path=Path(review.directory) / 'report.json', clock_ns=lambda: 10_000_000_000)
  for index in range(1, 45):
    review.worker.backfill_input = index > 8
    target = .004 if index % 2 else .006
    result = pool(review, drive(review, 45 - index, {NAME: target}))
    status.set(dict(result, saved_adjustments=0, reason='steering_calibration_changed'))
    status.publish()
    details = read_report(status.path, now_ns=status.clock_ns())['current']['details']
    assert details['Overall review'] == [index, index]
    if index == 44:
      break
    status.analyzing({'reason': 'analyzing_last_completed_drive', 'analysis_progress': {
      'phase': 'reading', 'completed': 8, 'total': 19, 'recording_position': index + 1, 'recording_total': 44}})
    status.publish()
    report = read_report(status.path, now_ns=status.clock_ns())
    details = report['current']['details']
    assert details['Parked recording queue'] == [index + 1, 44]
    assert details['Overall review'] == [index, index]
    assert details['Saved route adjustment count'] == 0
    assert details['Analysis decision'] == 'steering_calibration_changed'
    expected = .004 if index % 2 else .005
    assert details['Recorded coordinate recommendations'][0][2] == pytest.approx(expected)
    source = details['Recorded suggestion assessments'][0][1]
    assert _finding(report, NAME, expected, source)[2][2] == expected
    with pytest.raises(ValueError):
      _finding(report, NAME, .006, source)
    if index == 10:
      # An unreadable drive should not revert to an older scheduling checkpoint.
      old = review.cache.checkpoints()[0]['result']
      status.set({'status': 'unavailable', 'reason': 'skipped', 'pending_review': old, 'completed_route': 'bad-input'})
      status.publish()
      retained = read_report(status.path, now_ns=status.clock_ns())['current']['details']
      assert retained['Overall review'] == [10, 10]
      assert retained['Completed drive analyzed'] == result['completed_route']
      assert retained['Recorded suggestion assessments'] == details['Recorded suggestion assessments']


def test_first_unfinished_drive_never_offers_an_uncommitted_finding(review):  # noqa: F811
  from pathlib import Path

  from openpilot.starpilot.flm.offroad_daemon import StatusReport
  from openpilot.starpilot.flm.training_report import read_report

  status = StatusReport(path=Path(review.directory) / 'report.json', clock_ns=lambda: 10_000_000_000)
  result = drive(review, 1, {NAME: .004})
  status.analyzing(dict(result, reason='analyzing_last_completed_drive'))
  status.publish()
  details = read_report(status.path, now_ns=status.clock_ns())['current']['details']
  assert 'Parked analysis progress' in details
  assert 'Recorded coordinate recommendations' not in details
