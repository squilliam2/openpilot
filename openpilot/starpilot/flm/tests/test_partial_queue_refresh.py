"""A newer empty Sonata tail may be checked before an older eligible drive."""
from dataclasses import replace
from pathlib import Path

import pytest

from openpilot.starpilot.flm.offroad_daemon import StatusReport
from openpilot.starpilot.flm.offroad_findings import reported_checkpoint
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
from openpilot.starpilot.flm.offroad_worker import _digest, recent_findings
from openpilot.starpilot.flm.sonata_calibration import HYBRID
from openpilot.starpilot.flm.sonata_law import named
from openpilot.starpilot.flm.tests.test_offroad_backend import scope
from openpilot.starpilot.flm.tests.test_offroad_coordinate_policy import TestLatestUsefulDriveReport as ReviewFixture
from openpilot.starpilot.flm.training_report import read_report


@pytest.fixture
def review():
  fixture = ReviewFixture()
  fixture.setUp()
  yield fixture
  fixture.doCleanups()


def tail(review, number, names=(), *, vehicle=HYBRID, settings='e' * 64, **profile):
  current = replace(scope(), controller_mode='sonata', controller_revision=named('declared', 'sonata'))
  result = review.result(number, windows=6 if names else 0, profile=replace(current, **profile))
  assessment = review.cache.get(result['assessment_sha256'])['assessment']
  receipt = assessment['route']
  receipt.update(truncated_tail=True, last_intact_wall_ns=receipt.pop('completed_wall_ns'), original_start_ns=1, original_end_ns=1001)
  assessment.update(vehicle=vehicle, review_settings_sha256=settings, recommendation_policy='recorded_baseline_v2')
  suggestions = [{'parameter': name, 'baseline': 0., 'target': .002 if route_bounds(name)[1] > 0 else -.002,
                  'reason': 'independent_support_for_frozen_training_profile', 'whole_windows': 6} for name in names]
  result.update(vehicle=vehicle, partial_drive=True, truncated_tail=True, partial_segments=[1, 2], omitted_segments=[[1, 'truncated']],
                recommendations=suggestions, assessment_sha256=review.cache.put({'kind': 'partial_assessment', 'assessment': assessment}))
  return result


def checkpoint(review, value):
  result = recent_findings(review.cache, [value, *[row['result'] for row in review.cache.checkpoints()]], value)
  review.worker._checkpoint({'routeId': value['completed_route']}, _digest(('declared', value['completed_route'])), result)
  return result


def test_empty_latest_remains_partial_while_earlier_review_returns_on_poll_and_restart(review):
  latest = checkpoint(review, tail(review, 8))
  prior = checkpoint(review, tail(review, 7, ROUTE_NAMES[:26]))
  assert not latest['recommendations'] and len(prior['recommendations']) == 26
  before = {f.name: f.read_bytes() for f in review.cache.directory.iterdir()}
  status = StatusReport(path=Path(review.directory) / 'report.json', clock_ns=lambda: 10**9)
  status.restore(review.cache)
  for active in (reported_checkpoint(review.cache, [latest, prior]), status.previous):
    assert active['recommendations'] == prior['recommendations'] and active['recommendation_assessments'] == prior['recommendation_assessments']
    for field in ('analysis_counts', 'completed_route', 'partial_segments', 'truncated_tail', 'reason', 'saved_adjustments'):
      assert active[field] == latest[field]
    assert not active['configuration_changed'] and not active['actual_application_proven']
  status.analyzing({'reason': 'analyzing_last_completed_drive'})
  status.publish()
  current = read_report(status.path, now_ns=10**9, expected_vehicle=HYBRID)['current']
  assert len(current['details']['Recorded suggestion assessments']) == 26 and current['reviewController'] == 'sonata'
  assert not current['application']['applied']
  assert before == {f.name: f.read_bytes() for f in review.cache.directory.iterdir()}


@pytest.mark.parametrize('change', [
  {'vehicle': 'other'}, {'settings': 'f' * 64}, {'settings': None}, {'reset_generation': '1'}, {'cp_sha256': 'd' * 64},
  {'controller_revision': 'another-controller'}, {'controller_mode': 'starpilot'}, {'baseline_revision': 'e' * 64},
])
def test_only_the_same_verified_vehicle_and_setup_may_supply_findings(review, change):
  current = tail(review, 8)
  older = tail(review, 7, ROUTE_NAMES[:2], **change)
  assert not reported_checkpoint(review.cache, [current, older])['recommendations']


@pytest.mark.parametrize('fault', ['old_law', 'source', 'digest', 'not_tail', 'settings', 'unknown', 'controller'])
def test_unverified_latest_never_reopens_an_older_queue(review, fault):
  profile = {'controller_revision': 'prior:sonata-0000000000000000'} if fault == 'old_law' else {}
  if fault == 'controller':
    profile['controller_mode'] = 'starpilot'
  if fault == 'settings':
    profile['settings'] = None
  if fault == 'unknown':
    profile['vehicle'] = 'other'
  current, older = tail(review, 8, **profile), tail(review, 7, ROUTE_NAMES[:2], **profile)
  if fault == 'source':
    current['source_sha256'] = 'f' * 64
  if fault == 'digest':
    current['assessment_sha256'] = 'f' * 64
  if fault == 'not_tail':
    current['truncated_tail'] = False
  assert not reported_checkpoint(review.cache, [current, older])['recommendations']


def test_newer_disagreement_refusal_accepted_cutoff_and_locks_still_suppress_older_targets(review):
  first, second, accepted, locked, eligible = ROUTE_NAMES[:5]
  current = tail(review, 8)
  current.update(accepted_at_ns={accepted: 6_000_000_000}, manual_locked_parameters=[locked])
  older, middle = tail(review, 6, ROUTE_NAMES[:5]), tail(review, 7, ROUTE_NAMES[:2])
  middle['recommendations'][0]['target'] *= -1
  middle['recommendations'][1].update(target=None, reason='controller_checks_did_not_support_change')
  result = reported_checkpoint(review.cache, [current, middle, older])
  assert [row['parameter'] for row in result['recommendations']] == [eligible]
  votes = {name: state for name, _, _, state in result['overall_review']['coordinates']}
  assert votes == {first: 'conflicting', second: 'refused', eligible: 'agreed'}
