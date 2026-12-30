"""A failed analysis cannot cast a vote, discard a current one or undo a withdrawal."""
from dataclasses import replace
import json
from unittest.mock import patch

import pytest

from openpilot.starpilot.flm import offroad_worker as worker
from openpilot.starpilot.flm.offroad_daemon import StatusReport, run_parked_analysis
from openpilot.starpilot.flm.offroad_findings import ZERO
from openpilot.starpilot.flm.offroad_store import KEY
from openpilot.starpilot.flm.sonata_law import named
from openpilot.starpilot.flm.tests.test_historical_reviews import C, assess, checkpoint
from openpilot.starpilot.flm.tests.test_overall_review import review  # noqa: F401
from openpilot.starpilot.flm.training_report import read_report

NAME = 'ff_gain_left'


def vote(fixture, n, kind='positive', *, revision=None):
  value = assess(fixture, n, revision or named('test', 'sonata'), [NAME] if kind in ('positive', 'opposing', 'refused') else [])
  value.update(review_values=ZERO, manual_locked_parameters=[], accepted_at_ns={})
  if kind == 'opposing':
    value['recommendations'][0]['target'] *= -1
  elif kind == 'refused':
    value['recommendations'][0].update(target=None, reason='controller_checks_did_not_support_change')
  elif kind == 'accepted':
    value['accepted_at_ns'] = {NAME: 2_000_000_000}
  elif kind == 'locked':
    value['manual_locked_parameters'] = [NAME]
  return checkpoint(fixture, value)


def fault(fixture, n, corrupt=True):
  route = {'routeId': f'{n:08x}--aaaaaaaaaa'}
  fingerprint = worker._digest((n,))
  runner = fixture.worker
  runner.pending_input = route, fingerprint
  runner.pending_latest = route
  runner.pending_logger = worker.logger_marker(fixture.params)
  error = worker.RouteInputError(route['routeId'], 'unreadable') if corrupt else ValueError('configuration unavailable')
  with patch.object(worker, 'latest_route', return_value=route), patch.object(runner, '_snapshot', return_value=fingerprint):
    return runner.record_failure(error)


def poll(fixture, status, n):
  rows = fixture.cache.checkpoints()
  queue = [{'routeId': f'{n-i:08x}--aaaaaaaaaa'} for i in range(len(rows))]
  fingerprints = {r['routeId']: row['input_fingerprint'] for r, row in zip(queue, reversed(rows), strict=True)}
  with patch.object(worker, 'latest_route', return_value=queue[0]), patch.object(worker, 'pending_routes', return_value=queue), \
       patch.object(fixture.worker, '_snapshot', side_effect=lambda r: fingerprints[r['routeId']]):
    run_parked_analysis(fixture.worker, status)


@pytest.mark.parametrize('kind', ['opposing', 'refused', 'accepted', 'locked', 'abstention'])
@pytest.mark.parametrize('corrupt', [True, False])
def test_latest_pooled_decision_survives_a_failed_drive_restart_and_checkpoint_eviction(review, tmp_path, kind, corrupt):  # noqa: F811
  first = vote(review, 1)
  last = vote(review, 2, kind)
  assert last['recommendations'] == (first['recommendations'] if kind == 'abstention' else [])
  warm = StatusReport(path=tmp_path / 'warm.json')
  warm.set(last)
  ledger = review.cache.directory / 'route-reviews.json'
  before = ledger.read_bytes()
  for n in range(3, 13):
    failure = fault(review, n, corrupt)
    assert failure['pending_review']['completed_route'] == last['completed_route']
    warm.set(failure)
    assert warm.current['recommendations'] == last['recommendations']
    if n not in (3, 9, 10, 12):
      continue
    status = StatusReport(path=tmp_path / 'cold.json', clock_ns=lambda: 10**9)
    status.restore(review.cache)
    status.analyzing({'reason': 'analyzing_last_completed_drive'})
    status.publish()
    current = read_report(status.path, now_ns=10**9)['current']
    assert len(current['details']['Recorded coordinate recommendations']) == len(last['recommendations'])
    assert not current['application']['applied']
    poll(review, status, n)
    assert status.current['recommendations'] == last['recommendations']
    assert status.current['recommendation_assessments'] == last['recommendation_assessments']
    assert status.current['overall_review'] == last['overall_review']
  assert ledger.read_bytes() == before and review.params.get(KEY) is None


def test_parked_configuration_blocker_does_not_reopen_earlier_assessment(review, tmp_path):  # noqa: F811
  vote(review, 1)
  result = {'status': 'collecting', 'reason': 'review_vehicle_changed', 'completed_route': '00000002--aaaaaaaaaa', 'recommendations': []}
  review.worker._checkpoint({'routeId': result['completed_route']}, worker._digest(('blocked',)), result)
  assert 'pending_review' not in fault(review, 3)
  status = StatusReport(path=tmp_path / 'status.json')
  status.restore(review.cache)
  assert not status.previous


@pytest.mark.parametrize('defect', ['legacy', 'copy', 'ledger', 'source', 'ledger_race'])
def test_unverifiable_or_superseded_failed_copies_never_fall_back_to_an_older_success(review, tmp_path, defect):  # noqa: F811
  original = vote(review, 1)
  for n in range(2, 10):
    fault(review, n)
  latest = review.cache.latest()
  ledger = review.cache.directory / 'route-reviews.json'
  if defect == 'legacy':
    latest['result'].pop('review_revision')
  if defect == 'copy':
    latest['result']['pending_review']['recommendations'][0]['target'] *= -1
  if defect == 'source':
    (review.cache.directory / (original['assessment_sha256'] + '.json')).unlink()
  if defect == 'ledger':
    ledger.write_bytes(ledger.read_bytes())
  review.cache.checkpoint(latest)
  status = StatusReport(path=tmp_path / 'status.json')
  get = review.cache.get
  def on_read(digest):
    if defect == 'ledger_race':
      ledger.write_bytes(ledger.read_bytes())
    return get(digest)
  with patch.object(review.cache, 'get', side_effect=on_read):
    status.restore(review.cache)
  assert not status.previous
  poll(review, status, 9)
  assert not status.current.get('recommendations')
  assert 'pending_review' not in fault(review, 10)


def test_cancellation_during_review_check_never_marks_the_failed_route(review):  # noqa: F811
  vote(review, 1)
  latest = review.cache.latest()
  get = review.cache.get
  def cancel(digest):
    review.worker.permitted = lambda: False
    return get(digest)
  with patch.object(review.cache, 'get', side_effect=cancel):
    assert fault(review, 2) is None
  assert review.cache.latest() == latest


def test_optional_copy_cannot_break_an_existing_checkpoint_at_the_size_limit(review):  # noqa: F811
  vote(review, 1)
  current = review.cache.latest()
  signature = current['result'].pop('review_revision')
  current['result']['padding'] = ''
  current['result']['padding'] = 'x' * (32768 - len(json.dumps(current, sort_keys=True, separators=(',', ':')).encode()))
  current['result']['review_revision'] = signature
  review.cache.checkpoint(current)
  assert 'review_revision' not in review.cache.latest()['result']


@pytest.mark.parametrize('opposing', [True, False])
def test_next_readable_drive_pools_original_votes_after_failed_review_copies_age_out(tmp_path, opposing):
  from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
  from openpilot.starpilot.flm.tests.test_offroad_backend import scope
  from openpilot.starpilot.flm.tests.test_offroad_fault_isolation import TestPartialDriveReview, TestRouteFaultIsolation

  root = tmp_path / 'logs'
  maker = TestPartialDriveReview()
  params, runner = TestRouteFaultIsolation().setup_worker(str(tmp_path), '00000012--aaaaaaaaaa')
  runner.scope_for = lambda cp, _: replace(scope(), cp_sha256=car_params_digest(cp))
  for number in range(18, 29):
    name, _, _ = maker.segment(root, number, 0)
    maker.segment(root, number, 1, ending='endOfRoute', fault='truncated')
    params.put('CurrentRoute', name, block=True)
    params.put('RouteCount', number + 1, block=True)
    if 20 <= number < 28:
      with patch.object(runner, 'assessor', side_effect=ValueError('configuration unavailable')), pytest.raises(ValueError) as caught:
        runner.run_once()
      assert runner.record_failure(caught.value) is not None
      continue
    candidate = {'parameter': NAME, 'baseline': 0., 'target': .002 if number == 18 else -.002,
                 'whole_windows': 6, 'reason': 'declared-review-only'}
    rows = [candidate] if number == 18 or number == 19 and opposing else []
    with patch.object(worker, 'recorded_recommendations', return_value=rows):
      result = runner.run_once()
    if number == 19:
      expected = result['recommendations']
  assert result['recommendations'] == expected
  assert len(expected) == (0 if opposing else 1)
  assert params.get(KEY) is None


@pytest.mark.parametrize('size', [26, 35])
def test_large_review_keeps_all_sources_before_binding_the_failure_copy(review, size):  # noqa: F811
  from openpilot.starpilot.flm.offroad_cache import MAX_CHECKPOINT_BYTES
  from openpilot.starpilot.flm.offroad_daemon import checkpoint_review
  from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES

  names = ROUTE_NAMES[:size]
  value = assess(review, 80, C, names, partial=True)
  value.update(partial_segments=[24, 88], review_values=ZERO, manual_locked_parameters=[], accepted_at_ns={},
               omitted_segments=[[i, 'Unable to decode the independently recorded section. ' * 3] for i in range(64)],
               skipped_routes=[[f'{i:08x}--bbbbbbbbbb', 'Original dense recording is incomplete'] for i in range(16)],
               configured_values=ZERO, configuration_state='ready_for_next_drive',
               recorded_tracking={'points': [[i * 50_000_000, .012345678901234, -.112345678901234] for i in range(64)]})
  active = worker.recent_findings(review.cache, [value], value)
  active['overall_review'].update(drives_reviewed=64, drives_with_findings=64,
                                  routes=[[f'{i:08x}--aaaaaaaaaa', 1750000000000000000 + i, True] for i in range(80, 16, -1)])
  assert len(active['recommendations']) == size
  assert len(json.dumps(active, separators=(',', ':')).encode()) > MAX_CHECKPOINT_BYTES
  original = json.dumps(active)
  review.worker._checkpoint({'routeId': value['completed_route']}, worker._digest((80,)), active)
  after = review.cache.latest()['result']
  assert json.dumps(active) == original
  assert (review.cache.directory / 'latest.json').stat().st_size <= MAX_CHECKPOINT_BYTES
  assert after['omitted_segments'] == active['omitted_segments'][:16]
  for key in ('drive_recommendations', 'recommendations', 'recommendation_sources', 'recommendation_assessments',
              'overall_review', 'partial_segments', 'source_sha256', 'assessment_sha256'):
    assert after[key] == active[key]
  assert checkpoint_review(review.cache, after) is not None
  failed = fault(review, 81)
  assert failed['pending_review']['recommendations'] == active['recommendations']
  assert checkpoint_review(review.cache, review.cache.latest()['result']) is not None


@pytest.mark.parametrize('failures', [1, 9])
def test_restart_never_restores_a_different_steering_law(review, tmp_path, failures):  # noqa: F811
  earlier = C if C != named('test', 'sonata') else 'test:sonata-0000000000000000'
  vote(review, 1, revision=earlier)
  for n in range(2, 2 + failures):
    fault(review, n)
  status = StatusReport(path=tmp_path / 'cold.json')
  status.restore(review.cache)
  assert not status.previous.get('recommendations')
