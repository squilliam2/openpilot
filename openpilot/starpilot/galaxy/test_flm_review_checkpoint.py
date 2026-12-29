"""A parked receipt can restore only previous display rows, never an approval or tune."""
from dataclasses import replace
import json
import os

import pytest

from opendbc.car.structs import car
from openpilot.starpilot.flm import review_display as receipt
from openpilot.starpilot.flm.offroad_cache import AssessmentCache, directory_for_params
from openpilot.starpilot.flm.offroad_daemon import REVIEW_FIELDS
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
from openpilot.starpilot.flm.review_settings import review_settings
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.sonata_law import current_law
from openpilot.starpilot.flm.tests.test_historical_reviews import checkpoint
from openpilot.starpilot.flm.tests.test_offroad_backend import scope
from openpilot.starpilot.flm.tests.test_overall_review import review  # noqa: F401
from openpilot.starpilot.flm.tests.test_sonata_recovered_scope import hybrid  # noqa: F401
from openpilot.starpilot.galaxy.flm_review_checkpoint import RetainedReview
from openpilot.starpilot.galaxy.flm_training_results import FlmTrainingResults
from openpilot.starpilot.galaxy.test_flm_training_results import ChoiceParams
from openpilot.starpilot.lateral.controller_selection import ControllerMode, replace_mode
from openpilot.starpilot.lateral.learning_preferences import KEY as CHOICE, replace_preference
from openpilot.starpilot.schema_cache import put_cache


@pytest.fixture
def parked(tmp_path, review):  # noqa: F811
  params = ChoiceParams(tmp_path)
  cp = car.CarParams.new_message(brand='hyundai', carFingerprint=receipt.VEHICLE, carVin='1HGCM82633A004352')
  cp.lateralTuning.init('torque').latAccelFactor = 3.
  for key in ('IsOffroad', 'OpenpilotEnabledToggle'):
    params.put(key, b'1')
  params.put(CHOICE, replace_preference(None, cp, True))
  params.put(receipt.MODE, replace_mode(None, cp, ControllerMode.SONATA))
  put_cache(params, 'CarParamsPersistent', cp)
  review.params = params
  review.cache = review.worker.cache = AssessmentCache(directory_for_params(params))
  review.cp = cp
  review.origin = replace(scope(), cp_sha256=car_params_digest(cp), controller_mode='sonata', controller_revision='test:sonata-' + current_law())
  review.settings = review_settings(cp, params)
  review.service = FlmTrainingResults(tmp_path / 'missing', params=params)
  review.parked_cp = (tmp_path / 'CarParamsPersistent').read_bytes(), True
  review.reader = RetainedReview()
  return review


def drive(f, i, names, *, remember=True, opposite=False):
  result = f.result(i, windows=6, profile=f.origin)
  doc = f.cache.get(result['assessment_sha256'])
  doc['assessment'].update(vehicle=receipt.VEHICLE, review_settings_sha256=f.settings)
  proposals = [{'parameter': name, 'baseline': 0., 'target': (.002 if route_bounds(name)[1] > 0 else -.002) * (-1 if opposite else 1),
                'reason': 'recorded_provisional_suggestion', 'whole_windows': 6} for name in names]
  result.update(recommendations=proposals, vehicle=receipt.VEHICLE, assessment_sha256=f.cache.put(doc))
  result = checkpoint(f, result)
  if remember:
    receipt.remember_display(f.cache, f.params, result, f.origin, f.settings, f.parked_cp, None, (None, True))
  return result


def show(f, current=None):
  report = f.service.snapshot()
  assert 'retainedReview' not in report
  return f.reader.read(f.params, dict(report, current=current))


def test_restart_and_no_inputs_or_stale_service_do_not_authorize_settings(parked, monkeypatch):
  f = parked
  for i, name in enumerate(ROUTE_NAMES[:26], 1):
    drive(f, i, [name])
  expected = {'version': 1, 'rows': [[name, 0., .002 if route_bounds(name)[1] > 0 else -.002, 6] for name in ROUTE_NAMES[:26]]}
  before = {p: p.stat().st_mtime_ns for root in (f.cache.directory, f.params.root) for p in root.iterdir()}
  assert len(f.cache.checkpoints()) == 8
  assert show(f) == expected
  for status, reason in [('collecting', 'waiting_for_fresh_deviceState'), ('fitting', 'loading_parked_analysis')]:
    assert show(f, {'status': status, 'reason': reason, 'details': {}}) == expected
  f.reader = RetainedReview()
  assert show(f) == expected
  with monkeypatch.context() as m:
    m.setattr(AssessmentCache, '_read', lambda *a: pytest.fail('Repeated poll reread cache'))
    assert show(f) == expected
  assert {p: p.stat().st_mtime_ns for root in (f.cache.directory, f.params.root) for p in root.iterdir()} == before
  checkpoint_raw = (f.cache.directory / receipt.DISPLAY).read_bytes()
  assert len(checkpoint_raw) < 128 and set(json.loads(checkpoint_raw)) == {'version', 'sha256'}


def test_opposing_new_vote_and_old_pending_copy_cannot_resurrect_queue(parked):
  f = parked
  first = drive(f, 1, ['ff_gain_left'])
  assert show(f)
  pending = {k: first[k] for k in (*REVIEW_FIELDS, 'status', 'reason') if k in first}

  def fail(i):
    f.cache.checkpoint({'input_fingerprint': f'{i:064x}', 'result': {'status': 'unavailable', 'reason': 'failed', 'pending_review': pending}})

  for i in range(8):
    fail(i)
    assert show(f)
  newest = drive(f, 2, ['ff_gain_left'], opposite=True)
  assert newest['recommendations'] == [] and not show(f)
  fail(9)
  assert not show(f)


@pytest.mark.parametrize('key,raw', [('IsOffroad', b'0'), ('AutoSteeringLearningReset', b'ae'), ('TurnAssist', b'1'),
                                      ('SafeMode', b'1'), (receipt.MODE, b'bad'), (receipt.KEY, b'bad'),
                                      (receipt.DOCUMENT_KEY, b'bad'), (CHOICE, b'bad'), ('CarParamsPersistent', b'bad')])
def test_settings_change_and_reset_withhold_previous_review(parked, key, raw):
  f = parked
  drive(f, 1, ['ff_gain_left'])
  assert show(f)
  f.params.put(key, raw)
  assert not show(f)


def test_changed_cp_or_law_and_races(parked, monkeypatch):
  f = parked
  latest = drive(f, 1, ['ff_gain_left'], remember=False)
  assert not show(f)
  for profile, manual in [(replace(f.origin, controller_revision='wrong'), (None, True)),
                          (replace(f.origin, reset_generation='12'), (None, True)),
                          (replace(f.origin, cp_sha256='e' * 64), (None, True)), (f.origin, (b'changed', True))]:
    receipt.remember_display(f.cache, f.params, latest, profile, f.settings, f.parked_cp, None, manual)
    assert not show(f)
  receipt.remember_display(f.cache, f.params, latest, f.origin, f.settings, f.parked_cp, None, (None, True))
  assert show(f)
  with monkeypatch.context() as m:
    m.setattr(receipt, 'current_law', lambda: 'f' * 16)
    f.reader = RetainedReview()
    assert not show(f)
  f.cp.wheelbase = 3.2
  put_cache(f.params, 'CarParamsPersistent', f.cp)
  assert not show(f)


def test_no_reactivation_or_overwriting_an_actual_status(parked):
  f = parked
  drive(f, 1, ['ff_gain_left'])
  assert show(f)
  for details in [{'Completed drive analyzed': 'new'}, {'Recorded coordinate recommendations': []},
                  {'Settings waiting for a new drive': 1}, {'Recorded vehicle identity': 'unavailable'}]:
    assert not show(f, {'status': 'fitting', 'details': details})
  for reason in ('waiting_for_new_drive_after_acceptance', 'vehicle_identity_unavailable',
                 'no_consistent_adjustment_in_completed_drive', 'recorded_with_other_sonata_steering'):
    assert not show(f, {'status': 'collecting', 'reason': reason})


def test_missing_corruption_io_failure_and_no_create(parked, monkeypatch):
  f = parked
  drive_result = drive(f, 1, ['ff_gain_left'], remember=False)
  with monkeypatch.context() as m:
    def fail(*args, **kwargs):
      raise OSError('storage')
    m.setattr(AssessmentCache, '_write', fail)
    receipt.remember_display(f.cache, f.params, drive_result, f.origin, f.settings, f.parked_cp, None, (None, True))
  assert not show(f)
  latest = drive(f, 2, ['ff_gain_right'])
  assert show(f)
  path = f.cache.directory / receipt.DISPLAY
  original, when = path.read_bytes(), path.stat()
  receipt.remember_display(f.cache, f.params, latest, f.origin, f.settings, f.parked_cp, None, (None, True))
  assert path.stat() == when
  path.write_bytes(b'{broken')
  assert not show(f)
  path.write_bytes(original)
  assert show(f)
  path.unlink()
  path.symlink_to(f.cache.directory / 'latest.json')
  assert not show(f)
  path.unlink()
  os.mkfifo(path)
  assert not show(f)
  # Optional display corruption must not interfere with the assessment budget.
  assert f.cache.get(f.cache.put({'independent': 'assessment'})) == {'independent': 'assessment'}
  path.unlink()
  path.write_bytes(original)
  assert show(f)
  latest = f.cache.latest()
  latest['result']['recommendations'][0]['target'] = .003
  f.cache.checkpoint(latest)
  assert not show(f)
  f.cache.directory.rename(f.cache.directory.with_suffix('.prev'))
  assert not show(f) and not f.cache.directory.exists()


def test_actual_worker_checkpoint_and_cached_restart(tmp_path, hybrid, monkeypatch):  # noqa: F811
  from pathlib import Path
  from openpilot.starpilot.flm import offroad_worker as worker
  from openpilot.starpilot.flm.offroad_processor import CompletedAssessment
  from openpilot.starpilot.flm.offroad_route import RouteReceipt
  from openpilot.starpilot.flm.tests.test_sonata_recovered_scope import save

  cp, params = hybrid
  params.put_bool('IsOffroad', True, block=True)
  Path(params.get_param_path(CHOICE)).write_bytes(replace_preference(None, cp, True))
  put_cache(params, 'CarParamsPersistent', cp)
  route = {'routeId': '00000002--aaaaaaaaaa', 'segments': []}
  source = RouteReceipt(route['routeId'], 'e' * 64, (), car_params_digest(cp), 100, 200, 1000, ())
  monkeypatch.setattr(worker, 'latest_route', lambda *_a, **_k: route)
  monkeypatch.setattr(worker, 'pending_routes', lambda *_a, **_k: [route])

  def assess(_params, _root, previous, *, permitted):
    assert permitted()
    previous(cp)
    return CompletedAssessment(source, (), {}, cp, (), route)

  # Supply only the already measured coordinate. Exercise the real selected controller, checkpoint,
  # profile identity, receipt, status reader and unchanged-input scheduler.
  proposal = {'parameter': 'ff_gain_left', 'baseline': 0., 'target': .002, 'whole_windows': 6, 'reason': 'recorded_provisional_suggestion'}
  monkeypatch.setattr(worker, 'recorded_recommendations', lambda *a: [dict(proposal)])
  cache = AssessmentCache(directory_for_params(params))
  run = worker.OffroadWorker(params, tmp_path, cache, permitted=lambda: True, assessor=assess)
  result = run.run_once()
  assert result['recommendations'] == [proposal]
  viewer = FlmTrainingResults(tmp_path / 'missing', params=params)
  view = RetainedReview()
  assert view.read(params, viewer.snapshot()) == {'version': 1, 'rows': [['ff_gain_left', 0., .002, 6]]}
  before = {p: p.stat().st_mtime_ns for p in cache.directory.iterdir()}
  run = worker.OffroadWorker(params, tmp_path, cache, permitted=lambda: True, assessor=lambda *_a, **_k: pytest.fail('No new inputs'))
  assert run.run_once()['recommendations'] == [proposal]
  assert {p: p.stat().st_mtime_ns for p in cache.directory.iterdir()} == before
  assert not Path(params.get_param_path(receipt.KEY)).exists()
  save(cp, params, '')
  assert not view.read(params, viewer.snapshot())


def test_authenticated_projection_preserves_last_review_across_page_and_service_restart(parked):
  f = parked
  for i, name in enumerate(ROUTE_NAMES[:26], 1):
    drive(f, i, [name])
  snapshot = f.service.for_display()
  assert snapshot['current'] is None and len(snapshot['retainedReview']['rows']) == 26
  assert 'retainedReview' not in f.service.snapshot()
  restarted = FlmTrainingResults(f.service.path, params=f.params)
  assert restarted.for_display()['retainedReview'] == snapshot['retainedReview']
  f.params.put('AutoSteeringLearningReset', b'b')
  assert 'retainedReview' not in restarted.for_display()


@pytest.mark.parametrize('tail', (True, False))
def test_only_verified_truncated_tail_receives_a_display_copy(parked, tail):
  f = parked
  result = f.result(1, windows=6, profile=f.origin)
  doc = f.cache.get(result['assessment_sha256'])
  doc['kind'] = 'partial_assessment'
  doc['assessment'].update(vehicle=receipt.VEHICLE, review_settings_sha256=f.settings)
  route = doc['assessment']['route']
  route.update(truncated_tail=tail, last_intact_wall_ns=route.pop('completed_wall_ns'))
  idea = {'parameter': 'ff_gain_left', 'baseline': 0., 'target': .002, 'reason': 'recorded_provisional_suggestion', 'whole_windows': 6}
  result.update(recommendations=[idea], partial_drive=True, truncated_tail=tail, vehicle=receipt.VEHICLE, assessment_sha256=f.cache.put(doc))
  result = checkpoint(f, result)
  receipt.remember_display(f.cache, f.params, result, f.origin, f.settings, f.parked_cp, None, (None, True))
  assert ('retainedReview' in f.service.for_display()) == tail
  if tail:
    assert f.service.for_display()['retainedReview']['truncated'] is True
