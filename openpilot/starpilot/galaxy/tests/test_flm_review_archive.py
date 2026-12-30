"""Drive history stays visible while old evidence remains ineligible for a new steering version."""
from dataclasses import replace
import json
import time

import pytest
from opendbc.car.structs import car

from openpilot.starpilot.flm.offroad_cache import AssessmentCache, directory_for_params
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
from openpilot.starpilot.flm.review_settings import review_settings
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.sonata_law import current_law
from openpilot.starpilot.flm.tests.test_offroad_backend import scope
from openpilot.starpilot.galaxy.flm_review_archive import _summary, VEHICLE
from openpilot.starpilot.galaxy.flm_training_results import FlmTrainingResults
from openpilot.starpilot.galaxy.test_flm_training_results import ChoiceParams
from openpilot.starpilot.lateral.controller_selection import ControllerMode, DOCUMENT_KEY, replace_mode
from openpilot.starpilot.lateral.learning_preferences import KEY, replace_preference
from openpilot.starpilot.schema_cache import put_cache


@pytest.fixture
def garage(tmp_path):
  root = tmp_path / 'namespace'
  root.mkdir()
  params = ChoiceParams(root)
  cp = car.CarParams.new_message(brand='hyundai', carFingerprint=VEHICLE)
  cp.lateralTuning.init('torque').latAccelFactor = 3.0
  params.put('IsOffroad', b'1')
  params.put(KEY, replace_preference(None, cp, True))
  params.put(DOCUMENT_KEY, replace_mode(None, cp, ControllerMode.SONATA))
  put_cache(params, 'CarParamsPersistent', cp)
  return params, cp, FlmTrainingResults(tmp_path / 'missing', params=params)


def archive(garage, *, law='a' * 16, reset='0', settings=None, car_id=None, names=ROUTE_NAMES[:26], partial=False, n=1):
  params, cp, _ = garage
  cache = AssessmentCache(directory_for_params(params))
  profile = replace(scope(), controller_mode='sonata', controller_revision='source:sonata-' + law,
                    cp_sha256=car_id or car_params_digest(cp), reset_generation=reset)
  route = f'{n:08x}--12345abcd1'
  receipt = {'route_id': route, 'source_sha256': f'{n:064x}', 'cp_sha256': profile.cp_sha256,
             'last_intact_wall_ns' if partial else 'completed_wall_ns': 1_750_000_000_000_000_000 + n * 1_000_000}
  record = {'vehicle': VEHICLE, 'route': receipt, 'current_scope': profile.document(),
            'review_settings_sha256': settings or review_settings(cp, params)}
  rows = [{'parameter': k, 'baseline': 0., 'target': .002 if route_bounds(k)[1] > 0 else -.002,
           'whole_windows': n, 'reason': 'recorded_provisional_suggestion'} for k in names]
  entry = {'binding': {'assessment': record, 'kind': 'partial_assessment' if partial else 'completed_assessment'},
           'result': {'vehicle': VEHICLE, 'partial_drive': partial, 'completed_route': route, 'assessment_sha256': f'{n + 10:064x}',
                      'source_sha256': receipt['source_sha256'], 'drive_recommendations': rows}}
  cache._keep_historical_review(route, entry, replace(profile, controller_revision='updated').document())
  return cache


def test_history_cannot_supply_current_findings_or_save_approval(garage, monkeypatch):
  params, cp, owner = garage
  assert owner.for_display()['preference']['sonataController']
  assert not directory_for_params(params).exists()
  archive(garage)
  cache = archive(garage, partial=True, names=ROUTE_NAMES[:1], n=2)
  old = {p: (p.stat().st_mtime_ns, p.read_bytes()) for p in cache.directory.iterdir()}
  result = owner.for_display()
  assert result['current'] is None and result['savedHistory']['profiles'] == []
  assert 'historicalReview' not in owner.snapshot()
  visible = result['historicalReview']
  assert len(visible['groups']) == 1
  group, = visible['groups']
  assert (group['kind'], group['sameLaw'], group['drives'], group['partial']) == ('review', False, 2, 1)
  assert len(group['rows']) == 26
  assert group['rows'][0][3:] == [2, 1750000000002, True]
  assert all(word not in json.dumps(visible) for word in ('12345abcd1', 'assessment', 'source', 'sha256', 'vehicle', 'scope'))
  assert FlmTrainingResults(owner.path, params=params).for_display()['historicalReview'] == visible
  assert not cache.route_reviews() and not cache.checkpoints()
  assert old == {p: (p.stat().st_mtime_ns, p.read_bytes()) for p in cache.directory.iterdir()}
  monkeypatch.setattr(AssessmentCache, 'historical_reviews', lambda *args: pytest.fail('poll should reuse projection'))
  assert owner.for_display()['historicalReview'] == visible
  params.put('IsOffroad', b'0')
  assert 'historicalReview' not in owner.for_display()


@pytest.mark.parametrize('change', ['identity', 'reset', 'settings', 'current', 'unsigned', 'invalid', 'opt_out', 'different_selection'])
def test_only_same_parked_sonata_setup(garage, change):
  params, cp, owner = garage
  options = {'identity': {'car_id': 'b' * 64}, 'reset': {'reset': 'a'}, 'settings': {'settings': 'c' * 64},
             'current': {'law': current_law()}, 'unsigned': {'law': ''}, 'invalid': {'law': 'x' * 16}}
  archive(garage, **options.get(change, {}))
  if change == 'opt_out':
    params.put(KEY, replace_preference(None, cp, False))
  if change == 'different_selection':
    params.put(DOCUMENT_KEY, replace_mode(None, cp, ControllerMode.STANDARD))
  assert 'historicalReview' not in owner.for_display()


def test_poll_rechecks_archive_after_reset_damage_replacement_and_race(garage, monkeypatch):
  params, _, owner = garage
  path = archive(garage).directory / 'historical-reviews.json'
  history = owner.for_display()['historicalReview']
  valid = path.read_bytes()
  path.write_bytes(valid.replace(b'"whole_windows":1', b'"whole_windows":2'))
  assert 'historicalReview' not in owner.for_display()
  path.write_bytes(valid)
  assert owner.for_display()['historicalReview'] == history
  read = owner._archive.read

  def reset(*args):
    result = read(*args)
    params.put('AutoSteeringLearningReset', b'a')
    return result

  monkeypatch.setattr(owner._archive, 'read', reset)
  assert 'historicalReview' not in owner.for_display()
  assert 'historicalReview' not in owner.for_display()
  path.unlink()
  path.symlink_to(owner.path)
  assert 'historicalReview' not in owner.for_display()


def test_summary_keeps_steering_versions_and_measured_values_apart():
  now = time.time_ns()
  common = 'abc', 'hash', now - 1, False, [{'parameter': 'ff_gain_left', 'baseline': .01, 'target': .02, 'whole_windows': 6}]
  values = [('measurement', 'a', *common), ('review', 'a', *common), ('measurement', 'b', *common),
            ('review', 'a', 'abc', 'hash2', *common[2:]), ('review', 'a', 'diff', 'hash', *common[2:]),
            ('measurement', 'e', 'invalid', 'invalid', now + 1, False, [])]
  groups = _summary(values, now)['groups']
  assert [(g['kind'], g['drives']) for g in groups] == [('review', 1), ('measurement', 1)]


def test_observation_recovery_is_distinct_and_never_replaces_source_review(garage):
  from openpilot.starpilot.flm.offroad_display import OBSERVATIONS, _save

  params, cp, owner = garage
  cache = AssessmentCache(directory_for_params(params))
  record = {'source': f'{1:064x}', 'cp': car_params_digest(cp), 'reset': '0', 'settings': review_settings(cp, params),
            'law': 'a' * 16, 'time': time.time_ns(), 'partial': True,
            'rows': [{'parameter': 'ff_gain_left', 'baseline': .02, 'target': .022, 'whole_windows': 11}]}
  _save(cache, '00000001--12345abcd1', record)
  only, = owner.for_display()['historicalReview']['groups']
  assert only['kind'] == 'measurement' and only['partial'] == 1
  archive(garage)
  review, = owner.for_display()['historicalReview']['groups']
  assert review['kind'] == 'review' and len(review['rows']) == 26
  _save(cache, '00000002--12345abcd1', dict(record, source='f' * 64, rows=[]))
  assert {g['kind'] for g in owner.for_display()['historicalReview']['groups']} == {'review', 'measurement'}
  (cache.directory / OBSERVATIONS).write_bytes(b'malformed')
  assert owner.for_display()['historicalReview']['groups'] == [review]
  assert 'historicalReview' not in owner.snapshot()


def test_prior_worker_index_is_read_only_before_first_replacement(garage):
  import hashlib

  _, _, owner = garage
  cache = archive(garage)
  entry, = cache.historical_reviews().values()
  (cache.directory / 'historical-reviews.json').unlink()
  route = entry['result']['completed_route']
  path = cache.directory / 'route-reviews.json'

  def write(rows):
    raw = json.dumps(rows, sort_keys=True, separators=(',', ':')).encode()
    path.write_text(json.dumps({'reviews': rows, 'sha256': hashlib.sha256(raw).hexdigest()}))

  write({route: entry})
  before = path.read_bytes(), path.stat().st_mtime_ns
  result = owner.for_display()
  group, = result['historicalReview']['groups']
  assert group['kind'] == 'review' and len(group['rows']) == 26 and group['drives'] == 1
  assert before == (path.read_bytes(), path.stat().st_mtime_ns)
  assert result['current'] is None and 'retainedReview' not in result
  assert not cache.historical_reviews()
  write({'00000001--bbbbaaaabd': entry})
  assert 'historicalReview' not in owner.for_display()
  write({route: entry})
  path.write_bytes(path.read_bytes().replace(b'12345abcd1', b'aaaaaaaaaa'))
  assert 'historicalReview' not in owner.for_display()
  write({route: entry})
  archive(garage)
  assert owner.for_display()['historicalReview']['groups'] == [group]
  write({})
  assert owner.for_display()['historicalReview']['groups'] == [group]


def test_cached_display_tracks_wall_clock_corrections_without_restarting(garage, monkeypatch):
  from types import SimpleNamespace
  from openpilot.starpilot.galaxy import flm_review_archive

  _, _, owner = garage
  cache = archive(garage)
  receipt, = cache.historical_reviews().values()
  stamp = receipt['binding']['assessment']['route']['completed_wall_ns']
  for delta, expected in ((-1, 0), (0, 26), (10**9, 26), (-1, 0), (1, 26)):
    monkeypatch.setattr(flm_review_archive, 'time', SimpleNamespace(time_ns=lambda delta=delta: stamp + delta))
    report = owner.for_display()
    assert sum(len(g['rows']) for g in report.get('historicalReview', {}).get('groups', ())) == expected
    assert 'historicalReview' not in owner.snapshot()


def test_newer_empty_measurements_preserve_past_suggestions_in_bounded_summary():
  from openpilot.starpilot.galaxy.flm_review_archive import MAX_GROUPS

  now = time.time_ns()
  rows = [{'parameter': 'ff_gain_left', 'baseline': .01, 'target': .02, 'whole_windows': 6}]
  values = [('measurement', f'{i:016x}', str(i), 'hash' + str(i), now - i * 10**6, False, []) for i in range(1, MAX_GROUPS + 1)]
  values.extend([('measurement', 'd' * 16, 'useful', 'measured', now - 10**9, False, rows),
                 ('review', 'e' * 16, 'prior', 'original', now - 2 * 10**9, False, rows)])
  groups = _summary(values, now)['groups']
  assert len(groups) == MAX_GROUPS
  assert [g['kind'] for g in groups if g['rows']] == ['measurement', 'review']
  assert all(newer['latest'] > older['latest'] for newer, older in zip(groups, groups[1:], strict=False))


def test_overnight_history_remains_per_drive_and_cannot_vote(garage):
  from openpilot.starpilot.flm.offroad_display import INTERVALS, _save, _save_interval

  params, cp, owner = garage
  cache = AssessmentCache(directory_for_params(params))
  finish = time.time_ns() - 10**9
  span = 6 * 3600 * 10**9
  for i in range(16):
    record = {'source': f'{i:064x}', 'cp': car_params_digest(cp), 'reset': '0', 'settings': review_settings(cp, params),
              'law': 'a' * 16, 'time': finish - i * 10**9, 'partial': True,
              'rows': [{'parameter': 'ff_gain_left', 'baseline': .02, 'target': .022, 'whole_windows': i + 1}] if i != 6 else []}
    _save(cache, f'{i:08x}--12345abcd1', record)
    _save_interval(cache, record, span)
  result = owner.for_display()
  drives = result['steeringDrives']
  assert len(drives) == 16 and not drives[6][-1]
  assert drives[-1][1] == (finish - 15 * 10**9 - span) // 10**6
  assert drives[0][-1][0][-1] == 1 and drives[-1][-1][0][-1] == 16
  assert len(result['historicalReview']['groups'][0]['rows']) == 1
  assert 'steeringDrives' not in owner.snapshot() and '12345abcd1' not in json.dumps(drives)
  assert not cache.checkpoints() and not cache.route_reviews() and not cache.reviewed_inputs()
  path = cache.directory / INTERVALS
  path.chmod(0o666)
  assert all(row[0] == row[1] for row in owner.for_display()['steeringDrives'])
  path.chmod(0o600)
  path.write_bytes(b'invalid')
  assert len(owner.for_display()['steeringDrives']) == 16
  params.put('IsOffroad', b'0')
  assert 'steeringDrives' not in owner.for_display()
