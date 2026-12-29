"""A separate display index cannot vote, recover an active document, or change a trial."""
from dataclasses import replace
import hashlib
import json

import pytest

from openpilot.starpilot.flm import offroad_cache
from openpilot.starpilot.flm.offroad_findings import recent_findings
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
from openpilot.starpilot.flm.offroad_worker import _digest
from openpilot.starpilot.flm.tests.test_offroad_backend import scope
from openpilot.starpilot.flm.tests.test_overall_review import review  # noqa: F401

A, B, C = ('test:sonata-' + x for x in ('03d2755007de50cc', 'a1da296888e15779', '97d431198c11781d'))


def assess(review, n, revision, names=(), *, reset='0', partial=False):  # noqa: F811
  source = replace(scope(), controller_mode='sonata', controller_revision=revision, reset_generation=reset)
  value = review.result(n, profile=source)
  report = review.cache.get(value['assessment_sha256'])
  data = report['assessment']
  data.update(vehicle='HYUNDAI_SONATA_HYBRID', review_settings_sha256='e' * 64)
  if partial:
    report['kind'] = 'partial_assessment'
    data['route']['last_intact_wall_ns'] = data['route'].pop('completed_wall_ns')
    value['partial_drive'] = True
  proposals = [{'parameter': name, 'baseline': 0., 'target': .002 if route_bounds(name)[1] > 0 else -.002,
                'reason': 'recorded_provisional_suggestion', 'whole_windows': 6} for name in names]
  value.update(vehicle=data['vehicle'], recommendations=proposals, assessment_sha256=review.cache.put(report))
  return value


def checkpoint(review, value):  # noqa: F811
  kept = [v['result'] for v in review.cache.checkpoints()]
  active = recent_findings(review.cache, [value, *kept], value)
  review.worker._checkpoint({'routeId': value['completed_route']}, _digest(('input', value['assessment_sha256'])), active)
  return active


def test_carried_votes_do_not_turn_into_active_or_duplicate_ideas(review):  # noqa: F811
  names = ROUTE_NAMES[:26]
  old = {}
  for n, name in enumerate(names, 1):
    active = checkpoint(review, assess(review, n, A, [name]))
    old[active['assessment_sha256']] = name
  assert len(active['recommendations']) == 26
  assert len(review.cache.checkpoints()) == 8
  assert not review.cache.historical_reviews()

  for n in range(26, 0, -1):
    latest = checkpoint(review, assess(review, n, B))
    assert latest['recommendations'] == []
  assert len(review.cache.route_reviews()) == 26
  assert all(not r['result']['drive_recommendations'] for r in review.cache.route_reviews().values())
  archived = review.cache.historical_reviews()
  assert archived.keys() == old.keys()
  for digest, item in archived.items():
    own, = item['result']['drive_recommendations']
    assert own['parameter'] == old[digest]
    assert item['binding']['assessment']['current_scope']['controller_revision'] == A
  before = (review.cache.directory / 'historical-reviews.json').stat()
  checkpoint(review, assess(review, 26, C))
  assert (review.cache.directory / 'historical-reviews.json').stat() == before
  digest = next(iter(old))
  (review.cache.directory / f'{digest}.json').unlink()
  with pytest.raises(FileNotFoundError):
    review.cache.review_document(digest)
  assert review.cache.historical_reviews() == archived


def test_partial_source_and_reset_and_retired_original(review):  # noqa: F811
  partial = checkpoint(review, assess(review, 1, A, ['ff_gain_left'], partial=True))
  digest = partial['assessment_sha256']
  (review.cache.directory / f'{digest}.json').unlink()
  checkpoint(review, assess(review, 1, B))
  archived = review.cache.historical_reviews()
  assert list(archived) == [digest] and archived[digest]['result']['partial_drive'] is True
  checkpoint(review, assess(review, 2, A, ['ff_gain_left']))
  checkpoint(review, assess(review, 2, B, reset='1'))
  checkpoint(review, assess(review, 3, A, ['ff_gain_left']))
  checkpoint(review, assess(review, 3, A, ['ff_gain_right']))
  checkpoint(review, assess(review, 3, B, partial=True))
  assert review.cache.historical_reviews() == archived


@pytest.mark.parametrize('defect', ['receipt', 'changed', 'unreadable', 'row', 'bound', 'route', 'vehicle'])
def test_bad_old_records_cannot_block_current_analysis(review, defect):  # noqa: F811
  old = checkpoint(review, assess(review, 6, A, ['ff_gain_left']))
  digest = old['assessment_sha256']
  route = old['completed_route']
  if defect == 'changed':
    (review.cache.directory / f'{digest}.json').write_bytes(b'{}')
  elif defect == 'unreadable':
    (review.cache.directory / 'historical-reviews.json').write_bytes(b'{}')
  else:
    entries = review.cache.route_reviews()
    value = entries[route]['result']
    if defect == 'receipt':
      value['source_sha256'] = 'e' * 64
    elif defect == 'row':
      value['drive_recommendations'][0]['target'] = None
    elif defect == 'bound':
      value['drive_recommendations'][0]['target'] = 20.
    elif defect == 'route':
      value['completed_route'] = '00000004--aaaaaaaaaa'
    else:
      value['vehicle'] = 'other'
    data = json.dumps(entries, sort_keys=True, separators=(',', ':')).encode()
    review.cache._write('route-reviews.json', json.dumps({'reviews': entries, 'sha256': hashlib.sha256(data).hexdigest()}).encode())
  current = checkpoint(review, assess(review, 6, B, ['ff_gain_right']))
  assert review.cache.route_reviews()[route]['result']['assessment_sha256'] == current['assessment_sha256']
  if defect == 'unreadable':
    with pytest.raises(ValueError):
      review.cache.historical_reviews()
  else:
    assert review.cache.historical_reviews() == {}


def test_bounded_display_cache_and_writes_are_optional(review, monkeypatch):  # noqa: F811
  monkeypatch.setattr(offroad_cache, 'MAX_HISTORICAL_REVIEWS', 2)
  for n in [1, 3, 2]:
    checkpoint(review, assess(review, n, A, ['ff_gain_left']))
    checkpoint(review, assess(review, n, B))
  stamps = [v['binding']['assessment']['route']['completed_wall_ns'] for v in review.cache.historical_reviews().values()]
  assert sorted(stamps) == [2_000_000_000, 3_000_000_000]
  original = review.cache._write
  def fail_archive(name, raw, **kw):
    if name == 'historical-reviews.json':
      raise OSError('unavailable')
    original(name, raw, **kw)
  monkeypatch.setattr(review.cache, '_write', fail_archive)
  checkpoint(review, assess(review, 5, A, ['ff_gain_left']))
  assert checkpoint(review, assess(review, 5, B))['recommendations'] == []
