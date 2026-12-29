"""An observation can explain a zero-result drive without becoming a pending or active setting."""
from dataclasses import replace
import hashlib
import json

import pytest

from openpilot.starpilot.flm.offroad_cache import AssessmentCache
from openpilot.starpilot.flm import offroad_display as view
from openpilot.starpilot.flm.offroad_route import PartialRouteReceipt
from openpilot.starpilot.flm.tests.test_offroad_observations import LAW, NAME, OLD, drive  # noqa: F401

SETTINGS = 'b' * 64


def test_history_is_durable_but_never_a_checkpoint_or_a_vote(tmp_path, drive):  # noqa: F811
  a, selected = drive
  cache = AssessmentCache(tmp_path)
  assert view.record_observation(cache, a, selected, SETTINGS)
  first = view.read_observations(AssessmentCache(tmp_path, create=False))
  assert set(first) == {a.receipt.route_id}
  row = first[a.receipt.route_id]
  assert row['law'] == LAW and not row['partial'] and row['settings'] == SETTINGS
  assert row['rows'] == [{'parameter': NAME, 'baseline': .0675, 'target': .0775, 'whole_windows': 11}]
  assert not cache.route_reviews() and not cache.historical_reviews() and not cache.checkpoints() and not cache.reviewed_inputs()
  with pytest.raises(FileNotFoundError):
    cache.get(row['source'])
  before = (tmp_path / view.OBSERVATIONS).stat()
  assert view.record_observation(cache, a, selected, SETTINGS)
  assert before == (tmp_path / view.OBSERVATIONS).stat()


def test_live_and_older_cases(tmp_path, drive):  # noqa: F811
  a, selected = drive
  selected = replace(selected, controller_revision=OLD)
  cache = AssessmentCache(tmp_path)
  assert view.record_observation(cache, a, selected, SETTINGS) is None
  assert view.record_observation(cache, a, selected, None, older=True) is None
  assert view.record_observation(cache, a, replace(selected, controller_mode='standard'), SETTINGS, older=True) is None
  assert not list(tmp_path.iterdir())
  part = replace(a, receipt=PartialRouteReceipt(**vars(replace(a.receipt, completed_wall_ns=0)),
                                              decoded_segments=(0,), last_intact_wall_ns=3, truncated_tail=True))
  assert view.record_observation(cache, part, selected, SETTINGS, older=True)
  assert view.read_observations(cache)[a.receipt.route_id]['partial']
  assert view.record_observation(cache, a, selected, SETTINGS, older=True)
  assert view.record_observation(cache, part, selected, SETTINGS, older=True)
  assert not view.read_observations(cache)[a.receipt.route_id]['partial']


@pytest.mark.parametrize('defect', ['digest', 'time', 'cp', 'law', 'window', 'coordinate', 'step', 'duplicate', 'extra', 'boolean'])
def test_malformed_optional_history_preserved_and_rejected(tmp_path, drive, defect):  # noqa: F811
  a, selected = drive
  cache = AssessmentCache(tmp_path)
  assert view.record_observation(cache, a, selected, SETTINGS)
  path = tmp_path / view.OBSERVATIONS
  entries = view.read_observations(cache)
  record = entries[a.receipt.route_id]
  row = record['rows'][0]
  if defect == 'duplicate':
    record['rows'].append(row)
  elif defect in ('time', 'cp', 'law'):
    record[defect] = {'time': -1, 'cp': 'z' * 64, 'law': 'broken'}[defect]
  elif defect != 'digest':
    row.update({'window': {'whole_windows': 0}, 'coordinate': {'parameter': 'missing'}, 'step': {'target': .20},
                'boolean': {'baseline': True}, 'extra': {'applied': True}}[defect])
  digest = 'b' * 64 if defect == 'digest' else hashlib.sha256(view._encode(entries)).hexdigest()
  path.write_text(json.dumps({'sha256': digest, 'entries': entries}))
  before = path.read_bytes()
  with pytest.raises(ValueError):
    view.read_observations(cache)
  assert view.record_observation(cache, a, selected, SETTINGS, older=True) is False
  assert path.read_bytes() == before
  assert not cache.route_reviews() and not cache.historical_reviews()
  with pytest.raises(FileNotFoundError):
    cache.get(a.receipt.source_sha256)


def test_bounded_history_keeps_latest_timestamp_first(tmp_path, drive, monkeypatch):  # noqa: F811
  a, selected = drive
  monkeypatch.setattr(view, 'MAX_HISTORICAL_REVIEWS', 2)
  cache = AssessmentCache(tmp_path)
  assert view.record_observation(cache, a, selected, SETTINGS)
  first = view.read_observations(cache)[a.receipt.route_id]
  for i in (5, 4, 2):
    view._save(cache, f'{i:08x}--1234567890', dict(first, time=i, source=f'{i:064x}'))
  assert {row['time'] for row in view.read_observations(cache).values()} == {5, 4}
