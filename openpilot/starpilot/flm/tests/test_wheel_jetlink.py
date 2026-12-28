"""Direct observations of one declared Jetlink artifact in parked Sonata Hybrid wheel checks."""
from functools import partial
import json

import pytest

from openpilot.starpilot.flm.offroad_worker import _independent_wheel_rows, _reported_models
from openpilot.starpilot.flm.sonata_wheel_review import (
  JETLINK_POLICY, MIN_MINUTES, NO_RISE, TOO_FEW_MINUTES, VETO, check_model, compare, model_receipt, wheel_jetlink_receipt, wheel_model,
)
from openpilot.starpilot.flm.tests.test_wheel_review import COMMA, NAME, ZONE, drive, loaded
from openpilot.starpilot.models.receipt import JetlinkLoad, recorded_jetlink_message

with_remote = partial(compare, include_jetlink=True)
NS = 1_000_000_000
DIGEST = 'ab' * 32
OTHER = DIGEST[:16] + 'cd' * 24
KEY = f'jetlink:{DIGEST}'
KEY2 = f'jetlink:{OTHER}'


def message(start=5, sha=DIGEST):
  return recorded_jetlink_message(JetlinkLoad(start, sha))


def model(events, *, family=True, change=None, invalid=()):
  stamps = list(range(10 * NS, 27 * NS, NS // 20))
  big = [change.get(t, family) if change else family for t in stamps]
  ordinary, remote = [], []
  for i, (stamp, raw) in enumerate(events):
    if i not in invalid and (identity := model_receipt(raw)) is not False:
      ordinary.append((stamp, identity))
    receipt = wheel_jetlink_receipt(raw, stamp, i not in invalid)
    if receipt is not False:
      remote.append((stamp, receipt))
  ordinary.sort(key=lambda item: item[0])
  receipts = ([t for t, _ in ordinary], [a for _, a in ordinary])
  plans = (stamps, big)
  # The independent fit still sees only normal recorded identities and anonymous families.
  result = check_model(plans, receipts, 15 * NS, 23 * NS)
  return result, wheel_model(plans, receipts, sorted(remote, key=lambda item: item[0]), 15 * NS, 23 * NS)


def test_remote_model_is_segment_local_and_only_for_wheel_review():
  a = message()
  assert model([(17 * NS, a), (12 * NS, a), (22 * NS, a)]) == ('big', KEY)
  assert model([(15 * NS, a), (20 * NS, a)]) == ('big', KEY)
  assert model([(15 * NS, a), (20 * NS, a)], family=False) == ('small', 'small')
  assert model([(12 * NS, loaded()), (17 * NS, loaded())], family=False) == (COMMA, COMMA)
  assert model([(12 * NS, a), (17 * NS, a)], change={19 * NS: None}) == (None, None)
  assert model([(12 * NS, a), (17 * NS, a)], change={19 * NS: False}) == (None, None)
  assert model([(12 * NS, a), (17 * NS, a)], change={13 * NS: False}) == ('big', 'big')
  assert model([(12 * NS, a), (17 * NS, a)], invalid=(1,)) == ('big', 'big')
  assert model([(12 * NS, a), (16 * NS, a), (17 * NS, a)], invalid=(1,)) == ('big', 'big')
  assert model([(12 * NS, a), (17 * NS, a), (25 * NS, message(24 * NS))]) == ('big', KEY)


@pytest.mark.parametrize('stamps', [
  [], [12], [16, 21], [11, 14, 24], [12, 12, 17], [13, 17, 17], [10, 21], [1, 11, 14],
])
def test_never_backfill_duplicate_or_stale(stamps):
  assert model([(n * NS, message()) for n in stamps]) == ('big', 'big')


@pytest.mark.parametrize('barrier', [
  message(5, OTHER), message(14 * NS), message(30 * NS), message(0), message(sha='a' * 63),
  message().replace('"version":1', '"version":true'), message().replace('"version":1', '"version":1.0'),
  message().replace('"version":1', '"version":1,"version":1'), message().replace('"loadedMonoNs":5', '"loadedMonoNs":false'),
  '{"msg":{"event":"modeld.loaded_jetlink"', '{"msg":{"event":"modeld.loaded_pair"}}', '{"msg":"modeld init"}',
  '{"msg":{"event":"modeld.identity-unavailable"}}', '{"msg":{"event":"jetlinkHandover"}}', loaded(),
])
def test_interruptions_even_when_a_new_heartbeat_arrives(barrier):
  assert model([(12 * NS, message()), (16 * NS, barrier), (18 * NS, message())]) == ('big', 'big')


def test_only_verified_heartbeats():
  for raw in ('{"msg":"jetlink: engine loaded abababababababab"}', json.dumps({'JetlinkModel': {'sha256': DIGEST}})):
    assert wheel_jetlink_receipt(raw, 12 * NS, True) is False
    assert model([(12 * NS, raw), (17 * NS, message())]) == ('big', 'big')
  assert wheel_jetlink_receipt(message(), 1, True) is None
  assert wheel_jetlink_receipt(message(), 5, False) is None
  assert wheel_jetlink_receipt(message(), 5, True) == JetlinkLoad(5, DIGEST)


def test_single_remote_artifact_permitted_only_as_a_regression_veto():
  before, after = drive(0, model=KEY), drive(1, model=KEY)
  assert _reported_models(before) == set()  # No incomplete-comparison rollback from these identities.
  assert compare(before, after, NAME, ZONE)['verdict'] == TOO_FEW_MINUTES
  result = with_remote(before, after, NAME, ZONE)
  assert result['reject'] and result['verdict'] == VETO and result['policy'] == JETLINK_POLICY
  assert with_remote(after, before, NAME, ZONE)['verdict'] == NO_RISE
  for other in [KEY2, 'jetlink:' + DIGEST[:16], 'chestnut:pick:' + DIGEST[:16], 'big', None]:
    result = with_remote(before, drive(1, model=other), NAME, ZONE)
    assert result['verdict'] == TOO_FEW_MINUTES and not result['reject']


def test_supported_ordinary_evidence_is_unchanged_by_extra_models():
  before = drive(0)
  for rise in (0, 1):
    after = drive(rise)
    assert with_remote(before + drive(0, minutes=100, model=KEY, start=30),
                   after + drive(1 - rise, minutes=100, model=KEY, start=30), NAME, ZONE) == with_remote(before, after, NAME, ZONE)


def test_no_pooling_or_picking_a_worse_result():
  x = MIN_MINUTES - 1
  assert with_remote(drive(0, minutes=x, model=KEY) + drive(0, minutes=x, model=KEY2, start=30),
                 drive(1, minutes=x, model=KEY) + drive(1, minutes=x, model=KEY2, start=30), NAME, ZONE)['verdict'] == TOO_FEW_MINUTES
  a = drive(0, model=KEY) + drive(0, minutes=20, model=KEY2, start=30)
  b = drive(1, model=KEY) + drive(0, minutes=20, model=KEY2, start=30)
  assert with_remote(a, b, NAME, ZONE)['verdict'] == NO_RISE
  assert with_remote(list(reversed(a)), list(reversed(b)), NAME, ZONE) == with_remote(a, b, NAME, ZONE)


def test_real_parked_aggregation_retains_unchanged_measurements():
  from openpilot.starpilot.flm.tests.test_uncalibrated_evidence import collect, sonata_baseline

  def rows(receipts):
    inputs = collect(('calibrated',), samples=(2000,), live_baseline=sonata_baseline, plans=lambda stamp: True, receipts=receipts)
    return [row for group in inputs.state['wheel_review'].values() for row in group['rows']]

  jet = rows(lambda stamp: message())
  assert [r[-1] for r in jet] == [KEY, KEY]
  assert [r[:7] for r in jet] == [r[:7] for r in rows(None)]
  assert [r[-1] for r in rows(lambda stamp: message(5 if stamp < 12 * NS else 12 * NS))] == [KEY, 'big']


@pytest.mark.parametrize('earlier', [
  message(10 * NS, OTHER), message(21 * NS), '{"msg":"modeld init"}', '{"msg":{"event":"modeld.identity-unavailable"}}',
  ' ' * 8200 + '{"msg":{"event":"modeld.identity-unavailable"}}',
])
def test_repeated_old_identity_cannot_reverse_an_interruption(earlier):
  assert model([(11 * NS, earlier), (12 * NS, message()), (17 * NS, message())]) == ('big', 'big')
  fresh = message(12 * NS)
  assert model([(11 * NS, earlier), (12 * NS, fresh), (17 * NS, fresh)]) == ('big', KEY)


def test_conflicting_remote_labels_cannot_invalidate_otherwise_sound_local_comparison():
  observed = drive(0, model=KEY)[0]
  plain = (*observed[:7], 'big')
  assert _independent_wheel_rows([observed, list(observed)]) == [observed]
  for variant in (KEY2, 'big'):
    copy = (*observed[:7], variant)
    assert _independent_wheel_rows([observed, copy, observed]) == [plain]
    assert _independent_wheel_rows([copy, observed]) == [plain]
  for variant in (KEY[:23], None, COMMA, 'small'):
    assert not _independent_wheel_rows([observed, (*observed[:7], variant)])
  assert not _independent_wheel_rows([observed, (*observed[:6], not observed[6], KEY2)])


@pytest.mark.parametrize('source', [KEY, KEY2, 'big', COMMA])
def test_parked_worker_uses_only_same_remote_artifact_on_the_hybrid(source):
  from openpilot.starpilot.flm.tests import test_wander_trials as trials
  from openpilot.starpilot.flm.tests.test_sonata_missing_trial import recorded_hybrid

  loud = dict(trials.LOUD, speed=14., wheel=0, model=KEY)
  quiet = dict(trials.QUIET, speed=14., wheel=9, model=source)
  steps = [loud, loud, quiet]
  recorded = []
  history = recorded_hybrid(steps, decisions=recorded)
  if source == KEY:
    assert history[-1] == ('rolled_back', 'wheel_chatter_increased_after_drive', 0.)
    assert recorded[-1]['wheel_comparison']['policy'] == JETLINK_POLICY
  else:
    assert history[-1][0] == 'accepted_after_drive'
  unrelated, _ = trials.run(steps)
  assert unrelated[-1][0] == 'accepted_after_drive'
