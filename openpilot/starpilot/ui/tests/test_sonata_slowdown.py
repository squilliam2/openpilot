from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.ui.sonata_slowdown import SlowdownNotice

START = 10_000_000_000
OFFSET = 3_000_000_000
FRAME = 50_000_000


def sample(i, vote=True):
  car = NS(vEgo=18., aEgo=0., canValid=True, canTimeout=False, brakePressed=False, gasPressed=False,
           leftBlinker=False, rightBlinker=False, stockFcw=False, stockAeb=False)
  control = NS(longActive=True)
  state = NS(active=True, enabled=True, experimentalMode=True, alertType='')
  # Press scores include the present. Unlike the disengage scores, they have six entries.
  press = [0.6 if vote else 0.3, 0.75, 0.8, 0.85, 0.9, 0.95]
  model = NS(frameId=i+1, frameAge=0, big=False, timestampEof=START + OFFSET + (i-1)*FRAME,
             meta=NS(laneChangeState='off', disengagePredictions=NS(brakePressProbs=press)),
             velocity=NS(x=[18.] * 32 + [7.]))
  return {'car': car, 'control': control, 'selfdrive': state, 'model': model}


def tick(n, i, vote=True, *, lag=0, drive=(1, 1), stale=None, **changes):
  inputs = sample(i, vote)
  for key, value in changes.items():
    target, attr = key.split('__')
    setattr(inputs[target], attr, value)
  t = START + FRAME*i
  stamps = dict.fromkeys(('modelV2', 'carState', 'carControl', 'selfdriveState'), t)
  if stale:
    stamps[stale] -= 151_000_000
  return n.update(drive, t + lag, OFFSET, stamps, **inputs)


def prepare():
  n = SlowdownNotice()
  for i in range(22):
    assert not tick(n, i, i == 19)
  return n


def test_sparse_votes_duplicate_and_expiry():
  n = prepare()
  assert tick(n, 22)
  assert tick(n, 22, lag=10_000_000)
  for i in range(23, 42):
    assert tick(n, i, False)
  for i in range(42, 222):
    assert not tick(n, i)
  assert tick(n, 222)


def test_one_observation_on_a_fast_display_is_not_two():
  n = SlowdownNotice()
  for i in range(24):
    for delay in (0, 10_000_000, 20_000_000):
      assert not tick(n, i, i == 20, lag=delay)


@pytest.mark.parametrize('change', [
  {'car__brakePressed': True}, {'car__gasPressed': True}, {'car__canValid': False}, {'car__canTimeout': True},
  {'car__leftBlinker': True}, {'car__rightBlinker': True}, {'car__stockAeb': True}, {'car__stockFcw': True},
  {'car__vEgo': 9.}, {'car__aEgo': -1.}, {'car__aEgo': float('nan')}, {'control__longActive': False},
  {'selfdrive__active': False}, {'selfdrive__enabled': False}, {'selfdrive__experimentalMode': False},
  {'selfdrive__alertType': 'steerRequired/warning'}, {'model__frameAge': 1}, {'model__big': True},
  {'model__timestampEof': START + 21*FRAME}, {'model__frameId': 22}, {'model__meta': None},
  {'model__velocity': NS(x=[])}, {'model__velocity': NS(x=[float('nan')] * 33)},
  {'stale': 'modelV2'}, {'stale': 'selfdriveState'}, {'stale': 'carState'}, {'stale': 'carControl'},
  {'lag': 101_000_000}, {'drive': (2, START)},
])
def test_discontinuous_or_unqualified_inputs_clear_history(change):
  n = prepare()
  assert not tick(n, 22, **change)
  assert not tick(n, 23)


def test_zero_delay_score_and_forecast_both_required():
  n = prepare()
  assert not tick(n, 22, False)
  assert not tick(n, 23, model__velocity=NS(x=[18.] * 33))
  assert not tick(n, 24, model__meta=NS(laneChangeState='off', disengagePredictions=NS(brakePressProbs=[.9]*5)))


def test_pedal_cancels_existing_prompt_without_rearming_on_release():
  n = prepare()
  assert tick(n, 22)
  assert not tick(n, 23, car__gasPressed=True)
  assert all(not tick(n, i) for i in range(24, 58))


def test_notice_is_information_only_and_yields_to_native_alerts(tmp_path):
  from openpilot.starpilot.ui.onroad import compact_edge_state
  from openpilot.starpilot.ui.onroad_state import OnroadAlert
  from openpilot.starpilot.ui.onroad_compact_widgets import compact_wheel_warning
  from openpilot.starpilot.ui.tests import test_runtime_snapshot as fx

  ui = fx.vehicle_ui(tmp_path, carFingerprint='HYUNDAI_SONATA_HYBRID', openpilotLongitudinalControl=True)
  sm = ui.sm
  sm['deviceState'].startedMonoTime = 1
  adapter = fx.RuntimeSnapshotAdapter(ui)
  for i in range(25):
    now = START + FRAME*i
    row = sample(i, i in (19, 22))
    row['model'].timestampEof += fx.BOOT_OFFSET_NS - OFFSET
    sm['carState'].__dict__.update(vars(row['car']))
    sm['selfdriveState'].__dict__.update(vars(row['selfdrive']))
    sm['carControl'].longActive = True
    if i == 24:
      sd = sm['selfdriveState']
      sd.alertType, sd.alertText1, sd.alertSize.raw, sd.alertStatus.raw = 'steerRequired/warning', 'Steer', 1, 1
    sm.frame = 3+i
    for key in ('carState', 'carControl', 'selfdriveState', 'modelV2'):
      sm.put(key, row['model'] if key == 'modelV2' else sm[key], age_ns=fx.NOW-now, frame=sm.frame)
    onroad = adapter.build(fx.ShellMode.ONROAD, now_ns=now).onroad
    if i == 24:
      assert onroad.alert.alert_type == 'steerRequired/warning'
      assert compact_wheel_warning(onroad)
    elif i >= 22:
      assert onroad.alert.alert_type == 'sonataSlowdown/info'
      assert onroad.lateral_active and not compact_wheel_warning(onroad)
      assert compact_edge_state(onroad).alert == OnroadAlert()
    else:
      assert onroad.alert.alert_type != 'sonataSlowdown/info'


def test_skipped_frame_ages_votes_and_does_not_supply_a_vote():
  n = prepare()
  assert not tick(n, 23)  # the prior vote has aged out
  assert not tick(n, 25, False)
  assert not tick(n, 27)
  assert tick(n, 29)
  assert not tick(n, 32)  # bigger gap clears even an existing prompt


def queue_fixture(monkeypatch):
  from openpilot.cereal import messaging
  from openpilot.starpilot.ui.sonata_slowdown import SlowdownQueue

  events = []
  queue = SlowdownQueue()

  def subscribe(service, *, conflate):
    assert service == 'modelV2' and not conflate
    return events

  monkeypatch.setattr(messaging, 'sub_sock', subscribe)
  monkeypatch.setattr(messaging, 'recv_one_or_none', lambda sock: sock.pop(0) if sock else None)
  notice = SlowdownNotice(queue)
  return events, queue, notice


def queued(i, vote=True):
  return NS(valid=True, which=lambda: 'modelV2', logMonoTime=START + i*FRAME, modelV2=sample(i, vote)['model'])


@pytest.mark.parametrize('hidden', [19, 22])
def test_either_real_vote_can_be_recovered(monkeypatch, hidden):
  events, _, n = queue_fixture(monkeypatch)
  for i in range(24):
    if i:
      events.append(queued(i, i in (19, 22)))
    if i != hidden:
      assert tick(n, i, i in (19, 22)) == (i >= 22)
  assert n._last_notice == START + 22*FRAME
  assert n._until == START + 22*FRAME + 1_000_000_000
  assert not tick(n, 24, car__brakePressed=True)


@pytest.mark.parametrize('fault', ['stale', 'big', 'age', 'id', 'capture', 'order', 'missing', 'invalid', 'repeat', 'unaligned',
                                   'lane', 'length', 'speed', 'override', 'drive', 'alarm', 'gap', 'other', 'future'])
def test_skipped_frame_never_invents_evidence(monkeypatch, fault):
  events, queue, n = queue_fixture(monkeypatch)
  for i in range(22):
    if i:
      events.append(queued(i, i == 19))
    assert not tick(n, i, i == 19, car__vEgo=11. if fault == 'speed' and i == 21 else 18.)
  mid, last = queued(22), queued(23, False)
  options = {}
  if fault == 'stale':
    options['lag'] = 51_000_000
  elif fault == 'big':
    mid.modelV2.big = True
  elif fault == 'age':
    mid.modelV2.frameAge = 1
  elif fault == 'id':
    mid.modelV2.frameId -= 1
  elif fault == 'capture':
    mid.modelV2.timestampEof += 26_000_000
  elif fault == 'order':
    mid.logMonoTime -= FRAME
  elif fault == 'invalid':
    mid.valid = False
  elif fault == 'repeat':
    last.logMonoTime = mid.logMonoTime
  elif fault == 'unaligned':
    last.modelV2.timestampEof -= 1
  elif fault == 'lane':
    mid.modelV2.meta.laneChangeState = 'laneChangeStarting'
  elif fault == 'length':
    mid.modelV2.velocity.x = []
  elif fault == 'override':
    options['car__gasPressed'] = True
  elif fault == 'drive':
    options['drive'] = (2, START)
  elif fault == 'alarm':
    options['selfdrive__alertType'] = 'steerRequired/warning'
  elif fault == 'gap':
    options['model__frameId'] = 25
  elif fault == 'other':
    mid.which = lambda: 'carState'
  elif fault == 'future':
    mid.logMonoTime = last.logMonoTime + FRAME
  events.extend([mid] if fault == 'missing' else [mid, last])
  assert not tick(n, 23, False, **options)
  assert not n._last_notice
  assert not tick(n, 24, False, car__brakePressed=True)
  assert queue.sock is events


def test_optional_cadence_queue_failure_preserves_normal_vote(monkeypatch):
  from openpilot.cereal import messaging
  _, _, n = queue_fixture(monkeypatch)
  monkeypatch.setattr(messaging, 'sub_sock', lambda *args, **kwargs: (_ for _ in ()).throw(messaging.IpcError('unavailable')))
  for i in range(23):
    assert tick(n, i, i in (19, 22)) == (i == 22)


@pytest.mark.parametrize('source', ['remote', 'invalid', 'aged'])
def test_observed_discontinuity_cannot_bridge_local_votes(monkeypatch, source):
  events, _, n = queue_fixture(monkeypatch)
  for i in range(21):
    if i:
      events.append(queued(i, i == 20))
    assert not tick(n, i, i == 20)
  mid = queued(21, False)
  mid.modelV2.big = source == 'remote'
  mid.modelV2.frameAge = int(source == 'aged')
  mid.valid = source != 'invalid'
  events.extend([mid, queued(22)])
  assert not tick(n, 22)


def test_queue_reuses_one_reader_and_limits_drain(monkeypatch):
  from openpilot.cereal import messaging
  events, _, n = queue_fixture(monkeypatch)
  assert not tick(n, 0)
  monkeypatch.setattr(messaging, 'sub_sock', lambda *args, **kwargs: pytest.fail('repeated registration'))
  for i in range(1, 100):
    assert not tick(n, i, car__brakePressed=bool(i % 2))
  assert not tick(n, 100)
  events.extend(queued(10) for _ in range(100))
  assert not tick(n, 101)
  assert len(events) == 96


@pytest.mark.parametrize('interrupted', [False, True])
def test_queue_can_run_ahead_of_snapshot_by_one_publication(monkeypatch, interrupted):
  events, queue, n = queue_fixture(monkeypatch)
  for i in range(21):
    if i:
      events.append(queued(i, i == 19))
    assert not tick(n, i, i == 19)
  # Frame 21 was seen on the main UI channel. The second reader has
  # already advanced to frame 22 before the UI samples the queue.
  events.append(queued(22))
  assert not tick(n, 21, False)
  assert not events and queue.pending is not None
  assert not n._last_notice
  if interrupted:
    assert not tick(n, 22, car__brakePressed=True)
  events.append(queued(23, False))
  assert tick(n, 23, False) is (not interrupted)
  assert queue.pending is None
  if not interrupted:
    assert n._last_notice == START + 22*FRAME
