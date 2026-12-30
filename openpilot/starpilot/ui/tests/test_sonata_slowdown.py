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
