from pathlib import Path

import pytest

from openpilot.starpilot.galaxy.drive_stats import DriveStatsOwner
from openpilot.starpilot.galaxy.long_auto_tune import learned_profile, valid_summary
from openpilot.starpilot.galaxy.tests.test_drive_analysis import BASE, ROUTE, event, write


def recording(interrupt=None):
  init = event('initData', BASE, gitCommit='0123456789abcdef')
  init.initData.params.entries = [{'key': 'FasterLeadTakeoff', 'value': b'0'}]
  yield init
  yield event('carParams', BASE, carFingerprint='HYUNDAI_SONATA_HYBRID', openpilotLongitudinalControl=True)
  for i in range(52):
    now = BASE + 100_000_000 * i
    yield event('selfdriveState', now, enabled=True)
    yield event('carControl', now, longActive=not (interrupt == 'inactive' and i == 25))
    if interrupt != 'stale' or i < 20:
      radar = event('radarState', now)
      radar.radarState.leadOne = {'present': True, 'radar': True, 'dRel': 5., 'vLead': 0. if i < 35 else 1.}
      yield radar
    yield event('carState', now, canValid=True, vEgo=5. if i < 12 else .8 if i < 20 or i >= 45 else 0.,
                standstill=20 <= i < 45, aEgo=-2. if i < 12 else -.8 if i < 20 else 0.,
                gasPressed=interrupt == 'pedal' and i == 25, stockAeb=interrupt == 'aeb' and i == 25)
  end = event('sentinel', BASE + 5_200_000_000)
  end.sentinel.type = 'endOfRoute'
  yield end


def test_parked_recording_persists_once_and_respects_ignore(tmp_path: Path):
  write(tmp_path, 0, list(recording()), kind='qlog')
  store = tmp_path / 'cache.json'
  owner = DriveStatsOwner(root=tmp_path, store=store, permitted=lambda: True)
  owner._run()
  assert not owner.long_auto_tune()['failed']
  p = owner.long_auto_tune()['profile']
  assert p['options'] == {'FasterLeadTakeoff': False}
  assert p['metrics']['launch']['typical'] == 1
  assert p['metrics']['gap']['typical'] == 5
  assert p['metrics']['finish']['typical'] == .8
  assert p['metrics']['release']['typical'] == pytest.approx(2.667)
  assert p['metrics']['braking']['typical'] == p['metrics']['lead']['typical'] == 2
  assert 'longTune' not in owner.snapshot()['lastDrive']
  restored = DriveStatsOwner(root=tmp_path, store=store, permitted=lambda: True)
  restored._run()
  assert restored.long_auto_tune()['profile'] == p
  restored.ignore(ROUTE, True, lambda: True)
  assert restored.long_auto_tune()['profile'] is None


@pytest.mark.parametrize('damaged', [b'', b'torn summary'])
def test_recovers_bad_summary_from_same_segment_without_double_counting(tmp_path, damaged):
  rows = list(recording())
  write(tmp_path, 0, rows[:44], kind='qlog')
  write(tmp_path, 1, rows[44:120])
  (tmp_path / f'{ROUTE}--1' / 'qlog.zst').write_bytes(damaged)
  write(tmp_path, 2, rows[120:], kind='qlog')
  owner = DriveStatsOwner(root=tmp_path, store=tmp_path / 'cache', permitted=lambda: True)
  owner._run()
  report = owner.long_auto_tune()
  assert report['failed'] == 0 and not report['failures']
  assert report['profile']['metrics']['finish']['events'] == 1
  assert report['profile']['metrics']['launch']['typical'] == 1
  assert not report['profile']['history'][0]['partial']
  assert (tmp_path / f'{ROUTE}--1' / 'qlog.zst').read_bytes() == damaged


def test_unreadable_recording_is_explained_and_retried_on_repair(tmp_path):
  write(tmp_path, 0, list(recording()))
  full = tmp_path / f'{ROUTE}--0' / 'rlog.zst'
  original = full.read_bytes()
  full.write_bytes(original[:-5])
  owner = DriveStatsOwner(root=tmp_path, store=tmp_path / 'cache', permitted=lambda: True)
  owner._run()
  report = owner.long_auto_tune()
  assert report['profile'] is None and report['failed'] == 1
  assert report['failures'] == [{'route': ROUTE, 'reason': 'incomplete or trailing zstd frame', 'retry': True}]
  owner._failures[ROUTE]['reason'] = 'private filesystem error'
  assert 'private' not in str(owner.long_auto_tune())
  full.write_bytes(original)
  owner._run()
  assert owner.long_auto_tune()['failures'] == []
  assert owner.long_auto_tune()['profile']['metrics']['finish']['events'] == 1


@pytest.mark.parametrize('reason', ['pedal', 'inactive', 'stale', 'aeb'])
def test_interruption_discards_pending_stop_or_lead(tmp_path: Path, reason):
  write(tmp_path, 0, list(recording(reason)))
  owner = DriveStatsOwner(root=tmp_path, store=tmp_path / 'cache', permitted=lambda: True)
  owner._run()
  metrics = owner.long_auto_tune()['profile']['metrics']
  if reason != 'stale':
    assert 'finish' not in metrics
  else:
    assert 'launch' not in metrics
    assert 'gap' not in metrics


def record(time, count=3, value=1., option=False, **overrides):
  data = {'options': {'FasterLeadTakeoff': option, 'LeadApproachBuffer': False}, 'vehicle': 'Car', 'build': '12345678', 'config': 'a' * 16,
              'metrics': {'launch': [count, value]}}
  return {'startTime': time, 'longTune': {**data, **overrides}, 'ignored': False, 'complete': True}


def test_compare_one_change_and_require_independent_drives():
  drives = [record(10, 2, 1.), record(9, 100, 2.), record(8, 5, .9, True),
            record(7, option=True, build='abcdef12'), record(6, option=True, vehicle='Other'),
            record(5, option=True, config='c' * 16), record(4, option=True, options={'FasterLeadTakeoff': True, 'LeadApproachBuffer': True})]
  p = learned_profile(drives)
  assert len(p['history']) == 2
  assert p['metrics']['launch']['typical'] == 1.5
  assert p['comparisons'] == {}
  p = learned_profile(drives + [record(3, 1, .7, True)])
  assert p['comparisons']['FasterLeadTakeoff'] == {'typical': .8, 'drives': 2}
  assert not valid_summary(record(11, value=float('nan'))['longTune'])
  assert not valid_summary(record(11, count=0)['longTune'])
  assert len(learned_profile([record(i) for i in range(22)])['history']) == 20


def test_previous_build_never_pooled():
  old = [record(t, value=1.8, build='abc12345') for t in range(2)]
  p = learned_profile([*old, record(3)])
  assert 'priorBuild' not in p['metrics']['launch']
  p = learned_profile([*old, record(3), record(4)])
  assert p['metrics']['launch']['typical'] == 1.
  assert p['metrics']['launch']['priorBuild'] == {'build': 'abc12345', 'drives': 2, 'typical': 1.8}
