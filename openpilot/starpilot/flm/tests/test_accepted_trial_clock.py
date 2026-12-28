"""Declared parked measurements. A clock fault cannot advance an accepted setting or hide a rollback."""
from dataclasses import replace
from unittest.mock import patch

import pytest

from openpilot.starpilot.flm import manual_coordinates as manual
from openpilot.starpilot.flm import offroad_worker as worker
from openpilot.starpilot.flm.tests import test_wander_trials as fx
from openpilot.starpilot.flm.tests.test_sonata_missing_trial import LOST, recorded_hybrid


def run(steps, *, accepted=fx.NAME, end=200, start=150, vote_end=100, paired=False, after=None):
  selected = manual.ManualCoordinates(('a' * 64, 'sonata', 'b' * 64), tuple(worker.ZERO.items()), automatic=(accepted,),
                                      accepted_at_ns=((accepted, 60),)).validate()
  original = fx.assessment

  def sample(index, *args):
    drive = original(index, *args)
    begin, finish = (70, 100) if index == 1 else (start, end) if index == 2 else (210, 220)
    if paired and index == 1:
      original_receipt = replace(drive.receipt, source_sha256='c' * 64, completed_wall_ns=vote_end)
      drive = replace(drive, evidence_sources={original_receipt.source_sha256: replace(drive, receipt=original_receipt)})
    if paired:
      drive.groups[0]['cohorts'][0]['proposal'] = {'parameter': 'ff_gain_left', 'values': dict(worker.ZERO, ff_gain_left=.005), 'delta': .005}
    return replace(drive, receipt=replace(drive.receipt, original_start_ns=1, original_end_ns=1 + finish - begin, completed_wall_ns=finish))

  prior = fx.QUIET if paired else dict(fx.QUIET, ordinary_center=True, turn_feasible=True, wheel=0)
  with patch.object(manual, 'selected_manual', return_value=selected), patch.object(fx, 'assessment', sample):
    return recorded_hybrid([dict(s, speed=14.) for s in (prior, *steps)], after=after)


@pytest.mark.parametrize(('start', 'end'), [(60, 200), (150, 301)])
def test_active_trial_waits_without_charging_a_neutral_or_positive_vote(start, end):
  better = dict(fx.QUIET, tracking='better')
  with patch.object(worker.time, 'time_ns', return_value=300):
    history = run([better, better], start=start, end=end)
    assert history[1][:2] == ('ready_for_next_drive', 'waiting_for_new_drive_after_acceptance')
    assert history[2][0] == 'accepted_after_drive'
    assert run([fx.QUIET, fx.QUIET], start=start, end=end)[-1][0] == 'ready_for_next_drive'
    assert run([better], start=start, end=end, accepted='ff_gain_right')[-1][0] == 'accepted_after_drive'


@pytest.mark.parametrize(('condition', 'reason'), [
  ({'tracking': 'worse'}, 'next_drive_observed_tracking_worse'),
  ({'tracking': 'better', 'wheel': 9}, 'wheel_chatter_increased_after_drive'),
  ({'withdrawn': True}, 'onroad_quality_guard_withdrew_map'),
])
def test_invalid_clock_never_bypasses_a_rollback(condition, reason):
  with patch.object(worker.time, 'time_ns', return_value=150):
    assert run([dict(fx.QUIET, **condition)])[-1] == ('rolled_back', reason, 0.)


@pytest.mark.parametrize('name', ['ff_gain_left', 'turn_in_boost_left'])
def test_recheck_all_votes_during_the_conditional_save(name):
  save = worker._save_route_trial

  def stepped(*args, **kwargs):
    with patch.object(worker.time, 'time_ns', return_value=250):
      return save(*args, **kwargs)

  # A prior vote includes evidence ending at 300. Checking just the current
  # recording (200) would allow the clock step to invalidate a contributing vote.
  with patch.object(worker.time, 'time_ns', return_value=300), patch.object(worker, '_save_route_trial', stepped):
    with pytest.raises(ValueError, match='Next-drive tune compare-and-swap refused'):
      run([fx.QUIET], vote_end=300, paired=True, accepted=name)
    assert run([fx.QUIET], vote_end=250, paired=True, accepted=name)[-1][0] == 'ready_for_next_drive'


@pytest.mark.parametrize(('trial', 'expiration'), [
  ('calibration', 'steering_calibration_trial_expired'),
  ('projection', 'sonata_trial_baseline_unavailable'),
  ('wander', 'trial_inconclusive_drive_limit'),
])
def test_three_clock_faults_at_the_last_slot_do_not_expire_a_trial(trial, expiration):
  selected = manual.ManualCoordinates(('a' * 64, 'sonata', 'b' * 64), tuple(worker.ZERO.items()), automatic=(fx.NAME,),
                                      accepted_at_ns=((fx.NAME, 99),)).validate()
  original = fx.assessment
  prior = [fx.LOUD] * 2 if trial == 'wander' else [dict(fx.QUIET, ordinary_center=True, turn_feasible=True)]
  step = dict(fx.QUIET, calibration={'learned_estimated': 100}) if trial == 'calibration' else fx.ABSENT

  def sample(index, *args):
    drive = original(index, *args)
    if 3 <= index - len(prior) <= 5:
      # On these three reviews the route overlaps the acceptance time.
      drive = replace(drive, receipt=replace(drive.receipt, original_end_ns=20))
    return drive

  def old(metadata):
    if trial == 'projection':
      metadata['baseline_values'] = LOST

  with patch.object(manual, 'selected_manual', return_value=selected), patch.object(fx, 'assessment', sample):
    history = recorded_hybrid([*prior, *[step] * 6], change_prior=old)
  assert [result[0] for result in history[-6:-1]] == ['ready_for_next_drive'] * 5
  assert [result[1] for result in history[-4:-1]] == ['waiting_for_new_drive_after_acceptance'] * 3
  assert history[-1] == ('rolled_back', expiration, 0.)


def test_clock_fault_during_positive_resolution_does_not_consume_the_attempt():
  resolve = worker.RouteStorage.resolve

  def stepped(*args, **kwargs):
    with patch.object(worker.time, 'time_ns', side_effect=OSError('clock unavailable')):
      return resolve(*args, **kwargs)

  with patch.object(worker.RouteStorage, 'resolve', stepped):
    assert run([dict(fx.QUIET, tracking='better')])[-1][:2] == ('ready_for_next_drive', 'waiting_for_new_drive_after_acceptance')
    assert run([dict(fx.QUIET, withdrawn=True)])[-1] == ('rolled_back', 'onroad_quality_guard_withdrew_map', 0.)


def test_clock_step_during_a_wheel_withdrawal_preserves_the_veto_without_a_neutral_vote():
  resolve = worker.RouteStorage.resolve

  def stepped(*args, **kwargs):
    if kwargs['outcome'] == 'rolled_back':
      with patch.object(worker.time, 'time_ns', return_value=150):
        return resolve(*args, **kwargs)
    return resolve(*args, **kwargs)

  def verify(params, cache):
    row = fx.saved_rows(params)[fx.OWNER.key()]
    result = cache.get(row['analysis_sha256'])
    assert result['inconclusive_drives'] == result['neutral_native_drives'] == len(result['neutral_native_reviews']) == 1
    assert result['wheel_comparison']['reject']

  with patch.object(worker.RouteStorage, 'resolve', stepped):
    result = run([dict(fx.QUIET, wheel=0), dict(fx.QUIET, wheel=9)], after=verify)
  assert result[-1] == ('rolled_back', 'wheel_chatter_increased_after_drive', 0.)
