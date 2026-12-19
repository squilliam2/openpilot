"""Wander trials (a pooled center-wander vote on the Sonata controller) stay judged, bounded and reversible.

A wander trial is kept only when a later drive's own wander rate dropped clearly. It is validated only on a straight
cohort in the voted speed band, walks at most two steps from the value before its first step, returns to its before
value when no drive can judge it, and its whole walk can be rolled back. Declared drives through the real worker, as
in test_pooled_agreement.py; nothing here is a native qualification claim.
"""
from dataclasses import replace
import hashlib
import math
from pathlib import Path
from types import SimpleNamespace
import tempfile
from unittest.mock import patch

import pytest

from openpilot.common.params import Params
from openpilot.starpilot.flm.learned_lifecycle import decode, encode
from openpilot.starpilot.flm.offroad_store import KEY, MAX_BYTES, NAMESPACE, RouteStorage
from openpilot.starpilot.flm.offroad_surface import REVISION, ROUTE_NAMES, STOP_REASONS, stop_marker
from openpilot.starpilot.flm.offroad_worker import (WANDER_CHANCE, WANDER_OPEN_MPS, WANDER_PENDING_DRIVES, wander_ledger, wander_measure,
                                                    wander_plan, wander_reduced, wander_rollback_values, wander_speeds)
from openpilot.starpilot.flm.sonata_wheel_review import VETO
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy_tests
from openpilot.starpilot.flm.tests.test_offroad_backend import scope
from openpilot.starpilot.saved_source import read_saved

OWNER = replace(scope(), controller_mode='sonata')
OTHER = replace(OWNER, cp_sha256='b' * 64)  # the same car and controller under another CarParams digest
NAME, STEP = 'friction_threshold_mid', -.005  # acts from 5 to 15 m/s: straight cohort band 1
WANDER = (('center_wander', 'center'),)
MIXED = (('center_wander', 'center'), ('low_speed_unwillingness', 'left'))
LOUD, QUIET, ABSENT = {'events': 6}, {'events': 0}, {'events': 0, 'tracking': 'absent'}
COMMA = 'small:ch3:84905ee2bbbbb042'  # a driving model identity from modeld's load receipt


def sha(text):
  return hashlib.sha256(text.encode()).hexdigest()


def saved_rows(params):
  raw, readable = read_saved(params, KEY, MAX_BYTES)
  assert readable
  return {} if raw is None else decode(raw)[NAMESPACE]


def assessment(index, current, tracking, guard, owner, withdrawn):
  from openpilot.starpilot.flm.offroad_processor import CompletedAssessment
  from openpilot.starpilot.flm.offroad_route import RouteReceipt

  route_id = f'{0x40 + index:08x}--{index:010x}'
  ids = [sha(f'window-{index}-{n}') for n in range(6)]
  residual = policy_tests.TestComparableNextDriveOutcomes.residual
  roles = {role: residual(part, improved=tracking == 'better', cohort=guard) for role, part in (('training', ids[:3]), ('heldout', ids[3:]))}
  if tracking == 'worse':
    roles['heldout']['error_reversal_hz'] = 2.0
  baseline = [{'identity': i, 'metrics': {'rmse': .1, 'error_reversal_hz': .5},
               'demand': {'goal_rms': .2, 'speed_low': 12., 'speed_high': 13., 'duration_ns': 2_000_000_000, 'goal_shape': [0.] * 8}} for i in ids]
  metadata = {'route_values': tuple((n, current[n]) for n in ROUTE_NAMES), 'route_revision': REVISION, 'controller_mode': 'sonata',
              'route_scope': owner.key(), 'domain': 'lateral_acceleration', 'cp_sha256': owner.cp_sha256,
              'controller_revision': owner.controller_revision, 'baseline_revision': owner.baseline_revision,
              'baseline_values': [1., .05, 1.2], 'sonata_live_torque': True, 'vehicle_model_anchor': [14.66, 178034.5, 187624.2]}
  cohorts = [] if tracking == 'absent' else [dict(roles, cohort=guard, whole_windows=6, proposal=None, qualification_roles=roles)]
  group = {'original_metadata': metadata, 'original_context_sha256': 'f' * 64, 'cohorts': cohorts,
           'qualification_original_windows': baseline, 'selected_original_windows': baseline, 'tracking_source_grade': 'declared-unit-only'}
  cp = SimpleNamespace(carFingerprint='declared-torque-unit', brand='hyundai', flags=0, lateralTuning=SimpleNamespace(which=lambda: 'torque'))
  receipt = RouteReceipt(route_id, sha(f'drive-{index}'), ((str(index), sha(f'segment-{index}'), 1),), 'a' * 64, 1, 2, 100 + index, ())
  markers = ({'reason': stop_marker(owner.key(), current, STOP_REASONS[0])},) if withdrawn else ()
  return replace(CompletedAssessment(receipt, (group,), {}, cp, (), {'routeId': route_id}), stable_groups=(group,),
                 diagnostic_groups=({'tracking_center_runs': [[{}]], 'cohorts': []},), quality_stop_markers=markers)


def run(plan, *, guard='1:both:center', symptoms=WANDER, turn_proposal=False, after=None, decisions=None):
  """One declared drive per step: its own wander events on 30 straight-run windows at 12 m/s (two or more also vote)."""
  def declared_checks(actual, original, ids, trial_values, root, *, permitted):
    # Declared protocol responses only, not a native qualification claim.
    return [{'window': wid, 'qualified': True, 'numerical': {'qualified': True, 'changed_frames': 1},
             'registered_encoder': {'qualified': True, 'candidate_changed_emissions': 1}} for wid in ids]

  # Load the prior reader before patching the synthetic vehicle identity.
  # It binds its digest function at import time and outlives this worker.
  from openpilot.starpilot.flm import offroad_prior_inputs, runtime_adapter_registry
  from openpilot.starpilot.flm.offroad_checks import fit_training_step

  def fit_wander(*args, **kwargs):
    if args[3].get('policy') == 'pooled_agreement_v1' or step.get('turn_feasible'):
      return fit_training_step(*args, **kwargs)
    return None, {'declared_training_refusal': True}

  history = []
  with tempfile.TemporaryDirectory() as directory:
    params = Params(directory)
    from openpilot.starpilot.flm.offroad_worker import OffroadWorker
    for index, step in enumerate(plan, 1):
      events, owner = step['events'], step.get('owner', OWNER)
      row = saved_rows(params).get(owner.key())
      current = dict.fromkeys(ROUTE_NAMES, 0.) if row is None else dict(row['values'])
      made = assessment(index, current, step.get('tracking', 'same'), guard, owner, step.get('withdrawn', False))
      made = replace(made, steering_calibration=step.get('calibration', {'initial_initial': 150}))
      speed = step.get('speed', 12.)
      if 'wheel' in step:
        meta = dict(made.groups[0]['original_metadata'], **step.get('wheel_metadata', {}))
        model = step.get('model', COMMA)  # False: rows saved before the driving model was recorded
        rows = [(n, 0, 7_950_000_000, speed, .06, step.get('change', 'other'), n < step['wheel'], *(() if model is False else (model,)))
                for n in range(12)]
        made = replace(made, wheel_review=({'metadata': meta, 'rows': rows},))
      if 'speed' in step:
        for w in made.groups[0]['qualification_original_windows']:
          w['demand'].update(speed_low=speed, speed_high=speed, goal_rms=.06)
      if step.get('repair'):
        prior = index - 1
        rid = f'{0x40 + prior:08x}--{prior:010x}'
        segments = ((str(prior), sha(f'segment-{prior}'), 1), ('tail', sha('recovered'), 1))
        made = replace(made, source_inventory={'routeId': rid, 'tail': 'recovered'},
                       receipt=replace(made.receipt, route_id=rid, segments=segments))
      if 'duplicate' in step:
        digest = sha(f"segment-{step['duplicate']}")
        made = replace(made, receipt=replace(made.receipt, segments=((str(index), digest, 1),)))
      if step.get('tail'):
        from openpilot.starpilot.flm.offroad_route import PartialRouteReceipt

        partial = PartialRouteReceipt(**vars(replace(made.receipt, completed_wall_ns=0)), decoded_segments=(0,),
                                      last_intact_wall_ns=100 + index, truncated_tail=True)
        made = replace(made, receipt=replace(partial, segments=partial.segments + (('tail', sha('partial'), 99),),
                                            omitted_segments=((1, 'incomplete zstd frame'),)))
      if turn_proposal and index == len(plan):  # the turn cohort's own (unpooled) finding makes it an ordinary guard
        made.groups[0]['cohorts'][0]['proposal'] = {'values': dict(current, turn_in_boost_left=.005), 'parameter': 'turn_in_boost_left', 'delta': .005}

      if step.get('ordinary_center'):
        made.groups[0]['cohorts'][0]['proposal'] = {'values': dict(current, **{NAME: STEP}), 'parameter': NAME, 'delta': STEP}

      def observations(*args, current=current, events=events, step=step, speed=speed, **kwargs):
        vote = [{'values': dict(current, **{NAME: current[NAME] + step.get('step', STEP)}),
                 'symptoms': [list(s) for s in step.get('symptoms', symptoms)]}] if events > 1 else []
        if step.get('contrary'):
          vote.append({'values': dict(current, **{NAME: current[NAME] - STEP}), 'symptoms': [['center_chatter', 'center']]})
        return [{'original_windows': list('abcdef'), 'source_baseline': dict(current), 'center_runs': [list('abcdef')],
                 'center_chatter_events': step.get('chatter', 0), 'center_wander_events': step.get('wander', events), 'coordinate_candidates': vote,
                 **({'center_motion_checked_speeds': [speed] * step['motion'],
                     'center_motion_speeds': [speed] * step.get('over', events)} if 'motion' in step else {}),
                 'center_run_speeds': [speed] * step.get('exposure', 30), 'center_wander_speeds': [speed] * step.get('wander', events)}]

      def assessed(params, root, previous, *, permitted, made=made):
        previous(made.cp)
        return made

      with (
        patch('openpilot.starpilot.flm.offroad_worker.latest_route', return_value=made.source_inventory),
        patch('openpilot.starpilot.flm.offroad_checks._original_results', new=declared_checks),
        patch('openpilot.starpilot.flm.offroad_checks.fit_training_step', new=fit_wander),
        patch('openpilot.starpilot.flm.offroad_partial.partial_inventory', return_value=made.source_inventory),
        patch('openpilot.starpilot.flm.offroad_stable_bridge.StableRouteSelector.propose', return_value=(None, {})),
        patch('openpilot.starpilot.flm.offroad_worker.observed_profile_reports', new=observations),
        patch('openpilot.starpilot.flm.runtime_adapter_registry.car_params_digest', return_value=owner.cp_sha256),
      ):
        worker = OffroadWorker(params, directory, Path(directory) / 'cache', permitted=lambda: True,
                               assessor=assessed, scope_for=lambda cp, params, owner=owner: owner)
        result = worker.run_once()
        if decisions is not None:
          decisions.append(worker.cache.get(result['assessment_sha256'])['assessment'])
      row = saved_rows(params).get(owner.key())
      history.append((result['status'], result['reason'], None if row is None else row['values'][NAME]))
      if row is not None and row['state'] == 'ready_for_next_drive':
        worker.cache.claim_trial(row['analysis_sha256'], f'{index:032x}')  # the car starts the next drive with the trial values
    if after is not None:
      after(params, worker.cache)
    assert offroad_prior_inputs.car_params_digest is runtime_adapter_registry.car_params_digest
    return history, saved_rows(params)


def test_a_drive_without_less_wander_rolls_the_trial_back_and_the_vote_is_not_repeated():
  history, rows = run([LOUD] * 6)
  assert history[1] == ('ready_for_next_drive', 'pooled_agreement_trial_configured_for_next_drive', STEP)
  assert history[2] == ('rolled_back', 'wander_not_reduced_after_drive', 0)  # straights tracked the same: neutral never retains
  assert all(status == 'collecting' and value == 0 for status, _, value in history[3:])
  assert rows[OWNER.key()]['state'] == 'rolled_back' and rows[OWNER.key()]['sequence'] == 1


@pytest.mark.parametrize('change', ['speeding_up', 'slowing_down', 'mixed', 'other'])
def test_worse_wheel_chatter_can_override_better_wander_but_never_the_reverse(change):
  loud = dict(LOUD, speed=14., wheel=0, change=change)
  quiet = dict(QUIET, speed=14., wheel=9, change=change)
  decisions = []
  history, _ = run([loud, loud, quiet, loud], decisions=decisions)
  assert history[2] == ('rolled_back', 'wheel_chatter_increased_after_drive', 0)
  assert history[3][:2] == ('ready_for_next_drive', 'pooled_agreement_trial_configured_for_next_drive')  # one retry
  comparison = decisions[2]['wheel_comparison']
  assert {k: comparison[k] for k in ('before_checks', 'before_flags', 'after_checks', 'after_flags', 'before_minutes', 'after_minutes', 'rise',
                                     'matched_rise', 'verdict', 'reject')} == {
    'before_checks': 12, 'before_flags': 0, 'after_checks': 12, 'after_flags': 9, 'before_minutes': 12, 'after_minutes': 12, 'rise': .75,
    'matched_rise': .75, 'verdict': VETO, 'reject': True}
  history, _ = run([loud, dict(loud, wheel=12), loud])
  assert history[2] == ('rolled_back', 'wander_not_reduced_after_drive', 0)


@pytest.mark.parametrize('extra', [
  {'wheel_metadata': {'route_scope': 'different'}}, {'wheel_metadata': {'baseline_values': [2., .05, 1.2]}},
  {'wheel_metadata': {'route_values': tuple((n, 0.) for n in ROUTE_NAMES)}}, {'change': 'speeding_up'}, {'wheel': 3},
  {'model': 'big'}, {'model': 'small'}, {'model': 'small:ch2:0123456789abcdef'}, {'model': False}, {'model': None},
])
def test_unmatched_or_insufficient_wheel_evidence_leaves_prior_verdict_alone(extra):
  loud = dict(LOUD, speed=14., wheel=0)
  history, _ = run([loud, loud, {**QUIET, 'speed': 14., 'wheel': 12, **extra}])
  assert history[2] == ('accepted_after_drive', 'wander_reduced_after_drive', STEP)


def test_a_trial_proposed_from_rows_saved_before_the_driving_model_was_recorded_is_never_vetoed():
  # The trial's own before-drive report is immutable. Its seven-field rows cannot show which model drove.
  loud = dict(LOUD, speed=14., wheel=0)
  decisions = []
  history, _ = run([loud, dict(loud, model=False), {**QUIET, 'speed': 14., 'wheel': 12}], decisions=decisions)
  assert history[2] == ('accepted_after_drive', 'wander_reduced_after_drive', STEP)
  comparison = decisions[2]['wheel_comparison']
  assert not comparison['reject'] and comparison['before_checks'] == comparison['after_checks'] == 0


def test_a_first_wheel_veto_allows_one_retry_and_a_second_from_the_same_tune_rejects_the_step():
  # One pair of drives can differ by chance: only a repeated veto from the same tune blocks the step.
  loud, chatter = dict(LOUD, speed=14., wheel=0), dict(QUIET, speed=14., wheel=9)

  def ledger(params, cache):
    votes = wander_ledger(cache, saved_rows(params)[OWNER.key()])
    assert [vote[:2] for vote in votes['rejected']] == [[NAME, -1]] and 'wheel' not in votes

  history, rows = run([loud, loud, chatter, loud, chatter, loud, loud], after=ledger)
  assert history[2] == history[4] == ('rolled_back', 'wheel_chatter_increased_after_drive', 0)
  assert history[3] == ('ready_for_next_drive', 'pooled_agreement_trial_configured_for_next_drive', STEP)
  assert all(status == 'collecting' and value == 0 for status, _, value in history[5:])
  # A retry that is not vetoed again keeps its ordinary verdict.
  history, _ = run([loud, loud, chatter, loud, {**QUIET, 'speed': 14., 'wheel': 0}])
  assert history[4] == ('accepted_after_drive', 'wander_reduced_after_drive', STEP)


def test_a_wheel_veto_blocks_the_same_change_only_once_confirmed():
  from openpilot.starpilot.flm.offroad_worker import WHEEL_VETO, _digest, rejected_trial_change

  previous = dict.fromkeys(ROUTE_NAMES, 0.)
  trial = {'kind': 'next_drive_trial', 'parameter': NAME, 'delta': STEP, 'values': dict(previous, **{NAME: STEP}), 'previous': previous}
  outcome = {'kind': 'next_drive_outcome', 'outcome': 'rolled_back', 'reason': WHEEL_VETO, 'trial_analysis_sha256': 'trial'}
  documents = {'trial': trial, 'outcome': outcome}
  cache = SimpleNamespace(get=lambda digest: documents[digest])
  row = {'analysis_sha256': 'outcome', 'state': 'rolled_back', 'values': previous}
  proposal = {'parameter': NAME, 'delta': STEP}
  assert not rejected_trial_change(cache, row, proposal)  # also a row rolled back by the earlier paired rule
  assert wander_ledger(cache, row)['wheel'] == [[NAME, -1, _digest(sorted(previous.items()))]]
  trial['wander_ledger'] = wander_ledger(cache, row)  # the retry carries the first veto
  assert rejected_trial_change(cache, row, proposal)
  assert wander_ledger(cache, row)['rejected'] == [[NAME, -1, _digest(sorted(previous.items()))]] and 'wheel' not in wander_ledger(cache, row)
  outcome['reason'] = 'wander_not_reduced_after_drive'  # other measured rollbacks block as before
  del trial['wander_ledger']
  assert rejected_trial_change(cache, row, proposal)


def test_a_clear_drop_keeps_the_step_and_the_walk_stops_two_steps_from_its_start():
  def explicit_rollback(params, cache):
    row = saved_rows(params)[OWNER.key()]
    ledger, before_walk = wander_ledger(cache, row), wander_rollback_values(cache, row)
    assert ledger['baseline'] == {NAME: 0} and ledger['steps'] == {NAME: 2} and row['state'] == 'accepted_after_drive'
    raw = read_saved(params, KEY, MAX_BYTES)[0]
    store = RouteStorage(params)
    assert not store.rollback(scope=OWNER, expected=raw, authorized=lambda: True)  # unchanged without the recorded values
    assert not store.rollback(scope=OWNER, expected=raw, authorized=lambda: True, baseline=dict(before_walk, **{NAME: .1}))
    assert store.rollback(scope=OWNER, expected=raw, authorized=lambda: True, baseline=before_walk)
    row = saved_rows(params)[OWNER.key()]
    assert row['state'] == 'rolled_back' and row['values'] == row['previous'] == dict.fromkeys(ROUTE_NAMES, 0.)
    assert wander_rollback_values(cache, row) is None and [vote[:2] for vote in wander_ledger(cache, row)['rejected']] == [[NAME, -1]]

  history, _ = run([LOUD, LOUD, QUIET, LOUD, LOUD, QUIET, LOUD, LOUD, LOUD], after=explicit_rollback)
  assert [value for *_, value in history] == [None, *[pytest.approx(STEP)] * 3, *[pytest.approx(2 * STEP)] * 5]
  assert history[2][:2] == history[5][:2] == ('accepted_after_drive', 'wander_reduced_after_drive')
  assert all(status == 'collecting' for status, *_ in history[6:])  # two more agreeing drives: no third step


def test_three_counted_drives_without_a_verdict_return_the_before_value():
  history, rows = run([LOUD, LOUD, ABSENT, ABSENT, ABSENT, LOUD, LOUD])
  assert [reason for _, reason, _ in history[2:5]] == ['trial_started_waiting_for_comparable_drive'] * 2 + ['trial_inconclusive_drive_limit']
  assert [value for *_, value in history[1:]] == [STEP, STEP, STEP, 0, 0, 0]
  assert rows[OWNER.key()]['state'] == 'rolled_back'


def test_a_trial_saved_for_another_carparams_digest_returns_to_its_before_value():
  history, rows = run([LOUD, LOUD, dict(LOUD, owner=OTHER), LOUD, LOUD])
  assert history[1][2] == STEP and history[2][2] is None  # the drive under the other digest has no saved row of its own
  assert rows[OWNER.key()]['state'] == 'rolled_back' and rows[OWNER.key()]['values'][NAME] == 0 and OTHER.key() not in rows
  assert all(status == 'collecting' for status, *_ in history[3:])


def test_only_a_straight_cohort_in_the_voted_speed_band_validates_a_wander_vote():
  for guard, symptoms, expected in [('1:both:center', WANDER, True), ('2:both:center', WANDER, False),
                                    ('1:left:steady', MIXED, False), ('1:both:center', MIXED, True)]:
    history, rows = run([LOUD, LOUD], guard=guard, symptoms=symptoms, turn_proposal=guard.endswith('steady'))
    assert (history[1][2] == STEP) == expected, (guard, symptoms, history[1])
    assert bool(rows) == expected


def test_the_cars_quality_guard_returns_the_whole_walk():
  # Undo both steps with the assessment write. A separate write could leave the first step in use.
  with patch.object(RouteStorage, 'rollback', side_effect=AssertionError('non-atomic second write')):
    history, rows = run([LOUD, LOUD, QUIET, LOUD, LOUD, dict(QUIET, withdrawn=True)])
  assert history[4][2] == pytest.approx(2 * STEP)
  assert history[5] == ('rolled_back', 'onroad_quality_guard_withdrew_map', 0)
  assert rows[OWNER.key()]['values'] == rows[OWNER.key()]['previous']


def test_an_unrelated_trial_keeps_the_walk_but_a_replacement_value_is_preserved():
  trial = {'kind': 'next_drive_trial', 'previous': {NAME: STEP, 'ff_gain_left': .01},
           'wander_ledger': {'baseline': {NAME: 0.}, 'steps': {NAME: 1}, 'rejected': []}}
  cache = SimpleNamespace(get=lambda digest: trial)
  row = {'analysis_sha256': sha('ordinary'), 'state': 'accepted_after_drive', 'values': {NAME: STEP, 'ff_gain_left': .02}}
  assert wander_rollback_values(cache, row) == {NAME: 0., 'ff_gain_left': .02}
  row['values'][NAME] = -.002  # An ordinary, separately confirmed adjustment supersedes the earlier wander value.
  assert wander_rollback_values(cache, row) is None


def test_worse_straight_tracking_still_rolls_a_wander_trial_back():
  history, _ = run([LOUD, LOUD, dict(QUIET, tracking='worse')])
  assert history[2] == ('rolled_back', 'next_drive_observed_tracking_worse', 0)


def test_better_straight_tracking_alone_does_not_keep_a_wander_trial():
  history, _ = run([LOUD, LOUD, dict(LOUD, tracking='better')])
  assert history[2] == ('rolled_back', 'wander_not_reduced_after_drive', 0)
  history, _ = run([LOUD, LOUD, dict(QUIET, tracking='better')])
  assert history[2] == ('accepted_after_drive', 'wander_reduced_after_drive', STEP)


def test_a_clear_drop_needs_enough_straights_and_at_most_half_the_rate():
  assert wander_reduced([4, 30], [0, 10]) is None  # even no event at all would not be clear
  assert wander_reduced([4, 30], [0, 30]) is True
  # 4 then 1 on the same straights happens 6 times in 32 (0.19) with the rate unchanged: not a clear drop.
  assert wander_reduced([4, 30], [1, 30]) is False
  assert wander_reduced([8, 30], [1, 30]) is True
  assert wander_reduced([4, 30], [2, 30]) is False
  assert wander_reduced([40, 300], [21, 300]) is False  # unlikely by chance, but more than half the rate
  assert wander_reduced([40, 300], [20, 300]) is True
  assert wander_reduced([1, 10], [0, 30]) is None  # one event before needs far more straights after (here 1 in 4 by chance)
  assert wander_reduced([4, 30], [0, 0]) is None and wander_reduced([4, 0], [0, 30]) is None


def _poisson(mu, k):
  return math.exp(-mu + k * math.log(mu) - math.lgamma(k + 1)) if mu > 0 else float(k == 0)


def keep_probability(rate, before_windows, after_windows, ratio=1.0):
  """P(keep) by the real rule (wander_reduced in wander_outcome's order: up to 3 counted drives, cumulative), exact.

  The voting drive saw at least one event in the zone (wander_plan); the step multiplies the true rate by `ratio`."""
  mu1, mu2 = rate * before_windows, rate * ratio * after_windows
  top1, top2 = int(mu1 + 12 * math.sqrt(mu1) + 15), int(mu2 + 12 * math.sqrt(mu2) + 15)
  kept = total = 0.0
  for before in range(1, top1):
    pb = _poisson(mu1, before)
    total += pb
    pending, keep = {0: 1.0}, 0.0
    for look in range(1, WANDER_PENDING_DRIVES + 1):
      following = {}
      for seen, p in pending.items():
        for new in range(top2):
          pa, count = _poisson(mu2, new), seen + new
          reduced = wander_reduced([before, before_windows], [count, after_windows * look])
          if reduced:
            keep += p * pa
          elif not (reduced is False and count * before_windows >= before * after_windows * look):
            following[count] = following.get(count, 0.0) + p * pa  # pending; rolled back after the last look
      pending = following
    kept += pb * keep
  return kept / total


@pytest.mark.parametrize(('rate', 'before_windows', 'after_windows'), [
  (0.01, 10, 20), (0.02, 20, 40), (0.05, 30, 30), (0.1, 30, 30), (0.05, 60, 60), (0.1, 60, 60), (0.05, 96, 96),
  (0.2, 60, 30), (0.3, 30, 15), (0.3, 20, 10), (0.5, 20, 10), (0.15, 96, 96),
])
def test_a_step_that_changes_nothing_is_kept_less_than_one_time_in_ten(rate, before_windows, after_windows):
  # The before count is noisy and the verdict looks up to three times: both are inside the 1 in 10.
  assert keep_probability(rate, before_windows, after_windows) < WANDER_CHANCE


def test_a_step_that_ends_the_wander_is_kept():
  assert keep_probability(0.2, 30, 30, ratio=0.) > 0.95   # LOUD (6 of 30) and then none
  assert keep_probability(0.1, 60, 60, ratio=0.25) > 0.7


def test_the_rate_is_judged_over_the_setting_zone_and_the_band_only_picks_the_guard():
  # friction_threshold_mid acts from 5 to 15 m/s, across cohort bands 0 and 1: 1 event in one, 3 in the other. Judging the
  # band that happened to show more would test the larger of two noisy counts.
  current = dict.fromkeys(ROUTE_NAMES, 0.)
  report = {'steering_calibration': {'initial_initial': 150},
            'observed_profile_reports': [{'source_baseline': current, 'center_run_speeds': [7.] * 30 + [12.] * 30 + [17.] * 30,
                                          'center_wander_speeds': [7.] + [12.] * 3 + [17.] * 5}]}
  proposal = {'parameter': 'stable:' + NAME, 'values': dict(current, **{NAME: STEP})}
  tag, _ = wander_plan(None, None, report, current, proposal)
  assert tag == {'parameter': NAME, 'cohort': '1:both:center', 'zone': [5, 15], 'before': [4, 60]}


def test_the_guard_withdrawal_of_a_walk_always_completes():
  # The walk restored on top of a setting changed in between was never itself a saved profile: here 1.07 x 1.18 is past the
  # 25 % envelope. The withdrawal then undoes this step (a saved, checked profile) and never raises out of the review.
  base = dict.fromkeys(ROUTE_NAMES, 0.) | {'unwind_threshold_increase_left': .18}
  previous, values = base | {NAME: .046}, base | {NAME: .022}
  with tempfile.TemporaryDirectory() as directory:
    params = Params(directory)
    row = {'scope': OWNER.document(), 'values': values, 'previous': previous, 'route_sha256s': [sha('drive-1')],
           'source_start_ns': 1, 'source_end_ns': 2, 'analysis_sha256': sha('trial'), 'completed_wall_ns': 100,
           'sequence': 3, 'state': 'ready_for_next_drive'}
    params.put(KEY, encode({'version': 3, 'profiles': {}, 'fullSurfaces': {}, NAMESPACE: {OWNER.key(): row}}), block=True)
    raw = read_saved(params, KEY, MAX_BYTES)[0]
    assert RouteStorage(params).resolve(scope=OWNER, expected=raw, outcome='rolled_back', route_sha256=sha('drive-2'),
                                        completed_wall_ns=200, analysis_sha256=sha('outcome'), authorized=lambda: True,
                                        wander_baseline={NAME: .07})
    row = saved_rows(params)[OWNER.key()]
    assert row['state'] == 'rolled_back' and row['values'] == row['previous'] == previous


def test_speed_zones_and_measurement_follow_the_recorded_tune():
  assert wander_speeds('friction_threshold_crawl') == (0, 5) and wander_speeds('friction_threshold_mid') == (5, 15)
  assert wander_speeds('friction_threshold_highway') == wander_speeds('center_deadband_highway_deg') == (15, WANDER_OPEN_MPS)
  standard, highway = wander_speeds('center_taper_max'), wander_speeds('highway_center_taper_max')
  assert 0. < standard[0] < highway[0] < 25. and standard[1] == highway[1] == WANDER_OPEN_MPS
  assert wander_speeds('ff_gain_left') is None
  tune = {'friction_threshold_mid': -.024}
  proofs = [{'source_baseline': tune, 'center_run_speeds': [9., 11., 14., 16., 21.], 'center_wander_speeds': [12., 19., 25.]},
            {'source_baseline': {'friction_threshold_mid': 0.}, 'center_run_speeds': [12.] * 9, 'center_wander_speeds': [12.] * 9},
            {'source_baseline': tune, 'unknown_recorded_tune': True, 'center_run_speeds': [12.] * 9, 'center_wander_speeds': [12.] * 9}]
  assert wander_measure({'observed_profile_reports': proofs}, tune, [10, 15]) == (1, 2)
  assert wander_measure({'observed_profile_reports': proofs}, tune, [20, WANDER_OPEN_MPS]) == (1, 1)
  assert wander_measure({}, tune, [10, 15]) == (0, 0)


def test_intact_sections_support_automatic_wander_trials_and_review():
  plan = [dict(record, tail=True) for record in (LOUD, LOUD, QUIET)]
  history, rows = run(plan)
  assert history[1][0] == 'ready_for_next_drive'
  assert history[2][0] == 'accepted_after_drive'
  assert rows[OWNER.key()]['values'][NAME] == STEP


def test_positive_vote_needs_independent_motion_coverage_to_pass():
  strong = dict(LOUD, step=.005, motion=30)
  history, _ = run([strong, strong, dict(QUIET, motion=0), dict(QUIET, motion=30)])
  assert history[1][2] == .005 and history[2][0] == 'ready_for_next_drive'
  assert history[3] == ('accepted_after_drive', 'wander_reduced_after_drive', .005)


def test_relearning_cannot_confirm_a_trial_and_does_not_lose_the_saved_history():
  initial, learned = {'initial_initial': 200}, {'learned_estimated': 200}
  before = dict(LOUD, calibration=initial)
  shifted = dict(QUIET, calibration=learned)
  history, _ = run([before, before, shifted, dict(QUIET, calibration=initial)])
  assert history[2] == ('ready_for_next_drive', 'steering_calibration_changed', STEP)
  assert history[3] == ('accepted_after_drive', 'wander_reduced_after_drive', STEP)
  history, rows = run([before, before, shifted, shifted, shifted])
  assert history[-1] == ('rolled_back', 'steering_calibration_trial_expired', 0.)
  assert rows[OWNER.key()]['sequence'] == 1
  history, _ = run([before, before, dict(shifted, withdrawn=True)])
  assert history[-1][1] == 'onroad_quality_guard_withdrew_map'


def test_mixed_native_calibration_does_not_start_a_trial():
  mixed = dict(LOUD, calibration={'learned_estimated': 50, 'initial_initial': 100})
  history, rows = run([LOUD, mixed])
  assert not rows and history[-1][0] == 'collecting'


def test_repeated_straight_vote_gets_a_trial_even_with_an_eligible_turn_suggestion():
  history, rows = run([LOUD, dict(LOUD, turn_feasible=True)], turn_proposal=True)
  assert history[-1] == ('ready_for_next_drive', 'pooled_agreement_trial_configured_for_next_drive', STEP)
  assert rows[OWNER.key()]['values']['turn_in_boost_left'] == 0


def test_two_stable_but_different_learning_states_are_not_two_automatic_votes():
  first = dict(LOUD, calibration={'initial_initial': 120})
  learned = dict(LOUD, calibration={'learned_estimated': 150})
  history, _ = run([first, learned, learned])
  assert history[1][0] == 'collecting'
  assert history[2][0] == 'ready_for_next_drive'


def test_renamed_or_repaired_segments_cannot_supply_a_second_vote_or_validate_themselves():
  first = dict(LOUD, tail=True)
  history, _ = run([first, dict(first, duplicate=1), first, dict(QUIET, duplicate=3), QUIET])
  assert history[1][0] == 'collecting'
  assert history[2][0] == 'ready_for_next_drive'
  assert history[3][1] == 'this_completed_drive_already_assessed'
  assert history[4][0] == 'accepted_after_drive'


def test_opposite_center_votes_cannot_fall_through_to_an_ordinary_profile():
  mixed = dict(LOUD, contrary=True, ordinary_center=True, turn_feasible=True)
  history, rows = run([mixed, mixed])
  assert not rows and all(status == 'collecting' for status, _, _ in history)


def test_other_symptoms_touching_the_same_coordinate_do_not_supply_a_wander_vote():
  history, _ = run([dict(LOUD, symptoms=(('low_speed_unwillingness', 'left'),)), LOUD, LOUD])
  assert history[1][0] == 'collecting'
  assert history[2][0] == 'ready_for_next_drive'


def test_chatter_cannot_silently_override_weak_wander_in_the_same_zone():
  from openpilot.starpilot.flm.offroad_worker import straight_trial_controls

  report = {'observed_profile_reports': [{'source_baseline': {NAME: 0}, 'center_wander_speeds': [8., 18.]}]}
  row = {'parameter': NAME, 'target': .01}
  assert straight_trial_controls(report, {NAME: 0}, [row], {NAME: {'center_chatter'}}) == (set(), {NAME})
  report['observed_profile_reports'][0]['center_motion_speeds'] = [8.]
  assert straight_trial_controls(report, {NAME: 0}, [row], {NAME: {'center_chatter'}}) == (set(), set())


def test_turn_adjustment_must_use_the_recorded_side_and_phase():
  from openpilot.starpilot.flm.offroad_worker import sonata_guard_matches

  assert sonata_guard_matches('unwind_taper_right', '1:right:unwind')
  assert not sonata_guard_matches('unwind_taper_right', '1:both:center')
  assert not sonata_guard_matches('unwind_taper_right', '1:left:unwind')
  assert not sonata_guard_matches('turn_in_boost_left', '1:left:unwind')
  assert sonata_guard_matches('turn_in_boost_left', '0:left:turn_in')


def test_original_votes_and_duplicate_detection_outlast_full_assessment_retention():
  original = dict(LOUD, tail=True, calibration={'initial_initial': 200})
  duplicate = dict(original, duplicate=1, tail=False)
  history, _ = run([original, *([QUIET] * 10), duplicate, original])
  assert history[-2][0] == 'collecting'
  assert history[-1][0] == 'ready_for_next_drive'
