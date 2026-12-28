"""Historical pending trial metadata, declared outcomes only. No onroad actuation."""
from copy import deepcopy
from unittest.mock import patch

import pytest

from openpilot.starpilot.flm import offroad_worker as worker
from openpilot.starpilot.flm.native_refinement_wire import FIELD
from openpilot.starpilot.flm.offroad_cache import AssessmentCache
from openpilot.starpilot.flm.tests import test_wander_trials as fx

NUMERIC = (1., 2., .01, .02, 0., -2., 2., 0., 3., 10., 17., 25., .2, .3, .4, .5, .6, 0., 3., 10., 17., 25., .02, .03, .04, .05, .06)
FIXED = worker.sonata_fixed_baseline(NUMERIC)
LOST = worker.sonata_fixed_baseline((FIELD, *FIXED))
HYBRID = 'HYUNDAI_SONATA_HYBRID'


def scenario(steps, *, old=LOST, observed=FIXED, car=HYBRID, wander=False, warm=False, after=None):
  put = AssessmentCache.put
  assessment = fx.assessment
  original = {}

  def store(cache, document):
    if (document.get('kind') == 'next_drive_trial' and not original
        and (not warm or document['parameter'] == 'turn_in_boost_left')):
      document = deepcopy(document)
      document['original_metadata']['baseline_values'] = old
      original['digest'] = put(cache, document)
      original['document'] = cache.get(original['digest'])
      return original['digest']
    return put(cache, document)

  remember = AssessmentCache.remember_review
  first_reviews = {}

  def review(cache, result):
    remember(cache, result)
    rows = cache.route_reviews()
    if not first_reviews:
      first_reviews.update(rows)
    assert all(rows.get(route) == vote for route, vote in first_reviews.items())

  def sample(*args):
    drive = assessment(*args)
    drive.cp.carFingerprint = car
    drive.groups[0]['original_metadata']['baseline_values'] = FIXED if args[0] == 1 else observed
    if warm and args[0] == 3:
      drive.groups[0]['cohorts'][0]['proposal'] = {
        'values': dict(args[1], turn_in_boost_left=.005), 'parameter': 'turn_in_boost_left', 'delta': .005,
      }
    return drive

  def check(params, cache):
    assert cache.get(original['digest']) == original['document']
    if after is not None:
      after(params, cache)

  first = [fx.LOUD, fx.LOUD] if wander else [dict(fx.QUIET, ordinary_center=True, turn_feasible=True)]
  if warm:
    first += [dict(fx.QUIET, tracking='better'), dict(fx.QUIET, turn_feasible=True)]
  with patch.object(AssessmentCache, 'remember_review', review), \
       patch.object(AssessmentCache, 'put', store), patch.object(fx, 'assessment', sample), \
       patch.object(worker, '_current_configuration', return_value=(fx.OWNER, None, NUMERIC)):
    return fx.run([*first, *steps], after=check)


@pytest.mark.parametrize('wander', [True, False])
def test_only_pending_obsolete_projections_release_after_three_independent_drives(wander):
  def restored(params, cache):
    row = fx.saved_rows(params)[fx.OWNER.key()]
    assert row['values'] == row['previous']
    outcome = cache.get(row['analysis_sha256'])
    assert outcome['inconclusive_drives'] == 3 and not outcome['comparisons'] and outcome['missing_original_torque_baseline']
    assert not worker.rejected_trial_change(cache, row, {'parameter': fx.NAME, 'delta': fx.STEP})
    assert not worker.wander_ledger(cache, row)['rejected']
  history, _ = scenario([fx.QUIET] * 3, wander=wander, after=restored)
  assert [row[0] for row in history[-3:]] == ['ready_for_next_drive', 'ready_for_next_drive', 'rolled_back']
  assert history[-1][1:] == ('trial_inconclusive_drive_limit', 0.)


@pytest.mark.parametrize('car, old', [(HYBRID, FIXED), ('HYUNDAI_SONATA', LOST), (HYBRID, LOST[:-1]), (HYBRID, (FIELD, *FIXED))])
def test_no_expiry_for_normal_or_unrelated_trials(car, old):
  history, rows = scenario([fx.ABSENT] * 5, old=old, car=car)
  assert all(r[0] == 'ready_for_next_drive' for r in history)
  assert rows[fx.OWNER.key()]['values'][fx.NAME] == fx.STEP


def test_no_credit_for_repeated_recordings_and_quality_withdrawal_retains_priority():
  repeated = dict(fx.QUIET, tail=True)
  history, _ = scenario([repeated, dict(fx.QUIET, repair=True), fx.QUIET, dict(fx.QUIET, withdrawn=True)])
  assert all(r[0] != 'rolled_back' for r in history[:-1])
  assert history[-1] == ('rolled_back', 'onroad_quality_guard_withdrew_map', 0.)


def test_new_evidence_can_open_fresh_trial_without_retagging_or_blacklisting():
  history, rows = scenario([fx.ABSENT] * 3 + [dict(fx.QUIET, ordinary_center=True, turn_feasible=True)])
  assert history[-2][0] == 'rolled_back'
  assert history[-1][0] == 'ready_for_next_drive' and rows[fx.OWNER.key()]['sequence'] == 2


def test_prior_confirmed_values_are_preserved_after_obsolete_second_step():
  history, rows = scenario([fx.QUIET] * 3, warm=True)
  assert history[1][0] == 'accepted_after_drive'
  assert history[2][0] == 'ready_for_next_drive'
  assert history[-1][0] == 'rolled_back'
  values = rows[fx.OWNER.key()]['values']
  assert values[fx.NAME] == fx.STEP and values['turn_in_boost_left'] == 0.


@pytest.mark.parametrize('projected', [FIXED, FIXED[:2], FIXED[:-1], (*FIXED, .2), (1., 0., .1, *FIXED[3:])])
def test_equal_short_or_altered_trial_metadata_cannot_replace_the_registered_controller(projected):
  history, _ = scenario([dict(fx.QUIET, tracking='better')], old=projected, observed=projected)
  assert history[1][0] == ('accepted_after_drive' if projected == FIXED else 'ready_for_next_drive')
