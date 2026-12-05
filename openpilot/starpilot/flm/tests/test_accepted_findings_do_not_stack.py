"""Sonata Hybrid owner (Dec 5): accepting a finding, then reviewing again, must not suggest the same step again.

Recorded-tracking (diagnostic) findings measure a step from the error recorded on a drive. The step belongs to
the values that drive was driven on, not to whatever is current when it is reviewed again. And the overall review
counts the newest MAX_CHECKPOINTS drives (8), not every drive a carried-forward finding names (the owner saw 16).
"""
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm.offroad_cache import MAX_CHECKPOINTS
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
from openpilot.starpilot.flm.offroad_worker import recent_findings, recorded_recommendations
from openpilot.starpilot.flm.tests.test_overall_review import drive, review  # noqa: F401  (fixture)

NAME = 'ff_gain_left'


def values(**changed):
  return dict.fromkeys(ROUTE_NAMES, 0.0) | changed


def diagnostic(proposal, *baselines):
  cohort = {'provisional_proposal': proposal, 'whole_windows': 4}
  return SimpleNamespace(groups=(), diagnostic_groups=({'cohorts': [cohort],
                         'observed_sources': [{'coordinate_baselines': b} for b in baselines]},))


def targets(rows):
  return {row['parameter']: row['target'] for row in rows}


@pytest.mark.parametrize('form', ['delta', 'values'])
def test_accepted_finding_is_not_suggested_again_from_the_same_drive(form):
  def proposal(current):
    step = {'parameter': NAME, 'delta': .02}
    return step if form == 'delta' else dict(step, values=dict(current, **{NAME: current[NAME] + .02}))

  driven = values()                      # the drive was driven on 0
  first = targets(recorded_recommendations(diagnostic(proposal(driven), driven), driven, {}))
  assert first == {NAME: pytest.approx(.02)}
  accepted = values(**{NAME: .02})       # the owner accepts it; the same recorded drive is reviewed again
  again = recorded_recommendations(diagnostic(proposal(accepted), driven), accepted, {})
  assert again == [], 'the same recorded error must not push the value another step'
  for _ in range(5):                     # accepting repeatedly can never walk past what the drive measured
    assert recorded_recommendations(diagnostic(proposal(accepted), driven), accepted, {}) == []


def test_partly_applied_finding_offers_only_the_remaining_step():
  driven, partly = values(), values(**{NAME: .01})
  rows = recorded_recommendations(diagnostic({'parameter': NAME, 'delta': .02}, driven), partly, {})
  assert targets(rows) == {NAME: pytest.approx(.02)}
  assert rows[0]['baseline'] == .01


def test_a_new_drive_on_the_accepted_value_can_still_suggest_more():
  accepted = values(**{NAME: .02})
  rows = recorded_recommendations(diagnostic({'parameter': NAME, 'delta': .02}, accepted), accepted, {})
  assert targets(rows) == {NAME: pytest.approx(.04)}


@pytest.mark.parametrize('sources', [(), ({},), (values(), values(**{NAME: .01}))])
def test_unknown_drive_values_give_no_suggestion_once_anything_is_saved(sources):
  assessment = diagnostic({'parameter': NAME, 'delta': .02}, *sources)
  assert recorded_recommendations(assessment, values(**{NAME: .02}), {}) == []
  assert recorded_recommendations(assessment, values(friction_threshold_low=.004), {}) == []


def test_a_drive_without_a_recorded_setup_still_suggests_before_anything_is_saved():
  # Unidentified car or missing controller metadata: with nothing saved, nothing can stack.
  assessment = diagnostic({'parameter': NAME, 'delta': .02})
  assert targets(recorded_recommendations(assessment, values(), {})) == {NAME: pytest.approx(.02)}
  assert recorded_recommendations(assessment, values(**{NAME: .02}), {}) == [], 'accepting it does not re-offer it'


@pytest.mark.parametrize('distinct', [False, True])
def test_overall_review_counts_only_the_newest_eight_drives(review, distinct):  # noqa: F811
  # distinct: each drive finds a different setting, so every carried-forward finding keeps its own older drive.
  names = [n for n in ROUTE_NAMES if route_bounds(n)[0] <= .004 <= route_bounds(n)[1]][:16]
  assert len(names) == 16
  checkpoints = []
  for number in range(1, 17):
    latest = drive(review, number, {names[number - 1] if distinct else 'friction_threshold_low': .004})
    pooled = recent_findings(review.cache, [latest, *checkpoints[:MAX_CHECKPOINTS]], latest)
    checkpoints.insert(0, pooled)
    assert pooled['overall_review']['drives_reviewed'] <= MAX_CHECKPOINTS
  overall = checkpoints[0]['overall_review']
  assert overall['drives_reviewed'] == MAX_CHECKPOINTS == 8
  assert overall['drives_with_findings'] == 8
  found = {row['parameter'] for row in checkpoints[0]['recommendations']}
  assert found == (set(names[8:]) if distinct else {'friction_threshold_low'}), 'only the newest eight drives vote'


def test_newer_drives_without_findings_still_count_toward_the_eight(review):  # noqa: F811
  # Eight drives found something, then eight newer drives found nothing. The older findings are carried forward
  # in each checkpoint, but they are no longer among the last eight drives, so they must not vote.
  checkpoints = []
  for number in range(1, 17):
    latest = drive(review, number, {'friction_threshold_low': .004} if number <= 8 else {})
    pooled = recent_findings(review.cache, [latest, *checkpoints[:MAX_CHECKPOINTS]], latest)
    checkpoints.insert(0, pooled)
  overall = checkpoints[0]['overall_review']
  assert overall['drives_with_findings'] == 0
  assert checkpoints[0]['recommendations'] == [], 'a finding from drive 8 is not one of the last eight drives (9-16)'
  # One newer drive with nothing found still leaves the other seven within the window.
  checkpoints = []
  for number in range(1, 10):
    latest = drive(review, 100 + number, {'friction_threshold_low': .004} if number <= 8 else {})
    checkpoints.insert(0, recent_findings(review.cache, [latest, *checkpoints[:MAX_CHECKPOINTS]], latest))
  assert {row['parameter'] for row in checkpoints[0]['recommendations']} == {'friction_threshold_low'}
  assert checkpoints[0]['overall_review']['drives_with_findings'] == 7
