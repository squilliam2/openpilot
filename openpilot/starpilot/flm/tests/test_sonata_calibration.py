"""A recorded handover can provide a single-phase review, never two independent drives."""

from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm import offroad_processor as processor
from openpilot.starpilot.flm import offroad_worker as worker
from openpilot.starpilot.flm.offroad_findings import calibration_phase
from openpilot.starpilot.flm.sonata_calibration import PhaseCoverage, delay_at, separate_calibration
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy
from openpilot.starpilot.flm.tests.test_uncalibrated_evidence import collect, sonata_baseline

FIRST = 'initial_initial'
MIDDLE = 'initial_estimated'
LAST = 'learned_estimated'


def observed(coverage, segment, labels):
  coverage.observe_segment(segment, [(segment * 10_000_000_000 + n * 10_000_000, label) for n, label in enumerate(labels)])


def test_second_handover_cannot_keep_the_first_estimates_even_with_a_long_prefix():
  history = PhaseCoverage()
  observed(history, 0, [FIRST] * 300)
  observed(history, 1, [MIDDLE] * 300)
  observed(history, 2, [MIDDLE] * 400)
  observed(history, 3, [MIDDLE] * 450 + [LAST] * 150)
  observed(history, 4, [LAST] * 600)
  assert set(history.intervals) == {4}
  assert not history.covers(3, 31_100_000_000, 33_100_000_000)
  assert history.covers(4, 41_100_000_000, 43_100_000_000)


@pytest.mark.parametrize('gap', [None, 'long'])
def test_no_missing_or_stale_control_can_be_inside_a_selected_window(gap):
  history = PhaseCoverage()
  observed(history, 0, [FIRST] * 100 + [MIDDLE] * 100)
  rows = [(n * 10_000_000, MIDDLE if n != 300 else None) for n in range(600)]
  if gap == 'long':
    del rows[300:306]
  history.observe_segment(1, rows)
  assert history.covers(1, 100_000_000, 2_100_000_000)
  assert not history.covers(1, 2_000_000_000, 4_000_000_000)
  assert not history.covers(1, 0, 2_000_000_000)
  assert history.covers(1, 3_500_000_000, 5_500_000_000)


@pytest.mark.parametrize('later', ['estimated', 'unestimated'])
def test_packet_arriving_before_its_timestamp_requires_a_fresh_matching_predecessor(later):
  now = 1_000_000_000
  prior = (now - 250_000_000, 'estimated')
  future = (now + 10_000_000, later)
  assert delay_at(now, future, prior) == (prior if later == 'estimated' else None)
  assert delay_at(now, future, None) is None
  assert delay_at(now, None, prior) is None
  assert delay_at(now, future, (now - 500_000_001, later)) is None
  assert delay_at(now, (now + 50_000_001, later), (now - 1, later)) is None
  assert delay_at(now, future, (now + 1, later)) is None
  assert delay_at(now, prior, None) == prior


def recorded(phases):
  return collect(('calibrated',) * len(phases), samples=(800,) * len(phases), live_baseline=sonata_baseline, phases=phases)


@pytest.mark.parametrize(('before', 'after'), [(FIRST, MIDDLE), (MIDDLE, LAST)])
def test_real_collection_separates_controller_validation_tracking_and_diagnostics(before, after):
  inputs = recorded([before, after, after, after, after, after])
  original = dict(inputs.state['steering_calibration'])
  assert calibration_phase(original) is None
  candidates = separate_calibration(inputs)
  assert candidates is not None and candidates is not inputs
  assert candidates.receipt is inputs.receipt and candidates.quality_stops is inputs.quality_stops
  assert calibration_phase(candidates.state['steering_calibration']) == after
  assert inputs.state['steering_calibration'] == original
  for name in ('windows', 'raw_windows', 'stable_windows', 'baseline_tracking'):
    assert all(w.points[0].segment >= 2 for vs in getattr(candidates, name).values() for w in vs)
  assert all(row[0] >= 2 for g in candidates.state['wheel_review'].values() for row in g['rows'])
  result = processor.assess_recording({'routeId': 'calibration-fixture'}, inputs, dict.fromkeys(processor.AMPLITUDE_NAMES, 0.), permitted=lambda: True)
  assert result.full_calibration_drive is not None
  assert result.report()['all_steering_calibration'] == original
  assert result.receipt is result.full_calibration_drive.receipt
  assert result.counts['calibration_handover_segment'] == 1
  assert result.counts['calibration_tracking_windows'] < result.full_calibration_drive.counts['qualified_whole_windows']
  assert all(w['segment'] >= 2 for group in result.groups for w in group['selected_original_windows'])
  assert any(all(len(c[role]['windows']) >= 3 for role in ('training', 'heldout')) for group in result.groups for c in group['cohorts']
             if 'training' in c and 'heldout' in c)


@pytest.mark.parametrize('phases', [
  [FIRST, MIDDLE, MIDDLE], [LAST, MIDDLE, MIDDLE, MIDDLE], [FIRST, MIDDLE, FIRST, MIDDLE, MIDDLE, MIDDLE],
  [MIDDLE, MIDDLE], [FIRST, 'learned_initial', 'learned_initial', 'learned_initial'],
])
def test_short_missing_homogeneous_and_restarted_calibrations_cannot_create_a_split(phases):
  assert separate_calibration(recorded(phases)) is None


def test_missing_proof_other_fingerprint_quality_stop_and_partial_review_are_not_eligible():
  from openpilot.starpilot.flm.offroad_route import PartialRouteReceipt

  data = recorded([FIRST, MIDDLE, MIDDLE, MIDDLE, MIDDLE])
  assert separate_calibration(data) is not None
  for update in ({'cp': SimpleNamespace(carFingerprint='HYUNDAI_SONATA')}, {'sonata_phase_coverage': None},
                 {'steering_calibration': {FIRST: 13, MIDDLE: 92}}):
    assert separate_calibration(replace(data, state=dict(data.state, **update))) is None
  assert separate_calibration(replace(data, quality_stops=[{'reason': 'withdrawn'}])) is None
  assert separate_calibration(replace(data, receipt=PartialRouteReceipt(**vars(data.receipt)))) is None
  with pytest.raises(processor.RouteInputCancelled):
    processor.assess_recording({}, data, {}, permitted=lambda: False)


def test_advisory_groups_after_the_handover_keep_their_proven_windows():
  # On routes 32 and 38 every segment's first window starts before that segment's first delay
  # estimate, so requiring every window of a segment's advisory group dropped all of them.
  data = recorded([FIRST, MIDDLE, MIDDLE, MIDDLE, MIDDLE])
  proven = {w.identity for rows in separate_calibration(data).raw_windows.values() for w in rows}
  raw = sorted((w for rows in data.raw_windows.values() for w in rows), key=lambda w: w.points[0].mono_ns)

  def entry(window, **change):
    return dict({'identity': window.identity, 'route': window.points[0].route, 'segment': window.points[0].segment,
                 'start_ns': window.points[0].mono_ns, 'end_ns': window.points[-1].mono_ns}, **change)

  late = [entry(w) for w in raw if w.identity in proven]
  early = [entry(w) for w in raw if w.points[0].segment == 1]
  assert late and early and not proven & {w['identity'] for w in early}
  unproven = entry(raw[-1], identity='unproven-window')
  key = next(iter(data.raw_windows))
  groups = [{'metadata': {}, 'windows': [unproven, *late], 'coordinate_baselines': {}, 'missing_metadata_rows': 7},
            {'metadata': {}, 'windows': [*early, late[0]], 'coordinate_baselines': {}, 'missing_metadata_rows': 1},
            {'metadata': {}, 'windows': [entry(raw[-1], route='other')], 'coordinate_baselines': {}, 'missing_metadata_rows': 0},
            {'metadata': {}, 'windows': [unproven], 'coordinate_baselines': {}, 'missing_metadata_rows': 0}]
  kept = separate_calibration(replace(data, observed_sources={key: groups})).observed_sources[key]
  assert kept == [dict(groups[0], windows=late)]
  assert groups[0]['windows'][0] is unproven  # the original drive's aggregate is unchanged


def test_splitting_never_overrides_an_adverse_original_drive_outcome():
  owner = replace(policy.scope(), controller_mode='sonata')
  trial, selected = policy.TestComparableNextDriveOutcomes.documents()
  for row in (trial['original_metadata'], selected.stable_groups[0]['original_metadata']):
    row.update(controller_mode='sonata', route_scope=owner.key())
  trial['assessment']['current_scope'] = owner.document()
  trial['assessment']['steering_calibration'] = {LAST: 1500}
  selected.steering_calibration = {LAST: 2000}
  whole = deepcopy(selected)
  whole.steering_calibration = {FIRST: 700, LAST: 2000}
  selected.full_calibration_drive = whole
  assert worker.assess_next_drive(trial, selected, owner)['outcome'] == 'accepted_after_drive'
  whole.stable_groups[0]['cohorts'][0]['heldout']['error_reversal_hz'] = 2.
  result = worker.assess_next_drive(trial, selected, owner)
  assert result['outcome'] == 'rolled_back' and result['reason'] == 'next_drive_observed_tracking_worse'


def test_earlier_contradictions_and_weak_tracking_remain_vetoes_only():
  name = 'highway_center_taper_max'
  current = {name: 0.}
  proof = {'source_baseline': current, 'center_wander_speeds': [29., 21.], 'center_motion_speeds': [21.]}
  report = {'whole_drive_weak_speeds': list(worker._weak_speeds([proof], current))}
  assert report['whole_drive_weak_speeds'] == [29.]
  proposed = [{'parameter': name, 'target': .005}]
  assert worker.straight_trial_controls(report, current, proposed, {name: {'center_chatter'}}) == (set(), {name})
  assert worker.straight_trial_controls(report, current, proposed, {}) == (set(), set())
  report['whole_drive_conflicts'] = [name]
  assert worker.straight_trial_controls(report, current, proposed, {}) == (set(), {name})


def test_an_earlier_wander_vote_keeps_the_setting_off_ordinary_trials():
  # Route 32: the whole drive voted the mid, fast and highway friction thresholds down for slow
  # wander; its settled tail alone offered a Recommended profile raising all three.
  name = 'friction_threshold_highway'
  current = dict.fromkeys(worker.NAMES, 0.)
  wander = {'parameter': 'stable:' + name, 'values': dict(current, **{name: -.024}), 'symptoms': [['center_wander', 'center']]}
  turn = {'parameter': 'stable:ff_gain_left', 'values': dict(current, ff_gain_left=.01), 'symptoms': [['understeer', 'left']]}
  other = dict(wander, values=dict(current, friction_threshold_mid=-.024))
  proofs = [{'source_baseline': current, 'coordinate_candidates': [wander, turn]},
            {'source_baseline': current, 'unknown_recorded_tune': True, 'coordinate_candidates': [other]},
            {'source_baseline': dict(current, ff_gain_left=.05), 'coordinate_candidates': [other]}]
  assert set(worker._wander_names(proofs, current)) == {name}
  proposed = [{'parameter': name, 'target': .005}]
  assert worker.straight_trial_controls({}, current, proposed, {}) == (set(), set())
  report = {'whole_drive_wander_names': [name, 'ff_gain_left', 'unknown_setting']}
  assert worker.straight_trial_controls(report, current, proposed, {}) == ({name}, set())
  # A whole-drive vote never supports a change: a withheld finding stays withheld.
  assert worker.straight_trial_controls(report, current, [{'parameter': name, 'target': None}], {}) == ({name}, {name})


def test_a_later_profile_against_the_whole_drive_wander_vote_is_shown_as_conflicting():
  # Route 32: the whole drive voted the friction thresholds down; the settled tail's stable profile raised them.
  name = 'friction_threshold_highway'
  current = dict.fromkeys(worker.NAMES, 0.)
  down = {'parameter': 'stable:' + name, 'values': dict(current, **{name: -.024}), 'symptoms': [['center_wander', 'center']]}
  assert worker._wander_directions([{'source_baseline': current, 'coordinate_candidates': [down]}], current) == {name: {-1.}}
  report = {'whole_drive_wander_directions': {name: [-1.]}}
  raised = {'parameter': name, 'baseline': 0., 'target': .0048, 'whole_windows': 47, 'reason': 'independent_support_for_frozen_training_profile'}
  lowered = dict(raised, target=-.01)
  other = dict(raised, parameter='ff_gain_left')
  rows = [dict(raised), dict(lowered), dict(other)]
  worker.hold_opposed_to_whole_drive_wander(rows, report, current)
  assert rows == [dict(raised, target=None, reason='conflicting_recorded_candidates'), lowered, other]
  # Reserved and now withheld, it is held from every trial, as the whole drive's review held it.
  assert worker.straight_trial_controls({'whole_drive_wander_names': [name]}, current, rows, {}) == ({name}, {name})


def test_worker_uses_settled_evidence_once_and_still_rechecks_and_reverts(monkeypatch):
  from openpilot.starpilot.flm.tests import test_wander_trials as fixtures

  build = fixtures.assessment

  def mixed(*args, **kwargs):
    created = build(*args, **kwargs)
    whole = replace(created, steering_calibration={FIRST: 100, MIDDLE: 300, LAST: 500})
    return replace(created, full_calibration_drive=whole)

  monkeypatch.setattr(fixtures, 'assessment', mixed)
  loud = dict(fixtures.LOUD, calibration={LAST: 500})
  quiet = dict(fixtures.QUIET, calibration={LAST: 500})
  for other in (dict(loud, calibration={MIDDLE: 300}), dict(loud, duplicate=1)):
    history, rows = fixtures.run([loud, other])
    assert not rows and all(status == 'collecting' for status, _, _ in history)
  history, _ = fixtures.run([loud, loud, dict(quiet, calibration={MIDDLE: 300}), quiet])
  assert history[1][0] == 'ready_for_next_drive'
  assert history[2] == ('ready_for_next_drive', 'steering_calibration_changed', fixtures.STEP)
  assert history[3] == ('accepted_after_drive', 'wander_reduced_after_drive', fixtures.STEP)
  history, _ = fixtures.run([loud, loud, loud])
  assert history[2] == ('rolled_back', 'wander_not_reduced_after_drive', 0.)
  history, _ = fixtures.run([dict(loud, wheel=0), dict(loud, wheel=0), dict(quiet, wheel=10)])
  assert history[2] == ('rolled_back', 'wheel_chatter_increased_after_drive', 0.)
