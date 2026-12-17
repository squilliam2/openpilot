"""Straights reach the slow center-wander check as whole runs, for that symptom only, and its finding reaches the review."""
import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.flm.offroad_analysis import MAX_COHORT_WINDOWS, _spread, cohort
from openpilot.starpilot.flm.offroad_evidence import RoutePoint, RouteWindow, window_identity
from openpilot.starpilot.flm.offroad_processor import (CENTER_RUN_MINIMUM, CENTER_RUN_WINDOWS, CompletedAssessment, near_straight,
                                                     observed_center_runs, observed_selection)
from openpilot.starpilot.flm.offroad_route import RouteReceipt
from openpilot.starpilot.flm.offroad_stable_bridge import StableRouteSelector
from openpilot.starpilot.flm.offroad_stable_policy import FLMSample
from openpilot.starpilot.flm.offroad_surface import CURVE_NAMES, REVISION
from openpilot.starpilot.flm.offroad_worker import recorded_recommendations
from openpilot.starpilot.flm.tests.test_offroad_backend import scope, values

ROUTE = '0000001c--declared'
SPEED = 20.0  # 45 mph
WANDER_HZ, LAG = 0.15, 0.3  # route 0000001c: 10 s straights at 16-47 mph delivered 41-82 % of the request


def desired_at(t):
  return 0.08 * math.sin(2 * math.pi * WANDER_HZ * t)


def straight(segment, seconds, *, gain=0.6, twitch=False):
  """One straight: adjacent 2 s windows, cut only by the fixed source-time grid, with the stable-policy samples.

  twitch: what real logs add on top (route 0000001a/1c review): steering-angle sensor noise and steps, jitter in
  the request and a friction term in the output. On whole straights that fires the fast-twitch (chatter) check.
  """
  rng = np.random.default_rng(segment)
  windows, rows = [], {}
  for index in range(seconds // 2):
    points, samples = [], []
    for tick in range(200):
      stamp = segment * 100_000_000_000 + (index * 200 + tick) * 10_000_000
      t = stamp / 1e9
      desired = desired_at(t) + (rng.normal(0, 0.005) if twitch else 0.0)
      actual = gain * desired_at(t - LAG) + (rng.normal(0, 0.02) if twitch else 0.0)
      angle = output = 0.0
      if twitch:
        angle = round((gain * desired_at(t - LAG) / SPEED**2 * 2.8 * 14 * 57.3 + rng.normal(0, 0.05)) / 0.1) * 0.1
        output = desired / 2.5 + 0.03 * math.tanh(20 * math.cos(2 * math.pi * WANDER_HZ * t)) + rng.normal(0, 0.01)
      points.append(RoutePoint(ROUTE, segment, stamp, 'lateral_acceleration', 'c' * 64, desired, actual, SPEED,
                               0.1, 0.1, stamp, stamp, True, False, False, True))
      samples.append(FLMSample(ROUTE, segment, t, SPEED, True, False, False, actual, desired, 0.0, actual - desired, 0.0,
                               0.0, 0.0, 0.0, 0.0, output, angle, 0.0, 0.0, 0.0, 0.0))
    window = RouteWindow(window_identity(tuple(points)), tuple(points))
    windows.append(window)
    rows[window.identity] = samples
  return windows, rows


def adjacent(windows):
  """Longest piece of the given windows with no gap between them."""
  ordered = sorted(windows, key=lambda w: (w.points[0].segment, w.points[0].mono_ns))
  best = run = 1
  for a, b in zip(ordered, ordered[1:], strict=False):
    run = run + 1 if (a.points[0].segment == b.points[0].segment and 0 < b.points[0].mono_ns - a.points[-1].mono_ns <= 50_000_000) else 1
    best = max(best, run)
  return best


def old_selection(windows):
  conditions = {}
  for window in windows:
    conditions.setdefault(cohort(window) or 'mixed:observed', []).append(window)
  return [w for condition in sorted(conditions) for w in _spread(conditions[condition], MAX_COHORT_WINDOWS // 2)]


def test_a_wandering_straight_is_mostly_gentle_one_sided_windows():
  # Why runs are chosen by the requested steering, not the center label: slow wander keeps 2 s windows on one side.
  windows, _ = straight(3, 60)
  longest = run = 0
  for label in (cohort(w) for w in windows):
    run = run + 1 if label == '2:both:center' else 0
    longest = max(longest, run)
  assert longest < CENTER_RUN_MINIMUM
  assert all(near_straight(w) for w in windows)


def test_sonata_live_estimates_can_move_but_the_controller_tune_and_freshness_must_hold():
  from openpilot.starpilot.flm.offroad_observed import sonata_center_sources

  windows, _ = straight(3, 12)
  tune = tuple(values(0.02).items())
  timeline = []
  for window in windows:
    for i, point in enumerate(window.points):
      stamp = point.mono_ns
      factor = 2.9 + i / 5000
      row = SimpleNamespace(control_ns=stamp, state_ns=stamp, source_receipt_ns=stamp, native_required=False,
                            enabled=True, active=True, valid=True, manual=False, override=False, fault=False,
                            saturated=False, limited=i % 9 == 0, controller_mode='sonata',
                            baseline=(1., factor, i / 10000, 0.1, 0., -factor, factor, 3.),
                            route_applied_coordinates=tune)
      timeline.append((stamp, row if i % 4 else None))

  def metadata(row, domain):
    return {'domain': domain, 'baseline_values': row.baseline, 'route_scope': scope().key(), 'route_revision': REVISION,
            'route_values': row.route_applied_coordinates}

  def accepted():
    return sonata_center_sources(windows, timeline, metadata)

  result = accepted()
  assert len(result) == len(windows) and all(setup == result[windows[0].identity] for setup in result.values())
  timeline[1][1].baseline = (1., 3., 0., 0.1, 0., -3., 3., 4.)  # changed PID
  timeline[201][1].controller_mode = 'starpilot'
  timeline[401][1].route_applied_coordinates = tuple(values(0.05).items())
  timeline[601][1].override = True
  for _, row in timeline[850:875]:
    if row:
      row.limited = True
  for i in range(1050, 1075):
    timeline[i] = timeline[i][0], None
  assert accepted() == {}


def test_replay_windows_allow_recovery_on_other_segments_without_double_counting():
  from openpilot.starpilot.flm.offroad_processor import unobserved_center_windows

  windows = straight(1, 12)[0] + straight(2, 12)[0] + straight(3, 12)[0]
  reports = [{'observed_original_windows': [{'route': ROUTE, 'segment': 1}]}]
  observed = [{'windows': [{'route': ROUTE, 'segment': 2}]}]
  recovered = unobserved_center_windows(windows, {w.identity for w in windows}, reports, observed)
  assert recovered == windows[12:]
  assert len(observed_center_runs(recovered)) == 1


def test_straights_keep_whole_runs_and_the_existing_selection_unchanged():
  windows = straight(3, 60)[0] + straight(7, 40)[0] + straight(9, 8)[0]  # 30, 20 and 4 adjacent windows
  old = old_selection(windows)
  assert adjacent(old) < 5, 'the old even spread never gave the 10 s check one piece'
  rows, runs = observed_selection(windows)
  assert [w for _, w, run_only in rows if not run_only] == old, 'the existing selection is kept, in its order, unflagged'
  assert all(condition == (cohort(w) or 'mixed:observed') for condition, w, _ in rows)
  assert len(runs) == 2 and all(len(run) == CENTER_RUN_WINDOWS and adjacent(run) == CENTER_RUN_WINDOWS for run in runs)
  in_runs = {w.identity for run in runs for w in run}
  assert {w.identity for _, w, run_only in rows if run_only} == in_runs - {w.identity for w in old}
  assert in_runs <= {w.identity for _, w, _ in rows}
  assert len({w.identity for _, w, _ in rows}) == len(rows)


def test_curves_add_no_runs():
  windows, _ = straight(3, 60)
  curve = [RouteWindow(window_identity(points), points) for points in (tuple(replace(p, desired=p.desired + 0.5) for p in w.points) for w in windows)]
  assert observed_center_runs(curve) == []
  rows, runs = observed_selection(curve)
  assert runs == [] and [w for _, w, _ in rows] == old_selection(curve)


def selector(windows, rows):
  metadata = {'domain': 'lateral_acceleration', 'route_values': tuple(values().items()), 'route_revision': REVISION,
              'controller_mode': 'starpilot', 'route_scope': scope().key()}
  observed = [{'identity': w.identity, 'route': ROUTE, 'cohort': cohort(w) or 'mixed:observed', 'segment': w.points[0].segment,
               'start_ns': w.points[0].mono_ns, 'end_ns': w.points[-1].mono_ns} for w in windows]
  group = {'original_metadata': metadata, 'original_context_sha256': 'f' * 64, 'cohorts': [],
           'selected_original_windows': [], 'observed_original_windows': observed}
  cp = SimpleNamespace(brand='hyundai', flags=0, carFingerprint='declared-wander-car', lateralTuning=SimpleNamespace(which=lambda: 'torque'))
  receipt = RouteReceipt(ROUTE, 'd' * 64, (), 'a' * 64, 1, 2, 3, ())
  assessment = CompletedAssessment(receipt, (group,), {}, cp, (), {'routeId': ROUTE})
  reader = StableRouteSelector(assessment, '.', values(), scope(), permitted=lambda: True)
  reader.rows = {w.identity: rows[w.identity] for w in windows}
  return reader


def findings(reader, proof):
  assert not proof['automatic_application_allowed']
  found = {c['parameter'].removeprefix('stable:'): c['delta'] for c in proof['coordinate_candidates']}
  offered = recorded_recommendations(reader.assessment, values(), {'observed_profile_reports': [proof]})
  return found, offered


def run_findings(windows, rows):
  _, runs = observed_selection(windows)
  reader = selector([w for run in runs for w in run], rows)
  return findings(reader, reader.observe_center_runs(tuple(tuple(w.identity for w in run) for run in runs)))


def test_a_wandering_straight_becomes_a_lower_friction_threshold_finding():
  first, second = straight(3, 60), straight(7, 40)
  found, offered = run_findings(first[0] + second[0], first[1] | second[1])
  # 20 m/s sits between the fast (15 m/s) and highway (25 m/s) knots: both are lowered, nothing else moves
  # (center taper and deadband are already at their lower bound of 0 on a fresh tune).
  assert set(found) == {'friction_threshold_fast', 'friction_threshold_highway'}
  assert all(delta < 0 for delta in found.values())
  rows = {row['parameter']: row for row in offered}
  assert set(rows) == set(found)
  assert all(row['target'] < 0 and row['whole_windows'] >= 3 for row in rows.values())


def test_the_old_even_spread_found_nothing_on_the_same_drive():
  first, second = straight(3, 60), straight(7, 40)
  windows, rows = first[0] + second[0], first[1] | second[1]
  old = old_selection(windows)
  reader = selector(old, rows)
  assert findings(reader, reader.observe(tuple(w.identity for w in old))) == ({}, [])


def test_overlapping_flags_are_not_independent_and_signaled_windows_are_excluded():
  windows, rows = straight(3, 24)
  reader = selector(windows, rows)
  keys = tuple(w.identity for w in windows)
  proof = reader.observe_center_runs((keys,))
  assert proof['center_wander_events'] > 2
  assert all(len(c['original_windows']) <= 2 for c in proof['coordinate_candidates'])
  reader.signaled.update(keys[4:8])
  blocked = reader.observe_center_runs((keys,))
  assert blocked['unavailable_original_windows'] == list(keys[4:8])
  assert not blocked['center_wander_events'] and not blocked['coordinate_candidates']


@pytest.mark.parametrize(('speed', 'gain'), [(14.3, .6), (20., .82)])
def test_wander_trial_counts_independent_events_across_speed_and_severity_groups(speed, gain):
  windows, rows = straight(3, 24, gain=gain)
  reader = selector(windows, rows)
  reader.scope = replace(reader.scope, controller_mode='sonata')
  keys = tuple(w.identity for w in windows)
  for index, key in enumerate(keys):
    reader.rows[key] = [replace(sample, v_ego=speed + index * .25) for sample in rows[key]]
  proof = reader.observe_center_runs((keys,))
  # Six 10 s flags starting every 2.5 s. Only the first and fifth are independent, even when the
  # speed crosses 15 m/s halfway through the first or a stronger flag appears in the middle.
  assert proof['center_wander_events'] == 6
  assert sorted(proof['center_wander_speeds']) == pytest.approx([speed + .51, speed + 1.76])
  assert len(proof['center_run_speeds']) == 12


def test_wander_trial_exposure_needs_a_real_ten_second_check():
  windows, rows = straight(3, 24, gain=1.)
  reader = selector(windows, rows)
  reader.scope = replace(reader.scope, controller_mode='sonata')
  keys = tuple(w.identity for w in windows)
  clean = reader.observe_center_runs((keys,))
  assert clean['center_wander_speeds'] == [] and len(clean['center_run_speeds']) == 12
  reader.signaled.update(keys[4:8])  # Two 8 s fragments. Neither could trigger a wander event.
  assert reader.observe_center_runs((keys,))['center_run_speeds'] == []
  reader.signaled.clear()
  reader.rows = {key: [replace(sample, saturated=True) for sample in rows[key]] for key in keys}
  assert reader.observe_center_runs((keys,))['center_run_speeds'] == []


def test_no_envelope_straights_supply_only_manual_review(monkeypatch):
  from openpilot.starpilot.flm.offroad_worker import TRACKING_ONLY, observed_profile_reports

  drives = [straight(n, 24) for n in range(1, 4)]
  rows = {k: v for _, segment_rows in drives for k, v in segment_rows.items()}
  reader = selector([w for windows, _ in drives for w in windows], rows)
  runs = [[reader.spans[w.identity] for w in windows] for windows, _ in drives]
  diagnostic = {'cohorts': [], 'original_tracking_context_sha256': 'c' * 64, 'tracking_center_runs': runs}
  assessment = replace(reader.assessment, groups=(), diagnostic_groups=(diagnostic,))
  monkeypatch.setattr(StableRouteSelector, '_load', lambda sel: setattr(sel, 'rows', rows))
  reports = observed_profile_reports(assessment, '.', values(), replace(scope(), controller_mode='sonata'), None,
                                    selector=reader, raw_observed=[], permitted=lambda: True)
  assert len(reports) == 1 and reports[0]['unknown_recorded_tune'] and not reports[0]['automatic_application_allowed']
  findings = recorded_recommendations(assessment, values(), {'observed_profile_reports': reports})
  assert findings and all(f['reason'] == TRACKING_ONLY for f in findings)
  assert not observed_profile_reports(assessment, '.', values(), scope(), None, selector=reader, raw_observed=[], permitted=lambda: True)
  sonata = replace(scope(), controller_mode='sonata')
  diagnostic.update(tracking_center_scope=sonata.key(), tracking_center_values=tuple(values().items()))
  verified = observed_profile_reports(assessment, '.', values(), sonata, None, selector=reader, raw_observed=[], permitted=lambda: True)
  assert verified[0]['source_baseline'] == values()
  assert not verified[0]['automatic_application_allowed']
  votes = recorded_recommendations(assessment, values(), {'observed_profile_reports': verified})
  assert votes and all(v['reason'] == 'observed_center_wander_center' for v in votes)
  for tune, owner in ((values(0.1), sonata), (values(), replace(sonata, controller_revision='different'))):
    assert not observed_profile_reports(assessment, '.', tune, owner, None, selector=reader, raw_observed=[], permitted=lambda: True)


@pytest.mark.parametrize('gain', (0.6, 1.0))
def test_twitchy_real_signals_on_runs_never_soften_the_center(gain):
  # On whole straights the fast-twitch check fires on real logs and would raise taper, deadband and friction
  # threshold. Runs only feed the slow wander check: a weak car gets lower thresholds, a car that tracks gets nothing.
  first, second = straight(3, 60, gain=gain, twitch=True), straight(7, 40, gain=gain, twitch=True)
  windows, rows = first[0] + second[0], first[1] | second[1]
  _, runs = observed_selection(windows)
  whole = selector([w for run in runs for w in run], rows)
  everything, _ = findings(whole, whole.observe(tuple(w.identity for run in runs for w in run)))
  assert any(delta > 0 for delta in everything.values()), 'the twitch check does fire on whole runs (why runs are wander-only)'
  found, _ = run_findings(windows, rows)
  assert all(delta < 0 and name in CURVE_NAMES for name, delta in found.items())
  assert bool(found) is (gain < 0.85)


@pytest.mark.parametrize('offset', range(10))
def test_a_short_run_is_never_split_below_ten_seconds(offset):
  # Six adjacent windows (12 s) anywhere in the drive still reach the 10 s check in one piece.
  windows, rows = straight(5, 2 * (offset + CENTER_RUN_MINIMUM))
  run = windows[offset:]
  assert len(run) == CENTER_RUN_MINIMUM
  reader = selector(run, rows)
  proof = reader.observe_center_runs((tuple(w.identity for w in run),))
  assert proof['center_wander_events'] >= 1, 'a 12 s run must give the wander check one unbroken 10 s piece'


@pytest.mark.fast_auto_tune
@pytest.mark.parametrize(('speed', 'gain', 'before'), [
  (20., .82, []),
  (14.3, .6, [('stable:friction_threshold_fast', -0.024, 3), ('stable:friction_threshold_highway', -0.024, 2)]),
])
def test_other_cars_keep_their_center_run_wander_count(speed, gain, before):
  # The Sonata counts independent wander slices across every speed summary of a run; other cars keep the earlier count
  # (these are its findings, device rate).
  windows, rows = straight(3, 24, gain=gain)
  reader = selector(windows, rows)
  assert reader.scope.controller_mode != 'sonata'
  keys = tuple(w.identity for w in windows)
  for index, key in enumerate(keys):
    reader.rows[key] = [replace(sample, v_ego=speed + index * .25) for sample in rows[key]]
  proof = reader.observe_center_runs((keys,))
  assert sorted((c['parameter'], round(c['delta'], 4), len(c['original_windows'])) for c in proof['coordinate_candidates']) == before


def _stable_straights(gain, controller_mode):
  first, second = straight(3, 12, gain=gain), straight(7, 12, gain=gain)
  reader = selector(first[0] + second[0], first[1] | second[1])
  reader.scope = replace(reader.scope, controller_mode=controller_mode)
  cohort = {'cohort': '2:both:center', 'training': {'windows': [w.identity for w in first[0]]},
            'heldout': {'windows': [w.identity for w in second[0]]}}
  return reader, cohort


@pytest.mark.parametrize('controller_mode', ['sonata', 'starpilot'])
def test_sonata_wander_moves_the_tune_only_through_wander_trials(controller_mode):
  # 12 s of slow wander the car under-delivers in each role of a straight stable cohort. On the Sonata this symptom moves the
  # tune only through a tagged, bounded wander trial, never an ordinary stable trial; other cars keep their stable proposal.
  reader, cohort = _stable_straights(1.0, controller_mode)
  assert reader.propose(reader.assessment.groups[0], cohort)[0] is None
  reader, cohort = _stable_straights(0.6, controller_mode)
  proposal, proof = reader.propose(reader.assessment.groups[0], cohort)
  if controller_mode == 'sonata':
    assert proposal is None
    assert not any(c['parameter'].removeprefix('stable:').startswith('friction_threshold') for c in proof.get('coordinate_candidates', ()))
  else:
    assert proposal is not None and all(proposal['values'][name] < 0 for name in CURVE_NAMES)
