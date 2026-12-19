"""Parked chatter checks observe whole spans independently of tuning proposals."""
import json
import math
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm.offroad_daemon import StatusReport
from openpilot.starpilot.flm.sonata_chatter import add_counts, checks, classify


def trace(frequency, *, phase=0., movement=.35, requested=True):
  samples = []
  for i in range(160):
    t = i * .05
    wheel = movement * math.sin(math.tau * frequency * t + phase)
    torque = .04 * math.sin(math.tau * frequency * (t + .1) + phase)
    demand = -.09 * math.sin(math.tau * frequency * (t + .25) + phase) if requested else 0.
    samples.append((wheel, torque, demand))
  return samples


@pytest.mark.parametrize('phase', [0., .4, 1.1, 2.3])
@pytest.mark.parametrize('hz', [.55, .625, .8, 1., 1.5, 2.])
def test_fast_repeated_request_with_wheel_motion(hz, phase):
  assert classify(trace(hz, phase=phase)) == (True, True)
  assert classify(trace(hz, phase=phase, requested=False)) == (True, False)


@pytest.mark.parametrize('hz', [.15, .25, .4, .5, 2.25, 3.])
def test_out_of_band(hz):
  assert classify(trace(hz)) == (False, False)


def test_no_corroboration_curve_noise_and_single_impulses():
  samples = trace(1.)
  assert classify([(a, 0., r) for a, _, r in samples]) == (False, False)
  assert classify(trace(1., movement=.045)) == (False, False)
  assert classify([(a, t, .9) for a, t, _ in samples]) is None
  assert classify(samples[:-1]) is None
  assert classify([(.8 if i == 80 else 0., t, r) for i, (_, t, r) in enumerate(samples)]) == (False, False)
  assert classify([(a, t, float('nan')) for a, t, _ in samples]) is None


def segment(mph=60., acceleration=0.):
  points, steering = [], {}
  for i, (wheel, torque, request) in enumerate(trace(1.) * 2):
    stamp = 10**9 + i * 50_000_000
    points.append(SimpleNamespace(mono_ns=stamp, speed_mps=mph * .44704 + acceleration * (i % 160) * .05, emitted_torque=torque))
    steering[stamp] = (wheel, request)
  return points, set(steering), steering


@pytest.mark.parametrize('reason', ['override', 'blink', 'missing_output', 'gap', 'bad_value'])
def test_one_bad_window_does_not_contaminate_the_next(reason):
  points, eligible, steering = segment()
  bad = points[73]
  if reason == 'override':
    eligible.remove(bad.mono_ns)
  elif reason == 'blink':
    del steering[bad.mono_ns]
  elif reason == 'missing_output':
    bad.emitted_torque = None
  elif reason == 'gap':
    del points[73]
  else:
    steering[bad.mono_ns] = (float('nan'), .1)
  assert list(checks(points, eligible, steering)) == [(9_000_000_000, '50_to_65', 'other', True, True)]


def test_publish_counts_without_a_candidate_or_any_wander_run(tmp_path):
  counts = {}
  for speed, change in ((35., .55), (58., 0.), (78., -.55)):
    add_counts(counts, *segment(speed, change))
  assert not any(key.startswith('center_') for key in counts)
  report = StatusReport(path=tmp_path / 'review.json')
  report.set({'status': 'collecting', 'reason': 'waiting_for_completed_drive', 'completed_route': 'example', 'analysis_counts': counts})
  report.publish()
  current = json.loads(report.path.read_bytes())['current']
  assert current['details']['Wheel chatter by speed'] == [[2, 2, 2], [2, 2, 2], [2, 2, 2]]
  assert current['details']['Wheel chatter during speed changes'] == [[2, 2], [2, 2], [0, 0], [2, 2]]
  assert not current['details']['Automatic configuration changed']
  assert not current['application']['applied']


def test_parked_report_explains_a_reversal_or_magnitude_refusal(tmp_path):
  from openpilot.starpilot.flm.offroad_tracking import center_review

  first = {'domain': 'lateral_acceleration', 'reference_rms': .074, 'residual_interval': [.030, .04], 'error_reversal_hz': .544}
  second = dict(first, reference_rms=.090, residual_interval=[.036, .05], error_reversal_hz=.461)
  cohort = {'cohort': '2:both:center', 'reason': 'independent_windows_do_not_support_same_change', 'training': first, 'heldout': second}
  counts = center_review([cohort])
  assert counts == {'wheel_gate_2_training': 54, 'wheel_gate_2_heldout': 46, 'wheel_gate_2_minimum': 100, 'wheel_gate_2_low_error': 0}
  add_counts(counts, *segment(70.))
  report = StatusReport(path=tmp_path / 'review.json')
  report.set({'status': 'collecting', 'reason': 'waiting_for_completed_drive', 'completed_route': 'example', 'analysis_counts': counts})
  report.publish()
  details = json.loads(report.path.read_bytes())['current']['details']
  assert details['Center tracking screens'] == [[2, 54, 46, 100, 0]]
  assert not details['Automatic configuration changed']
  first['error_reversal_hz'] = second['error_reversal_hz'] = 1.
  assert not center_review([cohort])
  second['residual_interval'] = [.020, .05]
  assert center_review([cohort])['wheel_gate_2_low_error'] == 1
  assert not center_review([dict(cohort, cohort='2:left:steady'), dict(cohort, reason='candidate_requires_controller_checks')])


def test_bound_spans_preserve_actual_first_and_last_samples_and_decisions():
  points, eligible, steering = segment(58., -.5)
  spans = []
  add_counts({}, points, eligible, steering, spans=spans)
  assert [(s[0], s[1], *s[-2:]) for s in spans] == [
    (points[i].mono_ns, points[i + 159].mono_ns, 'slowing_down', True) for i in (0, 160)]
  eligible.remove(points[3].mono_ns)
  filtered = []
  add_counts({}, points, eligible, steering, spans=filtered)
  assert filtered == spans[1:]


@pytest.mark.parametrize('train,held,first', [
  (0, 3, 'original'), (1, 3, 'original'), (2, 0, 'chatter'), (2, 3, 'chatter'),
])
def test_only_repeated_training_flags_break_ties_between_existing_fits(train, held, first):
  from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
  from openpilot.starpilot.flm.offroad_worker import prefer_wheel_trials
  from openpilot.starpilot.flm.tests.test_wander_trials import OWNER, assessment

  current = dict.fromkeys(ROUTE_NAMES, 0.)
  data = assessment(1, current, 'same', '1:both:center', OWNER, False)
  group = data.groups[0]
  cohort = group['cohorts'][0]
  route = data.receipt.route_id
  rows = []
  for i, w in enumerate(group['selected_original_windows']):
    w.update(route=route, segment=i, start_ns=1_000_000_000, end_ns=3_000_000_000)
    w['demand'].update(speed_low=16., speed_high=16., goal_rms=.04)
    rows.append((i, 0, 7_950_000_000, 16., .04, 'other', i < train or 3 <= i < 3 + held))
  report = data.report()
  report['wheel_review'] = [{'metadata': group['original_metadata'], 'rows': rows}]
  original = {'values': dict(current, center_deadband_fast_deg=.005), 'kind': 'original'}
  chatter = {'values': dict(current, center_deadband_highway_deg=.005), 'kind': 'chatter', 'symptoms': [['center_chatter', 'center']]}
  choices = [(group, cohort, p) for p in (original, chatter)]
  prefer_wheel_trials(choices, report, current, OWNER)
  assert choices[0][2]['kind'] == first
  assert {id(c[2]) for c in choices} == {id(original), id(chatter)}
  # A held-out interval or its buffer excludes the check, even when a
  # training window also overlaps it.
  group['selected_original_windows'][3]['segment'] = 0
  group['selected_original_windows'][3].update(start_ns=9_500_000_000, end_ns=11_500_000_000)
  rows[3] = (*rows[3][:-1], False)
  choices = [(group, cohort, p) for p in (original, chatter)]
  prefer_wheel_trials(choices, report, current, OWNER)
  assert choices[0][2] is original


def test_spare_windows_can_help_only_within_the_training_route_and_speed_band():
  from openpilot.starpilot.flm.sonata_wheel_review import training_support

  windows = [{'identity': i, 'segment': i, 'route': 'drive', 'start_ns': 0, 'end_ns': 2_000_000_000} for i in (0, 1)]
  group = {'selected_original_windows': windows}
  cohort = {'training': {'windows': [0]}, 'heldout': {'windows': [1]}}
  rows = [(n, 0, 7_950_000_000, 16., .05, 'speeding_up', True) for n in range(1, 4)]
  def support():
    return training_support(rows, 'center_deadband_fast_deg', (10., 25.), group, cohort, 'drive', (10., 20.))
  assert support() == 2
  rows.append((4, 0, 7_950_000_000, 21., .05, 'other', True))
  assert support() == 2
  windows[0]['route'] = 'other'
  assert support() == 0


def test_one_comparison_per_segment_and_no_exposure_across_speed_demand_or_change():
  from openpilot.starpilot.flm.sonata_wheel_review import compare

  def samples(flag, speed=25., demand=.05, change='other', segments=11):
    return [(i, t, t + 7_950_000_000, speed, demand, change, flag) for i in range(segments) for t in (0, 8_000_000_000)]

  def result(**kw):
    return compare(samples(False), samples(True, **kw), 'center_deadband_highway_deg', (15., 100.))
  assert result()['reject'] and result()['pairs'] == 11
  assert result(segments=9)['pairs'] == 9 and not result(segments=9)['reject']
  assert result(speed=30.)['pairs'] == result(demand=.19)['pairs'] == result(change='slowing_down')['pairs'] == 0
  # A later brake window in the same minute remains usable. Pairing a
  # steady window first would hide it, while pooling both double-counts it.
  braking = [(i, 17_000_000_000, 24_950_000_000, 25., .05, 'slowing_down', True) for i in range(11)]
  rows = samples(False) + braking
  matched = compare(rows, samples(False) + [(*r[:-1], False) for r in braking], 'center_deadband_highway_deg', (15., 100.))
  assert matched['pairs'] == matched['cleared_flags'] == 11 and not matched['reject']


def test_missing_center_runs_are_unavailable():
  from openpilot.starpilot.flm.offroad_stable_bridge import StableRouteSelector
  from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES

  selector = object.__new__(StableRouteSelector)
  selector.rows = {'missing': None, 'empty': []}
  selector.spans = {key: {'identity': key} for key in selector.rows}
  selector.scope = SimpleNamespace(controller_mode='sonata')
  selector.previous = dict.fromkeys(ROUTE_NAMES, 0.)
  selector.permitted = lambda: True
  report = selector.observe_center_runs((('missing', 'empty'),))
  assert report['unavailable_original_windows'] == ['missing', 'empty']
  assert report['center_run_speeds'] == report['center_motion_checked_speeds'] == []
  assert report['coordinate_candidates'] == []
  assert not report['automatic_application_allowed']


def high_rate_segment(f, rate=100, *, phase=0., jitter=False, origin=1_000_000_000, wheel_f=None, torque_f=None, request_f=None):
  points, steering = [], {}
  for i in range(8 * rate):
    if jitter and i % 67 == 35:
      continue
    dt = round(2_500_000 * math.sin(i * 1.317)) if jitter else 0
    offset = i * (1_000_000_000 // rate) + dt
    stamp = origin + offset
    t = offset * 1e-9
    wheel = round(.35 * math.sin(math.tau * (wheel_f or f) * t + phase), 1)
    torque = .04 * math.sin(math.tau * (torque_f or f) * t + phase)
    demand = -.09 * math.sin(math.tau * (request_f or f) * t + phase)
    points.append(SimpleNamespace(mono_ns=stamp, speed_mps=60 * .44704, emitted_torque=torque))
    steering[stamp] = wheel, demand
  return points, set(steering), steering


@pytest.mark.parametrize('rate,jitter', [(20, False), (50, True), (100, True)])
@pytest.mark.parametrize('origin', [1_000_000_000, 97_500_010_112_147_007])
def test_in_band_steering_motion_survives_clock_jitter_and_short_drops(rate, jitter, origin):
  counts = {}
  for f in (.55, 1., 2.):
    add_counts(counts, *high_rate_segment(f, rate, origin=origin, jitter=jitter))
  assert counts['wheel_matched_50_to_65'] == 3
  for field in ('wheel_rechecked', 'wheel_confirmed', 'wheel_request_confirmed'):
    assert counts.get(field, 0) == (3 if rate > 20 else 0)


@pytest.mark.parametrize('frequency', [19., 21., 39., 41.])
def test_high_rate_alias_is_unconfirmed_and_cannot_clear_prior_veto(frequency):
  counts, spans = {}, []
  add_counts(counts, *high_rate_segment(frequency), spans=spans)
  assert counts['wheel_rechecked'] == counts['wheel_flagged_50_to_65'] == 1
  assert counts['wheel_confirmed'] == counts['wheel_request_confirmed'] == 0
  assert len(spans) == 1 and spans[0][-1] is True


def test_native_clock_confirms_wheel_torque_and_request_separately(tmp_path):
  counts = {}
  for field in ('wheel_f', 'torque_f', 'request_f'):
    add_counts(counts, *high_rate_segment(1., **{field: 21.}))
  report = StatusReport(path=tmp_path / 'review.json')
  report.set({'status': 'collecting', 'reason': 'waiting_for_completed_drive', 'completed_route': 'example', 'analysis_counts': counts})
  report.publish()
  details = json.loads(report.path.read_bytes())['current']['details']
  assert details['Wheel chatter by speed'][1] == [3, 3, 3]
  assert details['Higher rate wheel checks'] == [3, 1, 0]


@pytest.mark.parametrize('field', ['wheel', 'request', 'torque', 'speed', 'gap'])
def test_invalid_intermediate_rows_cannot_confirm_a_flag_or_remove_a_veto(field):
  points, eligible, steering = high_rate_segment(1.)
  point = points[251]  # 10 ms after a 20 Hz sample
  if field == 'wheel':
    steering[point.mono_ns] = (math.nan, 0.)
  elif field == 'request':
    steering[point.mono_ns] = (0., math.inf)
  elif field == 'torque':
    point.emitted_torque = -math.inf
  elif field == 'speed':
    point.speed_mps = math.nan
  else:
    del points[251:256]
  counts, spans = {}, []
  add_counts(counts, points, eligible, steering, spans=spans)
  assert 'wheel_rechecked' not in counts
  if field == 'gap':
    assert not counts and not spans
  else:
    assert counts['wheel_flagged_50_to_65'] == 1 and spans[0][-1] is True
