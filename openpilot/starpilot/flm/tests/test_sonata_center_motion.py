"""Independent straight-road evidence in the Sonata offroad worker."""

from dataclasses import replace
import math
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm.offroad_stable_bridge import StableRouteSelector
from openpilot.starpilot.flm.offroad_worker import recorded_recommendations
from openpilot.starpilot.flm.sonata_center_motion import CenterMotion, assess_motion, read_motion
from openpilot.starpilot.flm.tests.test_center_runs import selector, straight
from openpilot.starpilot.flm.tests.test_center_wander import drive


def observed(sample):
  delivered = sample.actual_la
  return replace(sample, steering_angle_deg=-6 * delivered, out_torque=-sample.desired_la,
                 motion=CenterMotion(delivered, 1.45 * delivered, 3.4))


def test_fresh_lane_pair_and_yaw_only():
  model = SimpleNamespace(valid=True, logMonoTime=100_000_000, modelV2=SimpleNamespace(
    laneLines=[None, SimpleNamespace(y=[-1.6]), SimpleNamespace(y=[1.8]), None], laneLineProbs=[0., .95, .92, 0.],
    meta=SimpleNamespace(laneChangeState='off')))
  cc = SimpleNamespace(valid=True, logMonoTime=140_000_000, carControl=SimpleNamespace(angularVelocity=[0., 0., .01]))
  value = read_motion(model, cc, 150_000_000, 20.)
  assert value.yaw_accel == pytest.approx(.2)
  assert value.midpoint == pytest.approx(.1)
  model.modelV2.meta.laneChangeState = 'laneChangeStarting'
  assert read_motion(model, cc, 150_000_000, 20.) is None
  model.modelV2.meta.laneChangeState = 'off'
  model.modelV2.laneLineProbs[1] = .4
  assert read_motion(model, cc, 150_000_000, 20.) is None
  model.modelV2.laneLineProbs[1] = .9
  model.logMonoTime = 10_000_000
  assert read_motion(model, cc, 150_000_000, 20.) is None
  model.logMonoTime = 120_000_000
  cc.carControl.angularVelocity[2] = math.nan
  assert read_motion(model, cc, 150_000_000, 20.) is None


@pytest.mark.parametrize('speed', [3., 7., 16., 31., 40.])
def test_good_tracking_requires_visible_lane_motion_wheel_and_yaw(speed):
  samples = [observed(s) for s in drive(speed, gain=1., amplitude=.10, seconds=10)]
  assert assess_motion(samples)['overcorrection']
  for field, value in [('midpoint', .05), ('yaw_accel', 0.)]:
    assert not assess_motion([replace(s, motion=replace(s.motion, **{field: value})) for s in samples])['overcorrection']
  assert not assess_motion([replace(s, steering_angle_deg=0.) for s in samples])['overcorrection']
  assert not assess_motion([replace(s, desired_la=0., out_torque=0.) for s in samples])['overcorrection']
  assert assess_motion([replace(s, desired_la=0.) for s in samples])['overcorrection']
  assert assess_motion([replace(s, steering_pressed=True) for s in samples]) is None
  assert assess_motion([replace(s, motion=None) if i < 6 else s for i, s in enumerate(samples)]) is None
  assert assess_motion([replace(s, motion=replace(s.motion, width=3. + i / 120.)) for i, s in enumerate(samples)]) is None
  assert assess_motion([replace(s, desired_la=s.desired_la + .65) for s in samples]) is None


def test_bias_and_drift_do_not_produce_symmetric_corrections():
  samples = [observed(s) for s in drive(16., gain=1., amplitude=.10, seconds=10)]
  bias = assess_motion([replace(s, motion=replace(s.motion, midpoint=.24)) for s in samples])
  assert bias['persistent_bias'] and not bias['overcorrection']
  drift = assess_motion([replace(s, motion=replace(s.motion, midpoint=.004 * i)) for i, s in enumerate(samples)])
  assert drift['drift'] and not drift['overcorrection']


def motion_proof(gains, *, sonata=True):
  windows, rows, runs = [], {}, []
  for i, gain in enumerate(gains):
    segment, original = straight(2 + i, 24, gain=gain)
    windows.extend(segment)
    runs.append(tuple(w.identity for w in segment))
    rows.update({k: [observed(s) for s in v] for k, v in original.items()})
  reader: StableRouteSelector = selector(windows, rows)
  if sonata:
    reader.scope = replace(reader.scope, controller_mode='sonata')
  proof = reader.observe_center_runs(tuple(runs))
  return reader, proof


def test_overshoot_votes_use_only_positive_bounded_center_settings_and_the_wander_guard():
  reader, proof = motion_proof([1.] * 3)
  assert len(proof['center_motion_speeds']) == 6
  assert len(proof['center_motion_checked_speeds']) == 36
  votes = {}
  recommended = recorded_recommendations(reader.assessment, reader.previous, {'observed_profile_reports': [proof]}, voted=votes)
  assert recommended and all(row['target'] > row['baseline'] for row in recommended)
  assert all(symptoms == {'center_wander'} for symptoms in votes.values())
  assert set(votes) <= {'center_taper_max', 'center_deadband_fast_deg', 'center_deadband_highway_deg'}
  assert not motion_proof([1.] * 3, sonata=False)[1]['coordinate_candidates']


def contradictory_straights(fingerprint='HYUNDAI_SONATA_HYBRID'):
  # The original slow response is unchanged. The 2 Hz request ripple
  # survives the tracking fit, but vanishes in the 0.5 s lane/yaw check.
  windows, rows, runs = [], {}, []
  for i in range(3):
    segment, original = straight(2 + i, 24, gain=1.)
    windows.extend(segment)
    runs.append(tuple(w.identity for w in segment))
    for key, samples in original.items():
      rows[key] = [observed(replace(s, desired_la=s.desired_la + .05 * math.sin(4 * math.pi * s.t))) for s in samples]
  reader = selector(windows, rows)
  reader.scope = replace(reader.scope, controller_mode='sonata')
  reader.assessment.cp.carFingerprint = fingerprint
  return reader, reader.observe_center_runs(tuple(runs))


def test_ambiguous_hybrid_wander_does_not_increase_friction_response_or_hide_observations():
  _, old = contradictory_straights('another-platform')
  assert 'center_motion_conflicts' not in old
  assert {c['parameter'] for c in old['coordinate_candidates']} == {'stable:friction_threshold_fast', 'stable:friction_threshold_highway'}
  _, proof = contradictory_straights()
  assert proof['center_motion_counts']['overcorrection'] == 18
  assert len(proof['center_wander_speeds']) == 6
  assert not proof['coordinate_candidates']
  assert set(proof['center_motion_conflicts']) == {
    'friction_threshold_fast', 'friction_threshold_highway', 'center_deadband_fast_deg', 'center_deadband_highway_deg', 'center_taper_max',
  }
  assert {k: v for k, v in proof.items() if k not in ('center_motion_conflicts', 'coordinate_candidates')} == {
    k: v for k, v in old.items() if k != 'coordinate_candidates'}


def test_other_proposals_cannot_bypass_hybrid_wander_conflict_on_the_same_tune():
  from openpilot.starpilot.flm.offroad_worker import straight_trial_controls

  reader, proof = contradictory_straights()
  current = reader.previous
  independent = dict(proof, coordinate_candidates=contradictory_straights('another-platform')[1]['coordinate_candidates'])
  for source, applies in (({'source_baseline': current}, True), ({'source_baseline': dict(current, center_taper_max=.012)}, False),
                          ({'unknown_recorded_tune': True}, False)):
    report = {'observed_profile_reports': [dict(proof, **source), independent]}
    recommendations = recorded_recommendations(reader.assessment, current, report)
    assert recommendations and all((item['target'] is None) == applies for item in recommendations)
    _, vetoes = straight_trial_controls(report, current, recommendations, {})
    assert vetoes == (set(proof['center_motion_conflicts']) if applies else set())


@pytest.mark.parametrize('speed', [0., 4.99, 5., 5.01, 10., 15., 24.99, 25., 25.01, 35.])
def test_veto_matches_the_actual_wander_vote_at_and_between_interpolation_knots(speed):
  from openpilot.starpilot.flm.offroad_coordinate_policy import _symptom_steps
  from openpilot.starpilot.flm.offroad_stable_bridge import _conflicting_center_coordinates

  event = {'bucket': 'center_wander', 'speed_mps': speed, 'severity': 1., 'direction': 'center'}
  weak = _symptom_steps(event, {})
  strong = _symptom_steps(dict(event, overcorrection=True), {})
  assert weak and weak == {key: -value for key, value in strong.items()}
  friction = {'friction_threshold_' + key.removeprefix('center_deadband_').removesuffix('_deg')
              for key in weak if key.startswith('center_deadband_')}
  assert _conflicting_center_coordinates(speed) == set(weak) | friction


def test_mixed_signs_block_even_friction_curve_adjustments():
  assert not motion_proof([.65] * 3 + [1.] * 2)[1]['coordinate_candidates']


def test_steering_settling_screens_before_and_after_across_spans():
  from openpilot.starpilot.flm.sonata_center_motion import settling_windows

  spans = [(second, {'start_ns': second * 10**9, 'end_ns': (second + 1) * 10**9}) for second in range(4, 19)]
  assert list(settling_windows(spans, [10_000_000_000])) == list(range(7, 16))
  assert not list(settling_windows(spans, []))


def test_fast_wheel_motion_needs_physical_yaw_and_does_not_vote_as_slow_wander():
  samples = []
  for i, sample in enumerate(drive(18., gain=1., amplitude=.01, seconds=10)):
    rotation = .10 * math.sin(2 * math.pi * i / 10)
    samples.append(replace(sample, steering_angle_deg=-5 * rotation, motion=CenterMotion(rotation, .01, 3.5)))
  metrics = assess_motion(samples)
  assert metrics['fast_corrections'] and not metrics['overcorrection']
  assert not assess_motion([replace(s, steering_angle_deg=0.) for s in samples])['fast_corrections']
  assert not assess_motion([replace(s, motion=replace(s.motion, yaw_accel=0.)) for s in samples])['fast_corrections']


def test_overlapping_lane_yaw_disagreement_vetoes_without_adding_a_vote(monkeypatch):
  from openpilot.starpilot.flm import offroad_stable_bridge as bridge

  # As in segment 18, the first 10 s tracking window wins the independent
  # vote. Only a later overlapping window disagrees on steering direction.
  original = bridge.motion_windows

  def later_only(run, coverage):
    for start, evidence in original(run, coverage):
      if start == 51:
        yield start, evidence

  monkeypatch.setattr(bridge, 'motion_windows', later_only)
  _, proof = contradictory_straights()
  assert proof['center_motion_counts']['overcorrection'] == 3
  assert len(proof['center_wander_speeds']) == 6
  assert not proof['center_motion_speeds']
  assert 'center_taper_max' in proof['center_motion_conflicts']
  assert 'center_deadband_fast_deg' in proof['center_motion_conflicts']
  assert not proof['coordinate_candidates']
