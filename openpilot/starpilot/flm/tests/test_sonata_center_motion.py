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


def test_mixed_signs_block_even_friction_curve_adjustments():
  assert not motion_proof([.65] * 3 + [1.] * 2)[1]['coordinate_candidates']
