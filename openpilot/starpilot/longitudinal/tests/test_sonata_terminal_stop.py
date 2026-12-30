"""A lead can still control braking while an existing light stop finishes."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from openpilot.starpilot.longitudinal.enhanced_stop import StopPlan
from openpilot.starpilot.longitudinal.enhanced_stop_runtime import _sonata_terminal_prediction
from openpilot.starpilot.longitudinal.tests.test_force_stop import frame
from openpilot.starpilot.longitudinal.tests.test_force_stop_runtime import Frame, ForceStopRuntimeFixture


def terminal(tick=41):
  sample = Frame(tick)
  sample['selfdriveState'].experimentalMode = True
  car = sample['carState']
  car.vEgo, car.aEgo = 1.3, -.7
  md = sample['modelV2']
  md.position.x = [0., .2, .4, .55, .65, *([.63] * 28)]
  md.velocity.x = [1.03, .6, .3, .1, *([.02] * 29)]
  md.action.desiredAcceleration = -1.
  lead = sample['radarState'].leadOne
  lead.present, lead.radar, lead.radarTrackId = True, True, 7
  lead.dRel, lead.vLead, lead.modelProb = 21., -2.6, 0.
  return sample


class TestFinishingLight(ForceStopRuntimeFixture):
  def setUp(self):
    super().setUp()
    self.cp.carFingerprint = 'HYUNDAI_SONATA_HYBRID'
    self.cp.openpilotLongitudinalControl = True
    self.cp.radarUnavailable = False
    self.sample(Frame(0))
    prior = Frame(40).stamp
    self.start = Frame(10).stamp
    policy = self.owner.policy
    policy.from_light = policy.forcing = policy.stop_requested = policy.previously_enabled = True
    policy.last_model_ns, policy.episode_ns = prior, self.start
    policy.distance = policy.distance_cap = 4.8
    policy.entry_speed = 8.
    self.owner.plan = StopPlan(model_ns=prior, episode_ns=self.start, forcing=True, should_stop=True, tracked_distance_m=4.8)

  def test_beyond_stop_preserves_commitment_and_driver_override(self):
    for tick in range(41, 58):
      sm = terminal(tick)
      sm['radarState'].leadOne.present = tick < 50 or tick >= 54
      result = self.sample(sm)
      self.assertTrue(result.forcing and result.should_stop)
      self.assertEqual(result.episode_ns, self.start)
      self.assertFalse(result.manual_hold)
      self.assertLess(result.tracked_distance_m, 4.8)
    sm = terminal(58)
    sm['carState'].gasPressed = True
    self.assertFalse(self.sample(sm).should_stop)

  def test_cannot_start_new_stop(self):
    self.owner.policy.reset()
    self.assertFalse(self.sample(terminal()).should_stop)

  def test_fresh_episode_yields(self):
    self.owner.policy.episode_ns = Frame(37).stamp
    self.owner.plan = replace(self.owner.plan, episode_ns=self.owner.policy.episode_ns)
    self.assertFalse(self.sample(terminal()).forcing)

  def test_camera_match_returns_to_lead(self):
    self.assertTrue(self.sample(terminal()).should_stop)
    sm = terminal(42)
    sm['radarState'].leadOne.modelProb = .95
    self.assertFalse(self.sample(sm).forcing)

  def test_stale_lead_returns_to_normal_fault_behavior(self):
    sm = terminal()
    sm.logMonoTime['radarState'] -= 151_000_000
    self.assertFalse(self.sample(sm).forcing)

  def test_existing_turn_and_sign_behavior(self):
    sm = terminal()
    sm['carState'].rightBlinker = True
    self.assertFalse(self.sample(sm).should_stop)

  def test_brake_loses_ownership(self):
    sm = terminal()
    sm['carState'].brakePressed = True
    self.assertFalse(self.sample(sm).forcing)

  def test_irregular_control_gap(self):
    self.assertFalse(self.sample(terminal(42)).forcing)

  def test_mismatched_prior_episode(self):
    self.owner.plan = replace(self.owner.plan, episode_ns=0)
    self.assertFalse(self.sample(terminal()).forcing)


@pytest.mark.parametrize('changes', [
  {'speed_mps': 2.}, {'speed_mps': 0.}, {'lead_present': False}, {'lead_speed_mps': 1.},
  {'lead_distance_m': 8.}, {'lead_distance_m': float('nan')}, {'radar_track_id': None}, {'tracking_lead': True},
  {'secondary_lead': True}, {'acceleration_mps2': .1}, {'blinker': True}, {'standstill': True}, {'sign_pending': True},
  {'sign': True}, {'resume_requested': True}, {'pedal_override': True}, {'steering_angle_deg': 15.}, {'driving_in_curve': True},
])
def test_normal_lead_policy(changes):
  md = terminal()['modelV2']
  sample = frame(41, speed_mps=1.3, lead_present=True, lead_distance_m=21., lead_speed_mps=-2.6,
                 radar_track_id=7, acceleration_mps2=-.7)
  lead = SimpleNamespace(modelProb=0.)
  assert _sonata_terminal_prediction(md, sample, lead)
  assert not _sonata_terminal_prediction(md, replace(sample, **changes), lead)


@pytest.mark.parametrize('field,index,value', [('position', 17, 2.), ('velocity', 31, .4),
                                               ('velocity', 4, float('nan')), ('position', 3, float('inf'))])
def test_geometry_must_confirm_the_whole_prediction(field, index, value):
  md = terminal()['modelV2']
  getattr(md, field).x[index] = value
  sample = frame(41, speed_mps=1.3, lead_present=True, lead_distance_m=21., lead_speed_mps=-2.6,
                 radar_track_id=7, acceleration_mps2=-.7)
  assert not _sonata_terminal_prediction(md, sample, SimpleNamespace(modelProb=0.))
