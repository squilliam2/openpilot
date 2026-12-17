"""A stop the model began as a light must not be dropped while the camera is still confirming a STOP sign.

Route 26 segment 7 (Sonata Hybrid): the model's stop cue cleared 11 m before a stop sign, the light release fired
one planner cycle before the sign's confirming sample arrived, and the confirmed sign could not restart the stop
because the turning path ahead read longer than 50 m.
"""
from dataclasses import replace
import math
import unittest

from openpilot.starpilot.longitudinal.enhanced_stop import (
  EnhancedStop, LIGHT_CLEAR_RELEASE_NS, SIGN_PENDING_RELEASE_MAX_NS, SIGN_REACQUIRE_NS, StopFrame, vehicle_tune,
)
from openpilot.starpilot.speed_limits.vision.stop_observation import StopBox, StopConfirmation, StopEvidence

BASE = 100_000_000_000
TICK = 50_000_000
TUNE = vehicle_tune('HYUNDAI_SONATA_HYBRID')


def frame(tick, **changes):
  # 6 m/s toward a model stop 40 m out; perception available, no lead, straight, no blinker.
  return replace(StopFrame(BASE + tick * TICK, 6., 40., True, False, False, False, True, False,
                           False, False, 200., 30., False, 0., False, 0.), **changes)


def sign(tick, distance=11.4, **changes):
  now = BASE + tick * TICK
  return frame(tick, light=False, horizon_m=67., sign=True, vision_distance_m=distance,
               vision_source_ns=now - 300_000_000, **changes)


class LightStopAtSignTests(unittest.TestCase):
  def committed(self):
    owner = EnhancedStop()
    for tick in range(20):
      plan = owner.step(frame(tick), TUNE)
    self.assertTrue(plan.forcing and owner.from_light)
    return owner

  def clear_ticks(self, ns):
    return math.ceil(ns / TICK)

  def test_without_sign_evidence_the_light_release_is_unchanged(self):
    owner = self.committed()
    release = 20 + self.clear_ticks(LIGHT_CLEAR_RELEASE_NS)
    for tick in range(20, release):
      self.assertTrue(owner.step(frame(tick, light=False, horizon_m=67.), TUNE).forcing)
    self.assertFalse(owner.step(frame(release, light=False, horizon_m=67.), TUNE).forcing)

  def test_pending_sign_keeps_the_stop_until_it_is_confirmed(self):
    owner = self.committed()
    # Route 26: the cue cleared ~0.5 s before the confirming sample arrived.
    for tick in range(20, 20 + self.clear_ticks(LIGHT_CLEAR_RELEASE_NS) + 2):
      plan = owner.step(frame(tick, light=False, horizon_m=67., sign_pending=True), TUNE)
      self.assertTrue(plan.forcing)
    tick += 1
    plan = owner.step(sign(tick), TUNE)
    self.assertTrue(plan.forcing and owner.sign_confirmed)
    assert plan.obstacle_m is not None and plan.speed_ceiling_mps is not None
    self.assertLess(plan.obstacle_m, 11.4)
    self.assertLess(plan.speed_ceiling_mps, 3.5)
    # Confirmed: the stop no longer depends on the light cue and is never light-released.
    for step_tick in range(tick + 1, tick + 60):
      self.assertTrue(owner.step(replace(sign(step_tick), sign=False, vision_distance_m=None, vision_source_ns=0), TUNE).forcing)

  def test_pending_sign_is_not_handed_to_the_model(self):
    # Upstream 3d45f7247f leaves a light stop's last metres to the model in Experimental Mode with no offset.
    # A STOP sign awaiting its second sample is not that case: the model's cue has gone, so the stop must stay.
    def run(follow, pending):
      owner, plans = EnhancedStop(), []
      for tick in range(45):
        plans.append(owner.step(frame(tick, speed_mps=1.8, horizon_m=5., follow_model_stop=follow, sign_pending=pending), TUNE))
      return plans
    kept, plain = run(True, True), run(False, True)
    self.assertEqual(kept, plain)
    self.assertTrue(kept[-1].should_stop and kept[-1].forcing)
    handed = run(True, False)[-1]  # upstream's behaviour without a pending sign is unchanged
    self.assertTrue(handed.forcing)
    self.assertFalse(handed.should_stop)
    self.assertIsNone(handed.obstacle_m)

  def test_pending_sign_hold_is_capped(self):
    owner = self.committed()
    cap = 20 + self.clear_ticks(SIGN_PENDING_RELEASE_MAX_NS)
    for tick in range(20, cap):
      self.assertTrue(owner.step(frame(tick, light=False, horizon_m=67., sign_pending=True), TUNE).forcing)
    self.assertFalse(owner.step(frame(cap, light=False, horizon_m=67., sign_pending=True), TUNE).forcing)

  def released(self):
    owner = self.committed()
    tick = 20
    while owner.step(frame(tick, light=False, horizon_m=67.), TUNE).forcing:
      tick += 1
    return owner, tick

  def test_sign_confirmed_right_after_a_release_restores_the_stop_at_once(self):
    owner, tick = self.released()
    self.assertFalse(owner.step(frame(tick + 1, light=False, horizon_m=67.), TUNE).forcing)
    plan = owner.step(sign(tick + 2), TUNE)
    self.assertTrue(plan.forcing and owner.sign_confirmed)
    assert plan.obstacle_m is not None and plan.speed_ceiling_mps is not None
    self.assertLess(plan.obstacle_m, 11.4)
    self.assertLess(plan.speed_ceiling_mps, 3.5)

  def test_reacquire_window_expires(self):
    owner, tick = self.released()
    late = tick + self.clear_ticks(SIGN_REACQUIRE_NS) + 1
    for between in range(tick + 1, late):
      owner.step(frame(between, light=False, horizon_m=67.), TUNE)
    self.assertFalse(owner.step(sign(late), TUNE).forcing)

  def test_reacquire_needs_a_normal_stop_no_lead_and_no_override(self):
    for name, changes in (('too fast for the range', {'speed_mps': 15., 'distance': 11.4}),
                          # A queued car blocks the stop. A car pulling away does not (upstream 3488f1ecdc).
                          ('lead ahead', {'lead_present': True, 'lead_distance_m': 30., 'lead_speed_mps': 0.}),
                          ('driver gas', {'pedal_override': True})):
      with self.subTest(name):
        owner, tick = self.released()
        distance = changes.pop('distance', 11.4)
        if changes.get('pedal_override'):
          owner.step(frame(tick + 1, light=False, horizon_m=67., pedal_override=True), TUNE)
        self.assertFalse(owner.step(sign(tick + 2, distance, **changes), TUNE).forcing)


  def test_a_departing_lead_does_not_block_the_reacquired_stop(self):
    owner, tick = self.released()
    self.assertTrue(owner.step(sign(tick + 2, lead_present=True, lead_distance_m=30., lead_speed_mps=8.), TUNE).forcing)


class PendingStopSignTests(unittest.TestCase):
  def sample(self, t, frame_id, confidence=.807, box=(758, 296, 808, 344)):
    return StopEvidence('s', 'road', t, t, frame_id, 1344, 760, (StopBox(confidence, box),))

  def test_unpaired_candidate_is_pending_until_confirmed(self):
    owner = StopConfirmation()
    first = self.sample(BASE, 1)
    self.assertEqual(owner.observe(first, now_ns=BASE + 300_000_000), 0)
    self.assertEqual(owner.pending_ns, BASE)
    second = self.sample(BASE + 950_000_000, 20, .843, (830, 228, 900, 300))
    self.assertEqual(owner.observe(second, now_ns=second.observed_ns + 300_000_000), second.observed_ns)
    self.assertEqual(owner.pending_ns, 0)

  def test_low_confidence_or_empty_samples_are_not_pending(self):
    owner = StopConfirmation()
    owner.observe(self.sample(BASE, 1, .667), now_ns=BASE + 300_000_000)
    self.assertEqual(owner.pending_ns, 0)
    owner.observe(StopEvidence('s', 'road', BASE + 500_000_000, BASE + 500_000_000, 10, 1344, 760, ()),
                  now_ns=BASE + 800_000_000)
    self.assertEqual(owner.pending_ns, 0)


if __name__ == '__main__':
  unittest.main()
