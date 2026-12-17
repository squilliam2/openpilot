"""The model-waypoint sign stop must not change what the camera sign path does when the model gives no waypoint.

Upstream 988a8df257 runs the waypoint path on every car once a STOP sign is seen. With no usable slow point it hands
the frame to the sign path, except when a lead is present: then it answers with no stop. Before this fix the sign path
did not see those frames, so its stop froze (a slow lead no longer cancelled it, and its distances stopped counting
down), and the waypoint's 10 s sign memory, which stops refreshing while the car stands, erased the sign path's hold.
"""
from dataclasses import replace
import unittest

from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop, StopFrame, StopPlan, vehicle_tune

BASE = 100_000_000_000
TICK = 50_000_000
TUNE = vehicle_tune('HYUNDAI_SONATA_HYBRID')
STATE = ('forcing', 'distance', 'dash_distance', 'vision_distance', 'standstill_reason', 'sign_confirmed', 'queue_line')


def frame(tick, speed=5., **changes):
  now = BASE + tick * TICK
  return replace(StopFrame(now, speed, 30., False, False, False, False, True, False, False, False, 200., 0., False, 0.,
                           False, 0., sign=True, acceleration_mps2=-.5, actuator_delay_s=.5, acceleration_ns=now,
                           sample_ns=now), **changes)


def run(frames, waypoint):
  owner, plans = EnhancedStop(), []
  for f in frames:
    # The runtime marks a frame for the waypoint path while a sign is seen or remembered.
    on = waypoint and (f.sign or bool(owner.waypoint_sign_ns))
    plans.append(owner.step(replace(f, model_sign_waypoint=on, slow_point_m=None), TUNE))
  return owner, plans


def state(owner):
  return {name: getattr(owner, name) for name in STATE}


class WaypointLeavesSignPathAloneTests(unittest.TestCase):
  def lead_episode(self, lead_speed):
    frames = [frame(t) for t in range(20)]
    frames += [frame(t, lead_present=True, lead_distance_m=25., lead_speed_mps=lead_speed) for t in range(20, 40)]
    frames += [frame(t, sign=False) for t in range(40, 46)]
    return frames

  def test_slow_lead_cancels_the_sign_stop_like_the_sign_path_alone(self):
    frames = self.lead_episode(1.)
    legacy, legacy_plans = run(frames, False)
    owner, plans = run(frames, True)
    self.assertTrue(legacy_plans[19].forcing and plans[19].forcing)
    self.assertFalse(legacy_plans[39].forcing)
    self.assertEqual(state(owner), state(legacy))
    # While the lead is there the waypoint path's answer (no stop) is unchanged.
    self.assertTrue(all(p == StopPlan(model_ns=f.model_ns) for p, f in zip(plans[20:40], frames[20:40], strict=False)))
    self.assertEqual(plans[40:], legacy_plans[40:])

  def test_departing_lead_keeps_counting_the_sign_stop_down(self):
    # A lead pulling away at 8 m/s outranks nothing: the sign path keeps its stop and must keep its distance current.
    frames = self.lead_episode(8.)
    legacy, legacy_plans = run(frames, False)
    owner, plans = run(frames, True)
    self.assertTrue(legacy_plans[39].forcing)
    self.assertEqual(state(owner), state(legacy))
    self.assertEqual(plans[40:], legacy_plans[40:])

  def test_sign_hold_outlasts_the_waypoint_sign_memory(self):
    frames = [frame(t) for t in range(20)]
    speed, t = 5., 20
    while speed > 0.:
      speed = max(0., speed - .05)
      frames.append(frame(t, speed=speed))
      t += 1
    frames += [frame(t + i, speed=0., standstill=True, sign=False) for i in range(15 * 20)]
    legacy, legacy_plans = run(frames, False)
    owner, plans = run(frames, True)
    self.assertTrue(legacy_plans[-1].forcing and legacy_plans[-1].manual_hold)
    self.assertEqual(plans, legacy_plans)
    self.assertEqual(state(owner), state(legacy))


if __name__ == '__main__':
  unittest.main()
