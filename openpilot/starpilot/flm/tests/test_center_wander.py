"""Slow ping-pong at any speed: detected when the car under-delivers, corrected toward more center authority."""
import math

import pytest

from openpilot.starpilot.flm.offroad_coordinate_policy import _symptom_steps, coordinate_candidates, recorded_observation
from openpilot.starpilot.flm.offroad_stable_policy import FLMSample, _center_wander_windows, classify_current_stable
from openpilot.starpilot.flm.tests.test_offroad_backend import values


def drive(speed, *, frequency=0.2, amplitude=None, gain=0.65, lag_s=0.3, seconds=40.0):
  amplitude = amplitude if amplitude is not None else min(.10, max(.035, .0025 * speed * speed))
  rows = []
  for i in range(int(seconds * 10)):
    t = i / 10
    desired = amplitude * math.sin(2 * math.pi * frequency * t)
    actual = gain * amplitude * math.sin(2 * math.pi * frequency * (t - lag_s))
    rows.append(FLMSample('declared-wander', 0, t, speed, True, False, False, actual, desired, 0.0, actual - desired, 0.0,
                          0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
  return rows


@pytest.mark.parametrize('speed', (1.5, 4.0, 8.0, 15.0, 25.0, 37.0))  # ~3 mph to ~83 mph
def test_weak_response_to_slow_requests_is_detected_at_every_speed(speed):
  samples = drive(speed)
  events = _center_wander_windows(samples, [True] * len(samples))
  assert events and all(e['metrics']['detector'] == 'center_wander_underdelivery' for e in events)
  assert all(0.55 < e['metrics']['responseGain'] < 0.75 for e in events)
  summaries, _ = classify_current_stable(samples)
  assert any(s['bucket'] == 'center_wander' and s['direction'] == 'center' for s in summaries)


def test_full_response_means_the_wander_is_the_models_and_nothing_is_changed():
  samples = drive(10.0, gain=1.0)
  assert _center_wander_windows(samples, [True] * len(samples)) == []


def test_fast_chatter_is_left_to_the_chatter_detector():
  samples = drive(25.0, frequency=1.2)
  assert _center_wander_windows(samples, [True] * len(samples)) == []


def test_curves_and_driver_override_are_excluded():
  curve = [s.__class__(**{**s.__dict__, 'desired_la': s.desired_la + 0.6, 'actual_la': s.actual_la + 0.6}) for s in drive(15.0)]
  assert _center_wander_windows(curve, [True] * len(curve)) == []
  samples = drive(15.0)
  assert _center_wander_windows(samples, [False] * len(samples)) == []


@pytest.mark.parametrize('speed,deadband', ((3.0, 'center_deadband_crawl_deg'), (8.0, 'center_deadband_low_deg'),
                                            (12.0, 'center_deadband_mid_deg'), (20.0, 'center_deadband_fast_deg'),
                                            (30.0, 'center_deadband_highway_deg')))
def test_wander_steps_reduce_center_softening_where_chatter_increases_it(speed, deadband):
  previous = values()
  wander = _symptom_steps({'bucket': 'center_wander', 'direction': 'center', 'severity': 1.0, 'speed_mps': speed}, previous)
  chatter = _symptom_steps({'bucket': 'center_chatter', 'direction': 'center', 'severity': 1.0, 'speed_mps': speed}, previous)
  assert set(wander) == set(chatter) and deadband in wander
  assert all(wander[name] < 0 < chatter[name] and wander[name] == -chatter[name] for name in wander)


def test_wander_lowers_a_softened_center_tune_like_the_users():
  previous = dict(values(), center_taper_max=0.012, center_deadband_low_deg=0.006)
  observed = recorded_observation('center_wander', 'center', 1.0, 8.0)
  candidates = coordinate_candidates([(str(i), observed) for i in range(3)], previous)
  changed = {c['parameter'].split(':')[-1]: c['delta'] for c in candidates}
  assert changed and all(delta < 0 for delta in changed.values())
  assert set(changed) <= {'center_taper_max', 'center_deadband_low_deg'}
  # Opposing chatter evidence in the same drive cancels instead of fighting.
  chatter = recorded_observation('center_chatter', 'center', 1.0, 8.0)
  mixed = [(str(i), observed) for i in range(3)] + [(str(i), chatter) for i in range(3, 6)]
  assert not any(c['parameter'].split(':')[-1] in ('center_taper_max', 'center_deadband_low_deg') for c in coordinate_candidates(mixed, previous))
