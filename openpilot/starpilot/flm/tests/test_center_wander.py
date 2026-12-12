"""Slow ping-pong at any speed: detected when the car under-delivers, corrected toward more center authority."""
import math
from dataclasses import replace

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


def sonata_events(samples):
  summaries, _ = classify_current_stable(samples, sonata=True)
  return [(row['bucket'], event) for row in summaries if row['bucket'].startswith('center_') for event in row['events']]


def oscillatory_steering(samples, wheel_hz, output_hz):
  return [replace(row, steering_angle_deg=math.sin(2 * math.pi * wheel_hz * row.t),
                  output=.1 * math.sin(2 * math.pi * output_hz * row.t + .4)) for row in samples]


def test_sonata_overlapping_frequencies_propose_only_one_center_direction():
  samples = drive(5., amplitude=.055)
  previous = values()
  for frequency, bucket, direction in ((.2, 'center_wander', 1), (1., 'center_chatter', -1)):
    events = sonata_events(oscillatory_steering(samples, frequency, frequency))
    assert {name for name, _ in events} == {bucket}
    assert {event['metrics']['frequencyHz'] for _, event in events} == {frequency}
    observed = recorded_observation(bucket, 'center', events[0][1]['peakScore'], 5.)
    candidates = coordinate_candidates([(str(index), observed) for index in range(4)], previous, sonata=True)
    center = [item for item in candidates if item['parameter'] == 'stable:center_response_10_mph']
    assert len(center) == 1 and center[0]['delta'] * direction > 0


@pytest.mark.parametrize(('wheel', 'command'), [(.2, .2), (.5, .5), (1., 2.), (4., 4.)])
def test_sonata_ambiguous_or_disagreeing_frequencies_cannot_suggest_chatter(wheel, command):
  samples = oscillatory_steering(drive(15., amplitude=0.), wheel, command)
  assert not sonata_events(samples)
  assert not sonata_events([replace(row, actual_la=.001 * row.steering_angle_deg) for row in samples])


def test_sonata_nonstraight_driver_and_gapped_windows_do_not_tune_center():
  samples = oscillatory_steering(drive(15., amplitude=0., seconds=5.2), 1., 1.)
  assert sonata_events(samples)
  assert not sonata_events([replace(row, steering_pressed=True) for row in samples])
  assert not sonata_events([replace(row, t=row.t + float(row.t > 2.)) for row in samples])
  assert not sonata_events([replace(row, desired_la=.45, actual_la=.5) for row in samples])
  assert not sonata_events([replace(row, v_ego=1., steering_angle_deg=20 + row.steering_angle_deg) for row in samples])


def test_sonata_retains_the_measured_highway_oscillation_at_the_bookmark():
  from openpilot.starpilot.flm.offroad_stable_policy import cadenced_runs
  from openpilot.starpilot.flm.tests.test_observed_maneuvers import recorded_highway_samples

  frequencies = [event['metrics']['frequencyHz'] for run in cadenced_runs(recorded_highway_samples())
                 for bucket, event in sonata_events(list(run)) if bucket == 'center_chatter'
                 and run[event['startIdx']].t <= 66.935690417 <= run[event['endIdx']].t]
  assert frequencies and all(.95 < frequency < 1.05 for frequency in frequencies)
