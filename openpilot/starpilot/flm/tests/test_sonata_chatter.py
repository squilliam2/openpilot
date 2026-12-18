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
