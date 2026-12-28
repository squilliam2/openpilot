import json
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.controls.lib.cycle_timing import ControlCycleTiming, PHASES, PUBLISH_PHASES, SonataCyclePressure


def _timings():
  c, p = ControlCycleTiming(), ControlCycleTiming(phases=PUBLISH_PHASES)
  c.cpu[:] = [100_000 * (i + 1) for i in range(len(PHASES))]
  p.cpu[:] = [500_000] * len(PUBLISH_PHASES)
  c.wall[:] = [500_000] * len(PHASES)
  p.wall[:] = [600_000] * len(PUBLISH_PHASES)
  c.last_cpu = 1_000_000 + sum(c.cpu)
  p.last_cpu = c.last_cpu + sum(p.cpu)
  c.count, p.count = len(c.phases), len(p.phases)
  return c, p


def _simulate(deltas, incomplete=False):
  obj, messages = SonataCyclePressure(), []
  c, p = _timings()
  published = 2_000_000_000

  def report(name, **kwargs):
    assert name == 'controls_cycle_pressure'
    assert not {'error', 'debug'} & kwargs.keys()
    messages.append((published, kwargs))

  for i, delta in enumerate((10_000_000, *deltas)):
    published += delta
    if incomplete:
      c.count = 1 if i % 3 == 0 else len(c.phases)
      p.overflow = i % 2 == 0
    obj.observe(published - 10_000_000, 0, published - 5_000_000, published, c, p, report)
  return messages


@pytest.mark.parametrize('deltas', [
  [10_000_000] * 800, [6_000_000, 14_000_000] * 420, [10_500_000] * 630,
  [10_000_000] * 104 + [250_000_000] + [10_000_000] * 420,
  ([10_000_000] * 159 + [20_000_000] * 51) * 4, [12_000_000] * 210 + [10_000_000] * 210, [11_000_000] * 419,
  [11_000_000] * 419 + [-1] + [11_000_000] * 419, [11_000_000] * 419 + [60_000_000] + [11_000_000] * 419,
])
def test_pressure_ignores_normal_cadence_jitter_short_bursts_and_discontinuities(deltas):
  assert not _simulate(deltas)


def test_pressure_reports_complete_phase_means_without_stale_partial_phases():
  ((_, msg),) = _simulate([11_500_000] * 420, incomplete=True)
  assert msg['cycles'] == msg['slow'] == 210
  assert msg['samples'] == 70
  assert msg['peak_ms'] == msg['interval_ms'] == 11.5
  assert msg['means'] == {'wall_ms': 10., 'cpu_to_final_mark_ms': 5., 'update_wall_ms': 5., 'precontrol_cpu_ms': 1.}
  assert msg['phase_means'][PHASES[0]] == {'wall_ms': .5, 'cpu_ms': .1}
  assert msg['phase_means'][PUBLISH_PHASES[-1]] == {'wall_ms': .6, 'cpu_ms': .5}
  assert len(json.dumps(msg)) < 1200


def test_pressure_info_rate_limit():
  messages = _simulate([11_500_000] * 8_500)
  assert len(messages) == 3
  assert min(b[0] - a[0] for a, b in zip(messages, messages[1:], strict=False)) >= 30_000_000_000


@pytest.mark.parametrize('fingerprint,raises,expected', [
  (controlsd.HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID, False, 2),
  (controlsd.HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID, True, 1),
  (controlsd.HYUNDAI_CAR.HYUNDAI_SONATA, False, 0),
])
def test_pressure_runs_after_publication_only_for_hybrid_and_never_interrupts_output(fingerprint, raises, expected):
  owner = controlsd.Controls.__new__(controlsd.Controls)
  owner.CP = SimpleNamespace(carFingerprint=fingerprint)
  actions, reports, output = [], [], []
  loops = 3_500
  stamps = iter(t * 12_000_000 + phase for t in range(1, loops + 1) for phase in (0, 5_000_000, 10_000_000, 11_000_000))

  def calculate():
    actions.append('control')
    return len(output), None

  def publish(value, log):
    output.append(value)
    actions.append('publish')

  def report(name, **kwargs):
    reports.append((name, actions[-1], kwargs))
    if raises:
      raise OSError

  class FinishedLoops(Exception):
    pass

  def finish():
    actions.append('monitor')
    if len(output) == loops:
      raise FinishedLoops

  owner.update = lambda: actions.append('update')
  owner.state_control, owner.publish = calculate, publish
  # Other tasks in a combined test run may read Python's global clock too.
  clock = SimpleNamespace(monotonic_ns=stamps.__next__, thread_time_ns=lambda: 0)
  with patch.object(controlsd, 'Ratekeeper', return_value=SimpleNamespace(monitor_time=finish)), \
       patch.object(controlsd, 'time', clock), \
       patch.object(controlsd, 'cloudlog', SimpleNamespace(event=report)), pytest.raises(FinishedLoops):
    owner.run()
  assert next(stamps, None) is None
  assert output == list(range(loops))
  assert actions == ['update', 'control', 'publish', 'monitor'] * loops
  assert len(reports) == expected
  for name, action, event in reports:
    assert action == 'publish' and name == 'controls_cycle_pressure'
    assert not event['samples'] and event['means'] == event['phase_means'] == {}
