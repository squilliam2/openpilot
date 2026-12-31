"""Separate a newly published radar packet from a changed closing return."""
import pytest

from openpilot.starpilot.longitudinal.sonata_approach import SonataApproach
from openpilot.starpilot.longitudinal.tests.test_sonata_approach import sample, step
from openpilot.starpilot.ui.sonata_radar import SonataRadar
from openpilot.starpilot.ui.tests.test_sonata_radar import scene, tick


def packet(i, measured):
  sm, now = sample(i)
  sm.logMonoTime['radarTracks'] = now
  sm.recv_time['radarTracks'] = now * 1e-9
  sm['radarTracks'].points[0].dRel = 55. - .3 * measured
  return sm, now


def test_frozen_radar_cannot_establish_closing_motion():
  owner = SonataApproach()
  for i in range(50):
    assert step(owner, *packet(i, 0)) == -.1


def test_brief_repeats_do_not_delay_a_continuously_closing_return():
  owner = SonataApproach()
  for i in range(15):
    # New camera support on every packet and a changed range every third scan.
    result = step(owner, *packet(i, i - i % 3))
    assert (result < -.1) == (i >= 14)


def test_ordinary_repeated_scan_preserves_confirmed_motion_and_camera_checks():
  owner = SonataApproach()
  for i in range(18):
    result = step(owner, *packet(i, i - int(i % 5 == 2)))
  assert result < -.1
  sm, now = packet(18, 16)
  sm['modelV2'].leadsV3[0].y = [3.4]
  assert step(owner, sm, now) == -.1
  assert owner.track.votes == 0


@pytest.mark.parametrize('lag_ns', [0, 1, 35_000_000])
def test_held_support_expires_at_measurement_age_and_needs_new_history(lag_ns):
  owner = SonataApproach()
  for i in range(16):
    result = step(owner, *packet(i, i))
  assert result < -.1
  for i in (16, 17, 18, 19):
    sm, now = packet(i, 15)
    result = step(owner, sm, now + lag_ns)
    assert (result < -.1) == ((i - 15) * 50_000_000 + lag_ns <= 150_000_000)
  for i in range(20, 33):
    assert step(owner, *packet(i, i)) == -.1
  assert step(owner, *packet(33, 33), target=-3.) == -3.
  assert step(owner, *packet(34, 34)) < -.1


@pytest.mark.parametrize('missing', ['range', 'camera'])
@pytest.mark.parametrize('lag_ns', [0, 1, 5_000_000])
@pytest.mark.parametrize('established', [False, True])
def test_changed_return_cannot_refresh_missing_evidence(missing, lag_ns, established):
  owner = SonataApproach()
  last = 16 if established else 11
  for i in range(last + 4):
    sm, now = packet(i, i if missing == 'camera' else min(i, last))
    if i > last:
      if missing == 'range':
        sm['radarTracks'].points[0].yRel = .05 * (i % 2)
      else:
        sm['modelV2'].leadsV3[0].prob = .02
    result = step(owner, sm, now + lag_ns)
  # At exactly 150 ms the observation is valid. One nanosecond later,
  # only the native request is allowed, even with a fresh radar packet.
  assert (result < -.1) == (lag_ns == 0)
  assert result <= -.1
  assert step(owner, *packet(last + 4, last + 4), target=-3.5) == -3.5


@pytest.mark.parametrize('event_arrives', [False, True])
def test_marker_expires_even_with_a_new_packet_containing_the_same_return(event_arrives):
  sm, event, _ = scene()
  reader = SonataRadar()
  for i in range(16):
    tick(reader, sm, event, i)
  assert reader.visible is not None
  original = event.logMonoTime
  for age in (50_000_000, 100_000_000, 150_000_000, 150_000_001):
    stamp = original + age
    sm.logMonoTime = dict.fromkeys(sm, stamp)
    event.logMonoTime = stamp
    update = event if age <= 150_000_000 or event_arrives else None
    marker = reader.update(sm, update, stamp)
    assert (marker is not None) == (age <= 150_000_000)


@pytest.mark.parametrize('noise', ['bearing', 'speed', 'range', 'receding'])
@pytest.mark.parametrize('confirmed', [False, True])
def test_range_must_make_net_progress_even_when_other_fields_change(noise, confirmed):
  owner = SonataApproach()
  stop = 15 if confirmed else 0
  for i in range(45):
    sm, now = packet(i, min(i, stop))
    p = sm['radarTracks'].points[0]
    if i > stop:
      if noise == 'bearing':
        p.yRel += .05 * (i % 2)
      elif noise == 'speed':
        p.vRel += .01 * (i % 2)
      elif noise == 'range':
        p.dRel += .1 * (i % 2)
      else:
        p.dRel += .1 * (i - stop)
    result = step(owner, sm, now)
    assert (result < -.1) == (confirmed and 14 <= i <= stop + 3)


def test_marker_expires_when_only_bearing_changes():
  sm, event, point = scene()
  reader = SonataRadar()
  for i in range(16):
    tick(reader, sm, event, i)
  assert reader.visible is not None
  for j in range(1, 12):
    event.logMonoTime += 50_000_000
    point.yRel = .05 * (j % 2)
    sm.logMonoTime = dict.fromkeys(sm, event.logMonoTime)
    assert (reader.update(sm, event, event.logMonoTime) is not None) == (j <= 3)


@pytest.mark.parametrize('settle', [6, 7, 8])
def test_short_acquisition_pause_then_normal_closing(settle):
  owner = SonataApproach()
  for i in range(26):
    sm, now = packet(i, max(0, i - settle))
    sm['radarTracks'].points[0].yRel = .05 * (i % 2)
    # More than half the qualification time without progress requires a new streak.
    first = 14 if settle <= 7 else 23
    assert (step(owner, sm, now) < -.1) == (i >= first)
