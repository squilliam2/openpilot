"""A second read of one scan may only smooth the release of an existing coast."""
import pytest

from openpilot.starpilot.longitudinal.sonata_approach import SonataApproach
from openpilot.starpilot.longitudinal.tests.test_sonata_approach import sample, step


@pytest.fixture(autouse=True)
def synchronized_clocks(monkeypatch):
  monkeypatch.setattr('openpilot.starpilot.longitudinal.sonata_approach.clock_pair_ns', lambda: (1, 1))


def scene(i, reuse=None):
  sm, now = sample(i)
  model = sm['modelV2']
  model.frameId, model.timestampEof = i + 1, now - 50_000_000
  model.leadsV3[0].x = [95. - .3 * i]
  if reuse is not None:
    sm['radarTracks'] = reuse['radarTracks']
    sm.logMonoTime['radarTracks'] = reuse.logMonoTime['radarTracks']
    sm.recv_time['radarTracks'] = reuse.recv_time['radarTracks']
  return sm, now


def coasting():
  owner = SonataApproach()
  previous = -.1
  for i in range(20):
    sm, now = scene(i)
    previous = step(owner, sm, now, previous=previous)
  assert previous < -.2
  return owner, sm, previous


@pytest.mark.parametrize('next_scan', [False, True])
def test_one_step_only_without_extra_evidence_or_ramp_accumulation(next_scan):
  owner, sm, previous = coasting()
  before = vars(owner.track).copy()
  held = step(owner, *scene(20, sm), previous=previous)
  assert held == pytest.approx(-.135)
  assert owner.raw_stage == 'repeated' and vars(owner.track) == before
  after = step(owner, *scene(21, None if next_scan else sm), previous=held)
  assert after == pytest.approx(-.135 if next_scan else -.1)
  assert owner.track.frames == before['frames'] + int(next_scan)


@pytest.mark.parametrize('target', [.05, 0., -.019, -.45, -2., -3.5])
def test_repeated_scan_never_initiates_or_clips_braking(target):
  owner, sm, previous = coasting()
  assert step(owner, *scene(20, sm), target=target, previous=previous) == target


@pytest.mark.parametrize('case', ['previous', 'no_coast', 'camera', 'frame', 'source', 'capture', 'future', 'weak', 'blind',
                                  'changed', 'age', 'lane', 'mode', 'covered', 'driver', 'model', 'disabled', 'drive'])
def test_repeated_scan_still_needs_active_coast_and_camera_evidence(case):
  owner, old, previous = coasting()
  if case == 'no_coast':
    old, now = scene(20)
    previous = step(owner, old, now, previous=previous, target=-.6)
  sm, now = scene(21 if case == 'no_coast' else 20, old)
  model = sm['modelV2']
  match case:
    case 'previous':
      previous -= .01
    case 'camera':
      model.leadsV3[0].y = [3.4]
    case 'frame':
      model.frameId -= 1
    case 'source':
      model.big = True
    case 'capture':
      model.timestampEof -= 50_000_000
    case 'future':
      model.timestampEof = now
    case 'weak':
      model.leadsV3[0].prob = .1
    case 'blind':
      model.leadsV3[0].v = [30.]
    case 'changed':
      sm['radarTracks'].points[0].dRel -= .1
    case 'age':
      now += 20_000_001
    case 'lane':
      model.laneLineProbs = [.1] * 4
    case 'mode':
      sm['selfdriveState'].experimentalMode = False
    case 'covered':
      sm['radarState'].leadOne.present = True
      sm['radarState'].leadOne.dRel = 55.
    case 'driver':
      sm['carState'].brakePressed = True
    case 'model':
      model.action.desiredAcceleration = .05
  assert step(owner, sm, now, previous=previous, active=case != 'disabled', drive=2 if case == 'drive' else 1) == -.1


@pytest.mark.parametrize('clock', ['offset', 'missing', 'previous_stale', 'can_timeout'])
def test_repeat_checks_camera_capture_on_the_boot_clock(monkeypatch, clock):
  delta = 12_000_000_000
  owner = SonataApproach()
  previous = -.1
  for i in range(20):
    sm, now = scene(i)
    sm['modelV2'].timestampEof += delta
    if i == 19 and clock == 'previous_stale':
      sm['modelV2'].timestampEof -= 200_000_000
    previous = step(owner, sm, now, previous=previous)
  following, now = scene(20, sm)
  following['modelV2'].timestampEof += delta
  following['carState'].canTimeout = clock == 'can_timeout'
  pair = (now, now + delta) if clock != 'missing' else None
  monkeypatch.setattr('openpilot.starpilot.longitudinal.sonata_approach.clock_pair_ns', lambda: pair)
  result = step(owner, following, now, previous=previous)
  assert result == pytest.approx(-.135 if clock == 'offset' else -.1)


@pytest.mark.parametrize('case', ['big', 'big_to_small', 'aged', 'aged_previous', 'identical', 'gap'])
def test_published_frame_metadata_alone_cannot_prove_a_new_prediction(case):
  owner, _, previous = coasting()
  sm, now = scene(20)
  sm['modelV2'].big = case in ('big', 'big_to_small')
  sm['modelV2'].frameAge = int(case == 'aged_previous')
  previous = step(owner, sm, now, previous=previous)
  assert previous < -.2
  following, now = scene(21, sm)
  model = following['modelV2']
  model.big = case == 'big'
  model.frameAge = int(case == 'aged')
  if case == 'identical':
    model.leadsV3[0].x = list(sm['modelV2'].leadsV3[0].x)
  if case == 'gap':
    model.frameId += 1
  assert step(owner, following, now, previous=previous) == -.1
