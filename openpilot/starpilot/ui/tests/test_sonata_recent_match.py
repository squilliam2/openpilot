"""A short prior match cannot supply current camera votes or a lead."""
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.ui import sonata_radar as sr
from openpilot.starpilot.ui.tests.test_sonata_radar import scene

BOOT_OFFSET = 2_000_000_000


@pytest.fixture
def crossing(monkeypatch):
  monkeypatch.setattr(sr, 'clock_pair_ns', lambda: (100, 100 + BOOT_OFFSET))
  reader = sr.SonataRadar()
  sm, event, pt = scene()
  car = sm['carState']
  car.canValid, car.canTimeout, car.gasPressed = True, False, False
  sm['radarState'].radarErrors = NS(to_dict=dict)
  return reader, sm, event, pt


def advance(crossing, i, issue=None, *, clear_at=16, camera_delay=50_000_000):
  reader, sm, event, pt = crossing
  stamp = 5_000_000_000 + 50_000_000 * i
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  event.logMonoTime = stamp
  pt.dRel = 60. - i * .25
  model, radar = sm['modelV2'], sm['radarState']
  radar.mdMonoTime = stamp
  for lead in radar.leadOne, radar.leadTwo:
    lead.present, lead.radar = i == 0, i == 0
    lead.modelProb, lead.radarTrackId = .54, pt.trackId
    lead.dRel, lead.vRel, lead.yRel = pt.dRel, pt.vRel, pt.yRel
  model.big, model.frameAge, model.frameId = False, 0, i + 1
  model.timestampEof = stamp + BOOT_OFFSET - camera_delay
  model.leadsV3[0].x = [98. - .15 * i]
  model.laneLineProbs[2] = .5 if i < clear_at else .98
  if issue == 'single':
    radar.leadTwo.present = False
  if issue == 'different':
    radar.leadTwo.radarTrackId += 1
  if issue == 'old_match':
    radar.mdMonoTime -= 50_000_000
  if issue == 'drift':
    pt.dRel += i * .07
  if issue == 'held':
    model.leadsV3[0].x = [98.]
  if issue == 'future':
    model.timestampEof += 100_000_000
  if i == clear_at + 1:
    if issue == 'missing':
      event.radarTracks.points = []
    if issue == 'big':
      model.big = True
    if issue == 'id':
      model.frameId -= 1
    if issue == 'duplicate':
      event.radarTracks.points.append(pt)
    if issue == 'stale':
      model.timestampEof -= 130_000_000
    if issue == 'age':
      model.frameAge = 1
    if issue == 'speed':
      model.leadsV3[0].v = [30.]
    if issue == 'timeout':
      sm['carState'].canTimeout = True
    if issue == 'fault':
      radar.radarErrors.to_dict = lambda: {'canError': True}
    if issue == 'jump':
      pt.vRel = -9.
    if issue == 'covered':
      radar.leadOne.present, radar.leadOne.radar, radar.leadOne.dRel = True, False, pt.dRel + 7.
  return reader.update(sm, event, stamp)


def test_uninterrupted_track_reuses_only_motion(crossing):
  reader, sm, _, pt = crossing
  for i in range(19):
    assert advance(crossing, i) is None
  shown = advance(crossing, 19)
  assert shown.track == pt.trackId and shown.distance == pt.dRel
  assert reader.check.frames == reader.check.votes == 4
  assert not sm['radarState'].leadOne.present and not sm['radarState'].leadTwo.present


@pytest.mark.parametrize('issue', ['single', 'different', 'old_match', 'drift', 'held', 'future', 'missing', 'big', 'id',
                                   'duplicate', 'stale', 'age', 'speed', 'timeout', 'fault', 'jump', 'covered'])
def test_early_marker_requires_an_unbroken_match_and_new_support(crossing, issue):
  for i in range(20):
    assert advance(crossing, i, issue) is None


def test_no_early_marker_after_expiry(crossing):
  for i in range(86):
    assert advance(crossing, i, clear_at=82) is None


def test_camera_can_revoke_between_packets(crossing):
  reader, sm, event, _ = crossing
  for i in range(20):
    advance(crossing, i)
  assert reader.visible is not None
  now = event.logMonoTime + 25_000_000
  sm['modelV2'].leadsV3[0].v = [32.]
  sm.logMonoTime['modelV2'] = now
  assert reader.update(sm, None, now) is None
  sm['modelV2'].leadsV3[0].v = [25.]
  for i in range(20, 23):
    assert advance(crossing, i) is None
  assert advance(crossing, 23) is not None


def test_history_cannot_bypass_minimum_observation_span(crossing):
  for i in range(14):
    assert advance(crossing, i, clear_at=1) is None
  assert advance(crossing, 14, clear_at=1) is not None


def test_missing_clock_pair_keeps_original_detector(crossing, monkeypatch):
  monkeypatch.setattr(sr, 'clock_pair_ns', lambda: None)
  for i in range(30):
    assert advance(crossing, i) is None
  assert advance(crossing, 30) is not None


def test_two_sweeps_under_one_publication_do_not_refresh_vote(crossing):
  reader, sm, event, pt = crossing
  for i in range(20):
    advance(crossing, i)
  history = reader.recent.track
  before = history.votes, history.last_vote
  assert before[0] == 4
  event.logMonoTime += 40_000_000
  pt.dRel -= .2
  assert reader.update(sm, event, event.logMonoTime) is not None
  assert (history.votes, history.last_vote) == before
  assert history.stamp == event.logMonoTime
  assert reader.update(sm, None, event.logMonoTime + 70_000_000) is None


@pytest.mark.parametrize('interval,shown', [(110_000_000, True), (160_000_000, False)])
def test_fresh_changed_return_checks_measurement_gap_separately_from_display_delay(crossing, interval, shown):
  reader, sm, event, pt = crossing
  for i in range(20):
    advance(crossing, i)
  last = event.logMonoTime
  event.logMonoTime += 50_000_000
  assert reader.update(sm, event, event.logMonoTime) is not None
  event.logMonoTime = last + interval
  pt.dRel -= 5. * interval / 1.e9
  now = last + 170_000_000
  sm.logMonoTime = dict.fromkeys(sm, now - 30_000_000)
  model = sm['modelV2']
  model.frameId += 2
  model.timestampEof += 140_000_000
  model.leadsV3[0].x[0] -= .35
  assert (reader.update(sm, event, now) is not None) == shown


@pytest.mark.parametrize('frame_delta, time_delta', [(-1, 0), (0, -60_000_000), (1, 0), (0, 20_000_000)])
def test_image_clock_break_revokes_marker_between_sweeps(crossing, frame_delta, time_delta):
  reader, sm, event, _ = crossing
  for i in range(20):
    advance(crossing, i)
  assert reader.early and reader.visible is not None
  now = event.logMonoTime + 25_000_000
  sm['modelV2'].frameId += frame_delta
  sm['modelV2'].timestampEof += time_delta
  sm.logMonoTime['modelV2'] = now
  assert reader.update(sm, None, now) is None
  assert reader.recent.track.votes == 0


def delayed_match(crossing, issue=None):
  reader, sm, event, pt = crossing
  model, radar = sm['modelV2'], sm['radarState']
  car = sm['carState']
  source = 5_000_000_000
  sm.logMonoTime = dict.fromkeys(sm, source)
  event.logMonoTime = source - 30_000_000
  model.big, model.frameAge, model.frameId = issue == 'remote', int(issue == 'aged'), 1
  model.timestampEof = source + BOOT_OFFSET - (104_000_000 if issue == 'stale' else 50_000_000)
  model.leadsV3[0].prob = .54
  model.leadsV3.append(NS(prob=.62))
  radar.mdMonoTime = source - 50_000_000
  radar.leadOne.present = False
  car.gasPressed = issue == 'gas'
  if issue == 'duplicate':
    event.radarTracks.points.append(pt)
  if issue == 'old_packet':
    event.logMonoTime = source - 103_000_000
  if issue != 'unseen':
    assert reader.update(sm, event, source) is None
  if issue == 'interrupt':
    reader.clear()

  now = source + 51_000_000
  car.gasPressed = model.big = False
  model.frameId, model.frameAge = (3 if issue == 'skip' else 2), 0
  model.timestampEof += 100_000_000 if issue == 'capture' else 50_000_000
  model.leadsV3[0].prob = .46
  radar.mdMonoTime = source + int(issue == 'wrong_model')
  sm.logMonoTime = dict.fromkeys(sm, now)
  sm.logMonoTime['radarState'] = source + (-1 if issue == 'reversed' else 3_000_000)
  for lead, probability in [(radar.leadOne, .54), (radar.leadTwo, .62)]:
    lead.present = lead.radar = True
    lead.modelProb, lead.radarTrackId = probability, pt.trackId
    lead.dRel, lead.vRel, lead.yRel = pt.dRel, pt.vRel, pt.yRel
  if issue == 'score':
    radar.leadTwo.modelProb += .01
  if issue == 'wrong_raw':
    radar.leadOne.dRel -= .1
  if issue == 'different':
    radar.leadTwo.radarTrackId += 1
  if issue == 'single':
    radar.leadTwo.present = False
  current = NS(trackId=pt.trackId, dRel=pt.dRel - .25, vRel=pt.vRel, yRel=pt.yRel)
  next_packet = NS(valid=True, logMonoTime=source if issue == 'old_current' else source + 25_000_000,
                   radarTracks=NS(points=[current], errors=NS(to_dict=dict)))
  assert reader.update(sm, next_packet, now) is None


def test_previous_local_model_needs_the_original_scan_and_four_later_votes(crossing):
  delayed_match(crossing)
  reader, sm, _, pt = crossing
  assert reader.recent.anchor[0] == 5_000_000_000
  assert reader.recent.track.votes == 0
  for i in range(2, 19):
    assert advance(crossing, i) is None
  assert advance(crossing, 19).track == pt.trackId
  assert reader.recent.track.votes == 4
  assert not sm['radarState'].leadOne.present


@pytest.mark.parametrize('issue', ['unseen', 'remote', 'aged', 'stale', 'gas', 'duplicate', 'old_packet',
                                   'interrupt', 'skip', 'capture', 'wrong_model', 'reversed', 'score',
                                   'wrong_raw', 'different', 'single', 'old_current'])
def test_previous_match_requires_exact_observed_evidence(crossing, issue):
  delayed_match(crossing, issue)
  assert crossing[0].recent.anchor is None
  for i in range(2, 20):
    assert advance(crossing, i) is None


@pytest.mark.parametrize('side', [-1, 1])
def test_persistent_closing_on_uncertain_boundary_is_advisory_only(crossing, side):
  reader, sm, event, pt = crossing
  for i in range(15):
    pt.vRel = -5. - .01 * i
    if side < 0:
      sm['modelV2'].laneLineProbs[1] = .5
    shown = advance(crossing, i, clear_at=100 if side > 0 else 0)
    assert (shown is not None) == (i == 14)
  assert not sm['radarState'].leadOne.present and not sm['radarState'].leadTwo.present
  assert reader.early and reader.check.last_change == 0
  assert reader.update(sm, None, event.logMonoTime + 22_000_000) == shown
  assert reader.update(sm, None, event.logMonoTime + 155_000_000) is None


@pytest.mark.parametrize('issue', ['constant', 'both', 'other', 'adjacent', 'moving_out', 'ambiguous', 'distant', 'release', 'unknown'])
def test_incomplete_lane_rejects_weak_or_competing_observations(crossing, issue):
  reader, sm, event, pt = crossing
  model = sm['modelV2']
  for i in range(31):
    pt.vRel = -5. if issue == 'constant' else -5. - .01 * i
    if issue == 'both':
      model.laneLineProbs[1] = .5
    elif issue == 'unknown' and i == 1:
      event.radarTracks.points.append(NS(trackId=9, dRel=42., yRel=float('nan'), vRel=-3.))
    elif issue == 'other' and i == 1:
      event.radarTracks.points.append(NS(trackId=9, dRel=42., yRel=.2, vRel=-3.))
    elif issue == 'adjacent':
      pt.yRel = 1.8
      model.leadsV3[0].y = [-1.8]
      model.position.y = [-1.8] * 33
      for line, offset in zip(model.laneLines, (-5., -1.75, 1.75, 5.), strict=True):
        line.y = [offset - 1.8] * 33
    elif issue == 'moving_out':
      model.position.y = [.5] * 33
    elif issue == 'ambiguous':
      model.laneLines[2].y = [.5] * 33
    elif issue == 'distant':
      model.leadsV3[0].v = [30.]
    elif issue == 'release':
      sm['carState'].gasPressed = i > 5
    assert advance(crossing, i, clear_at=100) is None


def test_recent_match_loses_boundary_between_sweeps(crossing):
  reader, sm, event, pt = crossing
  for i in range(15):
    pt.vRel = -5. - .01 * i
    shown = advance(crossing, i, clear_at=100)
  assert shown is not None
  sm['modelV2'].laneLineProbs[2] = .49
  assert reader.update(sm, None, event.logMonoTime + 20_000_000) is None
  assert reader.recent.track.votes == 0


def test_fresh_image_after_gap_starts_over_with_one_vote(crossing):
  reader, sm, event, pt = crossing
  for i in range(9):
    pt.vRel = -5. - .01 * i
    assert advance(crossing, i, clear_at=11) is None
  assert reader.recent.track.votes >= 4
  # Radar gap of exactly 150 ms, camera gap one nanosecond longer.
  # No credit from the earlier frames and no loss of the new one.
  for i in range(11, 15):
    pt.vRel = -5. - .01 * i
    shown = advance(crossing, i, clear_at=11, camera_delay=49_999_999)
    assert reader.recent.track.votes == i - 10
    assert (shown is not None) == (i == 14)
