from types import SimpleNamespace

import pytest

from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.adjacent_gate import SERVICE, AdjacentGate, eligible, slower_neighbor
from openpilot.starpilot.longitudinal.encouragement import NEIGHBOR_MAX_BOOST
from openpilot.starpilot.longitudinal.tests.test_encouragement import frame

STRAIGHT = ([0., 50., 100., 200.], [0., 0., 0., 0.])


def point(distance, lateral, closing, track_id=7):
  return SimpleNamespace(dRel=distance, yRel=lateral, vRel=closing, trackId=track_id)


@pytest.mark.parametrize('distance,lateral,closing,held', [
  (40., 3.5, -2., True),    # slower car in the left lane, 40 m ahead
  (40., -3.5, -2., True),   # ...or the right lane (route 38 at 3478 s: 44-52 m ahead, -3.4 m, 2 m/s slower)
  (59., 3.0, -1.5, True),   # just inside two seconds at 30 m/s
  (40., .5, -2., False),    # in our own lane: that is the lead's job
  (40., 6., -2., False),    # two lanes over
  (40., 3.5, 1., False),    # pulling away
  (40., 3.5, -.5, False),   # about our speed
  (70., 3.5, -2., False),   # beyond two seconds of travel
  (40., 3.5, -26., False),  # barely moving: a parked car or a sign
  (-5., 3.5, -2., False),   # beside or behind us
  (float('nan'), 3.5, -2., False),
])
def test_slower_neighbor_ahead_in_the_next_lane(distance, lateral, closing, held):
  assert slower_neighbor([point(distance, lateral, closing)], *STRAIGHT, 30.) is held


@pytest.mark.parametrize('distance,closing,held', [
  (16., -2., True),    # still ahead: it could move over in front
  (8., -2., True),     # close but four seconds from drawing level: it could still move over (no distance floor)
  (4.1, -2., True),
  (3.9, -2., False),   # level in under two seconds
  (30., -12., True),   # 2.5 s from drawing level
  (24.1, -12., True),
  (23.9, -12., False),  # level in under two seconds: being passed quickly
])
def test_a_neighbor_we_draw_level_with_in_under_two_seconds_no_longer_holds(distance, closing, held):
  assert slower_neighbor([point(distance, 3.5, closing)], *STRAIGHT, 30.) is held


def test_the_draw_level_rule_never_lets_a_neighbor_hold_when_it_otherwise_would_not():
  # the rule only removes holds: beyond reach, pulling away, in our lane or two lanes over stays unheld
  for distance, lateral, closing in ((70., 3.5, -2.), (40., 3.5, 1.), (40., .5, -2.), (40., 6., -2.), (20., 3.5, -.5)):
    assert not slower_neighbor([point(distance, lateral, closing)], *STRAIGHT, 30.)
  # one held neighbor among passed ones still holds
  assert not slower_neighbor([point(3., 3.5, -2.)], *STRAIGHT, 30.)
  assert slower_neighbor([point(3., 3.5, -2.), point(40., -3.5, -2., track_id=8)], *STRAIGHT, 30.)


def test_lead_tracks_and_bad_inputs_never_hold():
  near = [point(40., 3.5, -2., track_id=12)]
  assert slower_neighbor(near, *STRAIGHT, 30.)
  assert not slower_neighbor(near, *STRAIGHT, 30., frozenset({12}))
  assert not slower_neighbor(near, [], [], 30.)
  assert not slower_neighbor(near, [0., 50.], [0.], 30.)
  assert not slower_neighbor(near, *STRAIGHT, float('nan'))
  assert not slower_neighbor(near, *STRAIGHT, 0.)
  assert not slower_neighbor([SimpleNamespace(dRel=40.)], *STRAIGHT, 30.)
  assert slower_neighbor([point(40., .5, -2.), point(45., -3.6, -3.)], *STRAIGHT, 30.)  # any one neighbor holds


def test_lanes_follow_the_planned_path_in_a_curve():
  # The path bends 3.5 m to the right (model y is positive to the right, radar y to the left) by 40 m out.
  path = ([0., 20., 40., 80.], [0., .9, 3.5, 14.])
  assert not slower_neighbor([point(40., -3.5, -2.)], *path, 30.)  # on our curved path: in our lane
  assert slower_neighbor([point(40., 0., -2.)], *path, 30.)  # straight ahead is the next lane over


def with_tracks(sm, points, *, age_ns=5_000_000, now=None):
  msg = messaging.new_message(SERVICE)
  tracks = msg.radarTracks.init('points', len(points))
  for wire, (distance, lateral, closing, track_id) in zip(tracks, points, strict=True):
    wire.dRel, wire.yRel, wire.vRel, wire.trackId = distance, lateral, closing, track_id
  sm[SERVICE] = msg.radarTracks
  stamp = (now if now is not None else max(sm.logMonoTime.values()) + 5_000_000) - age_ns
  for table, value in ((sm.logMonoTime, stamp), (sm.valid, True), (sm.alive, True), (sm.seen, True), (sm.freq_ok, True),
                       (sm.recv_time, stamp / 1e9)):
    table[SERVICE] = value
  return sm


def test_gate_needs_fresh_tracks_and_skips_the_radar_lead():
  sm, now = frame(0)
  sm['carState'].vEgo = 30.
  sm['modelV2'].position.x, sm['modelV2'].position.y = STRAIGHT
  gate = AdjacentGate()
  assert not gate.update(sm, now_ns=now, drive_id=1)  # no radar tracks subscribed: Converge as before
  with_tracks(sm, [(40., 3.5, -2., 3)], now=now)
  assert gate.update(sm, now_ns=now, drive_id=1) and gate.active
  lead = sm['radarState'].leadOne
  lead.present, lead.radar, lead.radarTrackId = True, True, 3
  assert not gate.update(sm, now_ns=now, drive_id=1)
  lead.present = False
  with_tracks(sm, [(40., 3.5, -2., 3)], now=now, age_ns=300_000_000)
  assert not gate.update(sm, now_ns=now, drive_id=1) and not gate.active
  with_tracks(sm, [(40., 3.5, -2., 3)], now=now)
  sm.valid[SERVICE] = False
  assert not gate.update(sm, now_ns=now, drive_id=1)


def sonata():
  params = HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_SONATA_HYBRID)
  params.openpilotLongitudinalControl = True
  params.radarUnavailable = False
  return params


def test_gate_is_scoped_to_the_sonata_hybrid_with_radar():
  assert eligible(sonata())
  blind = sonata()
  blind.radarUnavailable = True
  assert not eligible(blind)
  assert not eligible(HondaInterface.get_non_essential_params(HONDA.HONDA_CIVIC))
  assert not eligible(HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_SONATA))
  assert LongitudinalPlanner(HondaInterface.get_non_essential_params(HONDA.HONDA_CIVIC), init_v=20.).adjacent_gate is None


@pytest.mark.parametrize('neighbor', [None, 'slower', 'faster'])
def test_native_planner_holds_converge_help_beside_a_slower_neighbor(neighbor):
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  assert planner.adjacent_gate is not None
  outputs = []
  for tick in range(120):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = 20., 0.
    sm['carState'].vCruise = 20.6 * 3.6  # 1.3 mph under the set speed, as on the Sonata tests above
    sm['modelV2'].velocity.x = [20.] * 33
    sm['modelV2'].orientationRate.z = [0.] * 33
    sm['modelV2'].position.x, sm['modelV2'].position.y = [i * 4. for i in range(33)], [0.] * 33
    sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)  # received with this frame, as on the car
    if neighbor is not None:
      with_tracks(sm, [(35., -3.5, -2. if neighbor == 'slower' else 2., 9)], now=now)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    outputs.append(planner.output_a_target)
  if neighbor == 'slower':
    assert planner.encouragement.boost == 0.
    assert max(outputs) == pytest.approx(0., abs=.02)  # the model's own plan only
  else:
    assert outputs[-1] > .1


def test_native_planner_holds_built_help_low_and_carries_it_on_after_the_neighbor():
  """Help already built is held at NEIGHBOR_MAX_BOOST beside a slower neighbor, not reset, and grows again after."""
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  boosts = []
  for tick in range(200):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = 20., 0.
    sm['carState'].vCruise = 20.6 * 3.6
    sm['modelV2'].velocity.x = [20.] * 33
    sm['modelV2'].orientationRate.z = [0.] * 33
    sm['modelV2'].position.x, sm['modelV2'].position.y = [i * 4. for i in range(33)], [0.] * 33
    sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
    if 80 <= tick < 120:
      with_tracks(sm, [(35., -3.5, -2., 9)], now=now)
    planner.update(sm, now_ns=now, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    boosts.append(planner.encouragement.boost)
  assert boosts[79] > NEIGHBOR_MAX_BOOST + .05                       # help had built on the clear road
  assert all(b == pytest.approx(NEIGHBOR_MAX_BOOST) for b in boosts[81:120])  # held low beside the slower car...
  assert boosts[120:] == sorted(boosts[120:]) and boosts[-1] > boosts[119] + .05  # ...and it grows on from there
  assert min(boosts[121:]) > 0.                                      # never started over from nothing
