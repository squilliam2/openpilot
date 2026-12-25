"""Separate a slowing fused cut-in from a closer, unassociated radar track."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.starpilot.longitudinal.sonata_approach import COAST_LIMIT, SonataApproach
from openpilot.starpilot.longitudinal.sonata_radar import at_distance
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import road, sonata


def sample(i, *, y=0., braking=False, slope=0.):
  sm, now = road(i)
  sm['carState'].vEgo = 30.
  sm['carState'].aEgo = -.1
  sm['carState'].vCruise = 117.
  t = i * .05
  x = 61. - 6. * t
  model = sm['modelV2']
  model.velocity.x = [30.] * 33
  model.position.y = [slope * z for z in model.position.x]
  model.action.desiredAcceleration = -.15
  model.laneLineProbs = [.2, .98, .98, .2]
  model.init('laneLines', 4)
  for line, offset in zip(model.laneLines, [-5., -1.8, 1.8, 5.], strict=True):
    line.x = list(model.position.x)
    line.y = [offset + slope * z for z in model.position.x]
  model.init('leadsV3', 1)
  vision = model.leadsV3[0]
  vision.x, vision.y, vision.v, vision.prob = [95.], [-y], [24.], .55
  if braking:
    lead = sm['radarState'].leadOne
    lead.radar = lead.present = True
    lead.dRel, lead.yRel, lead.radarTrackId = 60. - 6. * t - 2. * t ** 2, y, 22
    lead.modelProb, lead.aLeadK = .99, -2.
    lead.vRel = -6. - 4. * t
    lead.vLead = lead.vLeadK = 30. + lead.vRel
  else:
    sm['radarTracks'] = NS(points=[NS(dRel=x, vRel=-6., yRel=y, trackId=13)], errors=NS(to_dict=dict))
    sm.logMonoTime['radarTracks'] = now - 5_000_000
    sm.valid['radarTracks'] = sm.alive['radarTracks'] = sm.seen['radarTracks'] = True
    sm.recv_time['radarTracks'] = (now - 5_000_000) / 1.e9
  return sm, now


def step(owner, sm, now, *, target=-.1, previous=-.1, active=True, drive=1):
  return owner.limit(sm, target, previous, now, drive, active=active)


def fill(*, fused=False):
  owner = SonataApproach()
  for i in range(25):
    sm, now = sample(i, braking=fused and i >= 16)
    step(owner, sm, now)
  return owner


def test_raw_track_only_reinforces_existing_model_and_planner_slowdown():
  owner = SonataApproach()
  last = -.1
  for i in range(38):
    sm, now = sample(i)
    result = step(owner, sm, now, previous=last)
    if i < 14:
      assert result == -.1
    assert -COAST_LIMIT <= result <= -.1
    assert last - result <= .03500001
    last = result
  assert last == -COAST_LIMIT
  for i, req in enumerate([.5, 0., -.01, -1., -3.5], 38):
    assert step(owner, *sample(i), target=req) == req
  sm, now = sample(44)
  sm['modelV2'].action.desiredAcceleration = 0.
  assert step(owner, sm, now) == -.1


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('leave', [False, True])
def test_nearer_return_needs_camera_support_in_its_own_lane_on_a_bend(side, leave):
  owner = SonataApproach()
  for i in range(32):
    sm, now = sample(i)
    if not leave or i >= 21:
      # The farther car is across the line at 95 m. A nearer radar
      # point in our lane still agrees in lateral position and speed.
      model = sm['modelV2']
      camera_x = model.leadsV3[0].x[0]
      for line in (model.position, *model.laneLines):
        line.y = [y + side * 2.9 * (x / camera_x) ** 2 for x, y in zip(line.x, line.y, strict=True)]
      point = sm['radarTracks'].points[0]
      point.yRel = -side * 2.9 * ((point.dRel + RADAR_TO_CAMERA) / camera_x) ** 2
      if i >= 14:  # Matching lateral position once a track could qualify.
        assert abs(point.yRel) < 1.25
    result = step(owner, sm, now)
    if leave and 14 <= i < 21:
      assert result < -.1
    else:
      assert result == -.1
  assert owner.track.votes == 0


@pytest.mark.parametrize('side', [-1., 1.])
def test_camera_leaving_the_lane_clears_votes_before_the_next_return(side):
  owner = fill()
  sm, now = sample(25)
  sm['modelV2'].leadsV3[0].y = [3.4 * side]
  assert step(owner, sm, now) == -.1
  assert owner.track.votes == 0
  for i in range(26, 29):
    assert step(owner, *sample(i)) == -.1
  assert step(owner, *sample(29)) < -.1
  assert step(owner, *sample(30), target=-2.) == -2.


@pytest.mark.parametrize('fused', [True, False])
@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('slope', [0., .045, -.045])
def test_adjacent_even_if_return_is_near_the_car_axis(fused, side, slope):
  owner = SonataApproach()
  for i in range(26):
    y = side * 3.4 - slope * (61. - 6. * i * .05)
    assert step(owner, *sample(i, y=y, slope=slope, braking=fused and i >= 12)) == -.1


@pytest.mark.parametrize('fused', [True, False])
@pytest.mark.parametrize('change', ['gas', 'brake', 'steering', 'blink', 'lane_change', 'can', 'stale', 'invalid', 'gap',
                                    'drive', 'disabled', 'track', 'weak_lanes', 'duplicate', 'lane_width', 'nonfinite', 'opening'])
def test_loss_of_evidence_cancels_in_same_frame(fused, change):
  owner = fill(fused=fused)
  sm, now = sample(25, braking=fused)
  cs = sm['carState']
  lead = sm['radarState'].leadOne if fused else sm['radarTracks'].points[0]
  match change:
    case 'gas':
      cs.gasPressed = True
    case 'brake':
      cs.brakePressed = True
    case 'steering':
      cs.steeringPressed = True
    case 'blink':
      cs.leftBlinker = True
    case 'lane_change':
      sm['modelV2'].meta.laneChangeState = log.LaneChangeState.laneChangeStarting
    case 'can':
      cs.canValid = False
    case 'stale':
      sm.logMonoTime['modelV2'] -= 200_000_000
    case 'invalid':
      sm.valid['radarState'] = False
    case 'gap':
      now += 200_000_000
    case 'track':
      if fused:
        lead.radarTrackId += 1
      else:
        lead.trackId += 1
    case 'weak_lanes':
      sm['modelV2'].laneLineProbs = [.1, .1, .9, .1]
    case 'duplicate':
      sm.logMonoTime['modelV2'] -= 50_000_000
    case 'lane_width':
      sm['modelV2'].laneLines[1].y = [-5.] * 33
    case 'nonfinite':
      lead.dRel = float('nan')
    case 'opening':
      lead.vRel = 2.
  assert step(owner, sm, now, active=change != 'disabled', drive=2 if change == 'drive' else 1) == -.1


def test_established_traffic_and_broken_or_repeated_observations_do_not_rearm():
  owner = SonataApproach()
  for i in range(30):
    sm, now = sample(i, braking=True)
    assert step(owner, sm, now) == -.1
  owner = SonataApproach()
  for i in range(15):
    sm, now = sample(i, braking=i >= 5)
    if i in (7, 10, 13):
      sm['radarState'].leadOne.vLead += 1.
    assert step(owner, sm, now) == -.1


def test_confirmed_braking_cut_in_preserves_stronger_request_and_mpc_ownership():
  owner = SonataApproach()
  for i in range(25):
    sm, now = sample(i, braking=i >= 13)
    result = step(owner, sm, now)
    if i < 16:
      assert result == -.1
    else:
      assert -1.5 <= result < -.1
  assert step(owner, *sample(25, braking=True), target=-3.5) == -3.5
  assert step(owner, *sample(26, braking=True), target=-2.5) == -2.5


def test_planner_keeps_raw_return_out_of_fused_lead_and_respects_brake():
  planners = [LongitudinalPlanner(sonata(), init_v=30.) for _ in range(2)]
  planners[0].sonata_approach = None
  changed = 0
  for i in range(34):
    sm, now = sample(i)
    sm['carState'].brakePressed = i == 33
    for p in planners:
      p.update(sm, now_ns=now, drive_id=1)
    assert not sm['radarState'].leadOne.present and not sm['radarState'].leadTwo.present
    assert not planners[1].output_should_stop
    if planners[1].output_a_target < planners[0].output_a_target - .0001:
      changed += 1
  assert changed > 5
  assert planners[1].sonata_approach.track.frames == 0


@pytest.mark.parametrize('attr,value', [('radarUnavailable', True), ('carFingerprint', 'HYUNDAI_SONATA'),
                                        ('openpilotLongitudinalControl', False)])
def test_other_configurations_leave_the_planner_alone(attr, value):
  cp = sonata()
  setattr(cp, attr, value)
  assert LongitudinalPlanner(cp).sonata_approach is None


@pytest.mark.parametrize('failure', ['long_follow', 'light', 'rolling', 'rapid_native', 'no_match', 'late', 'radar_fault'])
def test_no_extra_braking_without_a_new_hard_braking_primary(failure):
  owner = SonataApproach()
  for i in range(41):
    sm, now = sample(i, braking=i >= 4)
    lead = sm['radarState'].leadOne
    request, previous = -.1, -.1
    if failure == 'long_follow' and i < 28:
      lead.vLead = lead.vLeadK = 24.
    if failure == 'light':
      lead.vRel = -6. - .1 * i
      lead.vLead = lead.vLeadK = 30. + lead.vRel
    if failure == 'rolling':
      # Substantial drop in speed but still plenty of stopping distance.
      lead.dRel = 99. - .15 * i - .0035 * i ** 2
      lead.vRel = -3. - .14 * i
      lead.vLead = lead.vLeadK = 30. + lead.vRel
    if failure == 'rapid_native':
      request = -.27
    if failure == 'no_match':
      lead.radar = False
    if failure == 'late' and i < 12:
      lead.modelProb = .4
    if failure == 'radar_fault':
      sm['radarState'].radarErrors.canError = True
    assert step(owner, sm, now, target=request, previous=previous) == request


def started_response(preview):
  owner = SonataApproach()
  for i in range(17):
    sm, now = sample(i, braking=i >= 13)
    owner.limit(sm, -.1, -.1, now, 1, active=True, preview_accel=preview)
  assert owner.responding
  return owner


def test_alignment_only_reconciles_the_prior_change_cost_and_does_not_count_a_packet_twice():
  owner = started_response(.6)
  sm, now = sample(17, braking=True)
  history = tuple(owner.history)
  reference = np.array([.5, -.7, -.25, .5, .5])
  owner.align_reference(sm, now, 1, -.3, np.array([0., .25, .5, 1., 2.]), reference)
  np.testing.assert_allclose(reference, [.325, -.7, -.2875, .4125, .5])
  once = reference.copy()
  owner.align_reference(sm, now, 1, -.3, np.array([0., .25, .5, 1., 2.]), reference)
  np.testing.assert_array_equal(reference, once)
  assert tuple(owner.history) == history
  assert step(owner, sm, now, target=-3.5) == -3.5
  assert owner.history[-1][0] == sm.logMonoTime['radarState']
  assert not owner.responding


@pytest.mark.parametrize('times', [[0., float('nan')], [0., float('inf')], [-1., 0.], [0.]])
def test_rejected_timing_does_not_modify_or_consume_the_observation(times):
  owner = started_response(.6)
  sm, now = sample(17, braking=True)
  reference = np.array([.5, .5])
  owner.align_reference(sm, now, 1, -.3, np.array(times), reference)
  np.testing.assert_array_equal(reference, [.5, .5])
  owner.align_reference(sm, now, 1, -.3, np.array([0., 2.]), reference)
  np.testing.assert_allclose(reference, [.325, .5])


def test_new_packet_can_reconcile_the_next_solve():
  owner = started_response(.6)
  reference = np.array([.5, .5])
  for i in (17, 18):
    sm, now = sample(i, braking=True)
    owner.align_reference(sm, now, 1, -.3, np.array([0., 2.]), reference)
    step(owner, sm, now, target=-.1, previous=-.3)
  np.testing.assert_allclose(reference, [.15, .5])


@pytest.mark.parametrize('preview', [None, float('nan'), float('inf'), -.6, 0., .25])
def test_positive_forecast_must_exist_at_onset(preview):
  owner = started_response(preview)
  assert not owner.reconcile
  sm, now = sample(17, braking=True)
  owner.limit(sm, -.1, -.1, now, 1, active=True, preview_accel=.9)
  assert owner.responding and not owner.reconcile


@pytest.mark.parametrize('reason', ['lane', 'track', 'absent', 'lost_speed', 'driver', 'brake', 'gas', 'repeat', 'new_drive',
                                     'blinker', 'old_model', 'can_error', 'not_fresh', 'stronger', 'invalid'])
def test_no_reference_change_without_continuing_primary_evidence(reason):
  owner = started_response(.8)
  sm, now = sample(17, braking=True)
  car, lead = sm['carState'], sm['radarState'].leadOne
  if reason == 'lane':
    lead.yRel = 3.4
  elif reason == 'track':
    lead.radarTrackId += 1
  elif reason == 'absent':
    lead.present = False
  elif reason == 'lost_speed':
    lead.vLead += .4
  elif reason == 'driver':
    car.steeringPressed = True
  elif reason == 'brake':
    car.brakePressed = True
  elif reason == 'gas':
    car.gasPressed = True
  elif reason == 'repeat':
    sm.logMonoTime['radarState'] = owner.radar
  elif reason == 'blinker':
    car.rightBlinker = True
  elif reason == 'old_model':
    sm.logMonoTime['modelV2'] = owner.model
  elif reason == 'can_error':
    car.canValid = False
  elif reason == 'not_fresh':
    now += 200_000_000
  reference = np.array([.1, float('nan') if reason == 'invalid' else .5, .8])
  before = reference.copy()
  owner.align_reference(sm, now, 2 if reason == 'new_drive' else 1, -2. if reason == 'stronger' else -.3,
                        np.array([0., .5, 1.]), reference)
  np.testing.assert_array_equal(reference, before)


@pytest.mark.parametrize('offset', [-3.4, 0., 3.4])
def test_mpc_feedback_is_specific_to_the_confirmed_in_lane_cut_in(offset, monkeypatch):
  from openpilot.selfdrive.controls.radard import KalmanParams, Track

  baseline, revised = [LongitudinalPlanner(sonata(), init_v=30.) for _ in range(2)]
  monkeypatch.setattr(baseline.sonata_approach, 'align_reference', lambda *_: None)
  track = Track(7, 35., KalmanParams(.05))
  differences = []
  for i in range(44):
    sm, now = road(i)
    cs = sm['carState']
    cs.vEgo, cs.aEgo, cs.vCruise = 30., 0., 118.8
    sm['selfdriveState'].personality = 'relaxed'
    model = sm['modelV2']
    model.velocity.x = [30.] * 33
    model.action.desiredAcceleration = .6 if 6 <= i < 21 else .05
    t = (i - 21) * .05
    if i == 21:
      track = Track(9, 27., KalmanParams(.05))
    v = 35. if i < 21 else 27. - 3. * t
    d = 90. + .25 * i if i < 21 else 50. - 3. * t - 1.5 * t**2
    track.update(d, 0. if i < 21 else offset, v - 30., v)
    for field, value in track.get_RadarState(.99).items():
      setattr(sm['radarState'].leadOne, field, value)
    for planner in (baseline, revised):
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
    differences.append(revised.output_a_target - baseline.output_a_target)
  if offset:
    np.testing.assert_array_equal(differences, np.zeros(len(differences)))
  else:
    assert min(differences) < -.02
    np.testing.assert_array_equal(differences[:25], np.zeros(25))


@pytest.mark.parametrize('fused', [False, True])
@pytest.mark.parametrize('line', ['path', 'left', 'right'])
@pytest.mark.parametrize('fault', ['fold', 'nan', 'inf'])
def test_ambiguous_range_cannot_confirm_extra_slowing(fused, line, fault):
  owner = SonataApproach()
  for i in range(23):
    sm, now = sample(i, braking=fused and i >= 13)
    result = step(owner, sm, now)
    if i == 22:
      assert result < -.1
  sm, now = sample(23, braking=fused)
  model = sm['modelV2']
  curve = {'path': model.position, 'left': model.laneLines[1], 'right': model.laneLines[2]}[line]
  # The first crossing looks centered. The distance ceases to be a
  # valid lookup key later, while both endpoints still look normal.
  curve.x[28] = {'fold': 35., 'nan': float('nan'), 'inf': float('inf')}[fault]
  curve.y[28] += 5.
  assert step(owner, sm, now) == -.1
  assert step(owner, *sample(24, braking=fused), target=-3.) == -3.
  for i in range(25, 27):
    assert step(owner, *sample(i, braking=fused)) == -.1
  # Only fresh evidence may requalify the helper.
  for i in range(27, 43):
    sm, now = sample(i, braking=fused and i >= 38)
    result = step(owner, sm, now)
  assert result < -.1


def test_stopped_path_beyond_lookup_does_not_invalidate_a_unique_crossing():
  line = NS(x=[float(i) for i in range(27)] + [26.] * 6, y=[float(i) / 2. for i in range(33)])
  assert at_distance(line, 23.5) == 11.75
  assert at_distance(line, 25.) == 12.5
  assert np.isnan(at_distance(line, 26.))
  line.x[29] = 23.5
  assert np.isnan(at_distance(line, 23.5))
