from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, T_IDXS
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.starpilot.longitudinal.sonata_fcw import MeasuredLeadWarning
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import cut_in, sonata
from openpilot.starpilot.longitudinal.tests.test_sonata_repeated_coast import scene


def encounter(i, gap=10., track=7):
  sm, now = scene(i + 20)
  sm.all_checks = lambda *args: True
  sm['carState'].vEgo = 24.
  sm['carState'].aEgo = 0.
  lead = sm['radarState'].leadOne
  cut_in(sm, gap, -10., track)
  lead.vLead = lead.vLeadK = 14.
  sm['radarState'].mdMonoTime = sm.logMonoTime['modelV2'] - 50_000_000
  point = sm['radarTracks'].points[0]
  point.trackId, point.dRel, point.vRel = track, gap, -10.
  model = sm['modelV2']
  model.velocity.x = [24.] * 33
  vision = model.leadsV3[0]
  vision.prob, vision.x, vision.v = .99, [gap + RADAR_TO_CAMERA], [14.]
  return sm, now


@pytest.fixture
def projection():
  # A solver that would just miss the padded obstacle, well past the real car.
  mpc = LongitudinalMpc()
  mpc.set_cur_state(24., 0.)
  mpc.x_sol[:, 0] = 14. * T_IDXS + np.minimum(26., 10. * T_IDXS)
  return mpc


@pytest.mark.parametrize('gap', [10., 22.])
def test_alert_for_measured_range_without_moving_the_solver_obstacle(projection, gap):
  warning = MeasuredLeadWarning()
  sm, _ = encounter(0, gap)
  lead = sm['radarState'].leadOne
  padded = projection.process_lead(lead)
  assert padded[0, 0] > 26. > gap
  assert min(padded[:, 0] - projection.x_sol[:, 0]) > .25
  before = projection.x_sol.copy()
  for i in range(3):
    sm, now = encounter(i, gap - .5 * i)
    assert warning.update(sm, projection, 1, now) == (i == 2)
  np.testing.assert_array_equal(before, projection.x_sol)
  assert projection.crash_cnt == 0.


@pytest.mark.parametrize('bad', ['noRadar', 'unmatched', 'ambiguous', 'stale', 'heldJetlink', 'noCamera', 'failed', 'blind',
                                 'invalid', 'badMotion', 'outsidePath', 'badDistance', 'newTrack', 'newDrive', 'longGap'])
def test_unconfirmed_cannot_inherit_or_raise_warning(projection, bad):
  warning = MeasuredLeadWarning()
  for i in range(2):
    sm, now = encounter(i, 11. - .5 * i)
    assert not warning.update(sm, projection, 1, now)
  assert warning.count == 2
  sm, now = encounter(6 if bad == 'longGap' else 2, track=8 if bad == 'newTrack' else 7)
  if bad == 'noRadar':
    sm['radarState'].leadOne.radar = False
  if bad == 'unmatched':
    sm['radarTracks'].points[0].trackId = 44
  if bad == 'ambiguous':
    sm['radarTracks'].points *= 2
  if bad == 'heldJetlink':
    sm['modelV2'].big = True
  if bad == 'stale':
    sm['radarState'].mdMonoTime = now - 250_000_000
  if bad == 'noCamera':
    sm['modelV2'].leadsV3[0].prob = .5
  if bad == 'failed':
    projection.solution_status = 1
  if bad == 'blind':
    sm['modelV2'].leadsV3[0].x = []
  if bad == 'invalid':
    sm.valid['radarTracks'] = False
  if bad == 'badMotion':
    sm['radarState'].leadOne.vLead = 40.
  if bad == 'outsidePath':
    sm['radarState'].leadOne.yRel = 2.
  if bad == 'badDistance':
    sm['radarTracks'].points[0].dRel = float('nan')
  assert not warning.update(sm, projection, 2 if bad == 'newDrive' else 1, now)
  assert warning.count <= 1


def test_reused_scan_does_not_count_twice(projection):
  warning = MeasuredLeadWarning()
  sm, now = encounter(0)
  assert not warning.update(sm, projection, 1, now)
  first = sm.logMonoTime['radarTracks']
  sm, now = encounter(1)
  sm.logMonoTime['radarTracks'] = first
  assert not warning.update(sm, projection, 1, now)
  assert warning.count == 1
  for i in (2, 3):
    sm, now = encounter(i, 10. - .5 * i)
    assert warning.update(sm, projection, 1, now) == (i == 3)
  assert not warning.update(sm, projection, 1, now + 200_000_000)


@pytest.mark.parametrize('gap,trajectory', [(40., 24.), (10., 14.)])
def test_unclipped_or_safe_path_stays_native(projection, gap, trajectory):
  warning = MeasuredLeadWarning()
  projection.x_sol[:, 0] = trajectory * T_IDXS
  for i in range(4):
    sm, now = encounter(i, gap)
    assert not warning.update(sm, projection, 1, now)


@pytest.mark.parametrize('native,extra', [(False, False), (False, True), (True, False), (True, True)])
def test_warning_is_additive_on_published_plan(native, extra):
  planner = LongitudinalPlanner(sonata(), init_v=24.)
  sm, now = encounter(0)
  planner.update(sm, now_ns=now, drive_id=1)
  planner.fcw, planner.measured_fcw = native, extra
  sent = {}
  planner.publish(sm, SimpleNamespace(send=lambda name, msg: sent.update({name: msg})))
  plan = sent['longitudinalPlan'].longitudinalPlan
  assert plan.fcw == (native or extra)
  assert planner.fcw == native
  assert plan.aTarget == pytest.approx(planner.output_a_target)


def test_no_measured_check_on_radarless_car():
  cp = sonata()
  cp.radarUnavailable = True
  assert LongitudinalPlanner(cp).measured_warning is None


def test_held_remote_prediction_cannot_confirm_or_bridge_local_evidence(projection):
  warning = MeasuredLeadWarning()
  for i in range(8):
    gap = 10. - .5 * i
    sm, now = encounter(i, gap)
    if 2 <= i <= 4:
      sm['modelV2'].big = True
      sm['modelV2'].leadsV3[0].x = [9. + RADAR_TO_CAMERA]
    assert warning.update(sm, projection, 1, now) == (i == 7)


@pytest.mark.parametrize('fault', ['slot', 'bearing', 'frame', 'jump'])
def test_advancing_envelopes_cannot_confirm_stalled_or_discontinuous_evidence(projection, fault):
  warning = MeasuredLeadWarning()
  for i in range(3):
    gap = 10. if fault in ('slot', 'bearing') else 10. - .5 * i
    sm, now = encounter(i, 6. if fault == 'jump' and i == 2 else gap)
    if fault == 'slot':
      sm['modelV2'].leadsV3[0].x = [10. - .5 * i + RADAR_TO_CAMERA]
    if fault == 'bearing':
      sm['radarTracks'].points[0].yRel = .02 * i
    if fault == 'frame':
      sm['modelV2'].timestampEof = 1
    assert not warning.update(sm, projection, 1, now)
  assert warning.count <= 1


def test_old_slot_does_not_keep_alert_alive(projection):
  warning = MeasuredLeadWarning()
  for i in range(6):
    sm, now = encounter(i, max(9., 10. - .5 * i))
    assert warning.update(sm, projection, 1, now) == (2 <= i <= 3)
