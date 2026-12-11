from itertools import product

import pytest

from openpilot.starpilot.flm.combined_limit import limit_issue
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates
from openpilot.starpilot.flm.offroad_coordinate_policy import coordinate_candidates
from openpilot.starpilot.flm.offroad_stable_bridge import independent_profile_support
from openpilot.starpilot.flm.offroad_surface import (
  ROUTE_MANIFEST_SHA256, ROUTE_NAMES, REVISION, SONATA_CALIBRATION_ROUTE_NAMES, SONATA_TURN_CURVES, SONATA_TURN_NAMES,
  SONATA_TURN_MPH, SONATA_TURN_LIMIT, SONATA_TURN_REVISION, RouteSurfaceEffects, route_values, stop_marker,
)
from openpilot.starpilot.flm.tests.test_combined_limit import OWNER_TUNE
from openpilot.starpilot.flm.torque_stages import StageFrame


ZERO = dict.fromkeys(ROUTE_NAMES, 0.0)


def source(values):
  return RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode='sonata')


def feedforward(surface, mph, demand, jerk, *, active=True, override=False, limited=False):
  surface.begin_frame(surface.frame_ns + 1)
  return surface.selected_stage(
    StageFrame(mph * .44704, demand, jerk, .4, .2, active, override, limited), original_anchor=surface.original_effect_anchor,
  )[0]


@pytest.mark.parametrize(('phase', 'side'), SONATA_TURN_CURVES)
def test_local_effect_blends_and_respects_steering_phase_and_frame_masks(phase, side):
  name = SONATA_TURN_CURVES[phase, side][4]  # 35 mph
  current = source(ZERO | {name: .04})
  assert current.revision == SONATA_TURN_REVISION
  demand = 1.0 if side == 'left' else -1.0
  jerk = demand * (1.0 if phase == 'entry' else -1.0)
  command = feedforward(current, 35, demand, jerk)
  assert command == pytest.approx(.416 if phase == 'entry' else .384, abs=.001)
  assert feedforward(current, 42.5, demand, jerk) == pytest.approx((command + .4) / 2)
  for mph, target, rate in ((20, demand, jerk), (50, demand, jerk), (35, demand, -jerk),
                            (35, -demand, -jerk), (35, demand, 0.0), (35, 0.0, jerk)):
    assert feedforward(current, mph, target, rate) == .4
  for mask in (dict(active=False), dict(override=True), dict(limited=True)):
    assert feedforward(current, 35, demand, jerk, **mask) == .4


def test_speed_curve_carries_highest_value_and_obeys_composed_envelope():
  boost, release = SONATA_TURN_CURVES['entry', 'left'][-1], SONATA_TURN_CURVES['exit', 'left'][-1]
  current = source(ZERO | {boost: SONATA_TURN_LIMIT})
  assert feedforward(current, 90, 1.0, 1.0) == feedforward(current, 105, 1.0, 1.0) > .4
  assert limit_issue(ZERO | {boost: .06, 'ff_gain_left': .21}, controller_mode='sonata') is not None
  assert limit_issue(ZERO | {release: -.06, 'ff_gain_left': .21}, controller_mode='sonata') is not None
  assert limit_issue(ZERO | {release: .06, 'ff_gain_left': -.20}, controller_mode='sonata') is not None
  assert limit_issue(ZERO | {boost: .06}, controller_mode='starpilot') is not None


def test_existing_calibration_document_and_stop_marker_keep_identity():
  old = {name: OWNER_TUNE.get(name, 0.0) for name in SONATA_CALIBRATION_ROUTE_NAMES}
  old['sonata_predictor_delay'] = .03
  doc = {'context': ['a' * 64, 'sonata', ROUTE_MANIFEST_SHA256], 'values': old, 'automatic': ['sonata_predictor_delay']}
  existing = ManualCoordinates.from_document(doc)
  expanded = route_values(old)
  assert existing.document() == doc
  assert all(expanded[name] == 0.0 for name in SONATA_TURN_NAMES)
  assert source(old).full_profile_sha256 == source(expanded).full_profile_sha256
  assert source(ZERO).revision == REVISION
  reason = 'gross_tracking_or_oscillation_worse'
  assert stop_marker('a' * 64, old, reason) == stop_marker('a' * 64, expanded, reason)
  assert stop_marker('a' * 64, old, reason) != stop_marker('a' * 64, expanded | {SONATA_TURN_NAMES[0]: .01}, reason)


@pytest.mark.parametrize(('phase', 'side', 'index'), product(('entry', 'exit'), ('left', 'right'), range(len(SONATA_TURN_MPH))))
def test_two_independent_sets_vote_only_for_the_matching_speed_side_and_phase(phase, side, index):
  name = SONATA_TURN_CURVES[phase, side][index]
  positive, negative = ('late_turn_in', 'early_turn_in') if phase == 'entry' else ('unwind_too_slow', 'unwind_too_fast')

  def evidence(bucket, prefix):
    return [(prefix + str(i), {'bucket': bucket, 'direction': side, 'severity': 1., 'speed_mps': SONATA_TURN_MPH[index] * .44704})
            for i in range(4)]

  def turn_candidates(windows, *, sonata=True):
    return [candidate for candidate in coordinate_candidates(windows, ZERO, sonata=sonata)
            if candidate['parameter'].removeprefix('stable:') in SONATA_TURN_NAMES]

  train, = turn_candidates(evidence(positive, 'train'))
  check, = turn_candidates(evidence(positive, 'check'))
  opposite, = turn_candidates(evidence(negative, 'opposite'))
  assert train['parameter'] == 'stable:' + name and train['values'][name] > 0.0
  assert opposite['values'][name] < 0.0
  assert independent_profile_support(train, check, ZERO)
  assert not independent_profile_support(train, opposite, ZERO)
  assert not turn_candidates([*evidence(positive, 'train'), *evidence(negative, 'opposite')])
  assert not turn_candidates(evidence(positive, 'train'), sonata=False)
