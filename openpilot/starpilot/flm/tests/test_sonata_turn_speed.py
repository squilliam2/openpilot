from itertools import product

import pytest

from openpilot.starpilot.flm.combined_limit import limit_issue
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates
from openpilot.starpilot.flm.offroad_coordinate_policy import coordinate_candidates
from openpilot.starpilot.flm.offroad_stable_bridge import independent_profile_support
from openpilot.starpilot.flm.offroad_surface import (
  ROUTE_MANIFEST_SHA256, ROUTE_NAMES, REVISION, SONATA_CALIBRATION_ROUTE_NAMES, SONATA_TURN_CURVES, SONATA_TURN_NAMES,
  SONATA_TURN_MPH, SONATA_TURN_LIMIT, SONATA_TURN_REVISION, RouteSurfaceEffects, route_values, stop_marker,
  SONATA_STEADY_CURVES, SONATA_STEADY_MPH, SONATA_RESPONSE_REVISION, SONATA_DELAY_NAMES, PREDICTOR_DELAY, timing_weights,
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
  for mask in ({'active': False}, {'override': True}, {'limited': True}):
    assert feedforward(current, 35, demand, jerk, **mask) == .4


def test_speed_curve_carries_highest_value_and_obeys_composed_envelope():
  boost, release = SONATA_TURN_CURVES['entry', 'left'][-1], SONATA_TURN_CURVES['exit', 'left'][-1]
  current = source(ZERO | {boost: SONATA_TURN_LIMIT})
  assert feedforward(current, 90, 1.0, 1.0) == feedforward(current, 105, 1.0, 1.0) > .4
  assert limit_issue(ZERO | {boost: .06, 'ff_gain_left': .21}, controller_mode='sonata') is not None
  assert limit_issue(ZERO | {release: -.06, 'ff_gain_left': .21}, controller_mode='sonata') is not None
  assert limit_issue(ZERO | {release: .06, 'ff_gain_left': -.20}, controller_mode='sonata') is not None
  assert limit_issue(ZERO | {boost: .06}, controller_mode='starpilot') is not None


@pytest.mark.parametrize(('side', 'index'), product(('left', 'right'), range(len(SONATA_STEADY_MPH))))
def test_steady_hold_independent_evidence_and_local_application(side, index):
  mph = SONATA_STEADY_MPH[index]
  name = SONATA_STEADY_CURVES[side][index]
  demand = 1.0 if side == 'left' else -1.0
  def candidate(prefix, bucket):
    votes = [(prefix + str(i), {'bucket': bucket, 'direction': side, 'severity': 1., 'speed_mps': mph * .44704}) for i in range(4)]
    proposal, = coordinate_candidates(votes, ZERO, sonata=True)
    assert proposal['parameter'] == 'stable:' + name
    return proposal
  training = candidate('train', 'understeer')
  assert independent_profile_support(training, candidate('check', 'understeer'), ZERO)
  assert not independent_profile_support(training, candidate('check', 'oversteer'), ZERO)
  tuned = source(training['values'])
  assert tuned.revision == SONATA_RESPONSE_REVISION
  value = feedforward(tuned, mph, demand, 0.)
  assert value > .4
  adjacent = SONATA_STEADY_MPH[index - 1 if index else 1]
  assert feedforward(tuned, (mph + adjacent) / 2, demand, 0.) == pytest.approx((value + .4) / 2)
  assert feedforward(tuned, adjacent, demand, 0.) == .4
  for target, jerk in ((-demand, 0.), (demand * .35, 0.), (demand, .18), (demand, -.18)):
    assert feedforward(tuned, mph, target, jerk) == .4
  for mask in ({'active': False}, {'override': True}, {'limited': True}):
    assert feedforward(tuned, mph, demand, 0., **mask) == .4
  assert limit_issue(ZERO | {name: .06, 'ff_gain_' + side: .21}, controller_mode='sonata') is not None


def test_global_fallbacks_and_disjoint_timing_ranges():
  from openpilot.starpilot.flm.offroad_worker import _superseded_sonata_settings
  blocked = _superseded_sonata_settings([SONATA_STEADY_CURVES['left'][2], SONATA_DELAY_NAMES[0]])
  assert {'ff_gain_left', PREDICTOR_DELAY} <= blocked and 'ff_gain_right' not in blocked
  assert not {'ff_gain_left', PREDICTOR_DELAY} & _superseded_sonata_settings([])
  assert timing_weights(20 * .44704) == (1., 0.)
  assert timing_weights(1 * .44704) == timing_weights(5 * .44704) == timing_weights(8.5 * .44704) == (0., 0.)
  assert timing_weights(35 * .44704) == (0., 1.)
  for i in range(1101):
    delay, lead = timing_weights(i * .1 * .44704)
    assert 0 <= delay <= 1 and 0 <= lead <= 1 and delay * lead == 0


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
