"""Coupled offsets: a recommended change carries the offset that cancels its known side effect (Sonata only)."""
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm import offroad_coordinate_policy as policy
from openpilot.starpilot.flm.offroad_coordinate_policy import coordinate_candidates, offsets_for, recorded_observation
from openpilot.starpilot.flm.offroad_stable_bridge import independent_profile_support
from openpilot.starpilot.flm.tests.test_offroad_backend import values

TABLE = {'ff_gain_right': {'+': ('highway_center_taper_max', 0.5), '-': ('friction_threshold_highway', -0.5)}}


def understeer_right(n=3, speed=30.0):
  observed = recorded_observation('understeer', 'right', 0.25, speed)
  return [(str(i), observed) for i in range(n)]


def test_offset_rides_with_the_primary_change():
  (candidate,) = coordinate_candidates(understeer_right(), values(), offsets=TABLE)
  step = candidate['delta']
  assert candidate['parameter'] == 'stable:ff_gain_right' and step > 0
  assert candidate['offsets'] == {'highway_center_taper_max': pytest.approx(0.5 * step)}
  assert candidate['values']['highway_center_taper_max'] == pytest.approx(0.5 * step)
  changed = {k for k, v in candidate['values'].items() if v != values()[k]}
  assert changed == {'ff_gain_right', 'highway_center_taper_max'}


def test_without_a_table_nothing_extra_changes():
  (candidate,) = coordinate_candidates(understeer_right(), values())
  assert 'offsets' not in candidate
  assert {k for k, v in candidate['values'].items() if v != values()[k]} == {'ff_gain_right'}


def test_independent_drive_supports_the_bundle_when_it_supports_the_primary():
  (training,) = coordinate_candidates(understeer_right(), values(), offsets=TABLE)
  (heldout,) = coordinate_candidates(understeer_right(5), values(), offsets=TABLE)
  assert independent_profile_support(training, heldout, values())
  (unbundled,) = coordinate_candidates(understeer_right(5), values())
  assert not independent_profile_support(training, unbundled, values())  # an offset is never applied unchecked


def test_own_evidence_on_the_offset_coordinate_wins():
  chatter = recorded_observation('center_chatter', 'center', 1.0, 30.0)
  observations = understeer_right() + [(str(i), chatter) for i in range(3, 6)]
  candidates = {c['parameter']: c for c in coordinate_candidates(observations, values(), offsets=TABLE)}
  assert 'offsets' not in candidates['stable:ff_gain_right']


def test_offsets_respect_coordinate_floors():
  table = {'ff_gain_right': {'+': ('highway_center_taper_max', -0.5)}}  # would push a 0-floored coordinate below 0
  (candidate,) = coordinate_candidates(understeer_right(), values(), offsets=table)
  assert 'offsets' not in candidate and candidate['values']['highway_center_taper_max'] == 0


def test_offsets_only_for_the_controller_they_were_derived_for():
  assert offsets_for(SimpleNamespace(controller_mode='sonata')) is policy.SONATA_OFFSETS
  assert offsets_for(SimpleNamespace(controller_mode='starpilot')) is None
  assert offsets_for(None) is None


def test_sonata_offset_table_is_well_formed():
  from openpilot.starpilot.flm.offroad_surface import NAMES as ROUTE_NAMES, route_bounds
  assert policy.SONATA_OFFSETS
  for name, rules in policy.SONATA_OFFSETS.items():
    assert name in ROUTE_NAMES and set(rules) <= {'+', '-'}
    for other, ratio in rules.values():
      assert other in ROUTE_NAMES and other != name and -1.0 <= ratio <= 1.0 and ratio != 0
      low, _ = route_bounds(other)
      assert low < 0 or ratio > 0, 'a negative offset on a 0-floored coordinate could never apply from a fresh chain'


def test_sonata_table_applies_to_a_real_right_oversteer_finding():
  observed = recorded_observation('oversteer', 'right', 0.25, 20.0)
  (candidate,) = coordinate_candidates([(str(i), observed) for i in range(3)], values(), offsets=policy.SONATA_OFFSETS)
  assert candidate['parameter'] == 'stable:ff_gain_right' and candidate['delta'] < 0
  # Lowering right feedforward pairs with LOWERING left turn-in boost (the study's absolute direction).
  assert candidate['offsets'] == {'turn_in_boost_left': pytest.approx(-abs(candidate['delta']))}


def test_left_understeer_finding_pairs_with_less_left_turn_in():
  observed = recorded_observation('understeer', 'left', 0.25, 20.0)
  (candidate,) = coordinate_candidates([(str(i), observed) for i in range(3)], values(), offsets=policy.SONATA_OFFSETS)
  assert candidate['parameter'] == 'stable:ff_gain_left' and candidate['delta'] > 0
  assert candidate['offsets'] == {'turn_in_boost_left': pytest.approx(-candidate['delta'])}


def test_sonata_speed_ownership_also_applies_to_secondary_offsets():
  observed = recorded_observation('understeer', 'left', 0.25, 20.0)
  previous = values()
  (candidate,) = coordinate_candidates([(str(index), observed) for index in range(4)], previous,
                                       offsets=policy.SONATA_OFFSETS, sonata=True)
  assert candidate['delta'] > 0 and 'offsets' not in candidate
  assert candidate['values']['turn_in_boost_left'] == previous['turn_in_boost_left']
