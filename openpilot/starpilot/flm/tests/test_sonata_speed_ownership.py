"""On the Sonata one learner owns each effect (owner, Dec 11: "verify that any new tuners ... would not interfere").

The by-speed turn entry and curve exit points (and center response by speed) replaced the older single-value
tuners that moved the same feedforward at every speed. A symptom now votes only the by-speed point, so two
learners never push the same correction twice; saved values of the older settings stay in use, unchanged.
"""
from dataclasses import replace

import pytest

from openpilot.starpilot.flm.offroad_coordinate_policy import SONATA_SPEED_OWNED, _symptom_steps
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, SONATA_CENTER_NAMES, SONATA_TURN_CURVES
from openpilot.starpilot.flm.offroad_worker import recent_findings
from openpilot.starpilot.flm.tests.test_combined_limit import ZERO
from openpilot.starpilot.flm.tests.test_dropped_findings import drive, review  # noqa: F401  (pytest fixture)
from openpilot.starpilot.flm.tests.test_offroad_coordinate_policy import scope

PREVIOUS = ZERO | {'curvy_turn_in_trim_left': .05, 'curvy_turn_in_trim_right': .05,
                   'curvy_unwind_floor_relief_left': .05, 'curvy_unwind_floor_relief_right': .05}
SYMPTOMS = [(bucket, side, speed) for bucket in ('late_turn_in', 'early_turn_in', 'low_speed_unwillingness', 'unwind_too_slow',
                                                 'unwind_too_fast', 'center_chatter', 'center_wander')
            for side in ('left', 'right') for speed in (2.0, 9.0, 15.0, 24.0, 31.0)]


def steps(bucket, side, speed, *, sonata):
  return _symptom_steps({'bucket': bucket, 'direction': 'center' if bucket.startswith('center') else side,
                         'severity': 1.0, 'speed_mps': speed}, PREVIOUS, sonata=sonata)


def test_every_owned_name_is_a_route_setting():
  assert SONATA_SPEED_OWNED <= set(ROUTE_NAMES)


@pytest.mark.parametrize('bucket,side,speed', SYMPTOMS)
def test_a_sonata_symptom_votes_the_speed_point_and_never_the_older_duplicate(bucket, side, speed):
  sonata = steps(bucket, side, speed, sonata=True)
  assert sonata, 'every symptom still corrects something'
  assert not set(sonata) & SONATA_SPEED_OWNED
  if bucket.endswith('turn_in') or bucket == 'low_speed_unwillingness':
    assert set(sonata) & set(SONATA_TURN_CURVES['entry', side])
  elif bucket.startswith('unwind'):
    assert set(sonata) & set(SONATA_TURN_CURVES['exit', side])
  else:
    assert set(sonata) & set(SONATA_CENTER_NAMES)


@pytest.mark.parametrize('bucket,side,speed', SYMPTOMS)
def test_other_controllers_keep_every_older_tuner(bucket, side, speed):
  everything = steps(bucket, side, speed, sonata=False)
  if bucket.endswith('turn_in') or bucket == 'low_speed_unwillingness':
    assert 'turn_in_boost_' + side in everything and 'curvy_turn_in_trim_' + side in everything
  elif bucket.startswith('unwind'):
    assert 'unwind_taper_' + side in everything and 'curvy_unwind_floor_relief_' + side in everything
  else:
    assert 'highway_center_taper_max' in everything or 'center_taper_max' in everything


def test_the_symptom_still_moves_the_same_direction_on_the_speed_point():
  entry = steps('late_turn_in', 'left', 9.0, sonata=True)
  assert entry['sonata_entry_left_20_mph'] > 0 and entry['turn_in_threshold_reduction_left'] > 0
  assert steps('early_turn_in', 'left', 9.0, sonata=True)['sonata_entry_left_20_mph'] < 0
  assert steps('unwind_too_slow', 'right', 31.0, sonata=True)['sonata_exit_right_65_mph'] > 0


def sonata_drive(review, number, rows):
  value = drive(review, number, rows)
  document = review.cache.get(value['assessment_sha256'])
  document['assessment']['current_scope'] = replace(scope(), controller_mode='sonata').document()
  value['assessment_sha256'] = review.cache.put(document)
  return value


def test_an_older_sonata_finding_for_a_retired_tuner_is_withdrawn_with_its_reason(review):  # noqa: F811
  rows = [('turn_in_boost_left', .07, 'recorded_provisional_suggestion'),
          ('sonata_entry_left_20_mph', .005, 'recorded_provisional_suggestion')]
  first = sonata_drive(review, 5, rows)
  five = recent_findings(review.cache, [first], first)
  latest = sonata_drive(review, 6, rows)
  result = recent_findings(review.cache, [latest, five], latest)
  assert [row['parameter'] for row in result['recommendations']] == ['sonata_entry_left_20_mph']
  assert ['turn_in_boost_left', 'replaced_by_speed_setting', 0, 0] in [row[:4] for row in result['dropped_findings']]


def test_the_same_finding_on_another_controller_is_still_offered(review):  # noqa: F811
  rows = [('turn_in_boost_left', .07, 'recorded_provisional_suggestion')]
  first = drive(review, 5, rows)
  five = recent_findings(review.cache, [first], first)
  latest = drive(review, 6, rows)
  result = recent_findings(review.cache, [latest, five], latest)
  assert [row['parameter'] for row in result['recommendations']] == ['turn_in_boost_left']
  assert not any(row[1] == 'replaced_by_speed_setting' for row in result['dropped_findings'])
