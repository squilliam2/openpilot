from itertools import product
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm.combined_limit import limit_issue
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates
from openpilot.starpilot.flm.offroad_coordinate_policy import coordinate_candidates
from openpilot.starpilot.flm.offroad_surface import (
  BASE_ROUTE_NAMES, ROUTE_NAMES, ROUTE_MANIFEST_SHA256, REVISION, SONATA_CENTER_MPH,
  SONATA_CENTER_NAMES, SONATA_REVISION, SONATA_SPEED_ROUTE_NAMES, SONATA_CALIBRATION_REVISION,
  PREDICTOR_DELAY, SONATA_CALIBRATION_ROUTE_NAMES, SONATA_TURN_REVISION, SONATA_TURN_NAMES, RouteSurfaceEffects, route_values,
  ROLL_GAIN, SONATA_EXTENSION_REVISION, SONATA_TURN_ROUTE_NAMES, SONATA_EXTENSION_ROUTE_NAMES, SONATA_RESPONSE_REVISION,
  SONATA_RESPONSE_NAMES,
)
from openpilot.starpilot.flm.route_recording import BASES, decode_configuration, encode
from openpilot.starpilot.flm.tests.test_combined_limit import OWNER_TUNE
from openpilot.starpilot.flm.torque_stages import StageFrame


def surface(values, mode='sonata'):
  return RouteSurfaceEffects({'ff_gain_left': values['ff_gain_left']}, 'a' * 64, accumulated=values, controller_mode=mode)


def test_existing_sonata_export_has_identical_math_with_neutral_speed_offsets():
  old_values = {name: OWNER_TUNE[name] for name in BASE_ROUTE_NAMES}
  doc = {'context': ['a' * 64, 'sonata', ROUTE_MANIFEST_SHA256], 'values': old_values, 'automatic': []}
  restored = ManualCoordinates.from_document(doc)
  assert restored.document() == doc
  extended = route_values(dict(restored.values))
  assert all(extended[name] == 0 for name in ROUTE_NAMES[len(BASE_ROUTE_NAMES):])
  old, new = surface(old_values), surface(extended)
  assert old.revision == new.revision == REVISION
  assert old.full_profile_sha256 == new.full_profile_sha256
  for tick, (speed, demand, jerk) in enumerate(product(range(91), (-3.0, -.15, 0.0, .15, 3.0), (-3.0, 0.0, 3.0)), 1):
    frame = StageFrame(speed, demand, jerk, .4, .2, True, False, False)
    old.begin_frame(tick)
    new.begin_frame(tick)
    assert old.selected_stage(frame, original_anchor=old.original_effect_anchor) == new.selected_stage(frame, original_anchor=new.original_effect_anchor)


def test_sonata_speed_offsets_blend_only_at_their_speeds_and_respect_stage_limits():
  previous = dict.fromkeys(ROUTE_NAMES, 0.0)
  config = previous | {'center_response_65_mph': .06, 'friction_threshold_90_mph': .08}
  selected = surface(config)
  assert selected.revision == SONATA_REVISION
  assert 'require the Sonata controller' in limit_issue(config, controller_mode='starpilot')
  assert limit_issue(config | {'ff_gain_left': .24}, controller_mode='sonata') is not None
  assert limit_issue(config | {'friction_threshold_highway': .2}, controller_mode='sonata') is not None
  def stage(tick, mph, demand):
    selected.begin_frame(tick)
    return selected.selected_stage(StageFrame(mph * .44704, demand, .1, .4, .2, True, False, False),
                                   original_anchor=selected.original_effect_anchor)

  assert stage(1, 65, .08) == pytest.approx((.424, .2))
  assert stage(2, 60, .08) == pytest.approx((.412, .2))
  assert stage(3, 65, .5) == pytest.approx((.4, .2))
  assert stage(4, 90, .08) == pytest.approx((.4, .216))
  assert stage(5, 105, .08) == stage(6, 90, .08)


@pytest.mark.parametrize('revision', [REVISION, SONATA_REVISION, SONATA_CALIBRATION_REVISION, SONATA_TURN_REVISION,
                                      SONATA_EXTENSION_REVISION, SONATA_RESPONSE_REVISION])
def test_named_recording_preserves_old_and_new_speed_coordinates(revision):
  values = dict.fromkeys(ROUTE_NAMES, 0.0)
  if revision == SONATA_REVISION:
    values['center_response_1_mph'] = .04
    values['friction_threshold_90_mph'] = -.03
  elif revision == SONATA_CALIBRATION_REVISION:
    values[PREDICTOR_DELAY] = .04
  elif revision == SONATA_TURN_REVISION:
    values[SONATA_TURN_NAMES[-1]] = -.035
  elif revision == SONATA_EXTENSION_REVISION:
    values[ROLL_GAIN] = .05
  elif revision == SONATA_RESPONSE_REVISION:
    values[SONATA_RESPONSE_NAMES[0]] = .03
    values[SONATA_RESPONSE_NAMES[-1]] = -.05
  coordinates = tuple(values.items())
  evidence = SimpleNamespace(route_effect_revision=revision, stage_schema_revision=BASES[0] + '@' + revision + '+configured-v1',
                             route_applied_coordinates=coordinates, route_configuration_scope='a' * 64, stage_values=(),
                             live_applied_coordinates=(), effect_trace=None, route_configured_coordinates=coordinates, replay_inputs=())
  wire = encode(evidence)
  names = {REVISION: BASE_ROUTE_NAMES, SONATA_REVISION: SONATA_SPEED_ROUTE_NAMES, SONATA_CALIBRATION_REVISION: SONATA_CALIBRATION_ROUTE_NAMES,
           SONATA_TURN_REVISION: SONATA_TURN_ROUTE_NAMES, SONATA_EXTENSION_REVISION: SONATA_EXTENSION_ROUTE_NAMES,
           SONATA_RESPONSE_REVISION: ROUTE_NAMES}[revision]
  assert len(wire) == 8 + 2 * len(names)
  assert decode_configuration(evidence.stage_schema_revision, wire) == ((), coordinates, revision, 'a' * 64, coordinates)


@pytest.mark.parametrize('mph, name', zip(SONATA_CENTER_MPH, SONATA_CENTER_NAMES, strict=True))
def test_near_center_findings_use_local_speed_and_independent_window_votes(mph, name):
  original = dict.fromkeys(ROUTE_NAMES, 0.0)
  def observation(bucket, speed):
    return {'bucket': bucket, 'direction': 'center', 'severity': .8, 'speed_mps': speed * .44704}

  rows = [(f'window-{i}', observation('center_wander', mph)) for i in range(3)]
  def find(evidence):
    return [row for row in coordinate_candidates(evidence, original, sonata=True)
            if row['parameter'].removeprefix('stable:') in SONATA_CENTER_NAMES]

  found = find(rows)
  assert len(found) == 1 and found[0]['parameter'] == 'stable:' + name and found[0]['values'][name] > 0
  assert find([rows[0]] * 4) == []
  assert find([*rows, ('opposed', observation('center_chatter', mph))]) == []
