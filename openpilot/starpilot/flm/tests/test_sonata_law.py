"""Separate original Sonata observations for parked review from evidence for automatic trials."""
from dataclasses import replace
from pathlib import Path
from shutil import copyfile
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.flm import offroad_worker as worker, sonata_law
from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory
from openpilot.starpilot.flm.offroad_store import RouteScope
from openpilot.starpilot.flm.offroad_surface import REVISION, ROUTE_NAMES
from openpilot.starpilot.flm.runtime_adapter_registry import ControllerDescriptor, baseline_revision, car_params_digest, selected_descriptor

LATERAL = Path(sonata_law.__file__).resolve().parents[1] / 'lateral'
SOFTWARE = 'selected-steering-compatibility-v1:'
ZERO = dict.fromkeys(ROUTE_NAMES, 0.)


def sonata():
  return interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()


@pytest.mark.parametrize('mode,named', [('standard', False), ('starpilot', False), ('sonata', True)])
def test_only_the_sonata_controller_names_its_law_in_the_log(mode, named):
  cp = sonata()
  controller, _ = SelectedControllerFactory(cp, mode).create()
  revision = selected_descriptor(cp, interfaces[CAR.HYUNDAI_SONATA_HYBRID](cp), controller).controller_revision
  assert sonata_law.recorded_law(revision) == (sonata_law.current_law() if named else '')
  assert len(sonata_law.recorded_law(revision)) == (16 if named else 0)
  assert len(revision) <= 128  # full_surface_profile's bound; the log and the route scope allow 192


def test_the_name_follows_the_sonata_steering_files_only(tmp_path):
  def name():
    sonata_law.current_law.cache_clear()
    return sonata_law.current_law(tmp_path)

  try:
    for path in LATERAL.glob('*.py'):
      copyfile(path, tmp_path / path.name)
    first = name()
    for other in ('sonata_hybrid_shaping.py', 'controller_selection.py'):  # StarPilot's controller; code for every car
      (tmp_path / other).write_text('changed = 1\n')
    assert name() == first
    seen = {first}
    for changed in ('sonata_shaping.py', 'sonata_policy.py', 'sonata_lane_damping_test_only.py'):
      (tmp_path / changed).write_text('changed = 1\n')
      seen.add(name())
    assert len(seen) == 4
  finally:
    sonata_law.current_law.cache_clear()


@pytest.mark.parametrize('recorded,counts', [('b' * 64 + ':sonata-' + '1' * 16, True), ('b' * 64 + ':sonata-' + '2' * 16, False), ('b' * 64, False)])
def test_same_numbers_under_another_law_are_not_the_same_steering(recorded, counts):
  # The damping and the shaping constants are not part of the numeric baseline, so the numbers alone cannot tell.
  cp = sonata()
  numeric = (1., 2.45, .01, .08, 0., -1., 1., 1., .15)
  now = SOFTWARE + 'a' * 64 + ':sonata-' + '1' * 16
  descriptor = ControllerDescriptor('torque', 'sonata', 'policy', now, 'stage', car_params_digest(cp), 'conversion', True)
  scope = RouteScope(descriptor.cp_sha256, now, baseline_revision(descriptor, numeric), 'b' * 64, '0', 'sonata', 'torque')
  before = replace(descriptor, controller_revision=SOFTWARE + recorded)
  old = replace(scope, controller_revision=before.controller_revision, baseline_revision=baseline_revision(before, numeric))
  metadata = {'controller_mode': 'sonata', 'controller_revision': before.controller_revision, 'baseline_values': numeric, 'cp_sha256': scope.cp_sha256,
              'route_scope': old.key(), 'route_revision': REVISION, 'baseline_revision': old.baseline_revision, 'domain': 'lateral_acceleration'}
  with (patch.object(worker, '_current_configuration', return_value=(scope, descriptor, numeric)),
        patch('openpilot.starpilot.flm.manual_coordinates.selected_manual', return_value=None)):
    assert (worker.recorded_source_contract(cp, metadata, scope, None) is not None) == counts


@pytest.mark.parametrize('mode', ['sonata', 'starpilot'])
@pytest.mark.parametrize('recorded,same', [('b' * 64 + ':sonata-' + '1' * 16, True), ('b' * 64 + ':sonata-' + '2' * 16, False), ('b' * 64, False)])
def test_suggestions_come_from_the_present_law_only(mode, recorded, same):
  scope = RouteScope('c' * 64, SOFTWARE + 'a' * 64 + (':sonata-' + '1' * 16 if mode == 'sonata' else ''), 'a' * 64, 'b' * 64, '0', mode, 'torque')
  cohorts = [{'proposal': {'values': dict(ZERO, center_taper_max=.005)}, 'whole_windows': 8}]
  shown = 1 if same or mode != 'sonata' else 0
  fitted = {'original_metadata': {'route_values': tuple(ZERO.items()), 'route_revision': REVISION, 'controller_revision': SOFTWARE + recorded},
            'cohorts': cohorts}
  tracked = {'original_tracking_context_sha256': 'd' * 64, 'sonata_laws': [sonata_law.recorded_law(SOFTWARE + recorded)], 'cohorts': cohorts}
  report = {'current_scope': scope.document()}
  for groups in ({'groups': (fitted,), 'diagnostic_groups': ()}, {'groups': (), 'diagnostic_groups': (tracked,)}):
    assert len(worker.recorded_recommendations(SimpleNamespace(**groups), ZERO, report)) == shown
    drive = SimpleNamespace(**groups)
    assert sonata_law.other_law_drive(drive, report['current_scope']) == (shown == 0)
    # Windows kept from other drives do not change what this drive was steered with.
    assert sonata_law.other_law_drive(SimpleNamespace(groups=(), diagnostic_groups=(), single_drive=drive), report['current_scope']) == (shown == 0)
  assert not sonata_law.other_law_drive(SimpleNamespace(groups=(), diagnostic_groups=()), report['current_scope'])
  # A drive without any steering metadata names no law. Its findings are still shown as before.
  unknown = {key: value for key, value in tracked.items() if key != 'sonata_laws'}
  assert len(worker.recorded_recommendations(SimpleNamespace(groups=(), diagnostic_groups=(unknown,)), ZERO, report)) == 1


def test_only_exact_original_sonata_groups_reach_manual_review():
  from openpilot.starpilot.flm.offroad_processor import CompletedAssessment, sonata_fixed_baseline

  cp = sonata()
  numeric = (1., 2.45, .01, .08, 0., -1., 1., 1., .15)
  now = SOFTWARE + 'a' * 64 + ':sonata-' + '1' * 16
  before = SOFTWARE + 'b' * 64 + ':sonata-' + '2' * 16
  descriptor = ControllerDescriptor('torque', 'sonata', 'policy', now, 'stage', car_params_digest(cp), 'conversion', True)
  scope = RouteScope(descriptor.cp_sha256, now, baseline_revision(descriptor, numeric), 'b' * 64, '0', 'sonata', 'torque')
  original = baseline_revision(replace(descriptor, controller_revision=before), numeric)
  receipt = SimpleNamespace(original_controller_contexts=(('sonata', before, original),), cp_sha256=scope.cp_sha256)
  metadata = {'controller_mode': 'sonata', 'controller_revision': before, 'baseline_values': sonata_fixed_baseline(numeric),
              'cp_sha256': scope.cp_sha256, 'route_scope': 'c' * 64, 'route_revision': REVISION, 'baseline_revision': original,
              'domain': 'lateral_acceleration', 'route_values': tuple(ZERO.items()), 'sonata_live_torque': True}
  group = {'original_metadata': metadata, 'cohorts': [{'proposal': {'values': dict(ZERO, unwind_taper_left=.005)}, 'whole_windows': 8}]}
  a = CompletedAssessment(receipt, (group,), {}, cp, (), {})
  with (patch.object(worker, '_current_configuration', return_value=(scope, descriptor, numeric)),
        patch('openpilot.starpilot.flm.manual_coordinates.selected_manual', return_value=None)):
    def review(value):
      return worker.matched_sonata_review(value, scope, None, ZERO, {})

    assert review(a) == [{'parameter': 'unwind_taper_left', 'baseline': 0., 'target': .005, 'whole_windows': 8, 'reason': worker.MANUAL_SONATA}]
    assert worker.recorded_source_contract(cp, metadata, scope, None) is None
    assert not worker.recorded_recommendations(a, ZERO, {'current_scope': scope.document()})
    assert not review(replace(a, quality_stop_markers=('bad',)))
    assert not review(replace(a, groups=(), diagnostic_groups=(group,)))
    assert not review(replace(a, evidence_sources={'one': {}, 'two': {}}))
    for update in ({'cp_sha256': '9' * 64}, {'baseline_revision': 'a' * 64}, {'sonata_live_torque': False}, {'route_revision': ''},
                   {'route_values': tuple(dict(ZERO, ff_gain_right=.01).items())}, {'baseline_values': (1., 0.)},
                   {'controller_revision': before[:-1]}, {'route_scope': 'd' * 64}):
      other = dict(group, original_metadata={**metadata, **update})
      assert not review(replace(a, groups=(group, other))), update


def test_matched_review_preserves_only_other_explicit_acceptances():
  from openpilot.starpilot.flm.review_settings import compatible_review_values

  changed = dict(ZERO, ff_gain_left=.065)
  assert compatible_review_values(ZERO, ZERO, {}, 100)
  assert not compatible_review_values(ZERO, changed, {}, 100)
  assert not compatible_review_values(ZERO, changed, {'ff_gain_left': 99}, 100)
  assert compatible_review_values(ZERO, changed, {'ff_gain_left': 101}, 100)
  assert not compatible_review_values(ZERO, changed, {'ff_gain_right': 101}, 100)
  assert not compatible_review_values(ZERO, changed, {'ff_gain_left': 101}, 0)
