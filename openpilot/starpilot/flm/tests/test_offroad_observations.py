"""Historical observations never join current recommendations or borrow evidence from another drive."""

from copy import deepcopy
from dataclasses import replace

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.flm.offroad_observations import historical_observation
from openpilot.starpilot.flm.offroad_processor import CompletedAssessment
from openpilot.starpilot.flm.offroad_route import PartialRouteReceipt, RouteReceipt
from openpilot.starpilot.flm.offroad_store import RouteScope
from openpilot.starpilot.flm.offroad_surface import REVISION, ROUTE_NAMES
from openpilot.starpilot.flm.offroad_worker import recorded_recommendations
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest

LAW = '1' * 16
OLD = 'selected-steering-compatibility-v1:' + 'a' * 64 + ':sonata-' + LAW
NOW = 'selected-steering-compatibility-v1:' + 'b' * 64 + ':sonata-' + '2' * 16
NAME = 'unwind_taper_left'


@pytest.fixture
def drive():
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  scope = RouteScope(car_params_digest(cp), NOW, '3' * 64, '4' * 64, '0', 'sonata', 'torque')
  receipt = RouteReceipt('00000055--1234567890', '5' * 64, (('rlog.zst', '6' * 64, 512),), scope.cp_sha256, 1, 2, 3,
                         (('sonata', OLD, '7' * 64),))
  values = dict.fromkeys(ROUTE_NAMES, 0.)
  values[NAME] = .0675
  meta = {'controller_mode': 'sonata', 'controller_revision': OLD, 'domain': 'lateral_acceleration', 'cp_sha256': scope.cp_sha256,
          'route_values': tuple(values.items()), 'route_revision': REVISION, 'route_scope': '8' * 64, 'baseline_revision': '7' * 64,
          'sonata_live_torque': True, 'baseline_values': (1., 0., 0.)}
  group = {'original_metadata': meta, 'selected_original_windows': [{'route': receipt.route_id, 'segment': 0}],
           'cohorts': [{'whole_windows': 11, 'proposal': {'parameter': NAME, 'delta': .01}}]}
  diagnostic = {'sonata_laws': [LAW], 'original_tracking_context_sha256': '9' * 64, 'cohorts': [
    {'whole_windows': 5, 'proposal': {'parameter': 'unwind_taper_right', 'delta': .005}}]}
  return CompletedAssessment(receipt, (group,), {}, cp, (), {}, diagnostic_groups=(diagnostic,)), scope


@pytest.mark.parametrize('partial', [True, False])
def test_only_recorded_values_and_original_windows(drive, partial):
  a, scope = drive
  if partial:
    a = replace(a, receipt=PartialRouteReceipt(**vars(replace(a.receipt, completed_wall_ns=0)),
                                              decoded_segments=(0,), last_intact_wall_ns=3, truncated_tail=True))
  before = deepcopy(a.report())
  prior = dict(a.groups[0]['original_metadata']['route_values'])
  assert recorded_recommendations(a, prior, {'current_scope': scope.document()}) == []
  summary = historical_observation(a, scope)
  assert summary == {'law': LAW, 'groups': 1, 'rows': [
    {'parameter': NAME, 'baseline': .0675, 'target': .0775, 'whole_windows': 11, 'reason': 'recorded_candidate_requires_automatic_checks'}]}
  assert a.report() == before
  assert recorded_recommendations(a, prior, {'current_scope': scope.document()}) == []
  matching = replace(scope, controller_revision=OLD)
  assert historical_observation(a, matching) is None
  assert historical_observation(a, matching, older=True) == summary
  assert historical_observation(a, replace(scope, controller_mode='standard'), older=True) is None


def test_empty_conflicting_and_locked_findings(drive):
  a, scope = drive
  group = a.groups[0]
  empty = {'law': LAW, 'groups': 1, 'rows': []}
  group['original_metadata']['route_revision'] = f'route-coordinate-locks-v1-r-{1 << ROUTE_NAMES.index(NAME):09x}'
  assert historical_observation(a, scope) == empty
  group['original_metadata']['route_revision'] = REVISION
  group['cohorts'].append({'whole_windows': 5, 'proposal': {'parameter': NAME, 'delta': -.005}})
  assert historical_observation(a, scope) == empty
  group['cohorts'].clear()
  assert historical_observation(a, scope) == empty


def test_own_drive_only(drive):
  a, scope = drive
  other = deepcopy(a.groups[0])
  other['selected_original_windows'][0]['route'] = '00000056--1234567890'
  pooled = replace(a, groups=(other,), evidence_sources={'a': object(), 'b': object()})
  assert historical_observation(pooled, scope) is None
  assert historical_observation(replace(pooled, single_drive=a), scope) == historical_observation(a, scope)
  assert historical_observation(replace(pooled, single_drive=replace(a, receipt=replace(a.receipt, source_sha256='a' * 64))), scope) is None
  assert historical_observation(replace(a, groups=(other,)), scope) is None
  other['selected_original_windows'] = [{'route': a.receipt.route_id, 'segment': 1}]
  assert historical_observation(replace(a, groups=(other,)), scope) is None


@pytest.mark.parametrize('bad', [OLD[:-1], OLD + '0', OLD + ':sonata-' + LAW, OLD[:-1] + 'A', 'x:sonata-' + LAW, ''])
def test_exact_recorded_suffix_and_source(drive, bad):
  a, scope = drive
  a.groups[0]['original_metadata']['controller_revision'] = bad
  receipt = replace(a.receipt, original_controller_contexts=(('sonata', bad, '7' * 64),))
  assert historical_observation(replace(a, receipt=receipt), scope, older=True) is None


def test_missing_mixed_or_malformed_evidence_is_optional(drive):
  a, scope = drive
  assert historical_observation(None, scope) is None
  assert historical_observation(replace(a, groups=()), scope) is None
  assert historical_observation(replace(a, quality_stop_markers=({'reason': 'route_quality_stop'},)), scope) is None
  assert historical_observation(a, replace(scope, cp_sha256='0' * 64)) is None
  assert historical_observation(replace(a, diagnostic_groups=({'sonata_laws': [LAW, '3' * 16]},)), scope) is None
  meta = a.groups[0]['original_metadata']
  for change in ({'cp_sha256': '0' * 64}, {'baseline_revision': '1' * 64}, {'controller_mode': 'standard'}, {'route_scope': '1' * 64},
                 {'controller_revision': NOW}, {'sonata_live_torque': False}, {'route_revision': ''}, {'route_values': ()},
                 {'route_values': meta['route_values'][:-1]}, {'route_values': tuple(reversed(meta['route_values']))}):
    second = dict(a.groups[0], original_metadata=dict(meta, **change))
    assert historical_observation(replace(a, groups=(*a.groups, second)), scope, older=True) is None
  for bad in (True, float('nan'), 1., .04):
    values = dict(meta['route_values'])
    values[NAME] = bad
    other = dict(a.groups[0], original_metadata=dict(meta, route_values=tuple(values.items())))
    assert historical_observation(replace(a, groups=(*a.groups, other)), scope) is None


def test_projection_failure_does_not_interrupt_assessment(drive, monkeypatch):
  from openpilot.starpilot.flm import offroad_worker

  def broken(*args):
    raise ValueError('unreadable optional observation')

  a, scope = drive
  monkeypatch.setattr(offroad_worker, 'recorded_recommendations', broken)
  assert historical_observation(a, scope) is None
