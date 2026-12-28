"""Sonata fixed-field reconstruction from the original controller and its optional proof."""
import base64
from dataclasses import replace
import struct
from types import SimpleNamespace

import pytest

from openpilot.starpilot.flm import offroad_control_metadata as reader, offroad_processor as processor, offroad_worker as worker
from openpilot.starpilot.flm.native_refinement_wire import FIELD, FORMAT, PREFIX
from openpilot.starpilot.flm.offroad_evidence import RoutePoint
from openpilot.starpilot.flm.offroad_route import RouteReceipt
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as policy
from openpilot.starpilot.flm.tests.test_configured_route_recording import control, wire
from openpilot.starpilot.flm.tests.test_offroad_backend import scope


GAINS = (0., 10., 20., .75, .55, .40, 0., .125)
FIXED = (1., 0., *GAINS)


def recorded(*, factor=2., proof=True):
  original = replace(control(), controller_mode='sonata', native_required=True, native_allowed=True)
  stamp = original.control_ns - 1
  tune = (factor, 0., .125)
  raw = struct.pack(FORMAT, 1, stamp, stamp, 0, .01, *tune, 2., 0., .125, *tune)
  extra = ((FIELD, PREFIX + base64.b64encode(raw).decode()),) if proof else ()
  row = replace(original, baseline_values=(1., *tune, 0., -factor, factor, *GAINS), replay_inputs=original.replay_inputs + extra)
  return reader.read_control_metadata(wire(row))


@pytest.mark.parametrize('proof', [True, False])
def test_uncompressed_pid_fields_and_original_proof_are_preserved(proof):
  a, b = recorded(proof=proof), recorded(factor=2.125, proof=proof)
  assert a.baseline_values != b.baseline_values
  for row in (a, b):
    numeric = row.baseline_values
    observed = row.tracking_baseline or numeric
    assert processor.sonata_recorded_baseline(row, observed) == FIXED
    assert row.tracking_baseline == ((FIELD, *FIXED) if proof else ())
    assert row.baseline_values == numeric
    for index in (0, 4, *range(7, len(numeric))):
      changed = list(numeric)
      changed[index] += .125
      other = replace(row, baseline_values=tuple(changed))
      assert processor.sonata_recorded_baseline(other, other.tracking_baseline or other.baseline_values) != FIXED


@pytest.mark.parametrize('mutation', [
  {'tracking_baseline': (FIELD, True, *FIXED[1:])}, {'tracking_baseline': (FIELD, 1., -0., *GAINS)},
  {'tracking_baseline': (FIELD, *FIXED[:-1], float('inf'))}, {'tracking_baseline': None},
  {'baseline_values': (1., 2., 0., True, 0., -2., 2., *GAINS)},
  {'native_allowed': False}, {'native_required': False}, {'manual': True}, {'baseline_values': ()},
  {'baseline_values': (1., 2., 0., .1, 0., -2.)}, {'tracking_baseline': (FIELD, *FIXED[:-1])},
  {'tracking_baseline': ('unknown', *FIXED)}, {'tracking_baseline': (FIELD, 1., .125, *GAINS)},
  {'baseline_values': (1., 2., 0., .125, 0., -1., 2., *GAINS)},
  {'baseline_values': (1., 2., 0., float('nan'), 0., -2., 2., *GAINS)},
])
def test_unpaired_or_unusable_projection_is_not_a_fixed_controller(mutation):
  row = replace(recorded(), **mutation)
  assert not processor.sonata_recorded_baseline(row, row.tracking_baseline)
  assert not processor.sonata_recorded_baseline(row, (FIELD, *FIXED[:-1]))


@pytest.mark.parametrize('mode, vehicle', [
  ('sonata', 'HYUNDAI_SONATA_HYBRID'), ('starpilot', 'HYUNDAI_SONATA_HYBRID'), ('sonata', 'HYUNDAI_SONATA'),
])
def test_collector_keeps_tagged_statistics_separate_from_replay(monkeypatch, mode, vehicle):
  from opendbc.car import structs

  cp = structs.CarParams.new_message()
  cp.carFingerprint = vehicle
  cp.lateralTuning.init('torque')
  route = {'routeId': 'declared-source'}
  pair = (recorded(), recorded(factor=2.125))
  start = 1_000_000_000

  def event(kind, now, **fields):
    return SimpleNamespace(which=lambda: kind, valid=True, logMonoTime=now, **{kind: SimpleNamespace(**fields)})

  def read_control(row):
    now = row.logMonoTime
    original = pair[(now // 10_000_000) % 2]
    return replace(original, controller_mode=mode, control_ns=now, state_ns=now, source_receipt_ns=now,
                   native_observed_ns=now, native_expires_ns=now + 100_000_000)

  def point(row, companions, *, route, segment, context_key):
    now = row.logMonoTime
    return RoutePoint(route, segment, now, 'lateral_acceleration', context_key, .1, .09, 20., .1, .1, now, now, True, False, False, True)

  def walk(root, selected, *, permitted, consume):
    events = [SimpleNamespace(which=lambda: 'carParams', valid=True, carParams=cp.as_reader(), logMonoTime=start),
              event('carState', start, leftBlinker=False, rightBlinker=False, steeringAngleDeg=.1),
              event('carControl', start, latActive=True, actuators=SimpleNamespace(curvature=.00025))]
    for i in range(270):
      now = start + i * 10_000_000
      events.append(event('starpilotLateralState', now, learningEvidence=SimpleNamespace(version=1), torqueTuning=SimpleNamespace(version=0)))
      events.append(event('controlsState', now, lateralControlState=SimpleNamespace(which=lambda: 'torqueState')))
    consume(0, events)
    return RouteReceipt(route['routeId'], 'd' * 64, (), 'a' * 64, 1, 2, 3, ())

  monkeypatch.setattr(reader, 'read_control_metadata', read_control)
  monkeypatch.setattr(processor, 'read_point', point)
  result = processor.collect_route_inputs(None, route, permitted=lambda: True, walker=walk)
  assert sum(map(len, result.windows.values())) == 1
  metadata = result.context_metadata[next(iter(result.windows))]
  if vehicle == 'HYUNDAI_SONATA_HYBRID' and mode == 'sonata':
    assert metadata['sonata_live_torque'] is True and metadata['baseline_values'] == FIXED
    assert len(result.center_sources) == 1 and next(iter(result.center_sources.values()))['baseline_values'] == FIXED
  else:
    assert 'sonata_live_torque' not in metadata and metadata['baseline_values'] == (FIELD, *FIXED)
    assert not result.center_sources


@pytest.mark.parametrize('stale', ['trial', 'observation', 'both', 'neither'])
def test_stale_projection_never_confirms_a_trial_or_enters_a_source_contract(stale):
  owner = replace(scope(), controller_mode='sonata')
  trial, drive = policy.TestComparableNextDriveOutcomes.documents()
  trial['assessment'].update(current_scope=owner.document(), steering_calibration={'learned_estimated': 324})
  drive.steering_calibration = {'learned_estimated': 475}
  for key, metadata in [('trial', trial['original_metadata']), ('observation', drive.stable_groups[0]['original_metadata'])]:
    bad = stale in ('both', key)
    fixed = processor.sonata_fixed_baseline((FIELD, *FIXED)) if bad else FIXED
    metadata.update(controller_mode='sonata', route_scope=owner.key(), sonata_live_torque=True, baseline_values=list(fixed))
    assert processor.usable_sonata_projection(metadata) is not bad
    if bad:
      assert worker.recorded_source_contract(None, metadata, owner, None) is None
  result = worker.assess_next_drive(trial, drive, owner)
  if stale == 'neither':
    assert result['outcome'] == 'accepted_after_drive' and len(result['comparisons']) == 1
  else:
    assert result['outcome'] == 'pending' and not result['comparisons']
    assert not worker.neutral_native_review(result, [{'qualified': True}])


@pytest.mark.parametrize('stale', [True, False])
def test_recomputed_history_binding_cannot_certify_missing_pid_terms(tmp_path, stale):
  import hashlib
  from openpilot.starpilot.flm.offroad_evidence import RouteWindow, window_identity
  from openpilot.starpilot.flm.offroad_history import EvidenceBank, combine

  source, inventory = policy.TestCrossDriveEvidence.inputs(1)
  current, incoming = policy.TestCrossDriveEvidence.inputs(2)
  metadata = next(iter(source.context_metadata.values()))
  bad = processor.sonata_fixed_baseline((FIELD, *FIXED))
  metadata.update(controller_mode='sonata', sonata_live_torque=True, baseline_values=bad if stale else FIXED)
  # Recreate the old collector's complete binding. A generic hash mismatch
  # would miss the case of an authentic, internally consistent bad projection.
  key = hashlib.sha256(repr(metadata).encode()).hexdigest()
  comparison = {k: v for k, v in metadata.items() if k not in ('route_values', 'route_revision')}
  context = hashlib.sha256(repr(comparison).encode()).hexdigest()
  windows = []
  for win in next(iter(source.windows.values())):
    points = tuple(replace(p, context_key=context) for p in win.points)
    windows.append(RouteWindow(window_identity(points), points))
  source.windows, source.context_metadata = {key: windows}, {key: metadata}
  bank = EvidenceBank(tmp_path)
  history = bank.retain(source, inventory, 'a' * 64, permitted=lambda: True)
  assert len(history) == 1
  rejected = []
  pooled, sources, _ = combine(current, incoming, history, on_skip=lambda _, why: rejected.append(why))
  assert (key in pooled.context_metadata) is not stale
  assert (inventory['routeId'] in sources) is not stale
  assert bool(rejected) is stale
  assert sum(map(len, pooled.windows.values())) == (2 if stale else 4)


def test_fixed_projection_matches_only_the_original_same_law_contract(monkeypatch):
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm import manual_coordinates
  from openpilot.starpilot.flm.offroad_store import RouteScope
  from openpilot.starpilot.flm.offroad_surface import REVISION
  from openpilot.starpilot.flm.runtime_adapter_registry import ControllerDescriptor, baseline_revision, car_params_digest

  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  sample = recorded()
  numeric = sample.baseline_values
  law = ':sonata-' + '2' * 16
  desc = ControllerDescriptor('torque', 'sonata', 'policy', 'new' + law, 'stage', car_params_digest(cp), 'conversion', True)
  owner = RouteScope(desc.cp_sha256, desc.controller_revision, baseline_revision(desc, numeric), 'b' * 64, 'generation', 'sonata', 'torque')
  old_desc = replace(desc, controller_revision='previous' + law)
  old = replace(owner, controller_revision=old_desc.controller_revision, baseline_revision=baseline_revision(old_desc, numeric))
  monkeypatch.setattr(worker, '_current_configuration', lambda *_: (owner, desc, numeric))
  monkeypatch.setattr(manual_coordinates, 'selected_manual', lambda *_: None)
  fixed = processor.sonata_recorded_baseline(sample, sample.tracking_baseline)
  metadata = {'controller_mode': 'sonata', 'controller_revision': old_desc.controller_revision, 'cp_sha256': owner.cp_sha256,
              'baseline_values': fixed, 'route_scope': old.key(), 'route_revision': REVISION, 'baseline_revision': old.baseline_revision,
              'domain': 'lateral_acceleration', 'sonata_live_torque': True}
  contract = worker.recorded_source_contract(cp, metadata, owner, None)
  assert contract['kind'] == 'original_inputs_require_current_controller_native_requalification_v1'
  assert contract['stored_tune_migrated'] is False
  assert contract['original_numeric_baseline'] == numeric
  current = dict(metadata, route_scope=owner.key(), controller_revision=owner.controller_revision, baseline_revision=owner.baseline_revision)
  assert worker.recorded_source_contract(cp, current, owner, None)['kind'] == 'same_recorded_scope'
  for changed in ({'cp_sha256': '0'*64}, {'route_revision': ''}, {'domain': 'steering_angle'}, {'controller_mode': 'native'},
                  {'controller_revision': 'wrong'}, {'baseline_revision': 'c'*64}, {'baseline_values': fixed[:2]},
                  {'baseline_values': (*fixed, .5)}, {'baseline_values': (fixed[0], -0., *fixed[2:])}):
    assert worker.recorded_source_contract(cp, current | changed, owner, None) is None
  older = dict(current, baseline_values=numeric)
  del older['sonata_live_torque']
  assert worker.recorded_source_contract(cp, older, owner, None)['kind'] == 'same_recorded_scope'
  for bad in (fixed, sample.tracking_baseline, numeric[:2], numeric[:-1]):
    assert worker.recorded_source_contract(cp, older | {'baseline_values': bad}, owner, None) is None
  diagnostic = dict(older, baseline_values=sample.tracking_baseline)
  diagnostic.pop('route_revision')
  assert worker.recorded_source_contract(cp, diagnostic, owner, None) is None
  assert worker.recorded_source_contract(cp, diagnostic, owner, None, diagnostic_only=True)['kind'] == 'same_recorded_scope'
  assert worker.recorded_source_contract(cp, diagnostic | {'route_values': ()}, owner, None, diagnostic_only=True) is None
  for i in range(len(fixed)):
    altered = (*fixed[:i], fixed[i] + .125, *fixed[i+1:])
    assert worker.recorded_source_contract(cp, dict(metadata, baseline_values=altered), owner, None) is None
    assert worker.recorded_source_contract(cp, dict(current, baseline_values=altered), owner, None) is None
  for changed in ({'route_scope': 'c' * 64}, {'controller_revision': 'other:sonata-' + '3' * 16}, {'sonata_live_torque': False},
                  {'baseline_revision': 'c' * 64}, {'baseline_values': sample.tracking_baseline}, {'baseline_values': ()}):
    assert worker.recorded_source_contract(cp, metadata | changed, owner, None) is None


def test_quality_withdrawal_precedes_any_projection_comparison():
  from openpilot.starpilot.flm.offroad_surface import STOP_REASONS, stop_marker

  owner = replace(scope(), controller_mode='sonata')
  trial, drive = policy.TestComparableNextDriveOutcomes.documents()
  old = processor.sonata_fixed_baseline((FIELD, *FIXED))
  trial['original_metadata'].update(controller_mode='sonata', sonata_live_torque=True, baseline_values=old)
  drive.quality_stop_markers = [{'reason': stop_marker(owner.key(), trial['values'], next(iter(STOP_REASONS)))}]
  result = worker.assess_next_drive(trial, drive, owner)
  assert result['outcome'] == 'rolled_back' and result['reason'] == 'onroad_quality_guard_withdrew_map'
