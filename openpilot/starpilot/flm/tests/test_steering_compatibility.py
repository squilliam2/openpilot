"""Compatibility follows steering consumers, not unrelated platform discovery."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from shutil import copyfile
from types import SimpleNamespace

import pytest
from openpilot.starpilot.flm import steering_compatibility as compatibility
from openpilot.starpilot.flm.steering_compatibility import source_paths, revision
from openpilot.starpilot.flm.offroad_store import RouteScope, startup_row, NAMESPACE, KEY
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.learned_lifecycle import encode


@pytest.fixture
def closure(tmp_path):
  control = tmp_path / 'openpilot/selfdrive/controls/lib/latcontrol_torque.py'
  brand = tmp_path / 'opendbc_repo/opendbc/car/hyundai/interface.py'
  seed = [control, brand, brand.with_name('hyundaicanfd.py'),
          tmp_path / 'openpilot/starpilot/lateral/model_turn_assist.py',
          tmp_path / 'opendbc_repo/opendbc/safety/modes/hyundai_canfd.h']
  for path in seed:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('declared baseline\n')
  for path in source_paths(tmp_path, control, brand):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
      path.write_text('declared baseline\n')
  def token(native='native-one'):
    return revision(tmp_path, control, brand, ('LatControlTorque', 'HyundaiInterface'), native)
  return tmp_path, control, brand, token


@pytest.mark.parametrize('state', ['ready_for_next_drive', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'])
def test_unrelated_updates_preserve_queued_accepted_and_rollback_selection(closure, state):
  root, _, _, token = closure
  before = token()
  for name in ('opendbc_repo/opendbc/car/car_helpers.py', 'opendbc_repo/opendbc/car/chrysler/discovery.py',
               'openpilot/starpilot/galaxy/server.py', 'openpilot/starpilot/flm/offroad_worker.py',
               'openpilot/starpilot/flm/route_recording.py', 'openpilot/starpilot/flm/feedback_wire.py',
               'openpilot/starpilot/aol/transport_pause.py'):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('unrelated changed implementation\n')
  assert token() == before
  scope = RouteScope('a' * 64, before, 'b' * 64, 'c' * 64, '0', 'native', 'torque')
  values = dict.fromkeys(ROUTE_NAMES, 0.)
  values['friction_threshold_mid'] = .0036
  row = {'scope': scope.document(), 'values': values, 'previous': dict.fromkeys(ROUTE_NAMES, 0.),
         'route_sha256s': ['d' * 64], 'source_start_ns': 1, 'source_end_ns': 2, 'analysis_sha256': 'e' * 64,
         'completed_wall_ns': 1794777785171179957, 'sequence': 1, 'state': state}
  store = root / KEY
  store.write_bytes(encode({'version': 3, 'profiles': {}, 'fullSurfaces': {}, NAMESPACE: {scope.key(): row}}))
  params = SimpleNamespace(get_param_path=lambda _: str(store))
  assert startup_row(params, scope) == (row, 'route_tune_loaded')
  legacy = replace(scope, controller_revision='actual-controller-registry-v2:' + 'f' * 64)
  assert startup_row(params, legacy) == (None, 'saved_tune_requires_controller_compatibility_review')


@pytest.mark.parametrize('name', [
  'openpilot/selfdrive/controls/lib/latcontrol_torque.py',
  'opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py',
  'openpilot/starpilot/lateral/model_turn_assist.py',
  'opendbc_repo/opendbc/safety/modes/hyundai_canfd.h',
  'openpilot/starpilot/flm/offroad_surface.py',
  'opendbc_repo/opendbc/car/vehicle_model.py',
])
def test_relevant_controller_encoder_model_safety_and_bounds_changes_invalidate(closure, name):
  root, _, _, token = closure
  before = token()
  (root / name).write_text('relevant steering changed\n')
  assert token() != before


def test_missing_semantics_or_changed_native_cannot_reuse_identity(closure):
  root, _, _, token = closure
  assert token('native-one') != token('native-two')
  (root / 'openpilot/starpilot/flm/offroad_surface.py').unlink()
  with pytest.raises(ValueError, match='source unavailable'):
    token()


ROOT = Path(__file__).resolve().parents[4]
TORQUE = Path('openpilot/selfdrive/controls/lib/latcontrol_torque.py')
RECEIPT = Path('openpilot/starpilot/flm/gm_profile_transition.json')


def copy_sources(directory, brand):
  for src in (*source_paths(ROOT, ROOT / TORQUE, ROOT / brand), ROOT / RECEIPT):
    dest = directory / src.relative_to(ROOT)
    dest.parent.mkdir(exist_ok=True, parents=True)
    copyfile(src, dest)


def restore_reviewed_inputs(directory):
  # These tests exercise the exact historical GM and Hyundai transitions.
  # Reproduce the changed files from 7deee3a006 with verified line replacements
  # on temporary copies, even on a shallow checkout with no Git history.
  edits = json.loads((Path(__file__).parent / 'fixtures/steering_sources_7deee3a006.json').read_text())
  for name, patch in edits.items():
    path = directory / name
    if not path.exists():
      continue  # Each vehicle copies only its selected steering sources.
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() == patch['expected']:
      continue
    assert hashlib.sha256(data).hexdigest() == patch['source'], name
    lines = data.decode().splitlines(keepends=True)
    for start, end, text in reversed(patch['edits']):
      lines[start:end] = [text]
    restored = ''.join(lines).encode()
    assert hashlib.sha256(restored).hexdigest() == patch['expected'], name
    path.write_bytes(restored)


def reviewed_hyundai_tree(directory):
  brand = Path(compatibility._HYUNDAI_CONTROLLER).with_name('interface.py')
  copy_sources(directory, brand)
  restore_reviewed_inputs(directory)
  return brand


@pytest.fixture
def reviewed_hyundai(tmp_path, monkeypatch):
  from openpilot.starpilot.flm.runtime_adapter_registry import implementation_revision

  reviewed_hyundai_tree(tmp_path)

  def archived_revision(root, control, brand, names, native, **options):
    return revision(tmp_path, tmp_path / control.relative_to(root), tmp_path / brand.relative_to(root), names, native, **options)

  implementation_revision.cache_clear()
  monkeypatch.setattr(compatibility, 'revision', archived_revision)
  try:
    yield
  finally:
    implementation_revision.cache_clear()


def test_live_sonata_sources_require_new_review(tmp_path):
  from openpilot.starpilot.flm.sonata_law import current_law, named, recorded_law

  brand = Path(compatibility._HYUNDAI_CONTROLLER).with_name('interface.py')
  copy_sources(tmp_path, brand)

  def key(classic):
    return revision(tmp_path, tmp_path / TORQUE, tmp_path / brand, ('torque', 'hyundai'), 'native', classic_sonata=classic)

  live = key(True)
  # Later changes exceed the scope of the old exception. The recorded
  # Sonata selection remains identifiable even without that exception.
  assert live == key(False)
  assert recorded_law(named(live, 'sonata')) == current_law()
  assert recorded_law(named(live, 'starpilot')) == ''
  restore_reviewed_inputs(tmp_path)
  assert key(True) != live
  assert key(True) != key(False)


def reviewed_gm_tree(directory):
  # The Card review was specific to 0a39081751. Reconstruct that exact file
  # in the test fixture before exercising both historical keys. The later
  # Tahoe addition must remain unreviewed in the real source tree.
  copy_sources(directory, Path(compatibility._GM_VALUES).with_name('interface.py'))
  restore_reviewed_inputs(directory)
  path = directory / compatibility._GM_VALUES
  tahoe = """  CHEVROLET_TAHOE_CC = GMPlatformConfig(
    [GMCommunityCarDocs("Chevrolet Tahoe (CC) 2016", "Cruise control; configuration-specific installation")],
    GMC_YUKON_CC.specs,
  )
"""
  prior = path.read_text().replace(tahoe, '').replace('CAR.CHEVROLET_TAHOE_CC, ', '')
  assert hashlib.sha256(prior.encode()).hexdigest() == compatibility._GM_AFTER
  path.write_text(prior)


@pytest.fixture(params=['reviewed', 'current'])
def gm_sources(request, monkeypatch, tmp_path):
  from openpilot.starpilot.flm.runtime_adapter_registry import implementation_revision

  if request.param == 'current':
    assert hashlib.sha256((ROOT / compatibility._GM_VALUES).read_bytes()).hexdigest() != compatibility._GM_AFTER
    yield False
    return
  tree = tmp_path / 'historical'
  reviewed_gm_tree(tree)

  def archived_revision(root, control, brand, names, native, *, optimized_gm):
    return revision(tree, tree / control.relative_to(root), tree / brand.relative_to(root),
                    names, native, optimized_gm=optimized_gm)

  implementation_revision.cache_clear()
  monkeypatch.setattr(compatibility, 'revision', archived_revision)
  try:
    yield True
  finally:
    implementation_revision.cache_clear()


@pytest.mark.parametrize('optimized', [False, True])
@pytest.mark.parametrize('state', ['ready_for_next_drive', 'accepted_after_drive', 'retained_after_drive', 'rolled_back'])
def test_gm_card_update_loads_existing_learning_without_rewriting(tmp_path, optimized, state, gm_sources):
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.gm.values import CAR
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.starpilot.flm.offroad_runtime import _current_controller, configure, current_configuration
  from openpilot.starpilot.flm.runtime_adapter_registry import baseline_revision, optimized_descriptor, selected_descriptor

  with OpenpilotPrefix():
    params = Params(str(tmp_path / 'params'))
    params.put_bool('OpenpilotEnabledToggle', True, block=True)
    model = CAR.CHEVROLET_BOLT_ACC_2022_2023
    cp = interfaces[model].get_non_essential_params(model)
    cp.carVin = '1G1FZ6S07N4100001'
    scope, descriptor, numeric = current_configuration(cp, params)
    ci, controller = _current_controller(cp, params)
    alternate = optimized_descriptor(descriptor, ci, controller)
    assert (alternate != descriptor) is gm_sources
    if optimized:
      descriptor = alternate
      scope = replace(scope, controller_revision=descriptor.controller_revision, baseline_revision=baseline_revision(descriptor, numeric))
    values = dict.fromkeys(ROUTE_NAMES, 0.)
    values['friction_threshold_mid'] = .0036
    row = {'scope': scope.document(), 'values': values, 'previous': dict.fromkeys(ROUTE_NAMES, 0.),
           'route_sha256s': ['d' * 64], 'source_start_ns': 1, 'source_end_ns': 2, 'analysis_sha256': 'e' * 64,
           'completed_wall_ns': 1794777785171179957, 'sequence': 1, 'state': state}
    store = Path(params.get_param_path(KEY))
    data = encode({'version': 3, 'profiles': {}, 'fullSurfaces': {}, NAMESPACE: {scope.key(): row}})
    store.write_bytes(data)
    assert current_configuration(cp, params) == (scope, descriptor, numeric)
    effects, status = configure(cp, ci, controller, params, manual_status='not_configured')
    assert status == 'configured_pending_actual_stage'
    assert effects.scope == scope and dict(effects.values) == values
    assert selected_descriptor(cp, ci, controller) == descriptor
    params.put('AutoSteeringLearningReset', '1', block=True)
    assert configure(cp, ci, controller, params, manual_status='not_configured')[0] is None
    assert store.read_bytes() == data


def test_gm_review_does_not_alias_unreviewed_source(tmp_path):
  reviewed_gm_tree(tmp_path)
  brand = Path(compatibility._GM_VALUES).with_name('interface.py')

  def keys():
    return {revision(tmp_path, tmp_path / TORQUE, tmp_path / brand,
                     ('torque', 'gm'), 'native', optimized_gm=v) for v in (False, True)}
  original = keys()
  assert len(original) == 2
  for path in (tmp_path / compatibility._GM_VALUES, tmp_path / RECEIPT, tmp_path / TORQUE,
               tmp_path / 'openpilot/starpilot/flm/offroad_runtime.py'):
    before = path.read_bytes()
    path.write_bytes(before + b'changed')
    assert original.isdisjoint(keys())
    path.write_bytes(before)


def test_hyundai_review_preserves_only_the_exact_scc12_change(tmp_path):
  brand = reviewed_hyundai_tree(tmp_path)
  controller = tmp_path / compatibility._HYUNDAI_CONTROLLER
  current = controller.read_bytes()
  assert hashlib.sha256(current).hexdigest() == compatibility._HYUNDAI_AFTER_HOLD
  # Recreate the pre-change controller without dropping any other source byte.
  start = current.index(b'      sonata_active = ')
  end = current.index(b'    set_speed_in_units = ', start)
  before = current[:start] + b"""      accel = self.sonata_soft_stop.update(accel, CS.out.vEgo, CS.out.standstill, actuators.longControlState,
                                           CC.enabled and CC.longActive and not CC.cruiseControl.override,
                                           pitch=pitch)
      stopping = self.sonata_soft_stop.stop_request(stopping)
      accel = self.sonata_launch.update(accel, CS.out.vEgo, CC.enabled and CC.longActive and not CC.cruiseControl.override,
                                        actuators.longControlState, CS.out.aEgo, pitch)
""" + current[end:]
  assert hashlib.sha256(before).hexdigest() == compatibility._HYUNDAI_BEFORE_HOLD

  def key(names=('torque', 'hyundai'), native='native'):
    return revision(tmp_path, tmp_path / TORQUE, tmp_path / brand, names, native)

  controller.write_bytes(before)
  original = key()
  controller.write_bytes(current)
  assert key() == original
  assert key(native='different') != original
  assert key(names=('other', 'hyundai')) != original
  for path in (controller, tmp_path / brand, tmp_path / TORQUE, tmp_path / RECEIPT,
               tmp_path / 'openpilot/starpilot/lateral/sonata_policy.py',
               tmp_path / 'opendbc_repo/opendbc/safety/modes/hyundai.h',
               tmp_path / 'openpilot/starpilot/flm/steering_compatibility.py'):
    reviewed = path.read_bytes()
    path.write_bytes(reviewed + b'changed')
    assert key() != original
    path.write_bytes(reviewed)
  assert key() == original
  (tmp_path / RECEIPT).unlink()
  assert key() != original


def test_classic_sonata_review_is_bound_to_all_reviewed_sources(tmp_path):
  brand = reviewed_hyundai_tree(tmp_path)
  for path, (_, after) in compatibility._SONATA_UNRELATED.items():
    assert hashlib.sha256((tmp_path / path).read_bytes()).hexdigest() == after

  def key(*, classic=True, native='native'):
    return revision(tmp_path, tmp_path / TORQUE, tmp_path / brand, ('torque', 'hyundai'), native, classic_sonata=classic)

  ordinary = key(classic=False)
  reviewed = key()
  assert ordinary != reviewed and key(native='other') != reviewed
  for name in (*compatibility._SONATA_UNRELATED, RECEIPT, TORQUE, 'openpilot/starpilot/lateral/sonata_policy.py',
               'openpilot/starpilot/lateral/lane_centering.py', 'openpilot/starpilot/lateral/signal_turn.py',
               'openpilot/starpilot/flm/runtime_adapter_registry.py', 'openpilot/starpilot/flm/steering_compatibility.py'):
    path = tmp_path / name
    original = path.read_bytes()
    path.write_bytes(original + b'changed')
    assert key() != reviewed
    if name in (*compatibility._SONATA_UNRELATED, RECEIPT):
      assert key() == key(classic=False)
    path.write_bytes(original)
    assert key() == reviewed


@pytest.mark.parametrize('order', [('standard', 'sonata', 'starpilot', 'sonata'), ('sonata', 'standard', 'starpilot')])
def test_implementation_cache_keeps_selected_sonata_distinct_from_other_torque_modes(order, reviewed_hyundai):
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory
  from openpilot.starpilot.flm.runtime_adapter_registry import implementation_revision, selected_descriptor
  from openpilot.starpilot.flm.sonata_law import named

  vehicle = CAR.HYUNDAI_SONATA_HYBRID
  cp = interfaces[vehicle].get_non_essential_params(vehicle).as_reader()
  ci = interfaces[vehicle](cp)
  implementation_revision.cache_clear()
  try:
    for mode in order:
      controller, _ = SelectedControllerFactory(cp, mode).create()
      selected = selected_descriptor(cp, ci, controller)
      regular = implementation_revision(type(controller), type(ci))
      classic = implementation_revision(type(controller), type(ci), classic_sonata=True)
      assert classic != regular
      assert selected.controller_revision == named(classic if mode == 'sonata' else regular, mode)
    controller, _ = SelectedControllerFactory(cp, 'sonata').create()
    controller.starpilot_extension.policy = SimpleNamespace()
    assert selected_descriptor(cp, ci, controller).controller_revision == named(regular, 'sonata')
  finally:
    implementation_revision.cache_clear()


@pytest.mark.parametrize('change', ['no_safety', 'canfd', 'blended', 'other_model', 'not_hybrid'])
def test_sonata_compatibility_requires_classic_hybrid_and_nonblended_safety(change, reviewed_hyundai):
  from opendbc.car import structs
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory
  from openpilot.starpilot.flm.runtime_adapter_registry import implementation_revision, selected_descriptor
  from openpilot.starpilot.flm.sonata_law import named

  vehicle = CAR.HYUNDAI_SONATA_HYBRID
  cp = interfaces[vehicle].get_non_essential_params(vehicle)
  ci = interfaces[vehicle](cp)
  controller, _ = SelectedControllerFactory(cp, 'sonata').create()
  before = selected_descriptor(cp, ci, controller)
  if change == 'no_safety':
    cp.safetyConfigs = []
  elif change == 'canfd':
    cp.flags |= HyundaiFlags.CANFD.value
  elif change == 'blended':
    cp.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAN_CANFD_BLENDED.value
  elif change == 'other_model':
    cp.safetyConfigs[0].safetyModel = structs.CarParams.SafetyModel.hyundaiCanfd
  elif change == 'not_hybrid':
    cp.flags &= ~HyundaiFlags.HYBRID.value
  expected = implementation_revision(type(controller), type(ci))
  assert before.controller_revision != named(expected, 'sonata')
  assert selected_descriptor(cp, ci, controller).controller_revision == named(expected, 'sonata')


@pytest.mark.parametrize("make", ["hyundai", "gm", "toyota"])
def test_only_reviewed_sonata_entry_yield_retains_other_profiles(tmp_path, make, monkeypatch):
  from openpilot.starpilot.flm import sonata_law

  brand = Path(f'opendbc_repo/opendbc/car/{make}/interface.py')
  copy_sources(tmp_path, brand)
  # The historical receipt includes manual_coordinates.py for every make.
  restore_reviewed_inputs(tmp_path)
  policy = tmp_path / compatibility._SONATA_POLICY
  current = policy.read_bytes()
  assert hashlib.sha256(current).hexdigest() == compatibility._SONATA_AFTER_ENTRY
  begin = current.index(b'    # On engagement from neutral')
  end = current.index(b'    if self.yield_level <= 0.0:', begin)
  prior = (current[:begin] + current[end:]).replace(b', *, starting):', b'):')
  prior = prior.replace(b'    starting = not self.request_initialized\n', b'').replace(b', starting=starting)', b')')
  prior = prior.replace(b'from opendbc.car.hyundai.values import CAR, CarControllerParams\n', b'from opendbc.car.hyundai.values import CAR\n')
  prior = prior.replace(b'    parent.sonata_press_threshold = CarControllerParams(cp).STEER_THRESHOLD\n', b'')
  assert hashlib.sha256(prior).hexdigest() == compatibility._SONATA_BEFORE_ENTRY

  def key(*, classic=False):
    return revision(tmp_path, tmp_path / TORQUE, tmp_path / brand, ('torque', make), 'native', classic_sonata=classic)

  policy.write_bytes(prior)
  regular = key()
  classic = key(classic=True)
  old_law = sonata_law.current_law(policy.parent)
  policy.write_bytes(current)
  assert key() == regular
  if make == 'hyundai':
    assert key(classic=True) != classic
    # A Sonata selection outside the reviewed classic fingerprint still uses its actual law suffix.
    monkeypatch.setattr(sonata_law, '__file__', str(tmp_path / 'openpilot/starpilot/flm/sonata_law.py'))
    sonata_law.current_law.cache_clear()
    try:
      assert sonata_law.named(key(), 'sonata') != regular + sonata_law.MARK + old_law
    finally:
      sonata_law.current_law.cache_clear()
  for path in (policy, tmp_path / TORQUE, tmp_path / 'openpilot/starpilot/lateral/signal_turn.py', tmp_path / RECEIPT):
    data = path.read_bytes()
    path.write_bytes(data + b'\n')
    assert key() != regular
    path.write_bytes(data)
  assert key() == regular
