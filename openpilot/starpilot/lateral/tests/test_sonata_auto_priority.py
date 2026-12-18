"""Sonata controller: auto tune has priority and manual values are its starting point."""
from contextlib import contextmanager
import json
from pathlib import Path

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.flm.canonical_surface_adapter import NAMES
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, context
from openpilot.starpilot.flm.offroad_surface import REVISION, ROUTE_NAMES, revision_for_manual
from openpilot.starpilot.lateral.controller_selection import DOCUMENT_KEY as CONTROLLER_KEY, ControllerMode, replace_mode
from openpilot.starpilot.lateral.learning_preferences import KEY as LEARNING_KEY, replace_preference
from openpilot.starpilot.lateral.torque_runtime import TorqueHost, read_settings, sonata_auto_priority, sonata_learning_seed
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, FieldChoice, PlatformProfile, serialize_document
from openpilot.starpilot.lateral.torque_tuning import TorqueSource, TorqueTuning


def sonata_cp():
  return interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)


def manual_profile(cp, factor=1.04, friction=1.10, coordinates=None):
  tune = cp.lateralTuning.torque
  basis = (float(tune.latAccelFactor), float(tune.latAccelOffset), float(tune.friction))
  return PlatformProfile(basis, FieldChoice('custom', basis[0] * factor) if factor else FieldChoice(),
                         FieldChoice('custom', basis[2] * friction) if friction else FieldChoice(), manual_coordinates=coordinates)


@contextmanager
def saved(mode=ControllerMode.SONATA, **profile):
  cp = sonata_cp()
  with OpenpilotPrefix():
    params = Params()
    params.put(LEARNING_KEY, replace_preference(None, cp, True), block=True)
    params.put(CONTROLLER_KEY, json.loads(replace_mode(None, cp, mode)), block=True)
    params.put(DOCUMENT_KEY, json.loads(serialize_document({str(cp.carFingerprint): manual_profile(cp, **profile)})), block=True)
    yield cp, params


def test_priority_only_for_the_selected_sonata_controller():
  with saved() as (cp, params):
    assert sonata_auto_priority(cp, params)
    tune = cp.lateralTuning.torque
    seed = sonata_learning_seed(cp, params)
    assert seed is not None
    factor, friction = seed
    assert factor == pytest.approx(tune.latAccelFactor * 1.04) and friction == pytest.approx(tune.friction * 1.10)
  with saved(ControllerMode.STARPILOT) as (cp, params):
    assert not sonata_auto_priority(cp, params)
    assert sonata_learning_seed(cp, params) is None
  with saved(factor=None, friction=None) as (cp, params):
    assert sonata_learning_seed(cp, params) is None  # nothing manual: the learner keeps the vehicle values


@pytest.mark.parametrize('mode,expect_learned', ((ControllerMode.SONATA, True), (ControllerMode.STARPILOT, False)))
def test_learned_outranks_manual_only_for_sonata(mode, expect_learned):
  with saved(mode) as (cp, params):
    host = TorqueHost(params, cp)
    host.settings = read_settings(params, host.vehicle, CP=cp)
    assert host.settings.user_factor is not None
    learned = TorqueTuning(TorqueSource.LEARNED, host.vehicle.vehicle, host.vehicle.lat_accel_factor * 0.97, 0.01, host.vehicle.friction)
    host._learned = lambda sm, now_ns: learned
    chosen = host._select(None, 1)
    if expect_learned:
      assert chosen == learned
    else:
      assert chosen.source == TorqueSource.USER and chosen.lat_accel_factor == pytest.approx(host.settings.user_factor)
    host._learned = lambda sm, now_ns: None  # learner not valid yet: manual values drive
    chosen = host._select(None, 2)
    assert chosen.source == TorqueSource.USER and chosen.lat_accel_factor == pytest.approx(host.settings.user_factor)


def test_live_learner_starts_from_manual_values_and_keeps_progress_until_they_change():
  from openpilot.selfdrive.locationd.torqued import TorqueEstimator, seed_marker_path
  with saved() as (cp, params):
    seed = sonata_learning_seed(cp, params)
    cache = Path(params.get_param_path('LiveTorqueParameters'))
    cache.write_bytes(b'stale learned values from another starting point')
    first = TorqueEstimator(cp, allow_learning=True)
    assert (first.offline_latAccelFactor, first.offline_friction) == seed
    assert first.filtered_params['latAccelFactor'].x == pytest.approx(seed[0])
    assert first.filtered_params['frictionCoefficient'].x == pytest.approx(seed[1])
    assert first.min_lataccel_factor < seed[0] < first.max_lataccel_factor
    assert not cache.exists()  # a new starting point never inherits old learned values
    marker = Path(seed_marker_path(params)).read_bytes()
    cache.write_bytes(b'progress learned from this starting point')
    TorqueEstimator(cp, allow_learning=True)
    assert cache.exists() and Path(seed_marker_path(params)).read_bytes() == marker  # same seed: progress kept
    params.put(DOCUMENT_KEY, json.loads(serialize_document({str(cp.carFingerprint): manual_profile(cp, factor=0.98)})), block=True)
    third = TorqueEstimator(cp, allow_learning=True)
    assert third.offline_latAccelFactor == pytest.approx(cp.lateralTuning.torque.latAccelFactor * 0.98)
    assert not cache.exists() and Path(seed_marker_path(params)).read_bytes() != marker
  with saved(ControllerMode.STARPILOT) as (cp, params):
    other = TorqueEstimator(cp, allow_learning=True)
    assert other.seed is None and other.offline_latAccelFactor == cp.lateralTuning.torque.latAccelFactor


def test_learned_progress_survives_reboots():
  # Dec 5: the starting-point marker was a loose params file outside the native key table, so the manager's
  # startup cleanup deleted it at every boot, and each boot then threw away the torque values learned so far.
  from openpilot.selfdrive.locationd.torqued import TorqueEstimator, seed_marker_path
  from openpilot.starpilot.tests.manager_start import manager_start
  with saved() as (cp, params):
    cache, marker = Path(params.get_param_path('LiveTorqueParameters')), Path(seed_marker_path(params))
    TorqueEstimator(cp, allow_learning=True)
    assert marker.exists()
    for drive in range(3):
      progress = f'progress learned on drive {drive}'.encode()
      cache.write_bytes(progress)
      manager_start(params)
      assert marker.exists(), 'the startup cleanup must not delete the starting-point marker'
      TorqueEstimator(cp, allow_learning=True)
      assert cache.read_bytes() == progress, 'a reboot must not discard learned progress'


def test_clearing_manual_values_forgets_the_old_starting_point():
  from openpilot.selfdrive.locationd.torqued import TorqueEstimator, seed_marker_path
  with saved() as (cp, params):
    cache, marker = Path(params.get_param_path('LiveTorqueParameters')), Path(seed_marker_path(params))
    TorqueEstimator(cp, allow_learning=True)
    assert marker.exists()
    params.put(DOCUMENT_KEY, json.loads(serialize_document({str(cp.carFingerprint): manual_profile(cp, factor=None, friction=None)})),
               block=True)
    TorqueEstimator(cp, allow_learning=True)
    assert not marker.exists()
    cache.write_bytes(b'progress learned from the vehicle values')
    params.put(DOCUMENT_KEY, json.loads(serialize_document({str(cp.carFingerprint): manual_profile(cp)})), block=True)
    again = TorqueEstimator(cp, allow_learning=True)
    assert not cache.exists(), 'the same manual values entered again start the learner from them'
    assert (again.offline_latAccelFactor, again.offline_friction) == sonata_learning_seed(cp, params)


def test_sonata_manual_coordinates_are_starting_points_not_locks():
  cp = sonata_cp()
  values = dict.fromkeys(NAMES, 0.) | {'center_taper_max': .01, 'ff_gain_left': .005}
  sonata = ManualCoordinates(context(cp, 'sonata'), tuple(values.items())).validate()
  starpilot = ManualCoordinates(context(cp, 'starpilot'), tuple(values.items())).validate()
  assert sonata.locked == () and sonata.starting_values == {'center_taper_max': .01, 'ff_gain_left': .005}
  assert set(starpilot.locked) == {'center_taper_max', 'ff_gain_left'}
  assert revision_for_manual(sonata) == REVISION and revision_for_manual(starpilot) != REVISION


def test_first_sonata_trial_may_move_a_manual_value(tmp_path):
  from openpilot.starpilot.flm.offroad_store import KEY, MAX_BYTES, RouteScope, startup_row
  from openpilot.starpilot.flm.offroad_worker import _save_route_trial
  from openpilot.starpilot.saved_source import read_saved
  cp = sonata_cp()
  with OpenpilotPrefix():
    params = Params()
    params.put(LEARNING_KEY, replace_preference(None, cp, True), block=True)
    params.put(CONTROLLER_KEY, json.loads(replace_mode(None, cp, ControllerMode.SONATA)), block=True)
    prior = dict.fromkeys(ROUTE_NAMES, 0.) | {'ff_gain_left': .005, 'center_taper_max': .01}
    selected = ManualCoordinates(context(cp, 'sonata', recovered=True), tuple(prior.items()), automatic=()).validate()
    params.put(DOCUMENT_KEY, json.loads(serialize_document({str(cp.carFingerprint): manual_profile(cp, None, None, selected)})), block=True)
    scope = RouteScope(selected.context[0], 'selected-controller', 'a' * 64, 'b' * 64, '0', 'sonata', 'torque')
    # Auto tune moves the manually set center taper further (0.010 -> 0.011): allowed for the Sonata controller.
    row = {'scope': scope.document(), 'previous': prior, 'values': dict(prior, center_taper_max=.011),
           'route_sha256s': ['c' * 64], 'source_start_ns': 1, 'source_end_ns': 2, 'completed_wall_ns': 3,
           'analysis_sha256': 'd' * 64, 'sequence': 1, 'state': 'ready_for_next_drive'}
    assert _save_route_trial(params, cp, row, expected=None, authorized=lambda: True)
    assert startup_row(params, scope)[0]['values']['center_taper_max'] == .011
    assert read_saved(params, KEY, MAX_BYTES)[1]


def test_auto_learn_replay_rebuilds_the_selected_sonata_controller():
  # Regression: replay compared the rebuilt controller against the car's default policy and refused every
  # Sonata-controller replay with "selected policy mismatch".
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory
  from openpilot.starpilot.lateral.controller_selection import SONATA_POLICY
  from openpilot.starpilot.lateral.sonata_policy import SonataTorquePolicy
  from openpilot.starpilot.lateral.sonata_hybrid_policy import SonataHybridTorquePolicy
  cp = sonata_cp()
  controller, _ = SelectedControllerFactory(cp, ControllerMode.SONATA).create()
  assert controller.controller_policy == SONATA_POLICY
  assert isinstance(controller.starpilot_extension.policy, SonataTorquePolicy)
  controller, _ = SelectedControllerFactory(cp, ControllerMode.STARPILOT).create()
  assert controller.controller_policy == 'sonata_hybrid'
  assert isinstance(controller.starpilot_extension.policy, SonataHybridTorquePolicy)


def test_non_hybrid_sonata_keeps_its_upstream_policy():
  # Regression: the upstream non-hybrid Sonata policy is also named 'sonata'; it must never get the Hybrid controller.
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  from openpilot.starpilot.lateral.hkg_vehicle_policy import HKGVehicleTorquePolicy
  cp = interfaces[CAR.HYUNDAI_SONATA].get_non_essential_params(CAR.HYUNDAI_SONATA)
  controller = LatControlTorque(cp.as_reader(), interfaces[CAR.HYUNDAI_SONATA](cp), .01, controller_mode=ControllerMode.STARPILOT)
  assert controller.controller_policy == 'sonata'
  assert isinstance(controller.starpilot_extension.policy, HKGVehicleTorquePolicy)
  with pytest.raises(ValueError):
    replace_mode(None, cp, ControllerMode.SONATA)
