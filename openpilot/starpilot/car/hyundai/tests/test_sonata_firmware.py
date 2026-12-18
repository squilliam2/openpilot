"""The same firmware inventory must retain a Sonata trial across reboots."""

from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import RadarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarParams
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.car import card
from openpilot.starpilot.car.hyundai.sonata_firmware import retain_firmware_order
from openpilot.starpilot.flm.offroad_runtime import current_scope
from openpilot.starpilot.flm.offroad_store import KEY, NAMES, RouteStorage, startup_row
from openpilot.starpilot.flm.offroad_worker import unjudgeable_wander_trials
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.lateral.controller_selection import ControllerMode, replace_mode
from openpilot.starpilot.lateral.learning_preferences import KEY as LEARNING_KEY, replace_preference
from openpilot.starpilot.schema_cache import get_cache, put_cache
from openpilot.starpilot.vehicle_preferences import VehicleStartupPreferences


def sonata(order=(0, 1, 2, 3)):
  platform = CAR.HYUNDAI_SONATA_HYBRID
  cp = interfaces[platform].get_non_essential_params(platform)
  cp.carVin = '12345678901234567'
  eps = {'ecu': 'eps', 'address': 2000, 'fwVersion': b'eps', 'request': [b'\x22\xf1\x00']}
  camera = {'ecu': 'fwdCamera', 'address': 2001, 'fwVersion': b'lane'}
  inventory = [eps, camera, eps, dict(eps, bus=1)]
  cp.carFw = [inventory[i] for i in order]
  return cp


def test_live_publication_carries_existing_trial_and_history_without_rewriting_receipts():
  prior, fresh = sonata(), sonata((3, 2, 0, 1))
  with OpenpilotPrefix(), patch.object(card, 'REPLAY', False):
    params = Params()
    params.put_bool('OpenpilotEnabledToggle', True, block=True)
    params.put(LEARNING_KEY, replace_preference(None, prior, True), block=True)
    card.Car(CI=CarInterface(prior), RI=RadarInterface(prior))
    with CarParams.from_bytes(params.get('CarParams')) as published:
      prior = published.as_builder()
  with OpenpilotPrefix(), patch.object(card, 'REPLAY', False):
    params = Params()
    params.put_bool('OpenpilotEnabledToggle', True, block=True)
    params.put(LEARNING_KEY, replace_preference(None, prior, True), block=True)
    put_cache(params, 'CarParamsPersistent', prior, block=True)
    previous_scope = current_scope(prior, params)
    assert previous_scope.controller_mode == 'sonata'
    # An old rlog is still bound to its own exact original digest.
    recorded = prior.as_reader().as_builder()
    recorded.carFw = fresh.to_dict()['carFw']
    other = current_scope(recorded, params)
    assert other.cp_sha256 != previous_scope.cp_sha256
    zero = dict.fromkeys(NAMES, 0.)
    trial = {'scope': previous_scope.document(), 'previous': zero, 'values': dict(zero, friction_threshold_mid=-.005),
                 'route_sha256s': ['c' * 64], 'source_start_ns': 1, 'source_end_ns': 2, 'completed_wall_ns': 3,
                 'analysis_sha256': 'd' * 64, 'sequence': 1, 'state': 'ready_for_next_drive'}
    assert RouteStorage(params).save(trial, expected=None, authorized=lambda: True)
    saved = params.get(KEY)
    rows = {previous_scope.key(): trial}
    cache = {'d' * 64: {'kind': 'next_drive_trial', 'configured_after_route': '0000002a--0000000001', 'wander_trial': {}}}
    route = '0000002b--0000000002'
    assert unjudgeable_wander_trials(cache, rows, other, route) == [previous_scope]
    owner = card.Car(CI=CarInterface(fresh), RI=RadarInterface(fresh))
    with CarParams.from_bytes(params.get('CarParams')) as published:
      actual = current_scope(published, params)
      assert actual == previous_scope
      assert owner._feedback_cp_sha256 == actual.cp_sha256
      assert startup_row(params, actual)[0] == trial
      assert unjudgeable_wander_trials(cache, rows, actual, route) == []
    with CarParams.from_bytes(get_cache(params, 'CarParamsPrevRoute')) as previous:
      assert previous.to_dict() == prior.to_dict()
    assert car_params_digest(recorded) == other.cp_sha256
    assert params.get(KEY) == saved
    params.put('AutoSteeringLearningReset', '1' * 32, block=True)
    reset = current_scope(fresh, params)
    assert reset != actual and startup_row(params, reset)[0] is None


@pytest.mark.parametrize('change', ['vin', 'firmware', 'request', 'address', 'duplicate', 'safety', 'tune', 'other_car', 'other_mode', 'disabled', 'invalid'])
def test_real_configuration_or_inventory_change_does_not_bind_previous_order(change):
  prior, fresh = sonata(), sonata((3, 2, 0, 1))
  preferences = VehicleStartupPreferences()
  if change == 'vin':
    fresh.carVin = '22345678901234567'
  elif change == 'firmware':
    fresh.carFw[1].fwVersion = b'new'
  elif change == 'request':
    fresh.carFw[1].request = [b'\x22\xf1\x01']
  elif change == 'address':
    fresh.carFw[1].address += 1
  elif change == 'duplicate':
    fresh.carFw[1].bus = 1  # same set of unique ECUs, different multiplicities
  elif change == 'safety':
    fresh.safetyConfigs[0].safetyParam ^= 1
  elif change == 'tune':
    fresh.lateralTuning.torque.friction += .01
  elif change == 'other_car':
    prior.carFingerprint = fresh.carFingerprint = CAR.HYUNDAI_SONATA
  elif change == 'other_mode':
    preferences = replace(preferences, controller_selection=replace_mode(None, fresh, ControllerMode.STARPILOT))
  elif change == 'disabled':
    preferences = replace(preferences, controller_enabled=False)
  elif change == 'invalid':
    preferences = replace(preferences, controller_selection=b'invalid')
  before = fresh.to_dict()
  retain_firmware_order(fresh, prior, preferences)
  assert fresh.to_dict() == before


@pytest.mark.parametrize('source', ['replay', 'missing', 'invalid'])
def test_recorded_or_unverified_input_is_untouched(source):
  prior, fresh = sonata(), sonata((3, 2, 0, 1))
  before = fresh.to_dict()
  with OpenpilotPrefix(), patch.object(card, 'REPLAY', source == 'replay'):
    params = Params()
    if source == 'replay':
      put_cache(params, 'CarParamsPersistent', prior, block=True)
    elif source == 'invalid':
      params.put('CarParamsPersistent', prior.to_bytes(), block=True)
    instance = card.Car.__new__(card.Car)
    instance.params, instance.CP = params, fresh
    instance.save_previous_car_params(VehicleStartupPreferences())
    assert fresh.to_dict() == before

def test_sonata_classic_long_firmware_order_is_stable_before_publication():
  from opendbc.car import gen_empty_fingerprint
  platform = CAR.HYUNDAI_SONATA_HYBRID
  fingerprints = gen_empty_fingerprint()
  fingerprints[0][0x391] = 8

  def start(order, previous=None):
    fresh = CarInterface.get_params(platform, fingerprints, [], True, False, False)
    fresh.carVin = '12345678901234567'
    fresh.carFw = sonata(order).to_dict()['carFw']

    def synthetic_car(*args, pre_create_hook, **kwargs):
      return CarInterface(pre_create_hook(fresh, platform, fingerprints, fresh.carFw))

    with OpenpilotPrefix(), patch.object(card, 'REPLAY', False), patch.object(card, 'get_car', synthetic_car), \
         patch.object(card.Car, 'startup_diagnostic_admission', return_value=True), \
         patch.object(card.messaging, 'recv_one_retry', return_value=SimpleNamespace(can=[object()])), \
         patch.object(card, 'can_comm_callbacks', return_value=(list, Mock(side_effect=AssertionError('Unexpected CAN send')))):
      params = Params()
      params.put_bool('OpenpilotEnabledToggle', True, block=True)
      params.put_bool('AlphaLongitudinalEnabled', True, block=True)
      if previous is not None:
        put_cache(params, 'CarParamsPersistent', previous, block=True)
      instance = card.Car()
      owner = instance.vehicle_startup.owner
      assert owner is not None and owner.label == 'Classic LONG' and owner.published
      with CarParams.from_bytes(params.get('CarParams')) as published:
        assert owner.prepared_for(published)
        return published.as_builder()

  first = start((0, 1, 2, 3))
  shuffled = (3, 2, 0, 1)
  second = start(shuffled, first)
  assert first.to_dict() == second.to_dict()

  # Reject a near match in the previous route, even if the firmware is a permutation.
  prior = first.as_reader().as_builder()
  prior.safetyConfigs[0].safetyParam ^= 1
  unmatched = start(shuffled, prior)
  assert unmatched.to_dict()['carFw'] == sonata(shuffled).to_dict()['carFw']
  assert unmatched.to_dict()['safetyConfigs'] == first.to_dict()['safetyConfigs']

  # Any change after preparation must still fail at the original publication guard.
  archive = card.Car.save_previous_car_params

  for field in ('firmware', 'order', 'safety'):
    def change_after_prepare(instance, *args, field=field, **kwargs):
      archive(instance, *args, **kwargs)
      assert instance.vehicle_startup.owner.prepared_for(instance.CP)
      if field == 'firmware':
        instance.CP.carFw[0].fwVersion = b'changed'
      elif field == 'order':
        instance.CP.carFw = sonata(shuffled).to_dict()['carFw']
      else:
        instance.CP.safetyConfigs[0].safetyParam ^= 1

    with patch.object(card.Car, 'save_previous_car_params', change_after_prepare), \
         pytest.raises(RuntimeError, match='Classic LONG CP differs from its prepared startup decision'):
      start(shuffled, first)
