"""Parked review can only start from steering settings accepted by the selected startup owner."""
from pathlib import Path

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.flm import offroad_runtime as runtime, offroad_worker as worker
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, context, load
from openpilot.starpilot.flm.offroad_store import KEY
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.runtime_adapter_registry import digest
from openpilot.starpilot.lateral.controller_selection import ControllerMode, replace_mode
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, FieldChoice, PlatformProfile, serialize_document


@pytest.fixture
def hybrid(tmp_path):
  with OpenpilotPrefix():
    params = Params(str(tmp_path / 'params'))
    cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
    cp.carVin = '1G1FZ6S07N4100001'
    params.put_bool('OpenpilotEnabledToggle', True, block=True)
    Path(params.get_param_path('LateralControllerSelection')).write_bytes(replace_mode(None, cp, ControllerMode.SONATA))
    yield cp, params


def save(cp, params, token, *, amount=.024):
  tune = cp.lateralTuning.torque
  basis = (tune.latAccelFactor, tune.latAccelOffset, tune.friction)
  values = dict.fromkeys(ROUTE_NAMES, 0.) | {'center_taper_max': amount}
  manual = ManualCoordinates(context(cp, 'sonata', recovered=True), tuple(values.items()), token, None if token else ()).validate()
  profile = PlatformProfile(basis, FieldChoice(), FieldChoice(), manual_coordinates=manual)
  raw = serialize_document({str(cp.carFingerprint): profile})
  Path(params.get_param_path(DOCUMENT_KEY)).write_bytes(raw)
  return raw


def startup(cp, params):
  ci, controller = runtime._current_controller(cp, params)
  manual, status = load(cp, 'sonata', params)
  if manual is not None and not manual.compatible(cp, ci, controller, params):
    status = 'context_changed'
  effects, why = runtime.configure(cp, ci, controller, params, manual_status=status)
  return controller.route_flm_scope, effects, why


@pytest.mark.parametrize('profile', ['absent', 'local', 'matching', 'cleared', 'stale', 'disabled'])
def test_parked_scope_tracks_registered_owner(hybrid, profile):
  cp, params = hybrid
  before = None
  if profile != 'absent':
    token = digest(runtime.current_compatibility(cp, params)) if profile in ('matching', 'disabled') else '' if profile == 'local' else 'f' * 64
    before = save(cp, params, token, amount=0. if profile == 'cleared' else .024)
  if profile == 'disabled':
    params.put_bool('ForceAutoTuneOff', True, block=True)
  scope, effects, status = startup(cp, params)
  if profile in ('stale', 'disabled'):
    assert scope is None and effects is None and status == 'configuration_unavailable'
    for check in (runtime.current_scope, worker._current_scope):
      with pytest.raises(ValueError, match='recovered' if profile == 'stale' else 'off'):
        check(cp, params)
  else:
    assert scope is not None and runtime.current_scope(cp, params) == worker._current_scope(cp, params) == scope
    if profile in ('local', 'matching'):
      assert dict(effects.values)['center_taper_max'] == .024
    else:
      assert effects is None
  assert not Path(params.get_param_path(KEY)).exists()
  if before is not None:
    assert Path(params.get_param_path(DOCUMENT_KEY)).read_bytes() == before


def test_parked_worker_does_not_seed_a_recovered_profile_after_controller_change(hybrid, monkeypatch, tmp_path):
  cp, params = hybrid
  params.put_bool('TurnAssist', True, block=True)
  token = digest(runtime.current_compatibility(cp, params))
  before = save(cp, params, token)
  assert startup(cp, params)[0] == worker._current_scope(cp, params)
  params.put_bool('TurnAssist', False, block=True)
  assert digest(runtime.current_compatibility(cp, params)) != token
  assert startup(cp, params)[0] is None
  route = {'routeId': '00000011--bbbbbbbbbb'}
  monkeypatch.setattr(worker, 'latest_route', lambda *args, **kwargs: route)
  monkeypatch.setattr(worker, 'pending_routes', lambda *args, **kwargs: [route])

  def assess(_, root, previous, *, permitted):
    assert permitted()
    previous(cp)
    pytest.fail('A rejected recovered map reached the parked assessor')

  runner = worker.OffroadWorker(params, tmp_path, tmp_path / 'cache', permitted=lambda: True, assessor=assess)
  with pytest.raises(ValueError, match='recovered') as error:
    runner.run_once()
  failure = runner.record_failure(error.value)
  assert failure['status'] == 'unavailable' and not failure['configuration_changed'] and not failure['route_skipped']
  assert not Path(params.get_param_path(KEY)).exists()
  assert Path(params.get_param_path(DOCUMENT_KEY)).read_bytes() == before
  params.put_bool('TurnAssist', True, block=True)
  assert startup(cp, params)[0] == worker._current_scope(cp, params)
