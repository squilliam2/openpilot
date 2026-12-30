"""Older original recordings are history only, including when a parked review resumes."""
import bz2
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.starpilot.flm import offroad_backfill as history, offroad_display, offroad_worker
from openpilot.starpilot.flm.offroad_daemon import history_power_ready
from openpilot.starpilot.flm.offroad_route import RouteInputCancelled, latest_route
from openpilot.starpilot.flm.offroad_worker import OffroadWorker, pending_routes
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.tests.test_offroad_backend import scope
from openpilot.starpilot.flm.tests.test_offroad_fault_isolation import recording
from openpilot.starpilot.power.offroad_preferences import KEY, PowerPolicy, encode
from openpilot.starpilot.schema_cache import put_cache


def route(n):
  return f'{n % 2**32:08x}--aaaaaaaaaa'


def test_gap_and_rollover_do_not_promote_old_or_ambiguous_inputs(tmp_path):
  root = tmp_path / 'logs'
  for i in (1, 0, -1, -5, -7, -8, -10, -11):
    recording(root, i % 2**32)
  (root / (route(1) + '--0')).rename(root / ('fffffff8--bbbbbbbbbb--0'))
  recording(root, 2)
  latest = next(row for row in history.route_inventory(root)['routes'] if row['routeId'] == route(0))
  captures = []
  assert [row['routeId'] for row in pending_routes(root, latest, on_inventory=captures.append)] == [route(i) for i in (0, -1, -5, -7)]
  assert history.older_routes(root, latest, inventory=captures[0]) == history.older_routes(root, latest)
  assert [row['routeId'] for row in history.older_routes(root, latest)] == [route(-10), route(-11)]
  anchor = {'routeId': None, 'loggerCounter': 0}
  assert history.older_routes(root, anchor) == history.older_routes(root, latest)
  for value in (True, None, -1, 2**32, '0', 1.0):
    assert not history.older_routes(root, dict(anchor, loggerCounter=value))
  assert not history.older_routes(root, dict(anchor, routeId='invalid'))


def test_power_is_an_extra_work_gate_only(tmp_path):
  params = Params(str(tmp_path))
  peripheral = SimpleNamespace(voltage=12040, pandaType='cuatro')
  device = SimpleNamespace(thermalStatus='ok')  # No onboard battery level.
  sm = {'deviceState': device, 'peripheralState': peripheral}
  assert history_power_ready(sm, params)
  Path(params.get_param_path(KEY)).write_bytes(encode(PowerPolicy(True, 2, 123)))
  assert not history_power_ready(sm, params)
  peripheral.voltage = 12400
  assert history_power_ready(sm, params)
  for owner, name, bad in ((peripheral, 'voltage', 0), (peripheral, 'pandaType', 'unknown'), (device, 'thermalStatus', 'critical')):
    old = getattr(owner, name)
    setattr(owner, name, bad)
    assert not history_power_ready(sm, params)
    setattr(owner, name, old)
  params.put_bool('DoShutdown', True, block=True)
  assert not history_power_ready(sm, params)


def library(tmp_path, monkeypatch, size=10):
  root = tmp_path / 'logs'
  cp = car.CarParams.new_message(brand='hyundai', carFingerprint='HYUNDAI_SONATA_HYBRID')
  cp.lateralTuning.init('torque').latAccelFactor = 3.
  for n in range(1, size + 1):
    _, path, raw = recording(root, n)
    if n <= size - 8:
      frames = [row.as_builder() for row in log.Event.read_multiple_bytes(bz2.decompress(raw))]
      frames[0].carParams = cp
      path.write_bytes(bz2.compress(b''.join(frame.to_bytes() for frame in frames)))
  params = Params(str(tmp_path / 'params'))
  params.put('CurrentRoute', route(size), block=True)
  params.put('RouteCount', size + 1, block=True)
  put_cache(params, 'CarParamsPersistent', cp)
  profile = replace(scope(), controller_mode='sonata', cp_sha256=car_params_digest(cp))
  def make_worker():
    return OffroadWorker(params, root, tmp_path / 'cache', permitted=lambda: True, older_permitted=lambda: True,
                         scope_for=lambda *_: profile)
  worker = make_worker()
  newest = latest_route(params, root, permitted=lambda: True, inventory_only=True)
  active = pending_routes(root, newest)
  assert len(active) == 8
  for current in active:
    worker.cache.checkpoint({'input_fingerprint': worker._snapshot(current), 'result': {
      'status': 'collecting', 'reason': 'active_review', 'completed_route': current['routeId'],
      'analysis_counts': {'active_lateral_request_rows': 0}}})
  observed = []
  def remember(cache, assessment, selected, settings, *, older):
    assert older and selected == profile and settings and not assessment.evidence_sources
    observed.append(assessment.receipt.route_id)
  monkeypatch.setattr(offroad_display, 'record_observation', remember)
  return worker, make_worker, observed


def test_first_eight_unchanged_and_older_history_resumes_without_reprocessing(tmp_path, monkeypatch):
  worker, make_worker, observed = library(tmp_path, monkeypatch, size=44)
  progress = []
  def files():
    return {f.name: f.read_bytes() for f in worker.cache.directory.iterdir() if f.name != 'older-inputs.json'}
  original = files()
  worker.on_progress = progress.append
  for n in (36, 35, 34):
    status = worker.run_once()
    assert status['completed_route'] == route(44) and status['reason'] == 'active_review'
    assert observed[-1] == route(n)
    assert worker.parked_analysis_due()
  assert (progress[-1]['recording_position'], progress[-1]['recording_total']) == (11, 44)
  from openpilot.starpilot.flm.offroad_daemon import StatusReport
  from openpilot.starpilot.flm.training_report import read_report

  status = StatusReport(path=tmp_path / 'report.json', clock_ns=lambda: 10**9)
  status.analyzing({'reason': 'analyzing_last_completed_drive', 'analysis_progress': progress[-1]})
  status.publish()
  details = read_report(status.path, now_ns=10**9)['current']['details']
  assert details['Historical observation only'] and details['Parked recording queue'] == [11, 44]
  assert 'Recorded coordinate recommendations' not in details
  restarted = make_worker()
  restarted.run_once()
  assert observed == [route(n) for n in (36, 35, 34, 33)]
  assert files() == original and not worker.cache.route_reviews() and not worker.cache.reviewed_inputs()
  assert worker.params.get('AutomaticSteeringProfiles') is None


@pytest.mark.parametrize('cause', ['power', 'offroad', 'controller', 'mode_changed', 'logger', 'source', 'newest_source', 'newest'])
def test_active_or_unverified_inputs_take_precedence(tmp_path, monkeypatch, cause):
  worker, _, observed = library(tmp_path, monkeypatch)
  if cause == 'power':
    worker.older_permitted = lambda: False
  elif cause == 'controller':
    worker.scope_for = lambda *_: scope()
  elif cause == 'newest':
    latest = latest_route(worker.params, worker.root, permitted=lambda: True, inventory_only=True)
    (worker.root / (latest['routeId'] + '--0') / 'rlog.bz2').touch()
    def ready(*a, **kw):
      assert kw['selected_route']['routeId'] == latest['routeId']
      raise RouteInputCancelled('newest first')
    worker.assessor = ready
    monkeypatch.setattr(offroad_worker, 'RECORDED_ASSESSOR', ready)
  else:
    def interrupt(_):
      if cause == 'offroad':
        worker.permitted = lambda: False
      elif cause == 'logger':
        worker.params.put('RouteCount', 12, block=True)
      elif cause in ('source', 'newest_source'):
        (worker.root / (route(2 if cause == 'source' else 10) + '--0') / 'rlog.bz2').touch()
      else:
        worker.params.put_bool('SafeMode', True, block=True)
    worker.on_progress = interrupt
  if cause == 'newest':
    with pytest.raises(RouteInputCancelled, match='newest first'):
      worker.run_once()
  else:
    worker.run_once()
  assert not observed and not worker.cache.reviewed_inputs(older=True)


@pytest.mark.parametrize('failure', ['power', 'shutdown', 'write', 'inventory'])
def test_interrupted_observation_is_retried_and_disk_errors_back_off(tmp_path, monkeypatch, failure):
  worker, restart, observed = library(tmp_path, monkeypatch)
  normal = offroad_display.record_observation
  calls = []

  def interrupted(*args, **kwargs):
    calls.append(True)
    if failure == 'power':
      worker.older_permitted = lambda: False
    elif failure == 'shutdown':
      worker.permitted = lambda: False
    elif failure == 'write':
      return False
    else:
      raise OSError('No space left')

  monkeypatch.setattr(offroad_display, 'record_observation', interrupted)
  assert worker.run_once()['reason'] == 'active_review'
  assert not worker.cache.reviewed_inputs(older=True)
  if failure in ('write', 'inventory'):
    assert worker.older_retry_after > history.time.monotonic()
    assert worker.run_once()['reason'] == 'active_review'
    assert calls == [True]
  monkeypatch.setattr(offroad_display, 'record_observation', normal)
  assert restart().run_once()['reason'] == 'active_review'
  assert observed == [route(2)] and list(worker.cache.reviewed_inputs(older=True)) == [route(2)]


@pytest.mark.parametrize('duplicate', [False, True])
def test_history_survives_a_missing_or_ambiguous_newest_recording_after_restart(tmp_path, monkeypatch, duplicate):
  worker, restart, observed = library(tmp_path, monkeypatch)
  worker.params.remove('CurrentRoute')
  if duplicate:
    (worker.root / (route(9) + '--0')).rename(worker.root / '0000000a--bbbbbbbbbb--0')
  else:
    (worker.root / (route(10) + '--0')).rename(tmp_path / 'unavailable')
  latest = latest_route(worker.params, worker.root, permitted=lambda: True, inventory_only=True)
  assert latest['routeId'] is None and latest['loggerCounter'] == 10
  assert not any(r['routeId'] in (route(1), route(2)) for r in pending_routes(worker.root, latest))
  # The latest missing drive still has its own error. Neither candidate for its hash is reviewed.
  worker.cache.checkpoint({'input_fingerprint': worker._snapshot(latest), 'result': {
    'status': 'unavailable', 'reason': latest['selection_error'], 'analysis_counts': {'active_lateral_request_rows': 0}}})
  original = worker.cache.checkpoints()
  assert restart().run_once()['reason'] == latest['selection_error']
  assert observed == [route(2)]
  assert restart().run_once()['reason'] == latest['selection_error']
  assert observed == [route(2), route(1)]
  assert worker.cache.checkpoints() == original
  assert not worker.cache.route_reviews() and not worker.cache.reviewed_inputs()
  assert worker.params.get('AutomaticSteeringProfiles') is None


def test_external_power_requires_the_detached_comma_four(tmp_path):
  params = Params(str(tmp_path))
  params.put_bool('IsOffroad', True, block=True)
  Path(params.get_param_path(KEY)).write_bytes(encode(PowerPolicy(True, 2, 125)))
  panda = log.PandaState.new_message(pandaType='cuatro', harnessStatus='notConnected', safetyModel='noOutput', voltage=5100)
  device = log.DeviceState.new_message(deviceType='mici', started=False, thermalStatus='ok')
  peripheral = log.PeripheralState.new_message(pandaType='cuatro', voltage=5100)
  sm = {'deviceState': device, 'pandaStates': [panda], 'peripheralState': peripheral}
  for owner, name, bad in (
    (device, 'deviceType', 'tizi'), (device, 'started', True), (device, 'thermalStatus', 'overheated'),
    (peripheral, 'pandaType', 'unknown'), (peripheral, 'voltage', 4700), (peripheral, 'voltage', 5300),
    (peripheral, 'voltage', 11600), (panda, 'harnessStatus', 'normal'), (panda, 'harnessStatus', 'flipped'),
    (panda, 'ignitionCan', True), (panda, 'ignitionLine', True), (panda, 'controlsAllowed', True),
    (panda, 'pandaType', 'tres'), (panda, 'safetyModel', 'hyundai'),
    (panda, 'voltage', 0), (panda, 'voltage', 11600), (panda, 'voltage', 12900),
    (panda, 'heartbeatLost', True), (panda, 'faultStatus', 'faultTemp'), (panda, 'faultStatus', 'faultPerm'),
  ):
    assert history_power_ready(sm, params)
    old = getattr(owner, name)
    setattr(owner, name, bad)
    assert not history_power_ready(sm, params)
    setattr(owner, name, old)
  for pandas in ([], [panda, panda], [SimpleNamespace()]):
    assert not history_power_ready(dict(sm, pandaStates=pandas), params)
  for flag in ('ForcePowerDown', 'DoShutdown', 'DoReboot'):
    params.put_bool(flag, True, block=True)
    assert not history_power_ready(sm, params)
    params.put_bool(flag, False, block=True)
  assert history_power_ready(sm, params)


def test_unseen_originals_survive_restarts_before_reanalysis_of_older_results(tmp_path, monkeypatch):
  worker, restart, observed = library(tmp_path, monkeypatch, size=12)
  # A prior build got through two drives before the device shut down.
  worker.cache.mark_reviewed({route(n): 'a' * 64 for n in (4, 3)}, older=True)
  initial = worker.cache.checkpoints()
  positions = []
  for expected in (2, 1, 4, 3):
    worker = restart()
    worker.on_progress = lambda row: positions.append(row['recording_position'])
    assert worker.run_once()['completed_route'] == route(12)
    assert observed[-1] == route(expected)
    assert positions[-1] == 13 - expected
    assert worker.cache.checkpoints() == initial
    if expected == 1:
      assert worker.parked_analysis_due()
  assert restart().run_once()['completed_route'] == route(12)
  assert observed == [route(n) for n in (2, 1, 4, 3)]
  assert worker.params.get('AutomaticSteeringProfiles') is None
