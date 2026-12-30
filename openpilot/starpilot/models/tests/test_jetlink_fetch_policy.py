"""The large model's download and StarPilot's network policy (Wi-Fi only): nothing goes out over a refused network, and
a provisioning run that has to wait for one says it is waiting, not that it failed."""
import logging
from types import SimpleNamespace

import pytest

from jetlink.client import EngineMissing
from jetlink.comma import network
from jetlink.openpilot import fetch, link, provision
from jetlink.openpilot.models import Models

LOG = logging.getLogger("test_jetlink_fetch_policy")
MODEL = {"oid": "ab" * 32, "size": 900 << 20, "name": "big"}


@pytest.fixture
def models(tmp_path, monkeypatch):
  m = Models.__new__(Models)
  m.op = SimpleNamespace(log=LOG)
  monkeypatch.setattr(m, "selected_model", lambda: MODEL, raising=False)
  monkeypatch.setattr(m, "model_path", lambda model: tmp_path / "big.onnx", raising=False)
  monkeypatch.setattr(m, "has_file", lambda model: False, raising=False)
  m.attempts = []
  monkeypatch.setattr(m, "_fetch_once", lambda *a: m.attempts.append(a) or tmp_path / "big.onnx", raising=False)
  return m


@pytest.mark.parametrize("route", [network.CELL, network.NONE])
def test_a_refused_network_starts_no_download(models, monkeypatch, route):
  monkeypatch.setattr(network, "route_kind", lambda routes=None: route)
  with pytest.raises(fetch.NotAllowed):
    models.fetch_shipped_model(block=fetch.network_block)
  assert models.attempts == []


def test_a_stop_starts_no_download(models):
  with pytest.raises(fetch.Stopped):
    models.fetch_shipped_model(should_stop=lambda: True)
  assert models.attempts == []


def test_wifi_downloads(models, monkeypatch):
  monkeypatch.setattr(network, "route_kind", lambda routes=None: network.WIFI)
  assert models.fetch_shipped_model(block=fetch.network_block) is not None
  assert len(models.attempts) == 1


class Progress:
  def __init__(self):
    self.reports = []

  def report(self, state, *a, **k):
    self.reports.append(state)

  report_with_eta = report

  def clear(self):
    pass


def test_a_run_waiting_for_wifi_is_unfinished_not_failed(monkeypatch):
  monkeypatch.setattr(network, "route_kind", lambda routes=None: network.CELL)
  progress = Progress()

  def refused(**kwargs):
    reason = fetch.network_block()
    assert reason is not None
    raise fetch.NotAllowed(reason)

  parts = SimpleNamespace(log=LOG, progress=progress, spec=SimpleNamespace(clear_ready=lambda: None),
                          models=SimpleNamespace(selected_model=lambda: MODEL, adopt=lambda: None,
                                                 shipped_model_path=lambda: None, fetch_shipped_model=refused))
  run = provision.ProvisioningRun(parts)
  monkeypatch.setattr(run, "hello", dict)
  monkeypatch.setattr(link, "identity", lambda parts, entry: (MODEL["oid"], MODEL["size"]))

  def ensure(*a, **k):
    raise EngineMissing("the server has no model")

  monkeypatch.setattr(link, "ensure", ensure)
  assert run.provision() is False
  assert progress.reports[-1] == "waiting" and "failed" not in progress.reports


@pytest.mark.parametrize('interface', ['bnep0', 'bnep12', 'spuplink0'])
def test_model_fetch_waits_on_a_phone_uplink(models, monkeypatch, interface):
  monkeypatch.setattr(network, 'default_route', lambda routes=None: interface)
  with pytest.raises(fetch.NotAllowed):
    models.fetch_shipped_model(block=fetch.network_block)
  assert models.attempts == []
