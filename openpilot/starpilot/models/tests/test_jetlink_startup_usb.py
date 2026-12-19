"""Run modeld's one-time preparation and its real background join on simulated USB."""
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from jetlink.client import LateReplies
from jetlink.comma import gadget
from jetlink.openpilot import Jetlink, joining, link, warp
from jetlink.openpilot.testing import RecordingLog


class FakeWarp:
  output = object()

  def start(self, frame, big_frame, tfm, big_tfm):
    pass

  def wait(self):
    pass


@pytest.fixture
def bench(monkeypatch, tmp_path):
  status = SimpleNamespace(error=None, attached=False, kind='usb', ios=False)
  monkeypatch.setattr(gadget, 'FFS_MOUNT', tmp_path)
  monkeypatch.setattr(gadget, 'build_error', lambda: status.error)
  monkeypatch.setattr(gadget, 'gadget_error', lambda: status.error)
  monkeypatch.setattr(gadget, 'write_record', lambda *_: None)
  monkeypatch.setattr(gadget, 'link_state', lambda: (status.kind, None))
  monkeypatch.setattr(gadget, 'built_for_ios', lambda: status.ios)
  monkeypatch.setattr(gadget, 'udc_state', lambda: 'configured' if status.attached else None)
  monkeypatch.setattr(warp, 'init_device', Mock())
  monkeypatch.setattr(joining, 'background_thread', lambda: None)
  monkeypatch.setattr(joining, 'REJOIN_DELAY', .02)
  monkeypatch.setattr(link, 'present_early', Mock())
  bus = Mock()
  bus.dial = None  # the USB gadget, not a phone dialed over Wi-Fi
  monkeypatch.setattr(link, 'Link', Mock(return_value=bus))
  parts = Mock()
  parts.log = RecordingLog()
  parts.settings.mode.return_value = 'usb'
  parts.enabled.return_value = True
  parts.warps.built.return_value = True
  parts.op.model_warp.return_value = FakeWarp()
  parts.op.in_control.return_value = True
  # StarPilot's adapter hooks, said rather than left to Mock: no engaged
  # warm-up (the shadow) unless a test asks for one, and no early-warp cameras
  parts.op.engaged_swap = None
  parts.op.shadow_strain = None
  parts.op.camera_clients.return_value = None
  # jetlink 0.11's connect reads the model's extra inputs (spec.ModelSpec.extra_input_names): none here
  spec = SimpleNamespace(sha256='1' * 64, nbytes=100, model_hw=(256, 512), extra_input_names=())
  parts.spec.load.return_value = parts.spec.ready_spec.return_value = spec
  parts.models.selected_model.return_value = {'oid': spec.sha256, 'size': spec.nbytes}
  parts.models.heard.side_effect = lambda response, sent: response
  parts.models.shipped_model_path.return_value = None
  client = bus.open.return_value
  client.hello.return_value = {'cached_models': [spec.sha256], 'loaded': spec.sha256}
  client.ensure_engine.return_value = spec
  big = SimpleNamespace(run=Mock(return_value='big'), close=Mock(), behind=False, lat_delay=0., chestnut=True, spec=spec)
  monkeypatch.setattr(joining, 'JetlinkModelState', Mock(return_value=big))
  ready, checked = Event(), Event()

  def report(stage, fraction, text, *, code, **kwargs):
    if code == 'ready_waiting_window':
      ready.set()

  parts.progress.report.side_effect = report
  log_warning = parts.log.warning

  def warning(msg, *args):
    log_warning(msg, *args)
    if 'not joined yet' in msg:
      checked.set()

  parts.log.warning = warning
  small = SimpleNamespace(run=Mock(return_value='small'), chestnut=False)
  return SimpleNamespace(parts=parts, api=Jetlink(parts), bus=bus, ep=tmp_path / 'ep0', status=status,
                         small=small, ready=ready, checked=checked)


@pytest.mark.parametrize('failure', ['missing', 'owner-error'])
def test_owner_appears_after_modeld_startup(bench, failure):
  b = bench
  if failure == 'owner-error':
    b.ep.touch()
    b.status.error = 'not ready yet'
  assert b.api.prepare()
  warp.init_device.assert_called_once()
  worker = b.api.attach(b.small, 1928, 1208)
  assert worker is not None
  try:
    assert b.checked.wait(3)
    link.present_early.assert_not_called()
    b.bus.open.assert_not_called()
    for _ in range(joining.SMALL_WARMUP_FRAMES + 1):
      assert worker.run(None, None, {}) == 'small'
    b.ep.touch()
    b.status.attached = True
    b.status.error = None
    assert b.ready.wait(3), b.parts.log.lines()
    assert worker.run(None, None, {}) == 'small'
    b.parts.op.in_control.return_value = False
    assert worker.run(None, None, {}) == 'big'
    assert worker.handovers == 1
    b.bus.open.assert_called_once()
    b.bus.open.return_value.hello.assert_called_once()
    warp.init_device.assert_called_once()
  finally:
    worker.close()
    worker._thread.join(2)
    assert not worker._thread.is_alive()


@pytest.mark.parametrize('change', ['off', 'ios', 'chestnut', 'unknown-kind', 'phone-owner', 'phone-interface'])
def test_deferred_join_rechecks_mode_before_open(bench, change):
  b = bench
  assert b.api.prepare()
  b.ep.touch()
  b.status.attached = True
  if change in ('off', 'ios'):
    b.parts.settings.mode.return_value = change
  elif change == 'chestnut':
    b.parts.enabled.return_value = False
  elif change == 'phone-interface':
    b.status.ios = True
  else:
    b.status.kind = None if change == 'unknown-kind' else 'cable'
  worker = b.api.attach(b.small, 1928, 1208)
  assert worker is not None
  try:
    assert b.checked.wait(3)
    assert worker.run(None, None, {}) == 'small'
    b.bus.open.assert_not_called()
    link.present_early.assert_not_called()
  finally:
    worker.close()
    worker._thread.join(2)
    assert not worker._thread.is_alive()


class WarmingBig:
  """The parts of JetlinkModelState that a warm-up beside the small model (the shadow) and a drive use."""
  def __init__(self, spec, client):
    self.spec, self.client = spec, client
    self.behind = None
    self.held = False
    self.lat_delay = 0.
    self.chestnut = True
    self.ahead_paused = self.warming = False
    self.warmed = 0
    self.run = Mock(return_value='big')
    self.close = Mock()

  def prepare(self, bufs, transforms, inputs):
    pass

  def send(self, want_telemetry=False):
    pass

  def end(self, after_enqueue=None, shadow=False):
    self.warmed += shadow
    return 'big plan'

  def stop_ahead(self, wait=True):
    pass


def test_owner_appears_while_engaged_warms_up_beside_the_small_model(bench, monkeypatch):
  # StarPilot's engaged join on the deferred USB path: the link comes up with
  # openpilot in control, the large model runs beside the small one, which
  # drives and publishes, and takes over once their plans agree
  b = bench
  compared = []

  def agree(small_plan, large_plan, inputs):
    compared.append((small_plan, large_plan))
    return True

  b.parts.op.engaged_swap = lambda: agree
  b.parts.op.shadow_strain = lambda: (lambda: None)
  client = b.bus.open.return_value
  client.late_replies = LateReplies()
  client.late_replies.record(60000, 500, 61000)
  big = WarmingBig(b.parts.spec.load.return_value, client)
  monkeypatch.setattr(joining, 'JetlinkModelState', Mock(return_value=big))
  assert b.api.prepare()
  worker = b.api.attach(b.small, 1928, 1208)
  assert worker is not None
  try:
    assert b.checked.wait(3)
    for _ in range(joining.SMALL_WARMUP_FRAMES + 1):
      assert worker.run(None, None, {}) == 'small'
    b.ep.touch()
    b.status.attached = True
    assert b.ready.wait(3), b.parts.log.lines()
    published = [worker.run(None, None, {}) for _ in range(joining.SHADOW_MIN_FRAMES + 5)]
    # in control throughout: the small model's frames until the warm-up is done, the large model's after
    first_big = published.index('big')
    assert set(published[:first_big]) == {'small'} and set(published[first_big:]) == {'big'}
    # the frame that earns the switch is still the small model's: the large model drives from the next
    assert first_big == joining.SHADOW_MIN_FRAMES
    assert big.warmed == joining.SHADOW_MIN_FRAMES
    assert compared and set(compared) == {('small', 'big plan')}
    assert worker.handovers == 1
    # what it held beside the small model is not counted against it driving
    assert client.late_replies.count == 0
    b.bus.open.assert_called_once()
    link.present_early.assert_not_called()
  finally:
    worker.close()
    worker._thread.join(2)
    assert not worker._thread.is_alive()


@pytest.mark.parametrize('reason', ['disabled', 'ios', 'no-warp'])
def test_original_vetoes_still_apply(bench, reason):
  if reason == 'disabled':
    bench.parts.enabled.return_value = False
  elif reason == 'ios':
    bench.parts.settings.mode.return_value = 'ios'
  else:
    bench.parts.warps.built.return_value = False
  assert not bench.api.prepare()
  assert bench.api.attach(bench.small, 1928, 1208) is None
  warp.init_device.assert_not_called()


def test_existing_interface_still_uses_early_presentation(bench):
  bench.ep.touch()
  bench.status.attached = True
  assert bench.api.prepare()
  worker = bench.api.attach(bench.small, 1928, 1208)
  assert worker is not None
  try:
    link.present_early.assert_called_once()
    assert bench.ready.wait(3)
  finally:
    worker.close()
    worker._thread.join(2)
    assert not worker._thread.is_alive()


@pytest.mark.parametrize('stop_at', ['before', 'during', 'configured'])
def test_stopping_aborts_the_host_wait(bench, stop_at, monkeypatch):
  stop = Event()
  if stop_at == 'before':
    stop.set()
  elif stop_at == 'during':
    monkeypatch.setattr(gadget, 'time', SimpleNamespace(monotonic=lambda: 0., sleep=lambda dt: stop.set()))
  else:
    bench.status.attached = True
    bench.bus.open.side_effect = lambda: stop.set() or bench.bus.open.return_value
  with pytest.raises(InterruptedError):
    link.connect_patiently(bench.bus, stop.is_set)
  assert bench.bus.open.call_count == int(stop_at != 'before')
  bench.bus.close.assert_called_once()
  bench.bus.open.return_value.hello.assert_not_called()
