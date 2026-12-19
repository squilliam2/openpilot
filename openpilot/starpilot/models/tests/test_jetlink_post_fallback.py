"""Exercise a mid-drive reconnect through StarPilot's actual control predicate."""
from queue import Queue
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from jetlink.openpilot import joining
from jetlink.openpilot.testing import RecordingLog
from jetlink.transport.base import LinkError
from openpilot.starpilot.models.tests.jetlink_fixture import ARMED_PAUSED, AXES_IDLE, rule


@pytest.mark.parametrize('failure', ['transport', 'lag', 'dropped_camera_frames'])
def test_rejoin_while_engaged_waits_for_controls_and_aol(monkeypatch, failure):
  # Use real join and frame threads with no hardware, device files, or retry sleeps.
  monkeypatch.setattr(joining, 'background_thread', lambda: None)
  monkeypatch.setattr(joining.gadget, 'write_record', lambda *_: None)
  monkeypatch.setattr(joining.gadget, 'cc_orientation', lambda: 1)
  monkeypatch.setattr(joining.gadget, 'host_attached', lambda: True)
  monkeypatch.setattr(joining.gadget, 'link_kind', lambda: 'usb')
  monkeypatch.setattr(joining.gadget, 'link_state', lambda: ('usb', None))
  monkeypatch.setattr(joining, 'REJOIN_DELAY_QUICK', 0.)
  monkeypatch.setattr(joining, 'REJOIN_DELAY', 0.)

  idle = SimpleNamespace(allowedLatch=False, lateralArmed=False)
  intent = Mock(return_value=idle)
  monkeypatch.setattr('openpilot.starpilot.aol.wire.decode_intent', intent)
  drive = SimpleNamespace(enabled=False, active=False)
  op = rule({'selfdriveState': drive}, {'aolIntentWire': b'intent', 'aolAxisState': AXES_IDLE})
  ready = Queue()

  def report(stage, fraction, text, *, code, **kwargs):
    if code == 'ready_waiting_window':
      ready.put(code)

  def model():
    return SimpleNamespace(run=Mock(return_value='big'), chestnut=True, lat_delay=0., behind=False, close=Mock())

  first, second = model(), model()
  small = SimpleNamespace(run=Mock(return_value='small'), chestnut=False)
  # The first retry fails too. No cable event or manual action triggers the next one.
  connect = Mock(side_effect=[(first, None), LinkError('host not ready'), (second, None)])
  reset = Mock()
  worker = joining.JoiningModelState(small, connect, lambda client, spec: client, reset_small=reset,
                                     in_control=op.in_control, progress=SimpleNamespace(report=report, clear=Mock()),
                                     log=RecordingLog())

  def frame():
    return worker.run(None, None, {})

  try:
    ready.get(timeout=3)
    for _ in range(joining.SMALL_WARMUP_FRAMES):
      assert frame() == 'small'
    assert frame() == 'big'
    drive.enabled = drive.active = True
    if failure == 'transport':
      first.run.side_effect = LinkError('USB lost')
    elif failure == 'lag':
      first.behind = True
      assert frame() == 'big'
    else:
      worker.frame_drop_ratio = joining.DROP_LIMIT + .001
    assert frame() == 'small'
    worker.frame_drop_ratio = 0.
    reset.assert_called_once_with()
    ready.get(timeout=3)
    assert connect.call_count == 3
    assert worker.big_model_available and worker.big_model_state == 'ready'
    assert frame() == 'small'
    drive.enabled = drive.active = False
    intent.return_value = ARMED_PAUSED
    assert frame() == 'small'
    intent.return_value = idle
    op._aol.alive['aolIntentWire'] = False
    assert frame() == 'small'
    op._aol.alive['aolIntentWire'] = True
    op._sm.valid['carControl'] = False
    assert frame() == 'small'
    second.run.assert_not_called()
    op._sm.valid['carControl'] = True
    assert frame() == 'big'
    second.run.assert_called_once()
    assert worker.big_model_state == 'running'
  finally:
    worker.close()
    worker._thread.join(timeout=3)
    assert not worker._thread.is_alive()


class WarmingModel:
  """A large model as the shadow drives it: sent each frame beside the small
  model, then read, and driving alone once promoted."""
  def __init__(self):
    self.client = SimpleNamespace(dead=False, leave=Mock(), close=Mock())
    self.chestnut, self.lat_delay, self.held, self.behind = True, 0., False, None
    self.ahead_paused = self.warming = False
    self.sent = self.driven = 0
    self.close = Mock()

  def prepare(self, bufs, transforms, inputs):
    pass

  def send(self, want_telemetry=False):
    self.sent += 1

  def end(self, after_enqueue=None, shadow=False):
    return 'big'

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.driven += 1
    return 'big'

  def stop_ahead(self, wait=True):
    pass

  def forget_holds(self):
    pass


@pytest.mark.parametrize('replug', [False, True], ids=['retry', 'replug'])
def test_rejoin_while_engaged_warms_up_beside_the_small_model(monkeypatch, replug):
  # StarPilot's engaged swap: the rejoined model warms up beside the small one
  # and drives once their plans agree, engaged all along. With `replug` the
  # retry after the failed connect waits a long backoff, which only the host
  # coming back on the cable can cut short
  host = {'attached': True}

  def host_attached():
    # a host that left is back by the next poll
    was, host['attached'] = host['attached'], True
    return was

  monkeypatch.setattr(joining, 'background_thread', lambda: None)
  monkeypatch.setattr(joining.gadget, 'write_record', lambda *_: None)
  monkeypatch.setattr(joining.gadget, 'cc_orientation', lambda: 1)
  monkeypatch.setattr(joining.gadget, 'host_attached', host_attached)
  monkeypatch.setattr(joining.gadget, 'link_kind', lambda: 'usb')
  monkeypatch.setattr(joining.gadget, 'link_state', lambda: ('usb', None))
  monkeypatch.setattr(joining, 'REJOIN_DELAY_QUICK', 0.)
  monkeypatch.setattr(joining, 'REJOIN_DELAY', 60. if replug else 0.)
  monkeypatch.setattr(joining, 'REPLUG_POLL', .01)
  monkeypatch.setattr(joining, 'SHADOW_MIN_FRAMES', 6)
  monkeypatch.setattr(joining, 'SHADOW_AGREE_FRAMES', 3)

  monkeypatch.setattr('openpilot.starpilot.aol.wire.decode_intent',
                      Mock(return_value=SimpleNamespace(allowedLatch=False, lateralArmed=False)))
  drive = SimpleNamespace(enabled=False, active=False)
  op = rule({'selfdriveState': drive}, {'aolIntentWire': b'intent', 'aolAxisState': AXES_IDLE})
  ready = Queue()

  def report(stage, fraction, text, *, code, **kwargs):
    if code == 'ready_waiting_window':
      ready.put(code)

  def unplugged(*args, **kwargs):
    host['attached'] = not replug
    raise LinkError('host not ready')

  first, second = WarmingModel(), WarmingModel()
  small = SimpleNamespace(run=Mock(return_value='small'), chestnut=False)
  agreed = []

  def agree(small_out, big_out, inputs):
    agreed.append((small_out, big_out))
    return True

  links = iter([lambda: (first, None), unplugged, lambda: (second, None)])
  connect = Mock(side_effect=lambda *args, **kwargs: next(links)())
  log = RecordingLog()
  worker = joining.JoiningModelState(small, connect, lambda client, spec: client, reset_small=Mock(),
                                     in_control=op.in_control, progress=SimpleNamespace(report=report, clear=Mock()),
                                     log=log, agree=agree)

  def frame():
    return worker.run(None, None, {})

  try:
    ready.get(timeout=3)
    for _ in range(joining.SMALL_WARMUP_FRAMES):
      assert frame() == 'small'
    assert frame() == 'big'
    drive.enabled = drive.active = True
    assert op.in_control()
    first.run = Mock(side_effect=LinkError('USB lost'))
    assert frame() == 'small'
    # the connect after the loss fails; the backoff after it is the full 60 s
    # with `replug`, and the test gives it 3
    ready.get(timeout=3)
    assert connect.call_count == 3
    assert log.has('host not ready')
    assert worker.big_model_state == 'ready'
    outs = [frame() for _ in range(joining.SHADOW_MIN_FRAMES)]
    assert outs == ['small'] * joining.SHADOW_MIN_FRAMES
    assert second.sent == joining.SHADOW_MIN_FRAMES and second.warming and not second.driven
    assert agreed and all(pair == ('small', 'big') for pair in agreed)
    assert op.in_control()
    assert frame() == 'big'
    assert second.driven == 1 and not second.warming
    assert worker.big_model_state == 'running'
  finally:
    worker.close()
    worker._thread.join(timeout=3)
    assert not worker._thread.is_alive()
