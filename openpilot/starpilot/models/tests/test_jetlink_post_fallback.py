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
