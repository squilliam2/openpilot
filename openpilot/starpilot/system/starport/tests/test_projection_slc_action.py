import json
import tempfile
from pathlib import Path

from openpilot.starpilot.system.starport.projection_slc_action import MAX_AGE_NS, SlcActionReceiver, SlcActionSender
from openpilot.starpilot.ui.onroad_state import SlcActionKind, SlcUiRequest


def test_request_round_trips_and_malformed_input_is_dropped():
  # AF_UNIX paths are short on macOS; pytest's tmp_path is not.
  with tempfile.TemporaryDirectory(dir='/tmp') as directory:
    path = Path(directory) / 's.sock'
    receiver, sender = SlcActionReceiver(path), SlcActionSender(path)
    try:
      request = SlcUiRequest(SlcActionKind.ADOPT, 'drive-1', 7, 9, 22.0)
      assert sender.send(request)
      sender.sock.sendto(b'not json', str(path))
      sender.sock.sendto(b'{"kind": "explode"}', str(path))
      assert receiver.drain() == [request]
      assert receiver.drain() == []
    finally:
      sender.close()
      receiver.close()


def test_experimental_request_round_trips_and_rejects_malformed_values():
  from openpilot.starpilot.ui.onroad_state import OnroadRequest
  now = 2 * MAX_AGE_NS
  with tempfile.TemporaryDirectory(dir='/tmp') as directory:
    path = Path(directory) / 's.sock'
    receiver, sender = SlcActionReceiver(path), SlcActionSender(path, clock=lambda: now)
    try:
      # The native token is not visible to the projection and is not sent.
      assert sender.send(OnroadRequest('set_experimental', True, 'projection-token'))
      assert not sender.send(OnroadRequest('set_experimental', None))
      assert not sender.send(OnroadRequest('open_settings', True))
      sender.sock.sendto(b'{"kind": "set_experimental", "value": "yes", "requested": 1}', str(path))
      sender.sock.sendto(b'{"kind": "set_experimental", "value": false}', str(path))
      sender.sock.sendto(b'{"kind": "set_experimental", "value": false, "requested": true}', str(path))
      sender.sock.sendto(b'[1]', str(path))
      assert receiver.drain(now) == [OnroadRequest('set_experimental', True)]
      sender.sock.sendto(json.dumps({'kind': 'set_experimental', 'value': False,
                                     'requested': now - MAX_AGE_NS - 1}).encode(), str(path))
      assert receiver.drain(now) == []
    finally:
      sender.close()
      receiver.close()


def test_legacy_experimental_taps_cannot_change_driving_mode(monkeypatch):
  from types import SimpleNamespace as NS
  from unittest.mock import Mock
  from openpilot.starpilot.ui import runtime_app
  from openpilot.starpilot.ui.onroad_state import OnroadRequest
  from openpilot.starpilot.ui.shell import ShellMode

  # Older projections can send this legacy wire format. The retired action has no live binding.
  session = runtime_app.StarShellSession.__new__(runtime_app.StarShellSession)
  session._native_favorite_actions = Mock(side_effect=AssertionError('unexpected favorite lookup'))
  session.slc_actions = Mock()
  session._projection_slc = Mock()
  session._projection_slc.drain.return_value = [OnroadRequest('set_experimental', value) for value in (True, False)]
  monkeypatch.setattr(runtime_app, 'ui_state', NS(started=True, replay_clock=None))
  for mode in (ShellMode.ONROAD, ShellMode.HOME):
    session._mode = mode
    session._poll_projection_slc(7)
    session._projection_slc.drain.assert_called_once_with(7)
    session._projection_slc.drain.reset_mock()
  session.slc_actions.dispatch.assert_not_called()


def test_native_poll_routes_only_live_speed_limit_requests(monkeypatch):
  from types import SimpleNamespace as NS
  from unittest.mock import Mock
  from openpilot.starpilot.ui import runtime_app
  from openpilot.starpilot.ui.onroad_state import OnroadRequest

  slc = SlcUiRequest(SlcActionKind.ACCEPT, 'drive-1', 7, 9, 22.0)
  session = runtime_app.StarShellSession.__new__(runtime_app.StarShellSession)
  session.slc_actions = Mock()
  session._projection_slc = Mock()
  session._projection_slc.drain.return_value = [OnroadRequest('set_experimental', True), slc]
  for started, replay in ((False, None), (True, object()), (True, None)):
    monkeypatch.setattr(runtime_app, 'ui_state', NS(started=started, replay_clock=replay))
    session._poll_projection_slc(7)
    session._projection_slc.drain.assert_called_once_with(7)
    session._projection_slc.drain.reset_mock()
    if started and replay is None:
      session.slc_actions.dispatch.assert_called_once_with(slc)
    else:
      session.slc_actions.dispatch.assert_not_called()


def test_projected_wheel_tap_hits_the_drawn_wheel_on_a_1280x720_head_unit():
  from dataclasses import replace
  from openpilot.starpilot.system.starport.projection_geometry import projection_geometry
  from openpilot.starpilot.system.starport.projection_layout import default_layout_for_viewport, projection_customization
  from openpilot.starpilot.ui.onroad_customization import default_document, offset, widget_size
  from openpilot.starpilot.ui.onroad_state import OnroadInput, OnroadRequest, OnroadState, SpeedLimitObservation
  geometry = projection_geometry(1280, 720)
  width = geometry.logical_width
  assert width == 1920
  customization = projection_customization(default_layout_for_viewport((width, geometry.logical_height)), default_document())
  state = replace(OnroadState(True, True, 15, 80, SpeedLimitObservation()), customization=customization,
                  experimental_available=True, viewport_width=width)
  # Where SteeringWheelWidget.render draws it on a canvas `width` wide.
  dx, dy = offset(customization, 'large', 'steering_wheel')
  size, _ = widget_size(customization, 'large', 'steering_wheel')
  x, y = width - 146 - 96 + dx + size / 2, 45 + dy + size / 2
  emitted = []
  gesture = OnroadInput(emitted.append)
  gesture.press(x, y, state)
  assert gesture.claimed
  gesture.release(x, y, state)
  assert emitted == [OnroadRequest('set_experimental', True, '')]
  # The comma's default width put the target off the drawn wheel.
  gesture.press(x, y, replace(state, viewport_width=2160.0))
  assert not gesture.claimed


def test_projected_taps_tolerate_touchscreen_drift():
  from dataclasses import replace
  from openpilot.starpilot.system.starport.projection_geometry import projection_geometry
  from openpilot.starpilot.system.starport.projection_layout import default_layout_for_viewport, projection_customization
  from openpilot.starpilot.ui.onroad_customization import default_document, offset, widget_size
  from openpilot.starpilot.ui.onroad_state import OnroadInput, OnroadRequest, OnroadState, SpeedLimitObservation
  geometry = projection_geometry(1280, 720)
  width = geometry.logical_width
  customization = projection_customization(default_layout_for_viewport((width, geometry.logical_height)), default_document())
  state = replace(OnroadState(True, True, 15, 80, SpeedLimitObservation()), customization=customization,
                  experimental_available=True, viewport_width=width)
  dx, dy = offset(customization, 'large', 'steering_wheel')
  size, _ = widget_size(customization, 'large', 'steering_wheel')
  x, y = width - 146 - 96 + dx + size / 2, 45 + dy + size / 2
  emitted = []
  gesture = OnroadInput(emitted.append, slop=30)
  gesture.press(x, y, state)
  gesture.move(x + 12, y - 9, state)
  gesture.release(x + 15, y - 12, state)
  assert emitted == [OnroadRequest('set_experimental', True, '')]
  gesture.press(x, y, state)
  gesture.release(x + 40, y, state)
  assert len(emitted) == 1
