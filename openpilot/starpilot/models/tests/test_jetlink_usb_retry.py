import unittest
from unittest.mock import Mock, patch

from jetlink.openpilot import joining
from jetlink.transport.base import LinkError


class Clock:
  def __init__(self, stop_at=None):
    self.now = 0.
    self.stop_at = stop_at

  def wait(self, seconds):
    self.now += seconds
    return self.is_set()

  def is_set(self):
    return self.stop_at is not None and self.now >= self.stop_at


class TestTransportRetry(unittest.TestCase):
  def setUp(self):
    self.state = object.__new__(joining.JoiningModelState)
    self.clock = Clock()
    self.state._stop = Mock(spec=Clock, wraps=self.clock)
    self.state._log = Mock()
    self.state._replugged = False
    self.state._rejoin_at = 0.

  def wait(self, error, attached, kind='usb'):
    with patch.object(joining, 'gadget') as device, patch.object(joining, 'time') as timer:
      device.link_state.return_value = (kind, None)
      device.host_attached.side_effect = attached
      timer.monotonic.side_effect = lambda: self.clock.now
      return self.state._wait_after_connect_error(error, 5.)

  def test_configured_again_only_once_per_streak(self):
    self.assertFalse(self.wait(LinkError(), lambda: not .25 <= self.clock.now < .75))
    self.assertEqual(self.clock.now, .75)
    self.assertTrue(self.state._replugged)
    self.assertFalse(self.wait(LinkError(), [False, True]))
    self.assertEqual(self.clock.now, 5.75)
    self.assertEqual(self.state._rejoin_at, 0.)

  def test_initially_detached(self):
    self.assertFalse(self.wait(TimeoutError(), [False, True]))
    self.assertEqual(self.clock.now, joining.REPLUG_POLL)

  def test_static_host_or_disconnected(self):
    for attached in (True, False):
      self.assertFalse(self.wait(LinkError(), lambda attached=attached: attached))
      self.assertFalse(self.state._replugged)
    self.assertEqual(self.clock.now, 10.)

  def test_phone_unknown_kind_and_non_transport_errors(self):
    explicit = LinkError()
    explicit.retry_after = 5.
    for kind, error in [('cable', LinkError()), (None, TimeoutError()), ('usb', RuntimeError()), ('usb', explicit)]:
      self.assertFalse(self.wait(error, [], kind))
    self.assertFalse(self.state._replugged)
    self.assertEqual(self.clock.now, 20.)

  def test_close_cancels_without_another_probe(self):
    self.clock.stop_at = .25
    self.assertTrue(self.wait(LinkError(), [False]))
    self.assertFalse(self.state._replugged)
