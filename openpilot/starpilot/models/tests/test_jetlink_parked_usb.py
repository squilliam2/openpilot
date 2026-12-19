"""Original owner loop with the physical cable, lease, process and clock simulated."""
from unittest import TestCase
from unittest.mock import Mock, patch

from jetlink.comma import owner


class TestParkedUsb(TestCase):
  def setUp(self):
    self.settings = Mock()
    self.settings.offroad.return_value = True
    self.settings.marks.return_value = {'model': 1}
    self.proc = owner.Owner(['provision'], settings=self.settings, chestnut_ids=())
    o = self.proc
    o.mode = 'usb'
    o.built_ios = False
    o.transport = Mock()
    self.lender = Mock(lent=False)
    o.lender = self.lender
    o.port = Mock()
    o.cable = Mock(held=False)
    for name in ('ensure_lender', 'ensure_steered', 'settle', 'hold', 'stop_worker'):
      setattr(o, name, Mock())
    o.ensure_gadget = Mock(return_value=True)
    o.open_link = Mock(return_value=True)
    o.switch_mode = Mock(return_value=False)
    o.far_end_sleeps = Mock(return_value=False)
    self.device = self.enterContext(patch.object(owner, 'gadget'))
    self.device.pending_shutdown.return_value = None
    self.clock = self.enterContext(patch.object(owner, 'time')).monotonic
    self.now = 100.
    self.spawn = self.enterContext(patch.object(owner.subprocess, 'Popen'))
    self.spawn.return_value.poll.return_value = None
    self.device.host_attached.return_value = True
    o.note_marks()
    o.configured = True
    self.tick(True)

  def tick(self, configured, cc=1, steps=1):
    self.device.host_attached.return_value = configured
    self.device.cc_orientation.return_value = cc
    for _ in range(steps):
      self.now += .5
      self.clock.return_value = self.now
      # what step() read this step, as step() passes it
      self.proc.link_step(False, self.settings.offroad())

  def step(self, configured, cc=1, mode='usb'):
    """One whole owner step, the way jetlinkd runs it."""
    self.settings.mode.return_value = mode
    self.device.host_attached.return_value = configured
    self.device.cc_orientation.return_value = cc
    self.now += .5
    self.clock.return_value = self.now
    self.proc.step()

  def test_whole_steps_and_a_step_without_the_port_breaks_the_observations(self):
    o = self.proc
    o.tuned = 'usb'
    for name in ('steer_draw', 'release_tuning', 'close_link'):
      setattr(o, name, Mock())
    self.settings.holds_port.side_effect = lambda mode=None: mode in ('usb', 'ios')
    # a step set to Wi-Fi between two detached ones: the port was not ours to look at
    self.step(False, 0)
    self.step(False, 0, mode='wifi')
    self.assertFalse(o.usb_absent)
    self.step(False, 0)
    self.step(True)
    self.spawn.assert_not_called()
    # two in a row, then the host comes back: one check
    self.step(False, 0)
    self.step(False, 0)
    self.step(True)
    self.spawn.assert_called_once()

  def test_unplug_replug_checks_once_and_remains_quiet_after_completion(self):
    self.tick(False, 0, 30)
    self.spawn.assert_not_called()
    self.tick(True, steps=6)
    self.spawn.assert_called_once()
    self.spawn.return_value.poll.return_value = 0
    self.spawn.return_value.returncode = 0
    self.tick(True, steps=50)
    self.spawn.assert_called_once()
    self.tick(False, 0, 8)
    self.tick(True)
    self.assertEqual(self.spawn.call_count, 2)

  def test_reset_unknown_and_one_sample_never_rearm(self):
    for cc in (1, 2, None):
      self.tick(False, cc, 6)
      self.tick(True, steps=3)
    self.tick(False, 0)
    self.tick(True, steps=4)
    self.spawn.assert_not_called()

  def test_no_extra_probe_or_work_during_drive_loan_or_running_worker(self):
    self.settings.offroad.return_value = False
    self.tick(False, 0, 6)
    self.tick(True)
    self.settings.offroad.return_value = True
    self.lender.lent = True
    self.tick(False, 0, 6)
    self.tick(True)
    self.lender.lent = False
    self.proc.worker = Mock()
    self.proc.worker.poll.return_value = None
    self.tick(False, 0, 6)
    self.tick(True)
    self.device.cc_orientation.assert_not_called()
    self.spawn.assert_not_called()

  def test_failed_preparation_respects_backoff(self):
    self.proc.unfinished = True
    self.proc.next_worker = 1000.
    self.tick(False, 0, 6)
    self.tick(True, steps=6)
    self.spawn.assert_not_called()

  def test_a_drive_or_a_reset_breaks_the_detach_observations(self):
    self.tick(False, 0)
    self.settings.offroad.return_value = False
    self.tick(False, 0)
    self.settings.offroad.return_value = True
    self.tick(False, 0)
    self.tick(False, 1)
    self.tick(False, 0)
    self.tick(True)
    self.spawn.assert_not_called()

  def test_replug_onroad_waits_for_park_and_loan_release(self):
    self.tick(False, 0, 8)
    self.settings.offroad.return_value = False
    self.tick(True, steps=8)
    self.settings.offroad.return_value = True
    self.lender.lent = True
    self.tick(True)
    self.lender.lent = False
    self.tick(True)
    self.spawn.assert_not_called()
    self.now += owner.LEASE_SETTLE
    self.tick(True)
    self.spawn.assert_called_once()

  def test_iphone_and_unsettled_loan_are_excluded(self):
    self.proc.built_ios = True
    self.proc.watch_the_port = Mock()
    self.tick(False, 0, 8)
    self.proc.built_ios = False
    self.proc.lease_settled = 500.
    self.tick(False, 0, 8)
    self.proc.lease_settled = 0.
    self.tick(True)
    self.device.cc_orientation.assert_not_called()
    self.spawn.assert_not_called()
