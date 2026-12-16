"""A native chestnut's loss soft-disables; a Jetlink hand-back keeps the small model driving."""
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from jetlink.openpilot.hooks import Hooks
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events, ET, EventName
from openpilot.selfdrive.selfdrived.helpers import (JETLINK_ABSENT_AFTER_S, JETLINK_ABSENT_ALERT, JETLINK_ABSENT_SHOW_S, jetlink_absent_alert,
                                                    jetlink_in_control, jetlink_lost_alert, update_jetlink_absent,
                                                    update_jetlink_swaps)
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.starpilot.aol.runtime import AxisDecision
from openpilot.starpilot.models import jetlink_adapter
from openpilot.starpilot.models.tests.jetlink_fixture import ARMED_PAUSED, AXES_IDLE, rule


class Sources:
  def __init__(self):
    self.data = {name: getattr(messaging.new_message(name), name) for name in ('modelV2', 'deviceState', 'carControl')}
    self.seen = dict.fromkeys(self.data, True)
    self.alive = dict.fromkeys(self.data, True)
    self.valid = dict.fromkeys(self.data, True)

  def __getitem__(self, key):
    return self.data[key]


def fixture(chestnut=None):
  drive = SelfdriveD.__new__(SelfdriveD)
  vars(drive)['params'] = SimpleNamespace(get=lambda key: chestnut, get_bool=lambda key: False)
  drive._refresh_chestnut_status()
  vars(drive)['sm'] = Sources()
  drive.enabled = True
  drive.big_model_active = drive.big_model_chestnut = drive.big_model_failed = False
  drive.events = Events()
  return drive


class TestBigModelStatus(unittest.TestCase):
  def test_failure_edge_restarts_settling_once_until_recovery(self):
    drive = fixture(True)
    drive.sm['deviceState'].chestnutPresent = True
    drive.big_model_ready_t = -1.0
    drive.sm['modelV2'].big = True
    with patch('openpilot.selfdrive.selfdrived.helpers.time.monotonic', side_effect=[50.0, 70.0]) as clock:
      self.assertFalse(drive.update_big_model_status())
      self.assertEqual(drive.big_model_ready_t, -1.0)
      clock.assert_not_called()
      drive.sm['modelV2'].big = False
      self.assertTrue(drive.update_big_model_status())
      self.assertEqual(drive.big_model_ready_t, 50.0)
      self.assertIn(EventName.bigModelFailed, drive.events.names)
      self.assertTrue(drive.update_big_model_status())
      self.assertEqual(drive.big_model_ready_t, 50.0)
      clock.assert_called_once_with()
      drive.sm['modelV2'].big = True
      self.assertFalse(drive.update_big_model_status())
      drive.sm['modelV2'].big = False
      self.assertTrue(drive.update_big_model_status())
      self.assertEqual(drive.big_model_ready_t, 70.0)
      self.assertEqual(clock.call_count, 2)

  def test_unattributed_big_model_demotion_retains_native_failure(self):
    drive = fixture()
    drive.sm['modelV2'].big = True
    self.assertFalse(drive.update_big_model_status())
    self.assertTrue(drive.big_model_active)
    self.assertFalse(drive.big_model_chestnut)
    drive.sm['modelV2'].big = False
    self.assertTrue(drive.update_big_model_status())
    self.assertIn(EventName.bigModelFailed, drive.events.names)
    self.assertTrue(drive.events.contains(ET.SOFT_DISABLE))

  def test_native_chestnut_loss_still_soft_disables(self):
    drive = fixture(True)
    drive.sm['deviceState'].chestnutPresent = True
    drive.sm['modelV2'].big = True
    self.assertFalse(drive.update_big_model_status())
    self.assertTrue(drive.big_model_chestnut)
    drive.sm['modelV2'].big = False
    self.assertTrue(drive.update_big_model_status())
    self.assertIn(EventName.bigModelFailed, drive.events.names)
    self.assertTrue(drive.events.contains(ET.SOFT_DISABLE))
    self.assertTrue(drive.events.contains(ET.PERMANENT))

  def test_remote_execution_does_not_inherit_failed_chestnut_startup_marker(self):
    drive = fixture(False)
    drive.sm['modelV2'].big = True
    self.assertFalse(drive.update_big_model_status())
    self.assertFalse(drive.big_model_chestnut)
    drive.sm['modelV2'].big = False
    self.assertTrue(drive.update_big_model_status())
    self.assertTrue(drive.events.contains(ET.SOFT_DISABLE))

  def test_stale_or_invalid_remote_output_cannot_clear_failure(self):
    for field in ('alive', 'valid'):
      with self.subTest(field=field):
        drive = fixture()
        drive.sm['modelV2'].big = True
        self.assertFalse(drive.update_big_model_status())
        getattr(drive.sm, field)['modelV2'] = False
        self.assertTrue(drive.update_big_model_status())
        self.assertIn(EventName.bigModelFailed, drive.events.names)

  def test_local_small_and_unseen_remote_never_report_execution(self):
    drive = fixture()
    self.assertFalse(drive.update_big_model_status())
    self.assertFalse(drive.big_model_active)
    drive.sm['modelV2'].big = True
    drive.sm.seen['modelV2'] = False
    self.assertFalse(drive.update_big_model_status())
    self.assertFalse(drive.big_model_active)
    self.assertNotIn(EventName.bigModelFailed, drive.events.names)

  def test_actual_aol_lateral_execution_latches_until_all_axes_disengage(self):
    for axis in ('latActive', 'longActive'):
      with self.subTest(axis=axis):
        drive = fixture()
        drive.enabled = False
        setattr(drive.sm['carControl'], axis, True)
        drive.sm['modelV2'].big = True
        self.assertFalse(drive.update_big_model_status())
        self.assertTrue(drive.big_model_active)
        drive.sm['modelV2'].big = False
        self.assertTrue(drive.update_big_model_status())
        self.assertTrue(drive.events.contains(ET.SOFT_DISABLE))
        self.assertTrue(drive.big_model_active)
        setattr(drive.sm['carControl'], axis, False)
        drive.update_big_model_status()
        self.assertFalse(drive.big_model_active)
        self.assertFalse(drive.update_big_model_status())

  def test_chestnut_startup_invalid_frame_does_not_report_run_failure(self):
    drive = fixture(True)
    drive.sm['deviceState'].chestnutPresent = True
    drive.sm['modelV2'].big = True
    drive.sm.valid['modelV2'] = False
    self.assertFalse(drive.update_big_model_status())
    self.assertFalse(drive.big_model_active)
    self.assertNotIn(EventName.bigModelFailed, drive.events.names)
    drive.sm.valid['modelV2'] = True
    self.assertFalse(drive.update_big_model_status())
    self.assertTrue(drive.big_model_active)
    drive.sm.valid['modelV2'] = False
    self.assertTrue(drive.update_big_model_status())
    self.assertIn(EventName.bigModelFailed, drive.events.names)

  def test_fresh_chestnut_execution_overrides_cached_negative_load_marker(self):
    drive = fixture(False)
    drive.sm['deviceState'].chestnutPresent = True
    drive.sm['modelV2'].big = True
    self.assertFalse(drive.update_big_model_status())
    self.assertTrue(drive.big_model_chestnut)
    drive.sm['modelV2'].big = False
    self.assertTrue(drive.update_big_model_status())
    self.assertIn(EventName.bigModelFailed, drive.events.names)

  def test_loaded_chestnut_with_initial_valid_small_output_is_a_failure(self):
    drive = fixture(True)
    drive.sm['deviceState'].chestnutPresent = True
    drive.sm['modelV2'].big = False
    self.assertTrue(drive.update_big_model_status())
    self.assertFalse(drive.big_model_active)
    self.assertIn(EventName.bigModelFailed, drive.events.names)

  def test_chestnut_failure_and_physical_loss_are_preserved(self):
    drive = fixture(False)
    drive.sm['deviceState'].chestnutPresent = True
    self.assertTrue(drive.update_big_model_status())
    self.assertIn(EventName.bigModelFailed, drive.events.names)
    drive = fixture(True)
    drive.sm['modelV2'].big = True
    drive.sm['deviceState'].chestnutPresent = True
    self.assertFalse(drive.update_big_model_status())
    drive.sm['deviceState'].chestnutPresent = False
    self.assertTrue(drive.update_big_model_status())
    self.assertIn(EventName.bigModelFailed, drive.events.names)


class TestChestnutStatusRefresh(unittest.TestCase):
  def test_main_loop_uses_preloaded_status(self):
    drive = fixture(None)
    with patch.object(drive.params, "get", side_effect=AssertionError("Params read in main loop")):
      for _ in range(10):
        self.assertFalse(drive.update_big_model_status())

  def test_next_params_refresh_delivers_updated_status(self):
    drive = fixture(None)
    with patch.object(drive.params, "get", return_value=False):
      drive._refresh_chestnut_status()
    self.assertTrue(drive.update_big_model_status())


def test_params_thread_keeps_button_personality_until_saved_value_changes():
  drive = fixture(None)
  drive.aol_replay = False
  drive.refresh_saved_driving_mode = Mock()
  drive._personality_param, drive.personality = 0, 1
  for saved, expected in ((0, 1), (2, 2)):
    with (
      patch.object(drive.params, "get", side_effect=lambda key, value=saved, **_: value if key == "LongitudinalPersonality" else None),
      patch("openpilot.selfdrive.selfdrived.selfdrived.nostalgia_saved_enabled", return_value=False),
      patch("openpilot.selfdrive.selfdrived.selfdrived.time.sleep"),
    ):
      drive.params_thread(SimpleNamespace(is_set=Mock(side_effect=[False, True])))
    assert drive.personality == expected


DISARMED = SimpleNamespace(allowedLatch=False, lateralArmed=False)


def jetlink_drive(chestnut=None, intent=None, axes=None):
  """A drive with Jetlink's swap tracker, past AOL's grace, idle unless given AOL's intent (heard and alive) and
  axis decision or engaged by the test."""
  drive = fixture(chestnut)
  drive.enabled = drive.active = False
  drive.big_model_ready_t = 0.
  drive.jetlink_settling = drive.jetlink_link_lost = False
  drive.jetlink_hooks = Hooks(jetlink_adapter.API, jetlink_adapter.adapter)
  drive.jetlink_swaps = drive.jetlink_hooks.swap_events(DT_CTRL)
  drive.aol_replay = drive.axis_transport_required = True
  drive.aol_axis_decision = axes or AxisDecision()
  drive.sm.frame = int(jetlink_adapter.AOL_GRACE_S / DT_CTRL)
  drive.sm.data['aolIntentWire'] = intent
  drive.sm.seen['aolIntentWire'] = drive.sm.alive['aolIntentWire'] = intent is not None
  return drive


def no_record(drive):
  """modeld's runtime record unreadable or stale: the tracker's own read of it finds none."""
  drive.jetlink_hooks.runtime = lambda: None


class TestJetlinkAbsent(unittest.TestCase):
  """Jetlink on and the big model never joined: one notice, so a whole drive on the small model is not silent."""
  def run_ticks(self, drive, seconds, state, big=False, engaged=True, visible=True):
    # visible: the alert manager really puts the offered notice on screen (nothing outranks it, warnings shown)
    drive.enabled = drive.active = engaged
    drive.sm['modelV2'].big = big
    drive.jetlink_hooks.runtime = (lambda: None) if state is None else (lambda: SimpleNamespace(state=state, active=big))
    shown = []
    for _ in range(round(seconds / DT_CTRL)):
      control = jetlink_in_control(drive)
      update_jetlink_swaps(drive, control)
      shown.append(update_jetlink_absent(drive, control))
      drive.AM = SimpleNamespace(current_alert=SimpleNamespace(alert_type=JETLINK_ABSENT_ALERT if shown[-1] and visible else 'other'))
    return shown

  def test_time_hidden_behind_another_alert_does_not_use_up_the_notice(self):
    drive = jetlink_drive()
    hidden = self.run_ticks(drive, JETLINK_ABSENT_AFTER_S + 30., 'retrying', visible=False)
    self.assertTrue(all(hidden[round((JETLINK_ABSENT_AFTER_S + 1.) / DT_CTRL):]))  # still offered, never displayed
    shown = self.run_ticks(drive, 20., 'retrying')
    self.assertAlmostEqual(sum(shown) * DT_CTRL, JETLINK_ABSENT_SHOW_S, delta=.1)
    self.assertFalse(any(self.run_ticks(drive, 30., 'retrying')))

  def test_notice_cannot_displace_a_driving_alert_or_silence_the_departure_chime(self):
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    from openpilot.selfdrive.selfdrived.events import EVENTS, Alert, Priority
    from openpilot.starpilot.audio.departure_alert import ALERT_TYPES, protect_safety_alerts
    absent = jetlink_absent_alert()
    self.assertLess(absent.priority, Priority.LOW)
    self.assertEqual(absent.audible_alert, log.SelfdriveState.AudibleAlert.none)
    for kinds in EVENTS.values():
      for kind in kinds.values():
        if isinstance(kind, Alert) and kind.alert_text_1.upper().startswith('TAKE CONTROL'):
          self.assertGreater(kind.priority, absent.priority)
    departure = jetlink_absent_alert()
    departure.alert_type = next(iter(ALERT_TYPES))
    self.assertEqual(protect_safety_alerts([departure, absent]), [departure, absent])
    # an older same-frame driving alert at the lowest driving priority still wins the screen
    manager, driving = AlertManager(), jetlink_absent_alert()
    driving.alert_type, driving.priority = 'steerSaturated/warning', Priority.LOW
    manager.add_many(0, [driving])
    for now in range(1, 30):
      manager.add_many(now, [driving, absent])
      manager.process_alerts(now, set())
      self.assertEqual(manager.current_alert.alert_type, 'steerSaturated/warning')

  def test_never_joined_shows_once_after_the_wait(self):
    for state in ('joining', 'retrying', 'unavailable'):
      drive = jetlink_drive()
      shown = self.run_ticks(drive, JETLINK_ABSENT_AFTER_S + JETLINK_ABSENT_SHOW_S + 60., state)
      first = shown.index(True)
      self.assertAlmostEqual(first * DT_CTRL, JETLINK_ABSENT_AFTER_S, delta=.5)
      self.assertAlmostEqual(sum(shown) * DT_CTRL, JETLINK_ABSENT_SHOW_S, delta=.1)
      self.assertFalse(any(shown[first + round((JETLINK_ABSENT_SHOW_S + 1.) / DT_CTRL):]))  # once, not again
      self.assertFalse(any(self.run_ticks(drive, 5., state, engaged=False)))
      self.assertFalse(any(self.run_ticks(drive, 30., state)))  # nor after re-engaging

  def test_silent_when_the_link_is_off_or_the_big_model_drives(self):
    for state, big in ((None, False), ('running', True), ('ready', False)):
      drive = jetlink_drive()
      self.assertFalse(any(self.run_ticks(drive, JETLINK_ABSENT_AFTER_S + 20., state, big)), (state, big))

  def test_only_time_in_control_counts(self):
    drive = jetlink_drive()
    self.assertFalse(any(self.run_ticks(drive, JETLINK_ABSENT_AFTER_S + 30., 'retrying', engaged=False)))
    shown = self.run_ticks(drive, JETLINK_ABSENT_AFTER_S + 1., 'retrying')
    self.assertAlmostEqual(shown.index(True) * DT_CTRL, JETLINK_ABSENT_AFTER_S, delta=.5)

  def test_a_join_before_the_wait_cancels_it_for_the_drive(self):
    drive = jetlink_drive()
    self.assertFalse(any(self.run_ticks(drive, JETLINK_ABSENT_AFTER_S - 5., 'joining')))
    self.assertFalse(any(self.run_ticks(drive, 10., 'running', True)))
    # the big model leaves later: that is the existing "Big Model Lost" alert's case, not this one
    self.assertFalse(any(self.run_ticks(drive, JETLINK_ABSENT_AFTER_S + 30., 'retrying')))

  def test_notice_is_informational_and_never_outranks_a_lost_link(self):
    absent, lost = jetlink_absent_alert(), jetlink_lost_alert()
    self.assertEqual((absent.alert_text_1, absent.alert_text_2), ("Big Model Not Connected", "Using small model"))
    self.assertEqual(absent.alert_status, log.SelfdriveState.AlertStatus.normal)
    self.assertEqual(absent.visual_alert, car.CarControl.HUDControl.VisualAlert.none)
    self.assertLess(absent.priority, lost.priority)
    self.assertNotEqual(absent.alert_type, lost.alert_type)

  def test_notice_changes_no_event_and_no_engagement_state(self):
    drive = jetlink_drive()
    self.run_ticks(drive, JETLINK_ABSENT_AFTER_S + 1., 'retrying')
    self.assertTrue(drive.jetlink_absent)
    self.assertEqual(list(drive.events.names), [])
    self.assertTrue(drive.enabled and drive.active)
    self.assertFalse(drive.jetlink_link_lost or drive.jetlink_settling)


class TestJetlinkSwaps(unittest.TestCase):
  def swaps(self, drive, ticks, state, big):
    # state None: the tracker reads modeld's runtime record itself
    drive.sm['modelV2'].big = big
    if state is not None:
      drive.jetlink_hooks.runtime = lambda: SimpleNamespace(state=state, active=big)
    return [update_jetlink_swaps(drive, jetlink_in_control(drive)) for _ in range(ticks)]

  def test_swap_in_refuses_engaging_then_settles(self):
    drive = jetlink_drive()
    self.swaps(drive, 10, 'ready', False)
    with patch('openpilot.selfdrive.selfdrived.helpers.time.monotonic', return_value=42.):
      flags = self.swaps(drive, 1, 'running', True)
    self.assertIn(EventName.bigModelLoading, drive.events.names)
    self.assertEqual(drive.big_model_ready_t, 0.)
    flags += self.swaps(drive, 149, 'running', True)
    self.assertTrue(flags[0].no_entry and not flags[-1].no_entry)
    self.assertEqual(drive.big_model_ready_t, 0.)  # no native grace restart
    self.assertFalse(drive.jetlink_link_lost)

  def test_hand_back_during_an_aol_pause_warns_and_never_disables(self):
    # AOL armed but paused: its axes are idle and only its intent says so, as the swap itself reads it
    drive = jetlink_drive(intent=b"intent")
    with patch("openpilot.starpilot.aol.wire.decode_intent", return_value=ARMED_PAUSED):
      self.swaps(drive, 200, 'running', True)
      self.assertFalse(drive.update_big_model_status())
      flags = self.swaps(drive, 600, 'retrying', False)
    self.assertTrue(flags[0].link_lost and flags[0].settling)
    self.assertTrue(drive.jetlink_link_lost is False and flags[-1].link_lost is False)
    self.assertFalse(drive.update_big_model_status())
    self.assertFalse(drive.events.contains(ET.SOFT_DISABLE))

  def test_hand_back_with_nothing_in_control_is_no_warning(self):
    drive = jetlink_drive()
    self.swaps(drive, 200, 'running', True)
    flags = self.swaps(drive, 10, 'retrying', False)
    self.assertFalse(any(f.link_lost for f in flags))
    self.assertFalse(drive.jetlink_link_lost)

  def test_a_record_gap_is_not_a_switch(self):
    # the big model still drives while modeld's record failed or went stale
    drive = jetlink_drive()
    drive.enabled = drive.active = True
    self.swaps(drive, 200, 'running', True)
    no_record(drive)
    flags = self.swaps(drive, 50, None, True) + self.swaps(drive, 50, 'running', True)
    self.assertFalse(any(f.no_entry or f.link_lost or f.settling for f in flags))

  def test_a_native_chestnut_or_no_jetlink_is_no_swap(self):
    drive = jetlink_drive(True)
    drive.enabled = drive.active = True
    no_record(drive)
    flags = self.swaps(drive, 10, None, True) + self.swaps(drive, 10, None, False)
    self.assertFalse(any(f.no_entry or f.link_lost or f.settling for f in flags))

  def test_selfdrived_and_the_adapter_agree_on_in_control(self):
    # one rule, aol_in_control(), over selfdrived's own state and over the adapter's reads of the same messages
    lateral = SimpleNamespace(**{**vars(AXES_IDLE), "desiredLateral": True})
    cases = [  # intent heard, alive, decoded, axes as published, the answer
      (False, False, DISARMED, AXES_IDLE, False),
      (False, False, DISARMED, lateral, True),
      (True, False, DISARMED, AXES_IDLE, True),
      (True, True, None, AXES_IDLE, True),
      (True, True, ARMED_PAUSED, AXES_IDLE, True),
      (True, True, SimpleNamespace(allowedLatch=True, lateralArmed=False), AXES_IDLE, True),
      (True, True, DISARMED, AXES_IDLE, False),
      (True, True, DISARMED, lateral, True),
      (True, True, DISARMED, SimpleNamespace(**{**vars(AXES_IDLE), "longitudinalActive": True}), True),
    ]
    for heard, alive, decoded, published, expected in cases:
      with self.subTest(heard=heard, alive=alive, decoded=decoded, axes=vars(published)):
        drive = jetlink_drive(intent=b"intent" if heard else None,
                              axes=AxisDecision(published.desiredLateral, published.desiredLongitudinal,
                                                published.lateralActive, published.longitudinalActive))
        drive.sm.alive['aolIntentWire'] = alive
        op = rule(aol={"aolIntentWire": b"intent", "aolAxisState": published} if heard else {"aolAxisState": published})
        op._aol.alive["aolIntentWire"] = alive
        with patch("openpilot.starpilot.aol.wire.decode_intent", return_value=decoded):
          self.assertEqual((jetlink_in_control(drive), op.in_control()), (expected, expected))
    drive, op = jetlink_drive(), rule(core={"selfdriveState": SimpleNamespace(enabled=True, active=True)})
    drive.enabled = drive.active = True
    self.assertEqual((jetlink_in_control(drive), op.in_control()), (True, True))


class TestJetlinkAdapterValidation(unittest.TestCase):
  def test_runtime_poll_is_bounded_and_not_duplicated_by_tracker(self):
    drive = jetlink_drive()
    runtime = SimpleNamespace(state='running', active=True)
    with patch.object(drive.jetlink_hooks, 'runtime', return_value=runtime) as poll:
      drive.sm['modelV2'].big = True
      for _ in range(200):
        update_jetlink_swaps(drive, False)
      self.assertEqual(poll.call_count, 10)  # five polls per 100 control ticks
    self.assertEqual(drive.big_model_ready_t, 0.)

  def test_invalid_model_values_cannot_create_swaps_or_handbacks(self):
    for field in ('seen', 'alive', 'valid'):
      for previous_big in (False, True):
        with self.subTest(field=field, previous_big=previous_big):
          drive = jetlink_drive()
          drive.enabled = drive.active = True
          drive.jetlink_hooks.runtime = lambda: SimpleNamespace(state='running', active=True)
          drive.sm['modelV2'].big = previous_big
          for _ in range(200):
            update_jetlink_swaps(drive, True)
          getattr(drive.sm, field)['modelV2'] = False
          drive.sm['modelV2'].big = not previous_big
          for _ in range(100):
            flags = update_jetlink_swaps(drive, True)
            self.assertFalse(flags.no_entry or flags.link_lost or flags.settling)
          self.assertEqual(drive.big_model_ready_t, 0.)

  def test_runtime_gap_does_not_supply_demotion_provenance(self):
    drive = jetlink_drive()
    drive.enabled = drive.active = True
    drive.jetlink_hooks.runtime = lambda: SimpleNamespace(state='running', active=True)
    drive.sm['modelV2'].big = True
    update_jetlink_swaps(drive, True)
    self.assertFalse(drive.update_big_model_status())
    drive.jetlink_hooks.runtime = lambda: None
    drive._jetlink_runtime_ticks = 0
    drive.sm['modelV2'].big = False
    update_jetlink_swaps(drive, True)
    self.assertTrue(drive.update_big_model_status())
    self.assertIn(EventName.bigModelFailed, drive.events.names)

  def test_missing_or_incompatible_api_has_no_demotion_exemption(self):
    from jetlink.openpilot.hooks import Off
    for hooks in (jetlink_adapter._NoJetlink('missing'), Off('incompatible API')):
      with self.subTest(hooks=type(hooks).__name__):
        drive = fixture()
        drive.jetlink_hooks = hooks
        drive.jetlink_swaps = hooks.swap_events(DT_CTRL)
        drive.sm['modelV2'].big = True
        self.assertFalse(drive.update_big_model_status())
        drive.sm['modelV2'].big = False
        self.assertTrue(drive.update_big_model_status())
