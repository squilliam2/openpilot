"""The Hybrid's rolling stop status only annotates the two existing widgets."""
from dataclasses import replace
import json
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

from openpilot.starpilot.conditional_mode.policy import ModeChoice
from openpilot.starpilot.conditional_mode.preferences import SavedPreferences, encode_preferences
from openpilot.starpilot.ui import onroad_compact_widgets as rail
from openpilot.starpilot.ui.onroad import driving_mode_description, displayed_edge_color
from openpilot.starpilot.ui.onroad_customization import MODE_WIDGET
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert
from openpilot.starpilot.ui.presentation import Profile
from openpilot.starpilot.ui.shell import ShellMode
from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, RuntimeSnapshotAdapter, vehicle_ui


@pytest.fixture
def hold(tmp_path):
  ui = vehicle_ui(tmp_path, carFingerprint='HYUNDAI_SONATA_HYBRID', openpilotLongitudinalControl=True, pcmCruise=False)
  ui.params.put('ConditionalModeConfig', json.loads(encode_preferences(SavedPreferences(mode=ModeChoice.STOCK))), block=True)
  sm = ui.sm
  drive = NOW - 3_000_000_000
  model = NOW - 45_000_000
  sm['deviceState'].startedMonoTime = drive
  vars(sm['carState']).update(canValid=True, canTimeout=False, gasPressed=False, brakePressed=False, steeringPressed=False,
                              vEgo=.42, vEgoRaw=.41, vEgoCluster=.42, gearShifter='drive', parkingBrake=False, regenBraking=False,
                              buttonEvents=[], stockAeb=False, stockFcw=False, espActive=False, accFaulted=False, cruiseState=NS(enabled=False))
  vars(sm['carControl']).update(enabled=True, longActive=True, cruiseControl=NS(override=False, resume=False))
  vars(sm['carControl'].actuators).update(longControlState='stopping', accel=-.45)
  vars(sm['selfdriveState']).update(enabled=True, active=True, experimentalMode=True, alertType='')
  sm.put('modelV2', NS(action=NS(shouldStop=False)), age_ns=45_000_000)
  sm.put('controlsState', NS(longControlState='stopping'))
  sm.put('longitudinalPlan', NS(aTarget=-.5, shouldStop=True, modelMonoTime=model, hasLead=False, fcw=False, longitudinalPlanSource='e2e'))
  sm.put('starpilotLongitudinalPlan', NS(version=1, driveStartMonoTime=drive, forceStopEpisodeMonoTime=NOW-200_000_000,
                                        modelMonoTime=model, sourcePlanMonoTime=NOW, forceStopBraking=False, forceStopHolding=True))
  adapter = RuntimeSnapshotAdapter(ui)
  return ui, lambda: adapter.build(ShellMode.ONROAD, now_ns=NOW).onroad


def test_rolling_request_only_while_matched_and_owned(hold):
  ui, read = hold
  sm = ui.sm
  rolling = read()
  assert rolling.show_stop_request
  assert driving_mode_description(rolling) == 'Stop requested'
  assert rolling.e2e_slowdown == 'Stopping'
  assert rolling.alert == OnroadAlert()
  sm['starpilotLongitudinalPlan'].forceStopHolding = False
  ordinary = read()
  assert not ordinary.show_stop_request
  assert driving_mode_description(ordinary) == 'Slowing Down'
  color, prior = displayed_edge_color(rolling), displayed_edge_color(ordinary)
  assert (color.r, color.g, color.b, color.a) == (prior.r, prior.g, prior.b, prior.a)
  sm['starpilotLongitudinalPlan'].forceStopHolding = True
  sm['carState'].standstill = True
  assert not read().show_stop_request
  sm['carState'].standstill = False
  sm['starpilotLongitudinalPlan'].forceStopEpisodeMonoTime += 1
  assert read().show_stop_request
  sm['carState'].gasPressed = True
  assert not read().show_stop_request


@pytest.mark.parametrize('service', ['carControl', 'carState', 'selfdriveState', 'modelV2', 'longitudinalPlan', 'starpilotLongitudinalPlan'])
def test_rolling_request_never_latches_on_a_stale_or_invalid_source(hold, service):
  ui, read = hold
  assert read().show_stop_request
  ui.sm.valid[service] = False
  assert not read().show_stop_request
  ui.sm.valid[service] = True
  ui.sm['starpilotLongitudinalPlan'].forceStopEpisodeMonoTime += 1
  assert read().show_stop_request
  ui.sm.logMonoTime[service] = NOW - 201_000_000
  assert not read().show_stop_request


def test_rolling_request_identity_command_and_driver_guards(hold):
  ui, read = hold
  sm = ui.sm
  for obj, key, bad in (
    (ui.CP, 'carFingerprint', 'HYUNDAI_SONATA'), (ui.CP, 'openpilotLongitudinalControl', False),
    (sm['starpilotLongitudinalPlan'], 'sourcePlanMonoTime', NOW - 1), (sm['starpilotLongitudinalPlan'], 'version', 2),
    (sm['starpilotLongitudinalPlan'], 'driveStartMonoTime', 1), (sm['starpilotLongitudinalPlan'], 'forceStopEpisodeMonoTime', 0),
    (sm['starpilotLongitudinalPlan'], 'modelMonoTime', NOW - 1), (sm['longitudinalPlan'], 'shouldStop', False),
    (sm['longitudinalPlan'], 'fcw', True), (sm['longitudinalPlan'], 'aTarget', .1), (sm['carState'], 'vEgo', float('nan')),
    (sm['carState'], 'brakePressed', True), (sm['carState'], 'stockAeb', True), (sm['carState'], 'stockFcw', True),
    (sm['carState'], 'gearShifter', 'reverse'), (sm['carControl'], 'longActive', False),
    (sm['carControl'].cruiseControl, 'resume', True), (sm['carControl'].actuators, 'longControlState', 'pid'),
    (sm['carControl'].actuators, 'accel', 0.), (sm['selfdriveState'], 'enabled', False),
    (sm['selfdriveState'], 'alertType', 'forceStopHold/warning')):
    sm['starpilotLongitudinalPlan'].forceStopEpisodeMonoTime += 1
    assert read().show_stop_request
    previous = getattr(obj, key)
    setattr(obj, key, bad)
    assert not read().show_stop_request, key
    setattr(obj, key, previous)
  sm['starpilotLongitudinalPlan'].forceStopEpisodeMonoTime += 1
  assert read().show_stop_request


def test_rolling_request_uses_existing_stop_cell_without_changing_the_cue(hold):
  _, read = hold
  state = read()
  fonts = Mock(profile=Profile.COMPACT)
  fonts.measure.return_value = NS(width=49, height=13)
  sidebar = rail.MiciSidebarWidgets(fonts)
  sidebar._stop_icon = Mock()
  rect = rail.rl.Rectangle(476, 80, 60, 80)
  with patch.object(rail.rl, 'get_time', return_value=0):
    for alert in (OnroadAlert(), OnroadAlert(AlertSize.SMALL), OnroadAlert(AlertSize.MID),
                  OnroadAlert(AlertSize.FULL, critical=True), OnroadAlert(visual_alert=1), OnroadAlert(user_prompt=True)):
      for mode in (False, True):
        view = replace(state, alert=alert)
        view.customization['layouts']['compact'][MODE_WIDGET]['enabled'] = mode
        assert sidebar._cue_name(view) == 'stop'
        sidebar._conditional(rect, view)
        assert sidebar._stop_icon.call_count == 1
        assert fonts.draw.call_count == int(not mode and alert == OnroadAlert())
        assert view.alert is alert
        fonts.reset_mock()
        sidebar._stop_icon.reset_mock()


def test_rolling_request_respects_hidden_widgets_and_missing_fonts(hold):
  _, read = hold
  state = read()
  fonts = Mock(profile=Profile.COMPACT)
  fonts.measure.return_value = NS(width=49, height=13)
  sidebar = rail.MiciSidebarWidgets(fonts)
  sidebar._stop_icon = Mock()
  screen = rail.rl.Rectangle(0, 0, 536, 240)
  layout = state.customization['layouts']['compact']
  with patch.object(rail, 'draw_widget_frame'):
    for enabled, mode in ((False, False), (True, False), (True, True), (False, True)):
      layout['conditional_mode']['enabled'] = enabled
      layout[MODE_WIDGET]['enabled'] = mode
      sidebar.render(screen, state, widget='conditional_mode', sprite=True)
      assert sidebar._stop_icon.call_count == int(enabled)
      assert fonts.draw.call_count == int(enabled and not mode)
      sidebar._stop_icon.reset_mock()
      fonts.reset_mock()
    layout['conditional_mode']['enabled'] = True
    layout[MODE_WIDGET]['enabled'] = False
    fonts.measure.return_value = NS(width=54, height=13)
    sidebar.render(screen, state, widget='conditional_mode', sprite=True)
    sidebar.fonts = None
    sidebar.render(screen, state, widget='conditional_mode', sprite=True)
    assert sidebar._stop_icon.call_count == 2
    fonts.draw.assert_not_called()


def test_rolling_request_visual_priority_and_reacquisition(hold):
  from openpilot.starpilot.ui.appearance_preferences import CameraViewChoice
  ui, read = hold
  state = read()
  assert state.show_stop_request
  for replacement in (
    {'quick_select_open': True}, {'slc_prompt_open': True}, {'driver_override_active': True},
    {'switchback_mode': True}, {'reversing': True}, {'reverse_driver_camera': True},
    {'appearance': replace(state.appearance, camera_view=CameraViewChoice.DRIVER)},
  ):
    assert not replace(state, **replacement).show_stop_request
  sm = ui.sm
  sm.logMonoTime['starpilotLongitudinalPlan'] -= 1
  assert not read().show_stop_request
  sm.logMonoTime['starpilotLongitudinalPlan'] += 1
  assert not read().show_stop_request  # No repeated flashing on staggered delivery.
  sm['starpilotLongitudinalPlan'].forceStopEpisodeMonoTime += 1
  assert read().show_stop_request
  sm['selfdriveState'].alertType = 'fcw/permanent'
  assert not read().show_stop_request
  sm['selfdriveState'].alertType = ''
  assert not read().show_stop_request
  sm['starpilotLongitudinalPlan'].forceStopEpisodeMonoTime += 1
  assert read().show_stop_request
  sm['selfdriveState'].experimentalMode = False
  assert not read().show_stop_request
