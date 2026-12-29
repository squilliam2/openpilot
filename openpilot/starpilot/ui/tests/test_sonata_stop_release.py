"""The fast placeholder is not an observed primary or secondary after a stop plan ends."""
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.conditional_mode.policy import ModeChoice
from openpilot.starpilot.conditional_mode.preferences import SavedPreferences, encode_preferences
from openpilot.starpilot.ui.onroad import driving_mode_description
from openpilot.starpilot.ui.onroad_state import OnroadAlert
from openpilot.starpilot.ui.shell import ShellMode
from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, RuntimeSnapshotAdapter, vehicle_ui


@pytest.fixture
def release(tmp_path):
  ui = vehicle_ui(tmp_path, carFingerprint='HYUNDAI_SONATA_HYBRID', openpilotLongitudinalControl=True, pcmCruise=False)
  ui.params.put('ConditionalModeConfig', json.loads(encode_preferences(SavedPreferences(mode=ModeChoice.STOCK))), block=True)
  sm = ui.sm
  drive = NOW - 3_000_000_000
  sm['deviceState'].startedMonoTime = drive
  vars(sm['carState']).update(canValid=True, canTimeout=False, gasPressed=False, brakePressed=False, steeringPressed=False,
                              vEgo=5., vEgoRaw=5., vEgoCluster=5., gearShifter='drive', parkingBrake=False, regenBraking=False,
                              buttonEvents=[], stockAeb=False, stockFcw=False, espActive=False, accFaulted=False, cruiseState=NS(enabled=False))
  vars(sm['carControl']).update(enabled=True, longActive=True, cruiseControl=NS(override=False, resume=False))
  vars(sm['carControl'].actuators).update(longControlState='pid', accel=-.47)
  vars(sm['selfdriveState']).update(enabled=True, active=True, experimentalMode=True, alertType='')
  sm.put('controlsState', NS(longControlState='pid'))
  sm.put('radarState', NS(leadOne=NS(present=False), leadTwo=NS(present=False)))
  adapter = RuntimeSnapshotAdapter(ui)

  def prepare(age, approaching=False, source='lead0', primary=False, target=-.47):
    stamp = NOW - age
    model = stamp - 20_000_000
    sm.put('modelV2', NS(action=NS(shouldStop=False)), age_ns=age + 20_000_000)
    sm.put('longitudinalPlan', NS(aTarget=target, shouldStop=False, modelMonoTime=model, hasLead=primary, fcw=False,
                                  longitudinalPlanSource='cruise' if approaching else source), age_ns=age)
    sm.put('starpilotLongitudinalPlan', NS(version=1, driveStartMonoTime=drive, forceStopEpisodeMonoTime=drive + 500 if approaching else 0,
                                          modelMonoTime=model, sourcePlanMonoTime=stamp, forceStopBraking=False, forceStopHolding=False,
                                          departureAlertKind=0), age_ns=age)

  return ui, prepare, lambda: adapter.build(ShellMode.ONROAD, now_ns=NOW).onroad


def test_residual_stays_visible_without_claiming_an_observed_vehicle(release):
  ui, prepare, read = release
  prepare(150_000_000, approaching=True)
  assert read().e2e_slowdown == 'Stopping'
  for age, target in [(100_000_000, -.91), (50_000_000, -.77), (0, -.17)]:
    prepare(age, target=target)
    for _ in range(2):
      state = read()
      assert state.e2e_slowdown == 'Slowing'
      assert not state.lead_detected
      assert state.alert == OnroadAlert()
      assert driving_mode_description(state) == 'Slowing Down'
      assert ui.sm['longitudinalPlan'].longitudinalPlanSource == 'lead0'
  prepare(0, source='e2e', target=-.35)
  assert read().e2e_slowdown is None


@pytest.mark.parametrize(('source', 'primary'), [('lead1', False), ('lead1', True), ('lead0', True)])
def test_observed_lead_or_secondary_still_takes_precedence(release, source, primary):
  ui, prepare, read = release
  prepare(100_000_000, approaching=True)
  assert read().e2e_slowdown == 'Stopping'
  prepare(50_000_000, source=source, primary=primary)
  assert read().e2e_slowdown == 'Lead vehicle'
  prepare(0)
  assert read().e2e_slowdown == 'Lead vehicle'


@pytest.mark.parametrize('change', ['other', 'no_prior', 'stale', 'unpaired', 'version', 'clock', 'model', 'different_drive', 'alert',
                                     'gas', 'front', 'second', 'radar', 'hold', 'braking', 'driver', 'fcw', 'departure', 'stop', 'positive'])
def test_do_not_change_a_different_or_ambiguous_state(release, change):
  ui, prepare, read = release
  sm = ui.sm
  if change == 'other':
    ui.CP.carFingerprint = 'HYUNDAI_SONATA'
  if change != 'no_prior':
    prepare(110_000_000, approaching=True)
    assert read().e2e_slowdown == 'Stopping'
  prepare(0)
  if change == 'stale':
    sm.logMonoTime['radarState'] -= 151_000_000
  if change == 'unpaired':
    sm.logMonoTime['starpilotLongitudinalPlan'] -= 1
  if change == 'version':
    sm['starpilotLongitudinalPlan'].version = 0
  if change == 'clock':
    sm['starpilotLongitudinalPlan'].sourcePlanMonoTime += 1
  if change == 'model':
    sm['starpilotLongitudinalPlan'].modelMonoTime -= 1
  if change == 'different_drive':
    sm['deviceState'].startedMonoTime += 1
  if change == 'alert':
    sm['selfdriveState'].alertType = 'warning'
  if change == 'gas':
    sm['carState'].gasPressed = True
  if change == 'front':
    sm['radarState'].leadOne.present = True
  if change == 'second':
    sm['radarState'].leadTwo.present = True
  if change == 'radar':
    sm.valid['radarState'] = False
  if change == 'hold':
    sm['starpilotLongitudinalPlan'].forceStopHolding = True
  if change == 'braking':
    sm['starpilotLongitudinalPlan'].forceStopBraking = True
  if change == 'driver':
    sm['carState'].steeringPressed = True
  if change == 'fcw':
    sm['longitudinalPlan'].fcw = True
  if change == 'departure':
    sm['starpilotLongitudinalPlan'].departureAlertKind = 1
  if change == 'stop':
    sm['longitudinalPlan'].shouldStop = True
  if change == 'positive':
    sm['longitudinalPlan'].aTarget = .5
  baseline = {'stop': 'Stopping', 'positive': None}.get(change, 'Lead vehicle')
  assert read().e2e_slowdown == baseline


@pytest.mark.parametrize('guard', ['same_source', 'new_drive', 'old_companion', 'new_lead', 'new_secondary', 'new_stop',
                                   'fcw', 'disabled', 'brake', 'override', 'alert', 'reverse', 'gap', 'nonfinite', 'timer'])
def test_continuation_needs_fresh_direct_evidence(release, guard):
  ui, prepare, read = release
  sm = ui.sm
  prepare(150_000_000, approaching=True)
  assert read().e2e_slowdown == 'Stopping'
  prepare(100_000_000)
  assert read().e2e_slowdown == 'Slowing'
  prior = sm['starpilotLongitudinalPlan']
  prepare(50_000_000)
  sm.put('starpilotLongitudinalPlan', prior, age_ns=100_000_000)
  if guard == 'new_drive':
    sm['deviceState'].startedMonoTime += 1
  if guard == 'old_companion':
    prior.modelMonoTime -= 1
  if guard == 'new_lead':
    sm['longitudinalPlan'].hasLead = True
  if guard == 'new_secondary':
    sm['radarState'].leadTwo.present = True
  if guard == 'new_stop':
    sm['longitudinalPlan'].shouldStop = True
  if guard == 'fcw':
    sm['longitudinalPlan'].fcw = True
  if guard == 'disabled':
    sm['carControl'].longActive = False
  if guard == 'brake':
    sm['carState'].brakePressed = True
  if guard == 'override':
    sm['carControl'].cruiseControl.override = True
  if guard == 'alert':
    sm['selfdriveState'].alertType = 'warning'
  if guard == 'reverse':
    sm['carState'].gearShifter = 'reverse'
  if guard == 'gap':
    sm.logMonoTime['radarState'] -= 150_000_001
  if guard == 'nonfinite':
    sm['carState'].vEgo = float('nan')
  if guard == 'timer':
    prior.sourcePlanMonoTime -= 1
  state = read()
  assert (state.e2e_slowdown == 'Slowing') == (guard == 'same_source')
  if guard == 'new_stop':
    assert state.e2e_slowdown == 'Stopping'


def test_source_pair_is_specific_to_current_episode_and_clocks(release):
  ui, prepare, read = release
  prepare(120_000_000, approaching=True)
  ui.sm['radarState'].leadTwo.present = True
  assert read().e2e_slowdown == 'Stopping'
  ui.sm['radarState'].leadTwo.present = False
  prepare(80_000_000)
  assert read().e2e_slowdown == 'Lead vehicle'
  prepare(120_000_000, approaching=True)
  assert read().e2e_slowdown == 'Stopping'
  prepare(50_000_000)
  assert read().e2e_slowdown == 'Slowing'
  prepare(75_000_000)
  assert read().e2e_slowdown == 'Lead vehicle'


def test_placeholder_reason_color_and_layout(release):
  from dataclasses import replace
  from unittest.mock import Mock
  from openpilot.starpilot.ui.onroad import displayed_edge_color
  from openpilot.starpilot.ui.onroad_cem_gauge import gauge_data
  from openpilot.starpilot.ui.onroad_compact_widgets import MiciSidebarWidgets
  from openpilot.starpilot.ui.onroad_conditional import status
  from openpilot.starpilot.ui.onroad_horizon_dock import HorizonDock

  _, prepare, read = release
  prepare(70_000_000, approaching=True)
  assert read().e2e_slowdown == 'Stopping'
  prepare(0)
  current = read()
  prior = replace(current, e2e_slowdown='Lead vehicle')
  assert status(current)[:2] == ('E2E', 'Slowing')
  assert gauge_data(current).text == 'SLOWING'
  assert gauge_data(prior).text == 'LEAD'
  for widget in (MiciSidebarWidgets, HorizonDock):
    assert widget._cue_name(NS(fonts=Mock()), current) == 'slowdown'
    assert widget._cue_name(NS(fonts=Mock()), prior) == 'lead'
  color, initial = displayed_edge_color(current), displayed_edge_color(prior)
  assert (color.r, color.g, color.b, color.a) == (initial.r, initial.g, initial.b, initial.a)
  assert current.alert == prior.alert


def test_a_late_pair_cannot_rewind_the_newest_plan(release):
  ui, prepare, read = release
  prepare(170_000_000, approaching=True)
  assert read().e2e_slowdown == 'Stopping'
  prepare(100_000_000)
  assert read().e2e_slowdown == 'Slowing'
  confirmed = ui.sm['starpilotLongitudinalPlan']
  prepare(50_000_000)
  ui.sm.put('starpilotLongitudinalPlan', confirmed, age_ns=100_000_000)
  assert read().e2e_slowdown == 'Slowing'
  prepare(60_000_000)
  assert read().e2e_slowdown == 'Lead vehicle'


@pytest.fixture
def lateral_only(release):
  from openpilot.starpilot.aol.wire import IntentState, encode_intent
  ui, prepare, read = release
  ui.aol_runtime = True
  prepare(0, source='e2e', target=-.65)
  sm = ui.sm
  sm.logMonoTime['carControl'] = NOW - 15_000_000
  vars(sm['selfdriveState']).update(enabled=False, active=False, state='disabled', alertType='buttonCancel/userDisable')
  sm.put('aolIntentWire', encode_intent(IntentState('card-ui', 1, NOW, NOW, NOW + 200_000_000, False, True, False, True, True)))
  sm.put('aolAxisState', NS(qualified=True, sessionId='axis', faultSessionId='axis', faultReason='none', sequence=12,
                            nativeAcknowledged=True, mode='lateralOnly', desiredLateral=True, lateralActive=True,
                            desiredLongitudinal=False, longitudinalActive=False, sourceCarStateMonoTime=NOW - 10_000_000,
                            observedMonoTime=NOW - 1_000_000, validUntilMonoTime=NOW + 29_000_000), age_ns=1_000_000)
  return ui, read


@pytest.mark.parametrize('brake', [False, True])
def test_cancel_retires_only_the_older_speed_command(lateral_only, brake):
  ui, read = lateral_only
  sm = ui.sm
  sm['carState'].brakePressed = sm['carState'].steeringPressed = brake
  sm['carState'].rightBlinker = True
  if brake:
    sm['selfdriveState'].state = 'overriding'  # Steering continues after the brake.
  state = read()
  assert state.lateral_active and state.engaged and not state.cruise_active
  assert driving_mode_description(state) == 'Always On Lateral'
  assert state.e2e_slowdown is None and state.alert.alert_type == 'buttonCancel/userDisable'
  assert sm['carControl'].longActive and sm['carControl'].actuators.accel == -.47
  sm.valid['aolAxisState'] = False
  assert not read().longitudinal_active
  sm.logMonoTime['carControl'] = NOW
  assert read().longitudinal_active



@pytest.mark.parametrize(('field', 'value'), [
  ('qualified', False), ('nativeAcknowledged', False), ('mode', 'combined'), ('desiredLongitudinal', True),
  ('longitudinalActive', True), ('faultReason', 'transportPause'), ('faultSessionId', 'other'),
  ('observedMonoTime', NOW + 1), ('sourceCarStateMonoTime', NOW - 32_000_000), ('validUntilMonoTime', NOW - 1),
])
def test_withdrawal_requires_a_valid_lateral_only_decision(lateral_only, field, value):
  ui, read = lateral_only
  setattr(ui.sm['aolAxisState'], field, value)
  assert read().longitudinal_active


@pytest.mark.parametrize('change', ['other', 'stock', 'ordinary', 'steer', 'invalid', 'stale', 'missing', 'old_axis', 'old_selfdrive', 'prior_drive'])
def test_withdrawal_requires_two_newer_current_sources(lateral_only, change):
  ui, read = lateral_only
  sm = ui.sm
  if change == 'other':
    ui.CP.carFingerprint = 'HYUNDAI_SONATA'
  elif change == 'stock':
    ui.CP.openpilotLongitudinalControl = False
  elif change == 'ordinary':
    ui.aol_runtime = False
  elif change == 'steer':
    vars(sm['selfdriveState']).update(enabled=True, active=True, state='overriding')
  elif change == 'invalid':
    sm.valid['selfdriveState'] = False
  elif change == 'stale':
    sm.logMonoTime['carControl'] = NOW - 50_000_000
    sm.logMonoTime['selfdriveState'] = NOW - 30_000_000
  elif change == 'missing':
    del sm.messages['aolAxisState']
  elif change == 'old_axis':
    sm.logMonoTime['carControl'] = sm.logMonoTime['aolAxisState']
  elif change == 'old_selfdrive':
    sm.logMonoTime['selfdriveState'] = sm.logMonoTime['carControl'] - 1
  else:
    sm.recv_frame['aolAxisState'] = ui.started_frame
  assert read().longitudinal_active
