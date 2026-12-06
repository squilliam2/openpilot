"""Sonata Hybrid: stability control while the driver brakes or steers pauses Always On Lateral without a takeover alert."""
from contextlib import ExitStack

import pytest
from opendbc.car.hyundai.values import CAR
from openpilot.cereal import log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.aol.esc_driver import quiet_esc
from openpilot.starpilot.aol.tests.test_classic_scc_profiles import params
from openpilot.starpilot.aol.tests import test_ioniq_availability as fixture

ESP = log.OnroadEvent.EventName.espActive


def esc_state(**inputs):
  cs = fixture.car_state()
  cs.espActive = True
  for k, v in inputs.items():
    setattr(cs, k, v)
  return cs


def drive(identity):
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  stack = ExitStack()
  stack.enter_context(OpenpilotPrefix())
  stack.callback(case.doCleanups)
  sd, _, step = case._authority_callers(False, cp=params(identity, 0x391), genuine_events=True)
  for tick in range(20):
    axis, host, command = step(tick)
  assert axis.lateralActive and command.latActive and not host.enabled
  return stack, sd, step


@pytest.mark.parametrize('inputs', [{'brakePressed': True}, {'steeringPressed': True, 'steeringTorque': -300.0},
                                    {'brakePressed': True, 'steeringPressed': True, 'steeringTorque': -300.0}])
def test_driver_in_control_pauses_steering_without_takeover_alert(inputs):
  stack, sd, step = drive(CAR.HYUNDAI_SONATA_HYBRID)
  with stack:
    # Route 00000011 segment 15: the driver had been braking and steering for over a second when ESC came on.
    for tick in range(20, 30):
      before = esc_state(**inputs)
      before.espActive = False
      step(tick, observed_state=before, steering=bool(inputs.get('steeringPressed')))
    for tick in range(30, 80):
      axis, host, command = step(tick, observed_state=esc_state(**inputs), steering=bool(inputs.get('steeringPressed')))
      assert ESP in sd.events.names
      assert not command.latActive, 'steering still pauses while stability control is active'
      assert not sd.aol_soft_takeover_alert
      assert host.alertStatus != log.SelfdriveState.AlertStatus.critical
      assert 'espActive/softDisable' not in sd.AM.alerts
    resumed = False
    for tick in range(80, 400):
      axis, host, command = step(tick)
      resumed |= command.latActive
      assert host.alertStatus != log.SelfdriveState.AlertStatus.critical
    assert resumed, 'steering comes back after stability control clears'


@pytest.mark.parametrize('identity', [CAR.HYUNDAI_SONATA_HYBRID, CAR.HYUNDAI_SONATA])
def test_takeover_alert_kept_without_driver_or_on_other_cars(identity):
  stack, sd, step = drive(identity)
  inputs = {} if identity == CAR.HYUNDAI_SONATA_HYBRID else {'brakePressed': True}
  with stack:
    saw = False
    for tick in range(20, 70):
      axis, host, command = step(tick, observed_state=esc_state(**inputs))
      assert not command.latActive
      saw |= host.alertType == 'espActive/softDisable' and host.alertStatus == log.SelfdriveState.AlertStatus.critical
    assert saw


def test_quiet_esc_needs_the_car_the_flag_and_a_driver_input():
  hybrid = params(CAR.HYUNDAI_SONATA_HYBRID, 0x391)
  assert quiet_esc(hybrid, esc_state(brakePressed=True))
  assert quiet_esc(hybrid, esc_state(steeringPressed=True))
  assert not quiet_esc(hybrid, esc_state())
  assert not quiet_esc(hybrid, fixture.car_state(brake=True))
  assert not quiet_esc(params(CAR.HYUNDAI_SONATA, 0x391), esc_state(brakePressed=True))
