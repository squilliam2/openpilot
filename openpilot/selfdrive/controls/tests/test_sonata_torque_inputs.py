import math
import os
import struct
from dataclasses import FrozenInstanceError, fields
from unittest import mock

import pytest

from openpilot.cereal import messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls import controlsd
from openpilot.starpilot.lateral.controller_selection import ControllerMode
from openpilot.starpilot.lateral.tests.test_lane_runtime import feed
from openpilot.starpilot.lateral.tests.test_sonata_lane import make_controls


@pytest.mark.parametrize('value', [0., -0., 10.1234, -2., math.inf, -math.inf, math.nan])
def test_snapshot_preserves_reader_fields_signed_zero_and_nonfinite(value):
  event = messaging.new_message('carState')
  event.carState.vEgo = event.carState.steeringAngleDeg = event.carState.steeringTorque = event.carState.steeringRateDeg = value
  event.carState.steeringPressed = event.carState.brakePressed = True
  reader = event.as_reader().carState
  state = controlsd._SonataTorqueInputs.capture(reader)
  for key in ('vEgo', 'steeringAngleDeg', 'steeringTorque', 'steeringRateDeg'):
    assert struct.pack('d', getattr(reader, key)) == struct.pack('d', getattr(state, key))
  assert state.steeringPressed and state.brakePressed and state.schema == reader.schema
  with pytest.raises(FrozenInstanceError):
    state.steeringPressed = False


@pytest.mark.parametrize('mode', [ControllerMode.SONATA, ControllerMode.STARPILOT])
def test_snapshot_used_only_for_custom_active_torque_and_refreshed_per_frame(mode):
  with OpenpilotPrefix(), mock.patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1',
       'LANE_CENTERING_REPLAY_RUNTIME': '0', 'AOL_REPLAY_RUNTIME': '0'}), mock.patch.object(controlsd.messaging, 'PubMaster'):
    controls = make_controls(mode)
    states = []
    original = controls.LaC.update

    def observe(active, state, *args, **kwargs):
      source = controls.sm['carState']
      if mode == ControllerMode.SONATA and active:
        assert isinstance(state, controlsd._SonataTorqueInputs) and state._reader is source
        for field in fields(state):
          if field.name != '_reader':
            assert getattr(state, field.name) == getattr(source, field.name)
      else:
        assert state is source
      states.append((bool(active), state))
      return original(active, state, *args, **kwargs)

    controls.LaC.update = observe
    for tick in range(60):
      active = 5 <= tick <= 45
      feed(controls, 2_000_000_000 + tick * 10_000_000, tick, active=active, enabled=active,
           override=tick % 11 == 0, speed=15. + tick / 10, signal=tick % 17 == 0)
      controls.state_control()
    assert len(states) == 60 and {row[0] for row in states} == {False, True}
    assert all(abs(state.vEgo - 15. - i / 10) < 2e-6 for i, (_, state) in enumerate(states))
    assert all(state.steeringPressed == (i % 11 == 0) for i, (_, state) in enumerate(states))


def test_reader_requires_exact_type_and_schema():
  state = messaging.new_message('carState').carState
  other = messaging.new_message('carControl').as_reader().carControl
  custom = mock.Mock(wraps=state)
  for original in (state, other, custom):
    assert controlsd._SonataTorqueInputs.capture(original) is original
  state.vEgo = 8.
  view = controlsd._SonataTorqueInputs.capture(state.as_reader())
  assert view.vEgo == 8.
  state.vEgo = 11.
  assert view.vEgo == 8.
  assert controlsd._SonataTorqueInputs.capture(state.as_reader()).vEgo == 11.


@pytest.mark.parametrize('gear', ['drive', 'low', 'reverse', 'park', 'unknown'])
def test_hybrid_carstate_distinguishes_signals_faults_gear_and_uncached_members(gear):
  flags = ('canValid', 'canTimeout', 'steeringPressed', 'steerFaultTemporary', 'steerFaultPermanent',
           'leftBlinker', 'rightBlinker', 'standstill', 'brakePressed', 'regenBraking', 'accFaulted', 'rightBlindspot')
  for bit in range(len(flags)):
    state = messaging.new_message('carState').carState
    state.gearShifter = gear
    state.vEgo, state.steeringAngleDeg, state.steeringRateDeg, state.steeringTorque = 19.5, -1.5, 5., -9.
    setattr(state, flags[bit], True)
    state.cruiseState.enabled = True
    reader = state.as_reader()
    view = controlsd._SonataTorqueInputs.capture(reader)
    assert view._reader is reader and view.gearShifter == gear
    assert (view.vEgo, view.steeringAngleDeg, view.steeringRateDeg, view.steeringTorque) == (19.5, -1.5, 5., -9.)
    assert [getattr(view, flag) for flag in flags] == [j == bit for j in range(len(flags))]
    assert view.cruiseState.enabled
