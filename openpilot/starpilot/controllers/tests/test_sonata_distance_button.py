"""Sonata Hybrid with openpilot longitudinal: the distance button works as on every other car. A tap steps the three
personalities and never touches Traffic Mode; holding it for 2.5 s toggles Traffic Mode and leaves the personality alone."""
import pytest

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import CRUISE_LONG_PRESS
from openpilot.starpilot.controllers.coast import CoastRuntime
from openpilot.starpilot.controllers.tests.test_native_wheel_callbacks import (
  native_session as native_session,
  personality_session as personality_session,
)
from openpilot.starpilot.controllers.tests.test_wheel_actions import DRIVE, NOW, Publisher, services, state
from openpilot.starpilot.controllers.wheel_actions import WheelPublisher
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import sonata
from openpilot.starpilot.ui.tests.test_screen_off_wheel import sleeping_wheel as sleeping_wheel

FRAME_NS = 10_000_000


def hold(params, cp, frames):
  """Press the button for `frames` CAN frames, release it, and return (actions sent, Traffic toggles the planner accepts)."""
  source, planner, publisher = WheelPublisher(params), CoastRuntime(), Publisher()
  source.observe(params, cp, state(), now_ns=NOW, drive_id=DRIVE)
  actions = []
  for frame in range(1, frames + 3):
    now = NOW + frame * FRAME_NS
    events = {1: state(True), frames + 1: state(False)}.get(frame, state())
    commands = source.observe(params, cp, events, now_ns=now, drive_id=DRIVE)
    actions += [action for _, action in commands if action]
    publisher.events.clear()
    source.publish(commands, cp, publisher, now_ns=now, drive_id=DRIVE, source_car_ns=now, source_control_ns=now)
    sm = services(cp, now)
    sm['selfdriveState'] = type('State', (), {'enabled': True})()
    for column in (sm.logMonoTime, sm.recv_time, sm.seen):
      column['selfdriveState'] = column['carControl']
    for _, raw in publisher.events:
      planner.receive(messaging.log_from_bytes(raw), params, cp, sm, now_ns=now)
  return actions, planner.traffic_toggles


@pytest.mark.parametrize('frames,expected', [
  (10, ([1], 0)),                          # a tap: next personality
  (CRUISE_LONG_PRESS + 20, ([], 0)),       # held for less than 2.5 s: nothing
  (CRUISE_LONG_PRESS * 5 + 20, ([6], 1)),  # held for 2.5 s: Traffic Mode, and no personality step on release
])
def test_tap_and_hold(tmp_path, frames, expected):
  assert hold(Params(str(tmp_path)), sonata(), frames) == expected


def test_taps_step_three_personalities(sleeping_wheel):
  test = sleeping_wheel
  test.ui.CP = sonata()
  test.panel('c4')
  test.ui.params.put('LongitudinalPersonality', 2, block=True)
  sent = []
  test.session.mode_actions = type('Modes', (), {'dispatch': lambda *args, **kwargs: sent.append(args)})()
  steps = []
  for _ in range(6):
    test.emit()
    test.poll()
    test.clock[0] += 300_000_000
    steps.append(test.ui.params.get('LongitudinalPersonality'))
  assert steps == [1, 0, 2] * 2  # Relaxed, then Standard, Aggressive, Relaxed
  assert not sent
