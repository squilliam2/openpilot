"""Sonata: the controller's slow-turn assist acts only on a turn the driver has really started (lateral/
sonata_turn_start.py), never on the signal alone, the model's turn, or a small nudge; it lets go once the wheel is
back to centre, and steering against it ends it until the signal is reset."""
import json
import math
import os
import unittest
from unittest.mock import patch

from opendbc.car.car_helpers import gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface as HyundaiCarInterface
from opendbc.car.hyundai.values import CAR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.starpilot.lateral.controller_selection import ControllerMode, DOCUMENT_KEY, policy_for, replace_mode
from openpilot.starpilot.lateral.tests.test_lane_runtime import feed

ENV = {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}


def sonata_feed(controls, timestamp, tick, *, speed=.5, signal=True, torque=0., pressed=False, model_turn=True, angle=0.):
  captured = []
  with patch.object(controls.sm, 'update_msgs', side_effect=lambda _time, events: captured.extend(events)):
    feed(controls, timestamp, tick, fault=False, active=True, enabled=True, signal=signal)
  events = [event.as_builder() for event in captured]
  cs = next(event.carState for event in events if event.which() == 'carState')
  cs.vEgo = cs.vEgoRaw = speed
  cs.standstill, cs.gearShifter, cs.aEgo = False, 'drive', -.1
  cs.leftBlinker, cs.rightBlinker = False, signal
  cs.steeringPressed, cs.steeringTorque, cs.steeringAngleDeg = pressed, torque, angle
  if tick % 5 == 0:
    md = next(event.modelV2 for event in events if event.which() == 'modelV2')
    md.position.x = [float(x) for x in range(51)]
    md.position.y = [.1 * x * x for x in range(51)]
    md.action.desiredCurvature = .0001
    md.meta.desireState = [0., 0., 1. if model_turn else 0., 0., 0., 0., 0., 0.] if signal else [1.] + [0.] * 7
  controls.sm.update_msgs(timestamp / 1e9, [event.as_reader() for event in events])


class TestSonataTurnOverride(unittest.TestCase):
  def construct(self):
    cp = HyundaiCarInterface.get_params(CAR.HYUNDAI_SONATA_HYBRID, gen_empty_fingerprint(), [], False, False, False)
    assert policy_for(cp) == 'sonata_hybrid'
    params = Params()
    params.put('CarParams', cp.to_bytes(), block=True)
    params.put_bool('TurnAssist', True, block=True)
    params.put_bool('AutomaticTurnInitiation', True, block=True)
    params.put_bool('OpenpilotEnabledToggle', True, block=True)
    params.put(DOCUMENT_KEY, json.loads(replace_mode(None, cp, ControllerMode.SONATA)), block=True)
    return Controls()

  def step(self, controls, tick, n, **kw):
    for _ in range(n):
      sonata_feed(controls, 1_000_000_000 + tick * 10_000_000, tick, **kw)
      controls.state_control()
      tick += 1
    return tick

  def start(self):
    controls = self.construct()
    self.assertTrue(controls.turn_override_ends)
    sonata_feed(controls, 1_000_000_000, 0, signal=False)
    controls.state_control()
    return controls, self.step(controls, 1, 30)  # right signal, slowed to a crawl: the slow-turn assist is unlocked

  def assert_no_help(self, controls):
    self.assertEqual(controls.model_turn_assist.turn_hold_curvature, 0.)

  def test_signal_alone_adds_no_turn_at_low_speed(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      for model_turn in (False, True):  # not even when the driving model is turning
        controls, tick = self.start()
        self.assertTrue(controls.turn_unlock.unlocked)
        for speed in (.5, 1.5, 3.):
          for _ in range(100):
            tick = self.step(controls, tick, 1, speed=speed, model_turn=model_turn)
            self.assert_no_help(controls)
            self.assertFalse(controls.LaC.turn_assist_maneuver)

  def test_a_nudge_toward_the_turn_is_not_a_turn(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls, tick = self.start()
      for _ in range(300):  # right signal: pushing right (negative torque), wheel 60 degrees right
        tick = self.step(controls, tick, 1, speed=1.5, torque=-250., pressed=True, angle=-60.)
        self.assertFalse(controls.turn_start.armed)
      for _ in range(100):
        tick = self.step(controls, tick, 1, speed=1.5)
        self.assert_no_help(controls)

  def drive_turn(self, controls, tick):
    """The driver turns right at about 3 mph, wheel 300 degrees, until the car has swung round enough."""
    for _ in range(800):
      tick = self.step(controls, tick, 1, speed=1.5, torque=-250., pressed=True, angle=-300.)
      self.assert_no_help(controls)  # never while the driver is steering
      if controls.turn_start.armed:
        break
    self.assertTrue(controls.turn_start.armed)
    self.assertGreaterEqual(math.degrees(controls.turn_start.heading), 40.)
    return tick

  def test_driver_started_turn_gets_help_until_the_wheel_is_straight(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls, tick = self.start()
      tick = self.drive_turn(controls, tick)
      tick = self.step(controls, tick, 30, speed=1.5, angle=-300.)  # driver lets go
      self.assertNotEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
      tick = self.step(controls, tick, 60, speed=1.5, angle=0.)  # wheel back to centre, signal still on
      self.assertFalse(controls.turn_start.armed)
      for _ in range(200):
        tick = self.step(controls, tick, 1, speed=1.5, angle=0.)
        self.assert_no_help(controls)

  def test_steering_against_the_turn_ends_assist_until_the_signal_is_reset(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls, tick = self.start()
      tick = self.drive_turn(controls, tick)
      tick = self.step(controls, tick, 30, speed=1.5, angle=-300.)
      self.assertNotEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
      # Right turn: steering left (positive torque) is against it.
      tick = self.step(controls, tick, 10, speed=1.5, torque=250., pressed=True, angle=-250.)
      self.assertTrue(controls.turn_unlock.ended)
      for _ in range(300):  # letting go, or even turning in again, does not bring it back on the same signal
        tick = self.step(controls, tick, 1, speed=1.5, torque=-250., pressed=True, angle=-300.)
        tick = self.step(controls, tick, 1, speed=1.5, angle=-300.)
        self.assert_no_help(controls)
      tick = self.step(controls, tick, 1, signal=False)
      tick = self.step(controls, tick, 30)  # a fresh signal at low speed: still needs the driver to start the turn
      self.assertTrue(controls.turn_unlock.unlocked)
      self.assert_no_help(controls)
      tick = self.drive_turn(controls, tick)
      tick = self.step(controls, tick, 30, speed=1.5, angle=-300.)
      self.assertNotEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
