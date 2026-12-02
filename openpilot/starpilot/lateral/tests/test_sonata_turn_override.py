"""Sonata: the controller's slow-turn assist acts only while the driving model is making a turn that modeld started
(lateral/sonata_turn_start.py: the model detected it or the driver started it), never on the signal alone or a push
of the wheel; it lets go the moment that turn ends, and steering against it ends it until the signal is reset."""
import json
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
    # Right signal, slowed to a crawl: the slow-turn assist is unlocked, but the model is not turning.
    return controls, self.step(controls, 1, 30, model_turn=False)

  def assert_no_help(self, controls):
    self.assertEqual(controls.model_turn_assist.turn_hold_curvature, 0.)

  def test_signal_alone_adds_no_turn_at_low_speed(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls, tick = self.start()
      self.assertTrue(controls.turn_unlock.unlocked)
      for speed in (.5, 1.5, 3.):
        for _ in range(100):
          tick = self.step(controls, tick, 1, speed=speed, model_turn=False)
          self.assert_no_help(controls)
          self.assertFalse(controls.LaC.turn_assist_maneuver)

  def test_a_push_of_the_wheel_is_not_a_turn(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls, tick = self.start()
      for _ in range(300):  # right signal: pushing right (negative torque), wheel 60 degrees right
        tick = self.step(controls, tick, 1, speed=1.5, torque=-250., pressed=True, angle=-60., model_turn=False)
      for _ in range(100):
        tick = self.step(controls, tick, 1, speed=1.5, model_turn=False)
        self.assert_no_help(controls)

  def test_helps_while_the_model_makes_the_turn_and_lets_go_when_it_ends(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls, tick = self.start()
      tick = self.step(controls, tick, 30, speed=1.5, model_turn=True)  # modeld started the turn
      self.assertNotEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
      tick = self.step(controls, tick, 5, speed=1.5, model_turn=False)  # modeld ended it (done, cancelled, false alarm)
      for _ in range(200):
        tick = self.step(controls, tick, 1, speed=1.5, model_turn=False)
        self.assert_no_help(controls)

  def test_steering_against_the_turn_ends_assist_until_the_signal_is_reset(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls, tick = self.start()
      tick = self.step(controls, tick, 30, speed=1.5, model_turn=True)
      self.assertNotEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
      # Right turn: steering left (positive torque) is against it.
      tick = self.step(controls, tick, 10, speed=1.5, torque=250., pressed=True, angle=-50.)
      self.assertTrue(controls.turn_unlock.ended)
      for _ in range(200):  # letting go does not bring it back on the same signal
        tick = self.step(controls, tick, 1, speed=1.5, model_turn=True)
        self.assert_no_help(controls)
      tick = self.step(controls, tick, 1, signal=False)
      tick = self.step(controls, tick, 30, model_turn=False)  # a fresh signal: nothing until the model turns again
      self.assertTrue(controls.turn_unlock.unlocked)
      self.assert_no_help(controls)
      tick = self.step(controls, tick, 30, speed=1.5, model_turn=True)
      self.assertNotEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
