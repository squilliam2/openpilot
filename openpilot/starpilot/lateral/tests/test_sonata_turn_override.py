"""Sonata: the controller's turn assist follows only a turn the driving model is actually making (or the driver
starts), never the signal alone; steering against it ends it until the signal is reset."""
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


def sonata_feed(controls, timestamp, tick, *, speed=.5, signal=True, torque=0., pressed=False, model_turn=True):
  captured = []
  with patch.object(controls.sm, 'update_msgs', side_effect=lambda _time, events: captured.extend(events)):
    feed(controls, timestamp, tick, fault=False, active=True, enabled=True, signal=signal)
  events = [event.as_builder() for event in captured]
  cs = next(event.carState for event in events if event.which() == 'carState')
  cs.vEgo = cs.vEgoRaw = speed
  cs.standstill, cs.gearShifter, cs.aEgo = False, 'drive', -.1
  cs.leftBlinker, cs.rightBlinker = False, signal
  cs.steeringPressed, cs.steeringTorque = pressed, torque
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

  def test_signal_alone_adds_no_turn_at_low_speed(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls = self.construct()
      sonata_feed(controls, 1_000_000_000, 0, signal=False)
      controls.state_control()
      for tick in range(1, 60):
        sonata_feed(controls, 1_000_000_000 + tick * 10_000_000, tick, model_turn=False)
        controls.state_control()
        self.assertEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
        self.assertFalse(controls.LaC.turn_assist_maneuver)

  def test_steering_against_the_turn_ends_assist_until_the_signal_is_reset(self):
    with OpenpilotPrefix(), patch.dict(os.environ, ENV):
      controls = self.construct()
      self.assertTrue(controls.turn_override_ends)
      sonata_feed(controls, 1_000_000_000, 0, signal=False)
      controls.state_control()
      tick = 1
      for tick in range(1, 30):
        sonata_feed(controls, 1_000_000_000 + tick * 10_000_000, tick)
        controls.state_control()
      self.assertTrue(controls.turn_unlock.unlocked)
      self.assertGreater(controls.model_turn_assist.turn_hold_curvature, 0.)
      # Right turn: steering left (positive torque) is against it.
      for tick in range(30, 40):
        sonata_feed(controls, 1_000_000_000 + tick * 10_000_000, tick, torque=250., pressed=True)
        controls.state_control()
      self.assertTrue(controls.turn_unlock.ended)
      for tick in range(40, 80):  # letting go does not bring it back on the same signal
        sonata_feed(controls, 1_000_000_000 + tick * 10_000_000, tick)
        controls.state_control()
        self.assertFalse(controls.turn_unlock.unlocked)
        self.assertEqual(controls.model_turn_assist.turn_hold_curvature, 0.)
      sonata_feed(controls, 1_000_000_000 + 80 * 10_000_000, 80, signal=False)
      controls.state_control()
      for tick in range(81, 110):  # a fresh signal at low speed may assist again
        sonata_feed(controls, 1_000_000_000 + tick * 10_000_000, tick)
        controls.state_control()
      self.assertTrue(controls.turn_unlock.unlocked)
