"""Sonata Hybrid gets the same model turn assist as the Ioniq 6 (curvature hold, turn lead, stop hold)."""
import json
import os
import unittest
from unittest.mock import patch

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.lateral.controller_selection import (
  ControllerMode, DOCUMENT_KEY, model_turn_assist_supported, policy_for, replace_mode, turn_assist_supported,
)
from openpilot.starpilot.lateral.tests.test_lane_runtime import ioniq_candidate


def sonata_cp():
  return interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)


def test_sonata_hybrid_gets_model_turn_assist():
  cp = sonata_cp()
  assert policy_for(cp) == 'sonata_hybrid'
  assert turn_assist_supported(cp)
  assert model_turn_assist_supported(cp)


def test_ioniq6_keeps_it_and_the_non_hybrid_sonata_does_not_gain_it():
  stock, _ = ioniq_candidate()
  assert model_turn_assist_supported(stock)
  other = interfaces[CAR.HYUNDAI_SONATA].get_non_essential_params(CAR.HYUNDAI_SONATA)
  assert policy_for(other) != 'sonata_hybrid'
  assert not model_turn_assist_supported(other)


class TestSonataTurnAssistRuntime(unittest.TestCase):
  def test_automatic_turn_assist_does_not_require_driver_input_on_either_side(self):
    from openpilot.starpilot.lateral.tests.test_turn_model_runtime import rolling_feed
    for left in (True, False):
      for automatic, brake in ((True, False), (False, False), (True, True)):
        with self.subTest(left=left, automatic=automatic, brake=brake), OpenpilotPrefix(), \
             patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
          controls = self.construct(True, ControllerMode.SONATA, automatic)
          sign = -1 if left else 1
          holds = []
          for tick in range(66):
            rolling_feed(controls, 1_000_000_000 + tick * 10_000_000, tick, signal=tick > 0, left=left, brake=brake)
            command, _ = controls.state_control()
            self.assertFalse(controls.sm['carState'].steeringPressed)
            self.assertEqual(controls.sm['carState'].steeringTorque, 0.)
            self.assertLessEqual(abs(command.actuators.torque), 1.)
            holds.append(sign * controls.model_turn_assist.turn_hold_curvature)
          self.assertFalse(controls.turn_unlock.driver_initiated)
          self.assertGreaterEqual(min(holds), 0.)
          self.assertEqual(max(holds) > 0., automatic and not brake)
          self.assertEqual(controls.LaC.turn_assist_maneuver, automatic and not brake)

  def construct(self, turn_assist, mode, automatic_turns):
    from openpilot.selfdrive.controls.controlsd import Controls
    cp = sonata_cp()
    params = Params()
    params.put('CarParams', cp.to_bytes(), block=True)
    params.put_bool('TurnAssist', turn_assist, block=True)
    params.put_bool('OpenpilotEnabledToggle', True, block=True)
    params.put_bool('AutomaticTurnInitiation', automatic_turns, block=True)  # the owner's Galaxy toggle
    params.put(DOCUMENT_KEY, json.loads(replace_mode(None, cp, mode)), block=True)
    return Controls()

  def test_controls_enable_model_turn_assist_for_each_controller_and_leave_turn_initiation_as_saved(self):
    # Respect the Galaxy toggle when automatic turn initiation is off.
    # Starting controls never writes Automatic Turn Initiation, whatever the controller and whichever way it is saved.
    from openpilot.selfdrive.controls.controlsd import Controls
    for mode in (ControllerMode.SONATA, ControllerMode.STARPILOT, ControllerMode.STANDARD):
      for enabled in (True, False):
        for automatic_turns in (False, True):
          with self.subTest(mode=mode, enabled=enabled, automatic_turns=automatic_turns), OpenpilotPrefix(), \
               patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
            controls = self.construct(enabled, mode, automatic_turns)
            self.assertEqual(Params().get_bool('AutomaticTurnInitiation'), automatic_turns)
            Controls()
            self.assertEqual(Params().get_bool('AutomaticTurnInitiation'), automatic_turns)
            self.assertEqual(controls.lateral_controller_selection.mode, mode)
            self.assertEqual(controls.turn_assist_enabled(), enabled)
            self.assertEqual(controls.LaC.turn_assist is not None, enabled)


def test_automatic_turn_initiation_follows_only_the_galaxy_toggle_through_reboots(tmp_path):
  # Dec 5: a besttest startup default turned it back on at every boot. Nothing in besttest writes it now: it is off
  # unless the owner turns it on in Galaxy (Lane Change > Automatic Turn Initiation), and a reboot keeps the choice.
  from openpilot.starpilot.lateral.turn_initiation_preferences import KEY, TurnInitiationPreference
  from openpilot.starpilot.tests.manager_start import manager_start
  params = Params(str(tmp_path))
  manager_start(params)
  assert not params.get_bool(KEY), 'off unless the owner turns it on'
  assert not TurnInitiationPreference(params).sample(1)
  for saved in (False, True, False):
    params.put_bool(KEY, saved, block=True)
    for _ in range(3):
      manager_start(params)
      assert params.get_bool(KEY) == saved
      assert TurnInitiationPreference(params).sample(1) == saved


def test_no_automatic_turn_is_requested_while_the_toggle_is_off(tmp_path):
  # Every automatic turn request (signal turns and route turns in modeld) is gated by this toggle.
  from types import SimpleNamespace
  from openpilot.cereal import log
  from openpilot.starpilot.lateral.turn_initiation_preferences import KEY
  from openpilot.starpilot.navigation.intent import TurnIntent
  params = Params(str(tmp_path))
  params.put_bool(KEY, False, block=True)
  intent = TurnIntent(params, sonata_cp())
  for left, right in ((True, False), (False, True)):
    sm = {'carState': SimpleNamespace(leftBlinker=left, rightBlinker=right)}
    for now_s in range(1, 6):
      assert intent.select(sm, now_s * 1_000_000_000, log.Desire.none, supported=True, model_stop=False) == log.Desire.none
      assert not intent.automatic_turn_enabled
