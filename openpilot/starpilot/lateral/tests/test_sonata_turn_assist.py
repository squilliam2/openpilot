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
  def construct(self, turn_assist, mode):
    from openpilot.selfdrive.controls.controlsd import Controls
    cp = sonata_cp()
    params = Params()
    params.put('CarParams', cp.to_bytes(), block=True)
    params.put_bool('TurnAssist', turn_assist, block=True)
    params.put_bool('OpenpilotEnabledToggle', True, block=True)
    params.put_bool('AutomaticTurnInitiation', True, block=True)  # as the old startup default left it at every boot
    params.put(DOCUMENT_KEY, json.loads(replace_mode(None, cp, mode)), block=True)
    return Controls()

  def test_controls_enable_model_turn_assist_for_each_controller_and_respect_the_toggle(self):
    from openpilot.selfdrive.controls.controlsd import Controls
    for mode in (ControllerMode.SONATA, ControllerMode.STARPILOT, ControllerMode.STANDARD):
      for enabled in (True, False):
        with self.subTest(mode=mode, enabled=enabled), OpenpilotPrefix(), \
             patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
          controls = self.construct(enabled, mode)
          self.assertFalse(Params().get_bool('AutomaticTurnInitiation'))  # turned off once at startup, as the owner asked
          Params().put_bool('AutomaticTurnInitiation', True, block=True)  # the owner turns it on in Galaxy
          Controls()
          self.assertTrue(Params().get_bool('AutomaticTurnInitiation'))  # a later start never changes the owner's choice
          self.assertEqual(controls.lateral_controller_selection.mode, mode)
          self.assertEqual(controls.turn_assist_enabled(), enabled)
          self.assertEqual(controls.LaC.turn_assist is not None, enabled)


def boot(params, cp=None):
  """A reboot: the manager's startup cleanup, then what controls does at startup for this car."""
  from openpilot.starpilot.lateral.sonata_turn_initiation import undo_old_default_once
  from openpilot.starpilot.tests.manager_start import manager_start
  manager_start(params)
  return undo_old_default_once(params, sonata_cp() if cp is None else cp)


def test_automatic_turn_initiation_is_turned_off_once_then_stays_as_saved_through_reboots(tmp_path):
  # Dec 5: the owner turned it off, and after the next boot it was on again. A startup default flipped it on "once",
  # recorded in a marker file that the manager's startup cleanup deleted at every boot. The owner wants it off: it
  # is turned off a single time, and from then on it stays exactly as the owner saves it.
  from openpilot.starpilot.lateral.turn_initiation_preferences import KEY, TurnInitiationPreference
  from openpilot.starpilot.tests.manager_start import manager_start
  params = Params(str(tmp_path))
  manager_start(params)
  params.put_bool(KEY, True, block=True)  # what the old startup default left behind
  assert boot(params)
  assert not params.get_bool(KEY)
  for saved in (True, False, True, False):
    params.put_bool(KEY, saved, block=True)  # the owner's choice in Galaxy (Lane Change > Automatic Turn Initiation)
    for _ in range(3):
      assert not boot(params), 'only ever once'
      assert params.get_bool(KEY) == saved
      assert TurnInitiationPreference(params).sample(1) == saved


def test_other_vehicles_keep_their_automatic_turn_initiation(tmp_path):
  from openpilot.starpilot.lateral.turn_initiation_preferences import KEY
  stock, _ = ioniq_candidate()
  other = interfaces[CAR.HYUNDAI_SONATA].get_non_essential_params(CAR.HYUNDAI_SONATA)
  for cp in (stock, other):
    params = Params(str(tmp_path / str(cp.carFingerprint)))
    params.put_bool(KEY, True, block=True)
    assert not boot(params, cp)
    assert params.get_bool(KEY)
