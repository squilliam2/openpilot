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
    params.put(DOCUMENT_KEY, json.loads(replace_mode(None, cp, mode)), block=True)
    return Controls()

  def test_controls_enable_model_turn_assist_for_each_controller_and_respect_the_toggle(self):
    for mode in (ControllerMode.SONATA, ControllerMode.STARPILOT, ControllerMode.STANDARD):
      for enabled in (True, False):
        with self.subTest(mode=mode, enabled=enabled), OpenpilotPrefix(), \
             patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
          controls = self.construct(enabled, mode)
          self.assertTrue(Params().get_bool('AutomaticTurnInitiation'))  # applied once at startup for the Sonata Hybrid
          self.assertEqual(controls.lateral_controller_selection.mode, mode)
          self.assertEqual(controls.turn_assist_enabled(), enabled)
          self.assertEqual(controls.LaC.turn_assist is not None, enabled)


def test_sonata_starts_with_automatic_turn_initiation_once_and_off_sticks(tmp_path):
  from pathlib import Path
  from openpilot.starpilot.lateral.turn_initiation_preferences import (
    KEY, SONATA_DEFAULT_MARKER, TurnInitiationPreference, apply_sonata_default,
  )
  params = Params(str(tmp_path))
  params.put_bool(KEY, False, block=True)  # what the manager writes on every install
  assert not TurnInitiationPreference(params).sample(1)
  assert apply_sonata_default(params, sonata_cp())
  assert params.get_bool(KEY) and Path(params.get_param_path(SONATA_DEFAULT_MARKER)).exists()
  assert TurnInitiationPreference(params).sample(1)
  params.put_bool(KEY, False, block=True)  # the driver turns it off in Galaxy
  assert not apply_sonata_default(params, sonata_cp())
  assert not params.get_bool(KEY)


def test_other_vehicles_keep_automatic_turn_initiation_off(tmp_path):
  from pathlib import Path
  from openpilot.starpilot.lateral.turn_initiation_preferences import KEY, SONATA_DEFAULT_MARKER, apply_sonata_default
  stock, _ = ioniq_candidate()
  other = interfaces[CAR.HYUNDAI_SONATA].get_non_essential_params(CAR.HYUNDAI_SONATA)
  for cp in (stock, other):
    params = Params(str(tmp_path / cp.carFingerprint))
    params.put_bool(KEY, False, block=True)
    assert not apply_sonata_default(params, cp)
    assert not params.get_bool(KEY)
    assert not Path(params.get_param_path(SONATA_DEFAULT_MARKER)).exists()


def test_sonata_starts_with_lane_centering_once_and_off_sticks(tmp_path):
  from pathlib import Path
  from openpilot.starpilot.lateral.lane_runtime import SONATA_LANE_CENTERING_MARKER, apply_sonata_lane_centering_default
  params = Params(str(tmp_path))
  params.put_bool('LaneCentering', False, block=True)
  assert apply_sonata_lane_centering_default(params, sonata_cp())
  assert params.get_bool('LaneCentering') and Path(params.get_param_path(SONATA_LANE_CENTERING_MARKER)).exists()
  params.put_bool('LaneCentering', False, block=True)  # the driver turns it off in Galaxy
  assert not apply_sonata_lane_centering_default(params, sonata_cp())
  assert not params.get_bool('LaneCentering')


def test_other_vehicles_keep_their_lane_centering_setting(tmp_path):
  from pathlib import Path
  from openpilot.starpilot.lateral.lane_runtime import SONATA_LANE_CENTERING_MARKER, apply_sonata_lane_centering_default
  stock, _ = ioniq_candidate()
  other = interfaces[CAR.HYUNDAI_SONATA].get_non_essential_params(CAR.HYUNDAI_SONATA)
  for cp in (stock, other):
    params = Params(str(tmp_path / cp.carFingerprint))
    params.put_bool('LaneCentering', False, block=True)
    assert not apply_sonata_lane_centering_default(params, cp)
    assert not params.get_bool('LaneCentering')
    assert not Path(params.get_param_path(SONATA_LANE_CENTERING_MARKER)).exists()
