"""Sonata uses the model path when Lane Centering is off, including at a split."""
import json
import os
from unittest import mock

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.starpilot.lateral.controller_selection import DOCUMENT_KEY, ControllerMode, replace_mode
from openpilot.starpilot.lateral.tests.test_lane_runtime import feed


def make_controls(mode):
  params = Params()
  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  params.put('CarParams', cp.to_bytes(), block=True)
  params.put(DOCUMENT_KEY, json.loads(replace_mode(None, cp, mode)), block=True)
  params.put_bool('LaneCentering', False, block=True)  # the switch is off
  params.put('HighwaySmoothingLevel', 1.0, block=True)
  return Controls()


@pytest.mark.parametrize('missing_right', [True, False])
def test_sonata_does_not_inject_one_line_correction_with_the_switch_off(missing_right):
  from openpilot.starpilot.lateral.tests.test_lane_centering import single
  with OpenpilotPrefix(), mock.patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1',
       'LANE_CENTERING_REPLAY_RUNTIME': '0', 'AOL_REPLAY_RUNTIME': '0'}), \
       mock.patch('openpilot.selfdrive.controls.controlsd.messaging.PubMaster'):
    controls = make_controls(ControllerMode.SONATA)
    assert controls.sonata_controller and controls.highway_gain == 1.
    for tick in range(20):
      feed(controls, 2_000_000_000 + tick * 10_000_000, tick)
      controls.state_control()
    # Only one line, 1.2 m away (closer than the usual spacing); single() mirrors it to the right side.
    with mock.patch('openpilot.starpilot.lateral.tests.test_lane_runtime.model',
                    side_effect=lambda: single(missing_right=missing_right, line=-1.2, edge=10.)):
      for tick in range(20, 120):
        feed(controls, 2_000_000_000 + tick * 10_000_000, tick)
        command, _ = controls.state_control()
    assert command.latActive
    assert controls.last_lane_centering_result is None
    assert controls.lane_centering_applied == 0.
    assert controls.highway_gain == 1.


def test_sonata_keeps_the_model_path_when_two_lines_are_available():
  from openpilot.starpilot.lateral.tests.test_lane_centering import model
  with OpenpilotPrefix(), mock.patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1',
       'LANE_CENTERING_REPLAY_RUNTIME': '0', 'AOL_REPLAY_RUNTIME': '0'}), \
       mock.patch('openpilot.selfdrive.controls.controlsd.messaging.PubMaster'):
    controls = make_controls(ControllerMode.SONATA)
    Params().put('HighwaySmoothingLevel', 1.0, block=True)
    with mock.patch('openpilot.starpilot.lateral.tests.test_lane_runtime.model',
                    side_effect=lambda: model(left=-1.3, right=2.3)):
      for tick in range(100):
        feed(controls, 2_000_000_000 + tick * 10_000_000, tick)
        command, _ = controls.state_control()
    assert command.latActive
    assert controls.last_lane_centering_result is None
    assert controls.lane_centering_applied == 0.
    assert controls.highway_gain == 1.
    # A unity correction gain leaves small highway steering requests unfiltered.
    for tick in range(100):
      request = .00005 if tick % 2 else -.00005
      actual = controls.highway_correction_gain.update(request, 30., True, controls.highway_gain, bypass=False)
      assert actual == request


def test_starpilot_controller_still_follows_the_switches():
  from openpilot.starpilot.lateral.tests.test_lane_centering import single
  with OpenpilotPrefix(), mock.patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1',
       'LANE_CENTERING_REPLAY_RUNTIME': '0', 'AOL_REPLAY_RUNTIME': '0'}), \
       mock.patch('openpilot.selfdrive.controls.controlsd.messaging.PubMaster'):
    controls = make_controls(ControllerMode.STARPILOT)
    assert not controls.sonata_controller and controls.highway_gain == pytest.approx(0.1)
    with mock.patch('openpilot.starpilot.lateral.tests.test_lane_runtime.model',
                    side_effect=lambda: single(line=-1.2, edge=10.)):
      for tick in range(100):
        feed(controls, 2_000_000_000 + tick * 10_000_000, tick)
        controls.state_control()
    assert controls.lane_centering_applied == 0.
