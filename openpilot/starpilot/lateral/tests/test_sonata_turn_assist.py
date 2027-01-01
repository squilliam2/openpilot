"""Sonata Hybrid gets the same model turn assist as the Ioniq 6 (curvature hold, turn lead, stop hold)."""
import json
import os
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.lateral.controller_selection import (
  ControllerMode, DOCUMENT_KEY, model_turn_assist_supported, policy_for, replace_mode, turn_assist_supported,
)
from openpilot.starpilot.lateral.sonata_turn_assist import SonataTurnAssist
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


def turn_forecast(left, probability):
  row = [1. - probability] + [0.] * 7
  row[int(log.Desire.turnLeft if left else log.Desire.turnRight)] = probability
  return row * 4


def forecast_feed(controls, timestamp, tick, probability, **kwargs):
  """rolling_feed with the model's own turn forecast"""
  from openpilot.starpilot.lateral.tests.test_turn_model_runtime import rolling_feed
  captured = []
  with patch.object(controls.sm, 'update_msgs', side_effect=lambda _time, events: captured.extend(events)):
    rolling_feed(controls, timestamp, tick, **kwargs)
  events = [event.as_builder() for event in captured]
  for event in events:
    if event.which() == 'modelV2':
      event.modelV2.frameId = tick
      event.modelV2.timestampEof = timestamp - 50_000_000
      event.modelV2.meta.desirePrediction = turn_forecast(kwargs['left'], probability)
  controls.sm.update_msgs(timestamp / 1e9, [event.as_reader() for event in events])


def test_turn_help_waits_for_the_models_own_forecast():
  assist, frame = SonataTurnAssist(), iter(range(1000))
  cs = SimpleNamespace(standstill=False)

  def sample(direction, probability, *, curvature=0., standstill=False, same=False, left=None):
    cs.standstill = standstill
    index = repeated if same else next(frame)
    model = SimpleNamespace(frameId=index, timestampEof=(index + 1) * 50_000_000,
                            meta=SimpleNamespace(desirePrediction=turn_forecast(direction < 0 if left is None else left, probability)))
    return assist.model_turns(cs, model, direction, curvature, model_valid=True)

  for direction in (-1, 1):
    assert not any(sample(direction, .5) for _ in range(50))
    assert not any(sample(direction, .9, left=direction > 0) for _ in range(50))   # the other side
    repeated = next(frame)
    assert not any(sample(direction, .9, same=True) for _ in range(50))            # one model frame, many control cycles
    assert [sample(direction, p) for p in (.5, .9, .9, .5, .9, .9, .9)] == [False] * 6 + [True]
    assert sample(direction, 0.)                                                   # decided for this signal
    assist.reset()                                                                 # lateral control drops at a stop ...
    assert sample(direction, 0., curvature=.05 * direction, standstill=True)       # ... in the middle of the turn: it goes on
    assert not sample(direction, .9, standstill=True)                              # on a straight wheel the model decides again
    assert sample(0, 0.)                                                           # no signal: nothing to wait for


def test_turn_forecast_requires_three_accepted_frames():
  cs = SimpleNamespace(standstill=False)

  def check(direction):
    assist = SonataTurnAssist()

    def sample(frame, *, valid=True, probability=.9, bad=None):
      forecast = turn_forecast(direction < 0, probability)
      if bad is not None:
        forecast[8 + int(log.Desire.turnLeft if direction < 0 else log.Desire.turnRight)] = bad
      model = SimpleNamespace(frameId=frame, timestampEof=(frame + 1) * 50_000_000, meta=SimpleNamespace(desirePrediction=forecast))
      return assist.model_turns(cs, model, direction, 0., model_valid=valid)

    for bad in (float('nan'), float('inf'), 1.1):
      assert not any(sample(i, bad=bad) for i in range(3))
    assert not sample(3)
    assert not sample(4)
    assert not sample(5, valid=False)
    assert not sample(5)  # recovering subscriber checks cannot re-admit the rejected picture
    for i in (6, 7):
      assert not any(sample(i) for _ in range(5))  # ordinary 20 Hz model, 100 Hz control
    assert sample(8)
    assert sample(9, probability=.1)  # a healthy forecast keeps the decision for this signal
    assert not sample(10, bad=float('nan'))
    assert not sample(11, probability=.1)
    assert not sample(12)
    assert not sample(13)
    assert sample(14)
    assert not sample(14, valid=False)
    assist.reset()
    assert not sample(15, probability=.1)  # the subscriber failed after confirmation

  check(-1)
  check(1)


class TestSonataTurnAssistRuntime(unittest.TestCase):
  def test_rejected_model_forecasts_cannot_start_a_turn_after_recovery(self):
    for left, refused_start in ((True, 30), (False, 30), (True, 40), (False, 45), (True, None)):
      with self.subTest(left=left, refused_start=refused_start), OpenpilotPrefix(), \
           patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
        controls = self.construct(True, ControllerMode.SONATA, True)
        for tick in range(71):
          probability = .9 if 30 <= tick < 45 or tick >= 60 else .1
          # In the last two cases braking prevented an already confirmed turn.
          if refused_start is None and tick == 45:
            probability = float('nan')  # malformed new picture with healthy service checks
          forecast_feed(controls, 1_000_000_000 + tick * 10_000_000, tick, probability, signal=tick >= 30, left=left,
                        brake=refused_start in (45, None) and tick < (47 if refused_start is None else 50))
          if refused_start is not None and refused_start <= tick < 50:
            controls.sm.valid['modelV2'] = False
          command, _ = controls.state_control()
          if tick >= 45:
            self.assertTrue(command.latActive)
            self.assertEqual(controls.model_turn_assist.turn_hold_curvature != 0., tick == 70)
            self.assertEqual(controls.LaC.turn_assist_maneuver, tick == 70)

  def test_automatic_turn_assist_does_not_require_driver_input_on_either_side(self):
    for left in (True, False):
      for automatic, brake, forecast in ((True, False, .9), (False, False, .9), (True, True, .9), (True, False, .4)):
        with self.subTest(left=left, automatic=automatic, brake=brake, forecast=forecast), OpenpilotPrefix(), \
             patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
          controls = self.construct(True, ControllerMode.SONATA, automatic)
          sign = -1 if left else 1
          holds = []
          for tick in range(66):
            forecast_feed(controls, 1_000_000_000 + tick * 10_000_000, tick, forecast, signal=tick > 0, left=left, brake=brake)
            command, _ = controls.state_control()
            self.assertFalse(controls.sm['carState'].steeringPressed)
            self.assertEqual(controls.sm['carState'].steeringTorque, 0.)
            self.assertLessEqual(abs(command.actuators.torque), 1.)
            holds.append(sign * controls.model_turn_assist.turn_hold_curvature)
          self.assertFalse(controls.turn_unlock.driver_initiated)
          self.assertGreaterEqual(min(holds), 0.)
          helped = automatic and not brake and forecast > .6
          self.assertEqual(max(holds) > 0., helped)
          self.assertEqual(controls.LaC.turn_assist_maneuver, helped)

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


def test_turn_confirmation_requires_distinct_ordered_captures():
  for direction in (-1, 1):
    for fault in ('zero', 'repeat', 'rewind', 'gap', 'frame_restart', 'frame_reuse', 'malformed'):
      assist = SonataTurnAssist()
      cs = SimpleNamespace(standstill=False)

      def sample(frame, stamp, *, malformed=False):
        forecast = turn_forecast(direction < 0, .9)
        if malformed:
          forecast[0] = .9
        model = SimpleNamespace(frameId=frame, timestampEof=stamp, meta=SimpleNamespace(desirePrediction=forecast))
        return assist.model_turns(cs, model, direction, 0., model_valid=True)

      assert not sample(1, 50_000_000)
      assert not sample(2, 100_000_000)
      frame = dict(frame_restart=1, frame_reuse=2).get(fault, 3)
      stamp = dict(zero=0, repeat=100_000_000, rewind=75_000_000, gap=251_000_000).get(fault, 150_000_000)
      assert not sample(frame, stamp, malformed=fault == 'malformed')
      assert not sample(frame, stamp, malformed=fault == 'malformed')
      assert not sample(4, 402_000_000)
      assert not sample(5, 452_000_000)
      assert sample(6, 502_000_000)
      assert sample(6, 502_000_000)
      assert not sample(7, 502_000_000)
