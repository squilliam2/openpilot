"""Sonata Hybrid: a turn is not let go of in one control cycle (brake tap, stop, cancelled signal, release speed)."""
import json
import math
import os
import random
import unittest
from types import SimpleNamespace as N
from unittest.mock import patch

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.lateral.controller_selection import ControllerMode, DOCUMENT_KEY, replace_mode
from openpilot.starpilot.lateral.model_turn_assist import CURVATURE_HOLD_RELEASE_SPEED, ModelTurnAssist
from openpilot.starpilot.lateral.sonata_turn_assist import TURN_KEEP_TRAVEL, TURN_SETTLED_TRAVEL, SonataTurnAssist


def path(curvature, reach=30):
  xs = [float(x) for x in range(reach + 1)]
  return N(position=N(x=xs, y=[curvature / 2. * x * x for x in xs]), meta=N(laneChangeState=0))


def car(direction, *, speed=1.1, signal=None, accel=0., pressed=False, blindspot=False, torque=0.):
  signal = direction if signal is None else signal
  return N(vEgo=speed, aEgo=accel, rightBlinker=signal > 0, leftBlinker=signal < 0, steeringPressed=pressed, steeringTorque=torque,
           rightBlindspot=blindspot and direction > 0, leftBlindspot=blindspot and direction < 0)


def step(assist, cs, request, wheel, *, model=None, admitted=True, paused=False, active=True):
  assist.curvature = wheel
  assist.turn_paused = paused
  model = model or path(.05 * (cs.rightBlinker - cs.leftBlinker))   # a path that still turns
  return assist.update(cs, model, N(latActive=active), request, turn_admitted=admitted)


def held_turn(direction, hold=.07, wheel=.04, request=.008):
  """A turn in progress: the hold asks for more than the wheel has, the model asks for little."""
  assist = SonataTurnAssist()
  assist.turn_hold_curvature = direction * hold
  for _ in range(5):
    output = step(assist, car(direction), direction * request, direction * wheel)
  assert output == direction * hold
  return assist


class TestSonataTurnRelease(unittest.TestCase):
  def test_brake_or_stop_leaves_the_wheel_where_it_is(self):
    for d in (-1, 1):
      assist = held_turn(d)
      reference = ModelTurnAssist()
      reference.turn_hold_curvature = d * .07
      reference.curvature = d * .04
      self.assertEqual(reference.update(car(d), path(0.), N(latActive=True), d * .008, turn_admitted=False), d * .008)
      # The wheel coasts a little further in: the request stays. It turns back a little: the request goes along.
      for wheel, kept in ((.04, .04), (.043, .04), (.045, .04), (.038, .038), (.039, .038)):
        self.assertAlmostEqual(step(assist, car(d), d * .008, d * wheel, admitted=False, paused=True), d * kept)
      self.assertEqual(assist.turn_hold_curvature, d * .07)

  def test_pause_never_asks_for_more_than_the_turn_did_or_less_than_the_model(self):
    for d in (-1, 1):
      self.assertAlmostEqual(step(held_turn(d), car(d), d * .008, d * .12, admitted=False, paused=True), d * .07)
      self.assertEqual(step(held_turn(d), car(d), d * .03, d * .01, admitted=False, paused=True), d * .03)

  def test_a_path_that_is_straight_again_ends_a_paused_turn_softly(self):
    for d in (-1, 1):
      for model in (path(0.), path(d * .009), path(-d * .05), N(position=N(x=[], y=[]), meta=N(laneChangeState=0))):
        assist = held_turn(d)
        step(assist, car(d), d * .008, d * .04, admitted=False, paused=True)
        outputs = [d * step(assist, car(d), d * .008, d * .04, model=model, admitted=False, paused=True) for _ in range(300)]
        self.assertEqual(assist.turn_hold_curvature, 0.)
        self.assertTrue(all(0. <= a - b < .0021 for a, b in zip([.04] + outputs, outputs, strict=False)))
        self.assertEqual(outputs[-1], .008)
        # The brake is let go: the old turn does not come back.
        self.assertEqual(step(assist, car(d), d * .008, d * .04, model=model), d * .008)

  def test_light_hands_turn_back_a_wheel_left_turned_but_do_not_end_a_held_turn(self):
    for d in (-1, 1):
      for torque, kept in ((-90., True), (0., True), (49., True), (50., False), (120., False)):
        assist = SonataTurnAssist()
        step(assist, car(d, speed=.8), 0., d * .05, admitted=False, paused=True)
        for _ in range(100):
          output = d * step(assist, car(d, speed=.8, torque=d * torque), 0., d * .05, admitted=False, paused=True)
        self.assertEqual(output > .0499, kept, (d, torque))
      assist = held_turn(d)
      for _ in range(50):
        output = step(assist, car(d, torque=d * 120.), d * .008, d * .04, admitted=False, paused=True)
      self.assertAlmostEqual(output, d * .04)
      self.assertEqual(assist.turn_hold_curvature, d * .07)

  def test_turn_comes_back_gradually_after_a_brake_tap(self):
    for d in (-1, 1):
      assist = held_turn(d)
      for _ in range(50):
        step(assist, car(d), d * .008, d * .04, admitted=False, paused=True)
      last = .04
      for _ in range(29):
        output = d * step(assist, car(d), d * .008, d * .04)
        self.assertTrue(0. < output - last < .0011)
        last = output
      for _ in range(3):
        output = step(assist, car(d), d * .008, d * .04)
      self.assertAlmostEqual(output, d * .07)

  def test_long_braking_ends_the_turn_softly(self):
    for d in (-1, 1):
      assist = held_turn(d)
      outputs = [d * step(assist, car(d), d * .008, d * .04, admitted=False, paused=True) for _ in range(700)]
      kept = sum(output > .0399 for output in outputs) * 1.1 / 100.
      self.assertAlmostEqual(kept, TURN_KEEP_TRAVEL, delta=.05)
      self.assertLess(max(a - b for a, b in zip(outputs, outputs[1:], strict=False)), .0021)
      self.assertEqual(outputs[-1], .008)

  def test_other_endings_fade_in_half_a_second(self):
    fast = CURVATURE_HOLD_RELEASE_SPEED + .1
    for d in (-1, 1):
      for name, cs in (('signal off', car(d, signal=0)), ('release speed', car(d, speed=fast)), ('not admitted', car(d))):
        with self.subTest(direction=d, ending=name):
          assist = held_turn(d)
          if name == 'signal off':
            assist.reset_turn()
          outputs = [d * step(assist, cs, d * .008, d * .04, admitted=name == 'release speed') for _ in range(300)]
          self.assertTrue(all(0. <= a - b < .0021 for a, b in zip([.07] + outputs, outputs, strict=False)))
          self.assertAlmostEqual(outputs[49], .008 + .062 * math.exp(-1.), delta=.001)
          self.assertEqual(outputs[-1], .008)
          self.assertEqual(assist.turn_hold_curvature, 0.)

  def test_driver_blindspot_opposite_signal_and_opposite_model_end_it_at_once(self):
    for d in (-1, 1):
      for paused in (False, True):
        cases = (('pressed', car(d, pressed=True), d * .008, False), ('blind spot', car(d, blindspot=True), d * .008, False),
                 ('other signal', car(d, signal=-d), d * .008, False), ('model turns away', car(d), -d * .02, paused))
        for name, cs, request, still_paused in cases:
          with self.subTest(direction=d, paused=paused, ending=name):
            assist = held_turn(d)
            if paused:
              step(assist, car(d), d * .008, d * .04, admitted=False, paused=True)
            if name == 'other signal':
              assist.reset_turn()
            self.assertEqual(step(assist, cs, request, d * .04, admitted=False, paused=still_paused), request)
            self.assertFalse(assist.fading)
      assist = held_turn(d)
      step(assist, car(d), d * .008, d * .04, admitted=False, paused=True)
      self.assertEqual(step(assist, car(d), d * .008, d * .04, active=False), d * .008)

  def test_wheel_left_turned_by_a_standstill_or_the_driver_stays_for_a_short_way(self):
    for d in (-1, 1):
      for start in ('standstill', 'driver'):
        with self.subTest(direction=d, start=start):
          if start == 'standstill':
            assist = SonataTurnAssist()
          else:
            assist = held_turn(d)
            step(assist, car(d), d * .008, d * .04, admitted=False, paused=True)
            for _ in range(30):
              self.assertEqual(step(assist, car(d, pressed=True), d * .008, d * .05, admitted=False), d * .008)
          outputs = [d * step(assist, car(d, speed=.8), 0., d * .05, admitted=False, paused=True) for _ in range(500)]
          self.assertAlmostEqual(sum(output > .0499 for output in outputs) * .8 / 100., TURN_SETTLED_TRAVEL, delta=.05)
          self.assertEqual(outputs[-1], 0.)
      # Not after the turn is over, and not when steering comes on at speed.
      assist = SonataTurnAssist()
      step(assist, car(d), 0., d * .03)
      self.assertEqual(step(assist, car(d), 0., d * .03, admitted=False, paused=True), 0.)
      self.assertEqual(step(SonataTurnAssist(), car(d, speed=3.), 0., d * .03, admitted=False, paused=True), 0.)

  def test_cancelled_turn_is_not_kept_by_the_stop_hold(self):
    for d in (-1, 1):
      assist = held_turn(d, hold=.05, wheel=.005, request=.002)
      assist.reset_turn()
      cs = car(d, speed=1., signal=0, accel=-2.)
      outputs = [d * step(assist, cs, d * .002, d * .005) for _ in range(300)]
      self.assertEqual(outputs[-1], .002)

  def test_uninterrupted_turns_are_the_shared_assist(self):
    for seed in range(40):
      rng = random.Random(seed)
      d = rng.choice((-1, 1))
      ours, shared = SonataTurnAssist(), ModelTurnAssist()
      speed, request, wheel, turn = rng.uniform(.3, 3.), 0., 0., rng.uniform(.0, .12)
      for tick in range(1200):
        speed = min(max(speed + rng.uniform(-.01, .012), .2), CURVATURE_HOLD_RELEASE_SPEED - .01)
        request += (d * turn * (tick > 150) - request) * .002
        cs = car(d, speed=speed, accel=rng.uniform(-.2, .5))
        model = path(d * turn, 14)
        a, b = step(ours, cs, request, wheel, model=model), step(shared, cs, request, wheel, model=model)
        # Only the end of a turn may differ, and then the turn is let go more slowly.
        if a != b:
          self.assertTrue(ours.fading)
          self.assertGreater(a * d, b * d)
        wheel += (b - wheel) * .01
        self.assertEqual(ours.turn_hold_curvature, shared.turn_hold_curvature)


class TestSonataTurnReleaseRuntime(unittest.TestCase):
  def construct(self, cp, mode):
    from openpilot.selfdrive.controls.controlsd import Controls
    params = Params()
    params.put('CarParams', cp.to_bytes(), block=True)
    for key in ('TurnAssist', 'OpenpilotEnabledToggle', 'AutomaticTurnInitiation'):
      params.put_bool(key, True, block=True)
    params.put(DOCUMENT_KEY, json.loads(replace_mode(None, cp, mode)), block=True)
    return Controls()

  def test_only_the_sonata_hybrid_gets_it(self):
    from openpilot.starpilot.lateral.tests.test_lane_runtime import ioniq_candidate
    from openpilot.starpilot.lateral.tests.test_sonata_turn_assist import sonata_cp
    for cp, mode, kind in ((sonata_cp(), ControllerMode.SONATA, SonataTurnAssist), (sonata_cp(), ControllerMode.STANDARD, SonataTurnAssist),
                           (ioniq_candidate()[0], ControllerMode.STARPILOT, ModelTurnAssist)):
      with OpenpilotPrefix(), patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
        self.assertIs(type(self.construct(cp, mode).model_turn_assist), kind)

  def test_brake_tap_in_a_real_control_loop(self):
    from openpilot.starpilot.lateral.tests.test_sonata_turn_assist import sonata_cp
    from openpilot.starpilot.lateral.tests.test_turn_model_runtime import rolling_feed
    for left in (True, False):
      for reason in ('brake', 'model_stop', 'planner_stop'):
        with self.subTest(left=left, reason=reason), OpenpilotPrefix(), \
             patch.dict(os.environ, {'SIMULATION': '1', 'REPLAY': '1', 'AOL_REPLAY_RUNTIME': '0'}):
          controls = self.construct(sonata_cp(), ControllerMode.SONATA)
          sign = -1 if left else 1
          requests = []
          for tick in range(150):
            tapped = 80 <= tick < 100
            rolling_feed(controls, 1_000_000_000 + tick * 10_000_000, tick, signal=tick > 0, left=left, **{reason: tapped})
            controls.state_control()
            requests.append((sign * controls.desired_curvature, sign * controls.curvature, sign * controls.model_turn_assist.turn_hold_curvature))
          before, during, after = requests[79], requests[95], requests[149]
          self.assertGreater(before[0], .05)
          self.assertAlmostEqual(during[2], before[2])
          self.assertAlmostEqual(during[0], max(during[1], .0001), delta=1e-6)
          self.assertGreater(after[0], during[0] + .03)


if __name__ == '__main__':
  unittest.main()
