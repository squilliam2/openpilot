"""Sonata Hybrid: four following settings on the distance button (Relaxed, Standard, Aggressive, Traffic)."""

from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.longitudinal.distance_cycle import (AGGRESSIVE, CONFIRM_NS, RELAXED, STANDARD, DistanceCycle,
                                                             eligible, next_step)
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import sonata


def test_only_the_sonata_hybrid_with_openpilot_longitudinal():
  cp = sonata()
  assert eligible(cp)
  cp.openpilotLongitudinalControl = False
  assert not eligible(cp)
  cp.openpilotLongitudinalControl = True
  cp.carFingerprint = CAR.HYUNDAI_SONATA
  assert not eligible(cp)
  assert not eligible(None)
  assert not eligible(object())


def test_the_cycle_is_relaxed_standard_aggressive_traffic():
  assert next_step(RELAXED, False) == (STANDARD, False)
  assert next_step(STANDARD, False) == (AGGRESSIVE, False)
  assert next_step(AGGRESSIVE, False) == (None, True)     # Traffic: Aggressive stays saved underneath
  for personality in (AGGRESSIVE, STANDARD, RELAXED):
    assert next_step(personality, True) == (RELAXED, True)  # leaving Traffic always lands on Relaxed


class Car:
  def __init__(self, personality=RELAXED, traffic=False, allowed=True):
    self.personality, self.traffic, self.allowed = personality, traffic, allowed
    self.toggles = 0

  def set_personality(self, value):
    self.personality = value
    return True

  def toggle(self):
    if not self.allowed:
      return False
    self.toggles += 1
    self.traffic = not self.traffic
    return True

  def press(self, cycle, now_ns, *, reported=None):
    observed = self.traffic if reported is None else reported
    return cycle.press(self.personality, observed, now_ns, set_personality=self.set_personality, toggle_traffic=self.toggle)


def test_four_presses_come_back_to_the_start():
  car, cycle = Car(), DistanceCycle()
  seen = []
  for i in range(8):
    assert car.press(cycle, i * 2 * CONFIRM_NS)
    seen.append('traffic' if car.traffic else ('aggressive', 'standard', 'relaxed')[car.personality])
  assert seen == ['standard', 'aggressive', 'traffic', 'relaxed'] * 2
  assert car.toggles == 4


def test_without_traffic_mode_the_button_still_steps_three_personalities():
  # Traffic Mode needs openpilot engaged with longitudinal control
  car, cycle = Car(personality=AGGRESSIVE, allowed=False), DistanceCycle()
  assert car.press(cycle, 0)
  assert (car.personality, car.traffic, car.toggles) == (RELAXED, False, 0)
  # Traffic on but cannot be turned off right now: the press still moves the saved personality
  car = Car(personality=AGGRESSIVE, traffic=True, allowed=False)
  assert car.press(DistanceCycle(), 0)
  assert car.personality == RELAXED and car.traffic


def test_a_quick_second_press_leaves_traffic_before_the_planner_reports_it():
  car, cycle = Car(personality=AGGRESSIVE), DistanceCycle()
  car.press(cycle, 0)
  assert car.traffic and car.toggles == 1
  car.press(cycle, CONFIRM_NS // 3, reported=False)     # the planner has not reported Traffic yet
  assert (car.traffic, car.personality, car.toggles) == (False, RELAXED, 2)


def test_the_planner_report_wins_once_it_arrives_or_the_wait_is_over():
  cycle = DistanceCycle()
  cycle.expected = (True, CONFIRM_NS)
  assert cycle.traffic(False, CONFIRM_NS // 2)
  assert cycle.traffic(True, CONFIRM_NS // 2)          # reported: the expectation is done
  assert cycle.expected is None
  cycle.expected = (True, CONFIRM_NS)
  assert not cycle.traffic(False, CONFIRM_NS + 1)      # refused by the planner: its report stands
  assert cycle.expected is None
  cycle.expected = (True, CONFIRM_NS)
  assert not cycle.traffic(False, -CONFIRM_NS - 1)     # a clock that went backwards does not keep it
