"""Sonata Hybrid: four following settings on the distance button (Relaxed, Standard, Aggressive, Traffic)."""

from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.conditional_mode.tests import test_traffic as traffic_fixture
from openpilot.starpilot.conditional_mode.tests.test_traffic import DRIVE, NOW
from openpilot.starpilot.controllers.mode_actions import ModeActionOwner, ModeActionPublisher, ModeIntent, publish_switchback
from openpilot.starpilot.conditional_mode.traffic_status import TrafficDisplayProjector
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
    stamp = i * 2 * CONFIRM_NS + 20_000_000
    cycle.observe(car.traffic, stamp, stamp, personality=car.personality, set_personality=car.set_personality)
    seen.append('traffic' if car.traffic else ('aggressive', 'standard', 'relaxed')[car.personality])
  assert seen == ['standard', 'aggressive', 'traffic', 'relaxed'] * 2
  assert car.toggles == 4


def test_without_traffic_mode_the_button_still_steps_three_personalities():
  # Traffic Mode needs openpilot engaged with longitudinal control
  car, cycle = Car(personality=AGGRESSIVE, allowed=False), DistanceCycle()
  assert car.press(cycle, 0)
  assert (car.personality, car.traffic, car.toggles) == (RELAXED, False, 0)
  car = Car(personality=AGGRESSIVE, traffic=True, allowed=False)
  assert not car.press(DistanceCycle(), 0)
  assert car.personality == AGGRESSIVE and car.traffic


def test_expired_entry_and_late_second_press_do_not_toggle_again():
  car, cycle = Car(personality=AGGRESSIVE), DistanceCycle()
  assert car.press(cycle, 0)
  car.traffic = False  # planner rejected the first request
  assert not car.press(cycle, 450_000_000)
  assert (car.traffic, car.personality, car.toggles) == (False, AGGRESSIVE, 1)
  assert car.press(cycle, CONFIRM_NS + 1)
  assert (car.traffic, car.personality, car.toggles) == (True, AGGRESSIVE, 2)


def test_only_a_fresh_confirmed_exit_saves_relaxed_once():
  car, cycle = Car(personality=AGGRESSIVE, traffic=True), DistanceCycle()
  saves = []
  assert car.press(cycle, 100)
  assert car.personality == AGGRESSIVE
  for state, stamp in [(False, 0), (False, 100), (False, 300), (True, 150)]:
    cycle.observe(state, stamp, 200, personality=AGGRESSIVE, set_personality=saves.append)
  assert saves == []
  for stamp in (250, 260):
    cycle.observe(False, stamp, stamp, personality=AGGRESSIVE, set_personality=saves.append)
  assert saves == [RELAXED]


def test_timeout_clock_reset_and_intervening_personality_edit_do_not_commit_an_exit():
  for now, value in [(CONFIRM_NS + 101, AGGRESSIVE), (99, AGGRESSIVE), (300, STANDARD), (300, None)]:
    car, cycle = Car(personality=AGGRESSIVE, traffic=True), DistanceCycle()
    assert car.press(cycle, 100)
    cycle.observe(False, 200, now, personality=value, set_personality=car.set_personality)
    assert car.personality == AGGRESSIVE and cycle.pending is None


@pytest.mark.parametrize('expire_at, expected', [
  (None, [(1, False), (0, False), (0, True), (2, False)]),
  (2, [(1, False), (0, False), (0, False), (0, False)]),
  (3, [(1, False), (0, False), (0, True), (0, True)]),
])
def test_serialized_traffic_cycle_with_real_planner_receipts(expire_at, expected):
  test = traffic_fixture.TrafficOwnerTests()
  test.setUp()
  try:
    cp, sm = sonata(), test.sm
    sm.payloads['deviceState'].startedMonoTime = DRIVE
    for field in ('valid', 'alive', 'seen'):
      getattr(sm, field)['slcState'] = True
    queue = []
    sender = SimpleNamespace(send=lambda service, message: queue.append(message))
    publisher, owner, cycle = ModeActionPublisher(), ModeActionOwner(), DistanceCycle()
    projector = TrafficDisplayProjector()
    saved = RELAXED
    states = []

    def save(value):
      nonlocal saved
      saved = value
      return True

    for index in range(4):
      now = NOW + 450_000_000 * index
      sm.advance(now)
      beat = publish_switchback(None, ModeIntent(DRIVE, False, False), session='b' * 32, sequence=index + 1,
                                now_ns=now, source_car_control_ns=sm.logMonoTime['carControl'])
      sm.payloads['slcState'] = beat.slcState
      sm.logMonoTime['slcState'], sm.recv_time['slcState'] = now, now / 1e9
      cycle.press(saved, projector.requested, now, set_personality=save,
                  toggle_traffic=lambda stamp=now: publisher.dispatch('traffic', sm, cp, sender, now_ns=stamp))
      read = now + (310_000_000 if index == expire_at else 20_000_000)
      sm.advance(read)
      updated = owner.update(queue.pop(), sm, cp, now_ns=read) if queue else False
      verdict = test.owner.sample(None, params=test.params, settings=test.settings, sm=sm, cp=cp, drive_id=DRIVE,
                                  now_mono_ns=read, now_boot_ns=read + 2_000_000_000, controller_toggle=updated,
                                  controller_requested=owner.requested['traffic'] if updated else None)
      event = test.owner.attach(None, verdict, now_ns=read, drive_id=DRIVE, profile_target_ready=True, profile_reason='qualified')
      display = projector.project(event.slcState, now_mono_ns=read, now_boot_ns=read + 2_000_000_000, drive_id=DRIVE,
                                  settings_fingerprint=verdict.settings_fingerprint, map_fingerprint=None, map_assigned=False,
                                  profile_valid=True, long_active=True, selfdrive_enabled=True, car_valid=True, system_long=True)
      if display is not None:
        cycle.observe(projector.requested, projector.observed_ns, read, personality=saved, set_personality=save)
      states.append((saved, bool(verdict.profile_mode)))
    assert states == expected
  finally:
    test.doCleanups()
