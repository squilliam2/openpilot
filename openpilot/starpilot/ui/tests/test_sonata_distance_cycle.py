"""Sonata Hybrid: real distance-button wheel events step Relaxed, Standard, Aggressive, Traffic through the UI."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from openpilot.starpilot.controllers.tests.test_native_wheel_callbacks import (
  native_session as native_session,
  personality_session as personality_session,
)
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import sonata
from openpilot.starpilot.ui.tests.test_screen_off_wheel import sleeping_wheel as sleeping_wheel


class Planner:
  """Stands in for plannerd's Traffic Mode owner behind the UI's mode-action publisher."""

  def __init__(self, test, allowed=True, reports=True):
    self.test, self.allowed, self.reports = test, allowed, reports
    self.requested = False
    self.dispatched = 0

  def dispatch(self, mode, sm, cp, publisher, *, now_ns):
    assert mode == 'traffic'
    if not self.allowed:
      return False
    self.dispatched += 1
    self.requested = not self.requested
    if self.reports:
      self.report()
    return True

  def report(self):
    self.test.shown[0] = replace(self.test.shown[0], traffic_selected=self.requested,
                                 traffic_observed_ns=self.test.clock[0] + 20_000_000)


def setup(test, cp, *, personality=2, **planner):
  test.ui.CP = cp
  test.panel('c4')
  test.ui.params.put('LongitudinalPersonality', personality, block=True)
  planner = Planner(test, **planner)
  test.session.mode_actions = NS(dispatch=planner.dispatch)
  return planner


def press(test):
  test.emit()
  test.poll()
  test.clock[0] += 50_000_000
  test.poll()  # next UI frame can confirm the planner response, even when the screen is asleep
  test.clock[0] += 250_000_000
  return test.ui.params.get('LongitudinalPersonality'), test.shown[0].traffic_selected


def test_four_steps_like_the_cars_own_cruise(sleeping_wheel):
  test = sleeping_wheel
  planner = setup(test, sonata())
  steps = [press(test) for _ in range(8)]
  assert steps == [(1, False), (0, False), (0, True), (2, False)] * 2
  assert planner.dispatched == 4


def test_traffic_unavailable_keeps_the_three_personalities(sleeping_wheel):
  test = sleeping_wheel
  planner = setup(test, sonata(), personality=0, allowed=False)
  assert press(test) == (2, False)
  assert planner.dispatched == 0


def test_quick_presses_wait_for_the_planner_to_confirm_traffic(sleeping_wheel):
  test = sleeping_wheel
  planner = setup(test, sonata(), personality=0, reports=False)
  assert press(test) == (0, False)
  assert press(test) == (0, False)
  assert planner.dispatched == 1 and planner.requested
  planner.report()
  test.clock[0] += 30_000_000
  assert press(test) == (0, True)  # off has been dispatched but is still unconfirmed
  assert planner.dispatched == 2 and not planner.requested
  planner.report()
  test.clock[0] += 30_000_000
  test.poll()
  assert test.ui.params.get('LongitudinalPersonality') == 2


def test_unconfirmed_exit_does_not_transfer_across_drives(sleeping_wheel):
  test = sleeping_wheel
  planner = setup(test, sonata(), personality=0)
  assert press(test) == (0, True)
  planner.reports = False
  assert press(test) == (0, True)
  test.ui.started_frame += 1
  planner.report()
  test.clock[0] += 30_000_000
  test.poll()
  assert test.ui.params.get('LongitudinalPersonality') == 0


@pytest.mark.parametrize('case', ['other_car', 'stock_long'])
def test_other_cars_and_stock_longitudinal_keep_three_steps(sleeping_wheel, case):
  test = sleeping_wheel
  if case == 'other_car':
    fingerprint = gen_empty_fingerprint()
    fingerprint[0].update({0x1a3: 8, 0x184: 8})
    cp = HondaInterface.get_params(HONDA.HONDA_CIVIC_2022, fingerprint, [], True, True, False)
  else:
    cp = sonata()
    cp.openpilotLongitudinalControl = False
  planner = setup(test, cp, personality=0)
  assert [press(test) for _ in range(3)] == [(2, False), (1, False), (0, False)]
  assert planner.dispatched == 0
