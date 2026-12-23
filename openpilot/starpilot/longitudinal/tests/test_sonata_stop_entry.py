"""Sonata Hybrid. The plan during a stop without a lead, through LongControl and the car's own shaping."""
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.sonata_longitudinal import SonataSoftStop
from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.starpilot.longitudinal.extension import LongitudinalContext


def params(car=CAR.HYUNDAI_SONATA_HYBRID):
  cp = CarInterface.get_non_essential_params(car)
  cp.openpilotLongitudinalControl = True
  return cp


def stop(speed, entry, plan, *, has_lead=False, cp=None):
  """Brake at `entry` to `speed`, then stop; plan(seconds since the stop began). Returns the metres to standstill and the requests."""
  cp = cp or params()
  control, shaping = LongControl(cp), SonataSoftStop(cp.stopAccel)
  context = LongitudinalContext(has_lead=has_lead)

  def update(v, a, target, should_stop):
    CS = SimpleNamespace(vEgo=v, aEgo=a, brakePressed=False, gasPressed=False, standstill=v < .1, cruiseState=SimpleNamespace(standstill=False))
    accel = control.update(True, CS, target, should_stop, (-3.5, 2.), context=context)
    return shaping.update(accel, v, v < .1, control.long_control_state, True)

  for _ in range(20):
    update(speed, entry, entry, False)
  assert control.long_control_state == LongCtrlState.pid
  measured, metres, sent = entry, 0., []
  while speed > 0. and len(sent) < 1500:
    sent.append(update(speed, measured, plan(len(sent) * .01), True))
    measured += (sent[-1] - measured) * .01 / .15
    metres += speed * .01
    speed = max(0., speed + measured * .01)
  return metres, sent


def test_the_stop_keeps_its_first_braking_while_the_plan_asks_for_no_more():
  metres, sent = stop(3.89, -.85, lambda t: -.4)
  assert min(sent) == pytest.approx(-.85, abs=.01)
  assert 8.5 < metres < 10.


@pytest.mark.parametrize('harder, metres', [(-1.5, 7.), (-2., 6.), (-3., 4.5)])
def test_a_harder_request_during_the_stop_reaches_the_brakes(harder, metres):
  # It was held at -0.85 and stood after 8.9 m from 8.7 mph, 3.9 m later than with LongControl's own ramp.
  reached, sent = stop(3.89, -.85, lambda t: -.85 if t < .3 else harder)
  assert sent[29] == pytest.approx(-.85, abs=.01)
  assert sent[30] == pytest.approx(harder, abs=.01)
  assert reached < metres


def test_a_stop_that_does_not_follow_on_driving_has_no_hold():
  control = LongControl(params())
  CS = SimpleNamespace(vEgo=3.5, aEgo=0., brakePressed=False, gasPressed=False, standstill=False, cruiseState=SimpleNamespace(standstill=False))
  context = LongitudinalContext(has_lead=False)
  control.update(True, CS, -.85, False, (-3.5, 2.), context=context)
  control.update(True, CS, -.85, True, (-3.5, 2.), context=context)
  assert control.stop_entry.hold is not None
  assert control.update(False, CS, -.85, True, (-3.5, 2.), context=context) == 0.
  assert control.update(True, CS, -.3, True, (-3.5, 2.), context=context) == pytest.approx(-.01)
  assert control.long_control_state == LongCtrlState.stopping and control.stop_entry.hold is None


def test_with_a_lead_the_ramp_is_longcontrols_own():
  _, sent = stop(3.89, -.85, lambda t: -.4, has_lead=True)
  assert sent[50] == pytest.approx(-.85 - .51, abs=.02)


def test_other_cars_and_the_stock_long_sonata_have_no_hold():
  assert LongControl(params()).stop_entry is not None
  assert LongControl(params(CAR.HYUNDAI_SONATA)).stop_entry is None
  cp = params()
  cp.openpilotLongitudinalControl = False
  assert LongControl(cp).stop_entry is None
