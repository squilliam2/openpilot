"""A live warning can outlast a positive solver target on a closing lead."""
import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.starpilot.longitudinal.extension import LongitudinalContext
from openpilot.starpilot.longitudinal.inputs import LongitudinalInputs
from openpilot.starpilot.longitudinal.output_max import final_output
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import sonata


class Messages(dict):
  def all_checks(self, keys):
    return all(k in self for k in keys)


def step(control, target, *, warning=False, active=True, gas=False, brake=False, stop=False):
  cs = structs.CarState(vEgo=7.1, aEgo=1.3, gasPressed=gas, brakePressed=brake)
  return control.update(active, cs, target, stop, (-3.5, 2.), context=LongitudinalContext(has_lead=True, sonata_fcw=warning))


@pytest.mark.parametrize('phase', (0, 1))
def test_positive_target_during_collision_warning_at_scc_output(tmp_path, phase):
  cp = sonata()
  ci = CarInterface(cp)
  ci.update([])
  ci.CS.out.vEgo = 7.1
  ci.CS.out.aEgo = 1.3
  ci.CS.out.canValid = True
  ci.CC.frame = phase
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [('SCC12', 0)], 0)
  control = LongControl(cp)
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.hudControl.setSpeed = 15.
  plan = log.LongitudinalPlan.new_message(hasLead=True)
  messages = Messages(longitudinalPlan=plan)
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), lambda: messages)
  # Similar to 51-003. FCW clears while the solver is still ramping down.
  records = []
  for i, target in enumerate((1.45, 1.24, .99, .74, .49, .25, .30, -.14, -.65)):
    plan.aTarget, plan.fcw = target, 1 <= i <= 3
    for j in range(5):
      t = 1_000_000_000 + (5 * i + j) * 10_000_000
      u = control.update(True, ci.CS.out, plan.aTarget, False, (-3.5, 2.), context=owner.context(True))
      assert u == pytest.approx(target if i == 0 else min(target, 0.))
      cc.actuators.longControlState = control.long_control_state
      cc.actuators.accel = final_output(u)
      _, sent = ci.CC.update(cc.as_reader(), ci.CS, t)
      if 1057 in parser.update((t, sent)):
        scc = parser.vl['SCC12']
        assert not scc['StopReq']
        assert scc['aReqRaw'] == scc['aReqValue']
        records.append((i, scc['aReqValue']))
  assert any(i == 0 and value > 0. for i, value in records)
  assert all(abs(value) < 1e-5 for i, value in records if 1 <= i <= 6)
  assert records[-1][1] == pytest.approx(-.65)
  assert plan.aTarget == pytest.approx(-.65)


def test_limit_expires_and_does_not_recharge_on_a_clear_plan():
  control = LongControl(sonata())
  assert step(control, 1., warning=True) == 0.
  for _ in range(20):
    assert step(control, 1.) == 0.
  assert step(control, .6) == pytest.approx(.012)
  assert step(control, .6) == pytest.approx(.024)
  assert step(control, .01) == pytest.approx(.01)
  assert step(control, .6) == pytest.approx(.6)


@pytest.mark.parametrize('phase', (0, 1))
def test_warning_release_cannot_rearm_launch_step_at_crawl(phase):
  cp = sonata()
  ci = CarInterface(cp)
  ci.update([])
  ci.CC.frame = phase
  cs = ci.CS.out
  cs.vEgo, cs.aEgo, cs.canValid = .6, 0., True
  control = LongControl(cp)
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.hudControl.setSpeed = 12.
  parser = CANParser(DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt], [('SCC12', 0)], 0)
  previous = None
  for i in range(-20, 60):
    target = .04 if i < 25 else .55 if i < 50 else -1.
    context = LongitudinalContext(has_lead=True, sonata_fcw=0 <= i < 5)
    u = control.update(True, cs, target, False, (-3.5, 2.), context=context)
    cc.actuators.longControlState = control.long_control_state
    cc.actuators.accel = final_output(u)
    t = 1_000_000_000 + (i + 20) * 10_000_000
    _, sent = ci.CC.update(cc.as_reader(), ci.CS, t)
    if 1057 in parser.update((t, sent)):
      value = parser.vl['SCC12']['aReqValue']
      if 0 <= i < 25:
        assert value == pytest.approx(0.)
      elif 25 <= i < 50:
        assert 0. < value - previous <= .030001
      elif i >= 50:
        assert value == pytest.approx(-1.)
      previous = value
  assert previous == pytest.approx(-1.)


@pytest.mark.parametrize('demand', [-3.5, -1.9, -.35, -.01, 0.])
def test_warning_cannot_reduce_braking_or_delay_it(demand):
  control = LongControl(sonata())
  assert step(control, 1., warning=True) == 0.
  assert step(control, demand, warning=True) == pytest.approx(demand)
  assert step(control, .1) == pytest.approx(.1)


@pytest.mark.parametrize('clear', ['gas', 'brake', 'inactive', 'reset'])
def test_interrupted_ownership_clears_recovery(clear):
  control = LongControl(sonata())
  assert step(control, .5, warning=True) == 0.
  if clear == 'reset':
    control.reset()
  else:
    step(control, .2, gas=clear == 'gas', brake=clear == 'brake', active=clear != 'inactive')
  assert step(control, .3) == pytest.approx(.3)


def test_stopping_ramp_and_starting_state_unaffected_by_nonpositive_warning():
  ordinary, warning = LongControl(sonata()), LongControl(sonata())
  for _ in range(50):
    assert step(warning, -.8, warning=True, stop=True) == step(ordinary, -.8, stop=True)
    assert warning.long_control_state == ordinary.long_control_state == LongCtrlState.stopping


def test_other_car_and_factory_cruise_have_no_limit():
  for stock in (True, False):
    cp = sonata()
    if stock:
      cp.openpilotLongitudinalControl = False
    else:
      cp.carFingerprint = CAR.HYUNDAI_SONATA
    control = LongControl(cp)
    assert step(control, .5, warning=True) == pytest.approx(.5)
