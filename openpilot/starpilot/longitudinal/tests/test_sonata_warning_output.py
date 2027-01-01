"""A live warning can outlast a positive solver target on a closing lead."""
from types import SimpleNamespace

import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.starpilot.longitudinal import inputs
from openpilot.starpilot.longitudinal.extension import LongitudinalContext
from openpilot.starpilot.longitudinal.inputs import LongitudinalInputs
from openpilot.starpilot.longitudinal.output_max import final_output
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import sonata


class Messages(dict):
  valid = True

  def all_checks(self, keys):
    return self.valid and all(k in self for k in keys)


def step(control, target, *, warning=False, active=True, gas=False, brake=False, stop=False):
  cs = structs.CarState(vEgo=7.1, aEgo=1.3, gasPressed=gas, brakePressed=brake)
  return control.update(active, cs, target, stop, (-3.5, 2.), context=LongitudinalContext(has_lead=True, sonata_fcw=warning))


@pytest.mark.parametrize('phase', (0, 1))
def test_positive_target_during_collision_warning_at_scc_output(tmp_path, phase, monkeypatch):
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
  monkeypatch.delenv('REPLAY', raising=False)
  monkeypatch.setattr(inputs, 'time', SimpleNamespace(monotonic_ns=lambda: t))
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), lambda: messages)
  # Similar to 51-003. FCW clears while the solver is still ramping down.
  records = []
  for i, target in enumerate((1.45, 1.24, .99, .74, .49, .25, .30, -.14, -.65)):
    plan.aTarget, plan.fcw = target, 1 <= i <= 3
    for j in range(5):
      t = 1_000_000_000 + (5 * i + j) * 10_000_000
      messages.logMonoTime = {'longitudinalPlan': t - j * 10_000_000}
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
  assert step(control, .1) == 0.


@pytest.mark.parametrize('clear', ['gas', 'brake', 'inactive', 'reset'])
def test_interrupted_ownership_preserves_warning_hold(clear):
  control = LongControl(sonata())
  assert step(control, .5, warning=True) == 0.
  if clear == 'reset':
    control.reset()
  else:
    assert step(control, .2, gas=clear == 'gas', brake=clear == 'brake', active=clear != 'inactive') <= 0.
  assert step(control, .3) == 0.
  assert step(control, -.8) == pytest.approx(-.8)
  for _ in range(50):
    resumed = step(control, .3)
  assert resumed == pytest.approx(.3)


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


@pytest.mark.parametrize('pedal', ['gas', 'brake'])
@pytest.mark.parametrize('onset', [-1, 0, 20, 21, 23])
def test_one_tick_pedal_before_override_cannot_rearm_positive_output(pedal, onset):
  control = LongControl(sonata())
  for i in range(-2, 30):
    pressing = i == onset
    u = step(control, .6, warning=i == 0, gas=pressing and pedal == 'gas', brake=pressing and pedal == 'brake',
             active=i != onset + 1)
    if pressing or 0 <= i <= 20:
      assert u <= 0.
    elif i >= 21:
      assert u <= .012 * (i - 20) + 1e-6


@pytest.mark.parametrize('warning', [False, True])
@pytest.mark.parametrize('pedal', ['gas', 'brake'])
def test_active_pedal_never_weakens_negative_demand(pedal, warning):
  control = LongControl(sonata())
  step(control, .5)
  assert step(control, -2., warning=warning, **{pedal: True}) == pytest.approx(-2.)


@pytest.mark.parametrize('replay', [False, True])
def test_stale_positive_plan_after_warning_requires_new_current_input(tmp_path, monkeypatch, replay):
  cp = sonata()
  control = LongControl(cp)
  plan = log.LongitudinalPlan.new_message(hasLead=True, fcw=True)
  cs = structs.CarState(vEgo=7.1)
  messages = Messages(longitudinalPlan=plan)
  t = 1_000_000_000
  messages.logMonoTime = {'longitudinalPlan': t}
  monkeypatch.setenv('REPLAY', '1' if replay else '0')
  monkeypatch.setattr(inputs, 'time', SimpleNamespace(monotonic_ns=lambda: t if not replay else 1))
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), lambda: messages)

  def send(target=.5, *, active=True):
    messages.logMonoTime.update(carState=t, selfdriveState=t)
    return control.update(active, cs, target, False, (-3.5, 2.), context=owner.context(active))

  assert send() == 0.
  t += 50_000_000
  messages.logMonoTime['longitudinalPlan'] = t
  plan.fcw = False
  for i in range(45):
    if i == 7:
      control.reset()
    assert send(active=i != 7) == 0.
    t += 10_000_000
  assert send(-1.2) == pytest.approx(-1.2)
  messages.logMonoTime['longitudinalPlan'] = t
  assert send() == pytest.approx(.012)
  messages.valid = False
  assert send() == 0.
  messages.valid = True
  messages.logMonoTime['longitudinalPlan'] = t - 1
  assert send() == 0.
  messages.logMonoTime['longitudinalPlan'] = t + 1
  assert send() == 0.
  t += 10_000_000
  messages.logMonoTime['longitudinalPlan'] = t
  assert send() == pytest.approx(.012)


@pytest.mark.parametrize('age, current', [(0, True), (150_000_000, True), (150_000_001, False), (-1, False), (1_000_000_000, False)])
def test_missing_warning_cannot_leave_stale_positive_demand(tmp_path, monkeypatch, age, current):
  cp = sonata()
  plan = log.LongitudinalPlan.new_message(hasLead=True)
  messages = Messages(longitudinalPlan=plan)
  t = 1_000_000_000
  messages.logMonoTime = {'longitudinalPlan': t - age}
  monkeypatch.delenv('REPLAY', raising=False)
  monkeypatch.setattr(inputs, 'time', SimpleNamespace(monotonic_ns=lambda: t))
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), lambda: messages)
  ctx = owner.context(True)
  assert ctx.sonata_plan_current is current
  control = LongControl(cp)
  cs = structs.CarState(vEgo=7.1)
  assert control.update(True, cs, .7, False, (-3.5, 2.), context=ctx) == pytest.approx(.7 if current else 0.)
  assert control.update(True, cs, -.7, False, (-3.5, 2.), context=ctx) == pytest.approx(-.7)


@pytest.mark.parametrize('startup', ['absent', 'no_clock', 'invalid'])
def test_unavailable_plan_at_startup_and_recovery(tmp_path, monkeypatch, startup):
  cp = sonata()
  messages = Messages()
  t = 1_000_000_000
  if startup != 'absent':
    messages['longitudinalPlan'] = log.LongitudinalPlan.new_message()
  if startup == 'invalid':
    messages.logMonoTime = {'longitudinalPlan': t}
    messages.valid = False
  monkeypatch.delenv('REPLAY', raising=False)
  monkeypatch.setattr(inputs, 'time', SimpleNamespace(monotonic_ns=lambda: t))
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), lambda: messages)
  assert not owner.context(False).sonata_plan_current
  assert not owner.context(True).sonata_plan_current
  messages['longitudinalPlan'] = log.LongitudinalPlan.new_message()
  messages.logMonoTime = {'longitudinalPlan': t}
  messages.valid = True
  assert owner.context(True).sonata_plan_current


def test_other_vehicle_has_no_sonata_clock_dependency(tmp_path):
  cp = sonata()
  cp.carFingerprint = CAR.HYUNDAI_SONATA
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), Messages)
  ctx = owner.context(True)
  assert ctx.sonata_plan_current and not ctx.sonata_fcw


@pytest.mark.parametrize('fault', ['none', 'not_seen', 'not_alive', 'invalid', 'future', 'expired', 'superseded', 'equal', 'other', 'removed'])
def test_only_fresh_newer_collision_event_can_replace_a_missing_warning(tmp_path, monkeypatch, fault):
  cp = sonata()
  now = 1_000_000_000
  plan = log.LongitudinalPlan.new_message(hasLead=True)
  event = log.OnroadEvent.new_message(name='stockFcw' if fault == 'other' else 'fcw')
  messages = Messages(longitudinalPlan=plan, onroadEvents=[] if fault == 'removed' else [event])
  stamp = now - (160_000_000 if fault == 'expired' else 40_000_000)
  event_stamp = {'future': now + 1, 'expired': now - 150_000_001, 'superseded': stamp - 1, 'equal': stamp}.get(fault, now - 1)
  messages.logMonoTime = {'longitudinalPlan': stamp, 'onroadEvents': event_stamp}
  messages.seen = {'onroadEvents': fault != 'not_seen'}
  messages.alive = {'onroadEvents': fault != 'not_alive'}
  messages.valid = {'onroadEvents': fault != 'invalid'}
  monkeypatch.delenv('REPLAY', raising=False)
  monkeypatch.setattr(inputs, 'time', SimpleNamespace(monotonic_ns=lambda: now))
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), lambda: messages)
  assert owner.context(True).sonata_fcw is (fault == 'none')


def test_superseding_plan_releases_event_after_normal_hold(tmp_path, monkeypatch):
  cp = sonata()
  now = 1_000_000_000
  plan = log.LongitudinalPlan.new_message(hasLead=True)
  messages = Messages(longitudinalPlan=plan, onroadEvents=[log.OnroadEvent.new_message(name='fcw')])
  messages.logMonoTime = {'longitudinalPlan': now - 50_000_000, 'onroadEvents': now - 5_000_000}
  messages.seen = messages.alive = messages.valid = {'onroadEvents': True}
  monkeypatch.delenv('REPLAY', raising=False)
  monkeypatch.setattr(inputs, 'time', SimpleNamespace(monotonic_ns=lambda: now))
  owner = LongitudinalInputs(cp, Params(str(tmp_path)), lambda: messages)
  control = LongControl(cp)
  cs = structs.CarState(vEgo=7.1)
  for i in range(101):
    if i % 5 == 1:
      messages.logMonoTime['longitudinalPlan'] = now
    ctx = owner.context(True)
    assert ctx.sonata_fcw is (i == 0)
    u = control.update(True, cs, .6, False, (-3.5, 2.), context=ctx)
    assert u == pytest.approx(min(.6, max(0., .012 * (i - 20))))
    now += 10_000_000
