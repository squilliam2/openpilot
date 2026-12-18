"""Regression coverage for releasing a tapered Sonata extra boost."""
import pytest

from openpilot.starpilot.longitudinal.encouragement import Encouragement, SONATA_HYBRID_TUNE
from openpilot.starpilot.longitudinal.tests.test_encouragement import frame, sonata


def run_step(*, model=.10, change=.44704, drop=None, alternating=False, coast=False):
  owner, cp, plan = Encouragement(), sonata(), []
  for tick in range(132):
    sm, now = frame(tick)
    car = sm['carState']
    car.vEgo, car.aEgo = (33.27 if coast and tick >= 98 else 33.), 0.
    car.vEgoCluster = (74. + (tick // 4) % 2) * .44704 if alternating else 0.
    sm['modelV2'].velocity.x = [car.vEgo] * 33
    sm['modelV2'].orientationRate.z = [0.] * 33
    args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 33.50 + (change if tick >= 100 else 0.),
            'model_accel': model, 'mpc_accel': .8, 'cruise_accel': .8, 'lateral_accel': 0., 'blocked': False,
            'converge': True, 'uncapped': True}
    if tick > 100 and drop is not None:
      drop(tick, sm, args)
    plan.append(owner.update(sm, cp, **args))
  return plan


@pytest.mark.parametrize('model', [.10, .30])
def test_preloaded_boost_does_not_jump_on_a_one_mph_increase(model):
  # The stronger model request can mask the same accumulated reserve.
  values = run_step(model=model)
  assert values[99] == pytest.approx(max(model, .20))
  assert values[100] == pytest.approx(values[99] + SONATA_HYBRID_TUNE.rate * .05)
  assert values[-1] == pytest.approx(.4980266667)
  assert all(0. <= b - a <= SONATA_HYBRID_TUNE.rate * .05 + 1e-8 for a, b in zip(values[99:-1], values[100:], strict=True))


def test_display_rounding_and_constant_target_do_not_pulse_boost():
  assert run_step(change=0., alternating=True)[99:] == pytest.approx([.20] * 33)


def test_tapered_coast_leaves_braking_untouched_and_still_limits_next_step():
  values = run_step(model=-.03, coast=True)
  assert values[99] == pytest.approx(-.01, abs=1e-5)
  assert 0. <= values[100] <= .020001
  assert values[101] <= values[100] + .020001


@pytest.mark.parametrize('reason', ['lead', 'stop', 'brake', 'pedal', 'blocked', 'model', 'new_drive', 'stale'])
def test_step_does_not_delay_withdrawal(reason):
  def drop(tick, sm, args):
    if reason == 'lead':
      lead = sm['radarState'].leadTwo
      lead.present, lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK = True, 20., -3., 30., 30., -.8
    elif reason == 'stop':
      sm['modelV2'].action.shouldStop = True
    elif reason == 'brake':
      sm['carState'].brakePressed = True
    elif reason == 'pedal':
      sm['carState'].gasPressed = True
    elif reason == 'blocked':
      args['blocked'] = True
    elif reason == 'model':
      args['model_accel'] = -1.
    elif reason == 'new_drive':
      args['drive_id'] = 2
    elif reason == 'stale':
      sm.alive['modelV2'] = False

  values = run_step(drop=drop)
  assert values[100] == pytest.approx(.22)
  assert values[101] == pytest.approx(-1. if reason == 'model' else .10)


@pytest.mark.parametrize('field', ['mpc_accel', 'cruise_accel'])
def test_falling_ceiling_takes_precedence(field):
  def drop(tick, sm, args):
    args[field] = max(.15, .45 - .02 * (tick - 101))

  values = run_step(drop=drop)
  assert values[100] == pytest.approx(.22)
  assert all(b <= a + 1e-8 for a, b in zip(values[100:116], values[101:117], strict=True))
  assert values[116] == pytest.approx(.15)


def test_unassisted_braking_and_lower_set_speed():
  assert run_step(change=-.44704)[100] == pytest.approx(.10)
  assert run_step(model=-1.)[99:102] == [-1.] * 3


def test_partial_undo_during_ramp_does_not_release_the_reserve():
  def lower(tick, sm, args):
    args['target_speed'] = 33.50 + .44704

  values = run_step(change=2 * .44704, drop=lower)
  assert values[100] == pytest.approx(.22)
  assert values[101] <= values[100]
  assert values[102] <= values[101] + .020001


def lead_release(*, source='leadOne', vanish=True, model=.10, interrupt=None):
  owner, cp, values = Encouragement(), sonata(), []
  for tick in range(155):
    sm, now = frame(tick)
    sm['carState'].vEgo, sm['carState'].aEgo = 30., .05
    sm['modelV2'].velocity.x = [30.] * 33
    sm['modelV2'].orientationRate.z = [0.] * 33
    lead = getattr(sm['radarState'], source)
    lead.present = tick < 100 or not vanish
    lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK = (71. if tick < 100 else 180.), -.5, 29.5, 29.5, 0.
    args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 35., 'model_accel': model, 'mpc_accel': 1.1,
            'cruise_accel': 1.1, 'lateral_accel': 0., 'blocked': False, 'converge': True, 'follow_seconds': 1.6, 'uncapped': True}
    if tick >= 101 and interrupt is not None:
      interrupt(sm, args)
    values.append(owner.update(sm, cp, **args))
  return values


@pytest.mark.parametrize('source', ['leadOne', 'leadTwo'])
@pytest.mark.parametrize('vanish', [True, False])
@pytest.mark.parametrize('model', [.10, -.08])
def test_lead_release_at_fixed_cruise(source, vanish, model):
  values = lead_release(source=source, vanish=vanish, model=model)
  # The effective speed used by the taper rises even though set speed is unchanged.
  assert values[99] == pytest.approx(.21149425 + min(model, 0.), abs=1e-5)
  step = SONATA_HYBRID_TUNE.rate * .05
  assert values[100] == pytest.approx(values[99] + step)
  assert all(0. <= b - a <= step + 1e-8 for a, b in zip(values[99:-1], values[100:], strict=True))
  assert values[-1] == pytest.approx(1. + min(model, 0.))


def test_returning_close_lead_and_model_brake_take_priority():
  def close(sm, args):
    lead = sm['radarState'].leadTwo
    lead.present, lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK = True, 17., -4., 26., 26., -1.

  assert lead_release(interrupt=close)[101:] == [.10] * 54
  assert lead_release(interrupt=lambda sm, args: args.update(model_accel=-1.))[101:] == [-1.] * 54
  # Below the steady-road threshold with a lead. Once clear, the ordinary
  # deeper-coast feature has its own settle time and can subsequently apply.
  assert lead_release(model=-.16)[99:104] == [-.16] * 5
  assert lead_release(model=-.45)[99:] == [-.45] * 56
  assert lead_release(interrupt=lambda sm, args: args.update(mpc_accel=-.75))[101] <= .10


def test_stronger_model_request_is_never_delayed_by_lead_release():
  assert lead_release(interrupt=lambda sm, args: args.update(model_accel=.85))[101] == pytest.approx(.85)


def test_one_frame_dropout_does_not_continue_ramping_on_a_tightening_limit():
  def back(sm, args):
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel = True, 72.

  values = lead_release(model=-.08, interrupt=back)
  assert values[100] == pytest.approx(values[99] + .02)
  assert values[101] == pytest.approx(values[100])
  assert values[102] == pytest.approx(values[101] + .02)
