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
    args = dict(now_ns=now, drive_id=1, dt=.05, target_speed=33.50 + (change if tick >= 100 else 0.),
                model_accel=model, mpc_accel=.8, cruise_accel=.8, lateral_accel=0., blocked=False,
                converge=True, uncapped=True)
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
