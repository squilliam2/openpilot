"""Regression coverage for releasing a tapered Sonata extra boost."""
import math

import pytest

import numpy as np

import openpilot.starpilot.longitudinal.encouragement as encouragement_module
from openpilot.starpilot.longitudinal.encouragement import Encouragement, HELP_RELEASE_RATE, MAX_BOOST, SONATA_HYBRID_TUNE
from openpilot.starpilot.longitudinal.tests.test_encouragement import frame, sonata

# The values below were set with the full 0.6 m/s^2 boost. Help on a steady road scales with the car's ceiling
# (SONATA_HYBRID_TUNE.max_boost); the ramp after a set-speed increase still moves one step per frame.
SCALE = SONATA_HYBRID_TUNE.max_boost / MAX_BOOST
# The ramp moves as fast as the boost itself builds: on a steady road at the tune's rate, plus the fast-recovery rate
# when far under the target (lead_release below is 5 m/s under, past FAST_RECOVERY_FULL_GAP).
STEP = SONATA_HYBRID_TUNE.rate * .05
LEAD_STEP = (SONATA_HYBRID_TUNE.rate + encouragement_module.SONATA_STEADY_RECOVERY_RATE) * .05


@pytest.fixture(autouse=True)
def boost_alone(monkeypatch):
  """These are about the stored boost. The help that keeps the set speed (test_sonata_keep_speed.py) would hide it."""
  monkeypatch.setattr(encouragement_module, 'KEEP_MAX_ACCEL', -math.inf)


def run_step(*, model=.10, change=.44704, drop=None, alternating=False, coast=False, ticks=132, **overrides):
  owner, cp, plan = Encouragement(), sonata(), []
  for tick in range(ticks):
    sm, now = frame(tick)
    car = sm['carState']
    car.vEgo, car.aEgo = (33.27 if coast and tick >= 98 else 33.), 0.
    car.vEgoCluster = (74. + (tick // 4) % 2) * .44704 if alternating else 0.
    sm['modelV2'].velocity.x = [car.vEgo] * 33
    sm['modelV2'].orientationRate.z = [0.] * 33
    args = {'now_ns': now, 'drive_id': 1, 'dt': .05, 'target_speed': 33.50 + (change if tick >= 100 else 0.),
            'model_accel': model, 'mpc_accel': .8, 'cruise_accel': .8, 'lateral_accel': 0., 'blocked': False,
            'converge': True, 'uncapped': True, **overrides}
    if tick > 100 and drop is not None:
      drop(tick, sm, args)
    plan.append(owner.update(sm, cp, **args))
  return plan


@pytest.mark.parametrize('model', [.10, .30])
def test_preloaded_boost_does_not_jump_on_a_one_mph_increase(model):
  # The stronger model request can mask the same accumulated reserve.
  values = run_step(model=model)
  assert values[99] == pytest.approx(max(model, .20 * SCALE))
  assert values[100] == pytest.approx(values[99] + STEP)
  assert values[-1] == pytest.approx(.4980266667 * SCALE)
  assert all(0. <= b - a <= STEP + 1e-8 for a, b in zip(values[99:-1], values[100:], strict=True))


def test_display_rounding_and_constant_target_do_not_pulse_boost():
  assert run_step(change=0., alternating=True)[99:] == pytest.approx([.20 * SCALE] * 33)


@pytest.mark.parametrize('release', [0., HELP_RELEASE_RATE])
def test_tapered_coast_leaves_braking_untouched_and_still_limits_next_step(monkeypatch, release):
  monkeypatch.setattr(encouragement_module, 'HELP_RELEASE_RATE', release)
  values = run_step(model=-.03, coast=True)
  if not release:
    assert values[99] == pytest.approx(-.03 + .02 * SCALE, abs=1e-5)
    assert 0. <= values[100] <= .020001
  else:
    # Dec 20: the help the taper takes away when the car jumps near the target is let go at HELP_RELEASE_RATE, never
    # below the tapered request and never above what was already sent; the next step is limited from there.
    tapered = -.03 + .02 * SCALE
    for previous, value in zip(values[97:99], values[98:100], strict=True):
      assert max(tapered - 1e-9, previous - release * .05 - 1e-9) <= value <= previous + 1e-9
    assert values[99] < values[97]
    assert values[99] <= values[100] <= values[99] + .020001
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
  assert values[100] == pytest.approx(.20 * SCALE + STEP)
  assert values[101] == pytest.approx(-1. if reason == 'model' else .10)


@pytest.mark.parametrize('field', ['mpc_accel', 'cruise_accel'])
def test_falling_ceiling_takes_precedence(field):
  def drop(tick, sm, args):
    # Starts below the request (the 0.332 m/s^2 the taper asks for here), so it binds from the first frame.
    args[field] = max(.15, .45 * SCALE - .02 * (tick - 101))

  values = run_step(drop=drop)
  assert values[100] == pytest.approx(.20 * SCALE + STEP)
  assert all(b <= a + 1e-8 for a, b in zip(values[100:116], values[101:117], strict=True))
  assert values[116] == pytest.approx(.15)


def test_unassisted_braking_and_lower_set_speed():
  assert run_step(change=-.44704)[100] == pytest.approx(.10)
  assert run_step(model=-1.)[99:102] == [-1.] * 3


def test_partial_undo_during_ramp_does_not_release_the_reserve():
  def lower(tick, sm, args):
    args['target_speed'] = 33.50 + .44704

  values = run_step(change=2 * .44704, drop=lower)
  assert values[100] == pytest.approx(.20 * SCALE + STEP)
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
  # The lead-limited taper now spans 1.8 m/s instead of the .9 m/s clear-road ramp.
  assert values[99] == pytest.approx(.21149425 * (.9 / 1.8) * SCALE + min(model, 0.), abs=1e-5)
  # The fast-recovery rate and extra need a clear road or a lead pulling away. A slower lead that only moves far ahead
  # gets the car's ordinary rate and ceiling.
  step, extra = (LEAD_STEP, SONATA_HYBRID_TUNE.recovery_extra) if vanish else (STEP, 0.)
  assert values[100] == pytest.approx(values[99] + step)
  assert all(0. <= b - a <= step + 1e-8 for a, b in zip(values[99:-1], values[100:], strict=True))
  assert values[-1] == pytest.approx(SONATA_HYBRID_TUNE.max_boost + extra + min(model, 0.))


@pytest.mark.parametrize('model', [.10, -.08])
def test_fast_recovery_behind_a_lead_that_pulls_away(model):
  def settled(opening, cp=None):
    owner, cp, values = Encouragement(), cp or sonata(), []
    for tick in range(120):
      sm, now = frame(tick)
      sm['carState'].vEgo, sm['carState'].aEgo = 30., .05
      sm['modelV2'].velocity.x = [30.] * 33
      sm['modelV2'].orientationRate.z = [0.] * 33
      lead = sm['radarState'].leadOne
      lead.present = opening is not None
      if lead.present:
        lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK = 180., opening, 30. + opening, 30. + opening, 0.
      values.append(owner.update(sm, cp, now_ns=now, drive_id=1, dt=.05, target_speed=35., model_accel=model, mpc_accel=1.1, cruise_accel=1.1,
                                 lateral_accel=0., blocked=False, converge=True, follow_seconds=1.6, uncapped=True))
    return values
  ordinary, clear = SONATA_HYBRID_TUNE.max_boost, SONATA_HYBRID_TUNE.max_boost + SONATA_HYBRID_TUNE.recovery_extra
  assert settled(None)[-1] == pytest.approx(clear + min(model, 0.))
  for opening, expected in ((-.5, ordinary), (0., ordinary), (.5, (ordinary + clear) / 2.), (1., clear), (2.06, clear), (4., clear)):
    assert settled(opening)[-1] == pytest.approx(expected + min(model, 0.)), opening
  other = sonata()
  other.carFingerprint = 'HYUNDAI_SONATA'
  assert settled(2.06, other)[-1] < settled(4., other)[-1]  # other cars keep StarPilot's rule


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
  assert values[100] == pytest.approx(values[99] + LEAD_STEP)
  # The returning lead immediately restores the tighter 1.8 m/s taper.
  assert values[101] < values[100]
  assert values[101] == pytest.approx(.05448276, abs=1e-6)
  assert values[102:] == pytest.approx([values[101]] * (len(values) - 102))


@pytest.mark.parametrize('strength', [.5, 2.])
def test_the_step_follows_boost_strength(strength):
  # Boost Strength scales the help, so it scales how fast the help may grow as well
  values = run_step(scale=strength)
  assert values[100] == pytest.approx(values[99] + strength * STEP)
  assert all(b - a <= strength * STEP + 1e-8 for a, b in zip(values[99:-1], values[100:], strict=True))


def test_a_frame_off_the_steady_road_does_not_release_the_reserve():
  # One frame in a bend right after the tap gets the stock answer; the steady road after it climbs from there
  def bend(tick, sm, args):
    if tick == 101:
      args['lateral_accel'] = 1.

  values = run_step(drop=bend)
  assert values[101] < values[100]
  assert all(b - a <= STEP + 1e-8 for a, b in zip(values[101:-1], values[102:], strict=True))
  assert values[-1] > values[101] + 10 * STEP


@pytest.mark.parametrize('capped_before', [True, False])
def test_a_speed_limit_cap_ramps_the_same(capped_before):
  # Following a speed limit (slc_limited) is a steady road too, and leaving it at the tap carries the limiter over
  def leave(tick, sm, args):
    if not capped_before:
      return
    args['uncapped'], args['slc_limited'] = True, False

  values = run_step(drop=leave, uncapped=False, slc_limited=True) if capped_before else \
    run_step(uncapped=False, slc_limited=True)
  assert values[100] == pytest.approx(values[99] + STEP)
  assert all(b - a <= STEP + 1e-8 for a, b in zip(values[99:-1], values[100:], strict=True))


@pytest.mark.parametrize('release', [0., HELP_RELEASE_RATE])
def test_radar_noise_on_a_distant_lead_does_not_hold_back_the_help(monkeypatch, release):
  # A distant lead (71 m, 0.5 m/s slower) whose measured distance jitters by a metre
  monkeypatch.setattr(encouragement_module, 'HELP_RELEASE_RATE', release)
  def lead_at(jitter):
    noise = iter(np.random.default_rng(0).normal(0., 1., 54).tolist())

    def place(sm, args):
      lead = sm['radarState'].leadOne
      lead.present, lead.dRel = True, 71. + jitter * next(noise)
    return lead_release(vanish=False, interrupt=place)

  # The request itself follows the noisy distance both ways; on average it must not be held much below the still lead's
  # (route-38 ceilings: 0.008 m/s^2 less; without the deadband 0.028 less, every frame the lead seemed nearer freezing
  # the help)
  still, shaken = lead_at(0.), lead_at(1.)
  if not release:
    assert np.mean(shaken[101:]) == pytest.approx(np.mean(still[101:]), abs=.01)
  else:
    # Dec 20: the noise's dips are let go at HELP_RELEASE_RATE (smoothed), so the help is never held below the still
    # lead's and sits at most a few hundredths of a m/s^2 above it on average (route-38 ceilings: 0.02), and it moves
    # less from frame to frame than with the release off (largest step 0.05 m/s^2 instead of 0.16)
    assert np.mean(still[101:]) - .002 <= np.mean(shaken[101:]) <= np.mean(still[101:]) + .03
    assert np.max(np.abs(np.diff(shaken[101:]))) < .08


@pytest.mark.parametrize('field', ['mpc_accel', 'cruise_accel'])
@pytest.mark.parametrize('strength', [.5, 1., 2.])
def test_fixed_target_release_of_a_binding_ceiling_is_rate_limited(field, strength):
  def release(tick, sm, args):
    if 102 <= tick < 110:
      args[field] = .06

  values = run_step(model=.025, change=0., scale=strength, drop=release)
  assert values[101] > .06
  assert values[102:110] == pytest.approx([.06] * 8)
  assert values[110] == pytest.approx(.06 + strength * STEP)
  assert all(0. <= b - a <= strength * STEP + 1e-8 for a, b in zip(values[109:-1], values[110:], strict=True))
  assert values[-1] == pytest.approx(values[101])


@pytest.mark.parametrize('interrupt', ['brake', 'model', 'blocked', 'ceiling'])
def test_ceiling_release_never_interferes_with_model_or_withdrawal(interrupt):
  def release(tick, sm, args):
    if tick == 101:
      args['mpc_accel'] = .06
    elif tick == 103:
      if interrupt == 'brake':
        args['model_accel'] = -.85
      elif interrupt == 'model':
        args['model_accel'] = .32
      elif interrupt == 'blocked':
        args['blocked'] = True
      else:
        args['cruise_accel'] = .04

  values = run_step(model=.025, change=0., drop=release)
  assert values[102] == pytest.approx(.06 + STEP)
  assert values[103] == pytest.approx({'brake': -.85, 'model': .32, 'blocked': .025, 'ceiling': .04}[interrupt])


def test_ceiling_release_on_the_first_steady_frame_is_rate_limited():
  # Off a steady road the stock answer is sent; a ceiling that clipped it and clears on the first steady frame must
  # not hand over the whole stored help at once either (3.5 m/s under: both instances have built their help).
  def release(tick, sm, args):
    if 102 <= tick < 110:
      args['mpc_accel'] = .06
      args['lateral_accel'] = 1.05

  values = run_step(model=.025, change=0., target_speed=36.5, drop=release, ticks=150)
  assert values[101] > .4
  assert values[102:110] == pytest.approx([.06] * 8)
  assert .06 < values[110] <= .06 + LEAD_STEP + 1e-8
  assert all(0. <= b - a <= LEAD_STEP + 1e-8 for a, b in zip(values[109:-1], values[110:], strict=True))
  assert values[-1] == pytest.approx(values[101])
