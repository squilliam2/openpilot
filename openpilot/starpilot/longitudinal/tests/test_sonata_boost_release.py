from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.starpilot.longitudinal.encouragement import SonataBoostRelease

BASE = 3_000_000_000
DT = 50_000_000


class Sample(dict):
  def __init__(self, stamp, *, brake=.46, speed=18., forecast=17.4, big=False):
    super().__init__(modelV2=NS(big=big, velocity=NS(x=[speed] * 20 + [forecast] * 13),
                               meta=NS(laneChangeState=log.LaneChangeState.off,
                                       disengagePredictions=NS(brakePressProbs=[0., brake]))), carState=NS(vEgo=speed), radarState=NS())
    self.seen = self.valid = self.alive = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, stamp)
    self.recv_time = dict.fromkeys(self, stamp * 1e-9)


def apply(release, tick=0, *, drive=1, sm=None, previous=.35, model=-.10, request=.32, blocked=False, allow=True):
  stamp = BASE + tick * DT
  return release.limit(sm or Sample(stamp), drive_id=drive, now_ns=stamp + 10_000_000, previous=previous,
                       model=model, request=request, blocked=blocked, allow_throttle=allow)


def test_retires_assistance_only():
  release = SonataBoostRelease()
  assert apply(release) == pytest.approx(.3)
  assert apply(release, 1, previous=.3, request=.12) == .12
  assert apply(release, 2, previous=.12, request=-.28) == -.28
  assert apply(release, 3, previous=-.28, request=.05) == pytest.approx(-.05)
  assert apply(release, 4, previous=-.1, model=-.1, request=-.04) == pytest.approx(-.1)
  assert apply(release, 5, previous=-.1, model=.1, request=.2) == pytest.approx(.165)


def test_veto_recovery_while_model_still_slowing():
  release = SonataBoostRelease()
  assert apply(release, previous=-.13, model=-.18, request=-.18, allow=False) == -.18
  for tick in range(1, 11):
    assert apply(release, tick, previous=-.13, model=-.114, request=-.043,
                 sm=Sample(BASE + DT * tick, brake=.045)) == -.114
  assert apply(release, 11, previous=-.114, model=-.114, request=-.043,
               sm=Sample(BASE + DT * 11, brake=.045)) == pytest.approx(-.1015)


@pytest.mark.parametrize('reason', ['missing', 'nan', 'short', 'bad_speed', 'slow', 'no_drop', 'low_brake', 'invalid', 'lane',
                                    'stale', 'future', 'blocked', 'past', 'other_drive', 'switch', 'gap', 'weak', 'positive'])
def test_no_false_release_or_hold(reason):
  release = SonataBoostRelease()
  assert apply(release) == pytest.approx(.30)
  tick = 5 if reason == 'gap' else 1
  sm = Sample(BASE + tick * DT, big=reason == 'switch')
  model = sm['modelV2']
  if reason == 'missing':
    del model.meta.disengagePredictions
  elif reason == 'nan':
    model.meta.disengagePredictions.brakePressProbs[1] = float('nan')
  elif reason == 'short':
    model.velocity.x = [18.]
  elif reason == 'bad_speed':
    model.velocity.x[20] = float('inf')
  elif reason == 'slow':
    sm['carState'].vEgo = 7.
  elif reason == 'no_drop':
    model.velocity.x[20] = 18.
  elif reason == 'low_brake':
    model.meta.disengagePredictions.brakePressProbs[1] = .2
  elif reason == 'invalid':
    sm.valid['radarState'] = False
  elif reason == 'lane':
    model.meta.laneChangeState = log.LaneChangeState.laneChangeStarting
  elif reason == 'stale':
    sm.recv_time['carState'] -= .2
  elif reason == 'future':
    sm.logMonoTime['modelV2'] += DT
  elif reason == 'past':
    sm.logMonoTime['modelV2'] = BASE
  if reason in ('no_drop', 'low_brake'):
    release.reset()
  demand = -.02 if reason == 'weak' else .2 if reason == 'positive' else -.1
  prev = -.12 if reason in ('switch', 'gap', 'other_drive') else .2
  assert apply(release, tick, previous=prev, sm=sm, drive=2 if reason == 'other_drive' else 1,
               model=demand, blocked=reason == 'blocked') == .32


def test_bounds_across_recovery():
  for model in (-.02, -.021, -.1, -.35, -.7, -2.):
    for previous in (-1., -.4, .0, .2, 1.5):
      for bonus in (-.25, .0, .04, .4, .8):
        release = SonataBoostRelease()
        apply(release)
        request = model + bonus
        result = apply(release, 1, model=model, previous=previous, request=request)
        assert min(model, request) <= result <= request
        assert result >= min(previous - .05, request)
        assert request - result <= -model + 1e-10


def test_restore_positive_model_immediately_and_no_history_when_blocked():
  release = SonataBoostRelease()
  assert apply(release, previous=.0, allow=False, model=-.3, request=.3) == pytest.approx(.0)
  assert apply(release, 1, model=.35, request=.38) == .35
  assert apply(release, 2, model=.35, request=.45, blocked=True) == .45
  assert apply(release, 3, model=.35, request=.45) == .45


def test_gradual_boost_recovery_is_bounded_and_does_not_reduce_stronger_limit():
  release = SonataBoostRelease()
  apply(release, previous=.0, allow=False, model=-.3, request=.3)
  for tick, value in enumerate([.225, .25, .275, .3, .3], 1):
    assert apply(release, tick, model=.1, request=.3) == pytest.approx(value)
  apply(release, 6, previous=.0, allow=False, model=-.3, request=.3)
  assert apply(release, 7, model=.1, request=-.5) == -.5
  assert apply(release, 8, model=.1, request=.3) == .3


def test_no_stale_recovery_after_alternating_forecast():
  release = SonataBoostRelease()
  apply(release, previous=.0, allow=False, model=-.3, request=.3)
  assert apply(release, 1, model=.1, request=.3) == pytest.approx(.225)
  assert apply(release, 2, model=-.1, request=.01, sm=Sample(BASE + 2 * DT, brake=.1)) == .01
  assert apply(release, 3, model=.1, request=.3) == .3


@pytest.mark.parametrize('bound', [None, .03])
@pytest.mark.parametrize('warm', [8, 40])
def test_optional_trim_cannot_lift_future_mpc_on_new_lead(bound, warm):
  import numpy as np
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import cut_in, road, sonata

  base, adjusted = (LongitudinalPlanner(sonata(), init_v=20.) for _ in range(2))
  base.sonata_boost_release = None
  changes = 0
  for i in range(40 - warm, 62):
    sm, now = road(i)
    sm['carState'].vCruise = 25 * 3.6
    sm['selfdriveState'].personality = 'aggressive'
    sm['carControl'].orientationNED = [0., 0., 0.]
    md = sm['modelV2']
    md.position.x = [x * 2. for x in range(33)]
    md.position.t = [x * .09375 for x in range(33)]
    coasting = 40 <= i < 46
    md.action.desiredAcceleration = -.13 if coasting else .1
    md.meta.disengagePredictions.gasPressProbs = [1., 1.]
    md.meta.disengagePredictions.brakePressProbs = [0., .52 if coasting else 0.]
    md.velocity.x = [20.] * 20 + [19.4 if coasting else 20.] * 13
    if i >= 46:
      cut_in(sm, 28. - (i - 46) * .2, -4., 7)
      sm['radarState'].leadOne.aLeadK = -2.
      md.action.desiredAcceleration = -.8
    for planner in (base, adjusted):
      planner.max_accel_override = bound if i < 46 else None
      planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
      assert planner.mpc.solution_status == 0
    changes += int(base.output_a_target > adjusted.output_a_target)
    assert adjusted.output_a_target <= base.output_a_target
    assert adjusted.fcw == base.fcw
    assert adjusted.output_should_stop == base.output_should_stop
    assert np.array_equal(adjusted.mpc.a_solution, base.mpc.a_solution)
    assert np.array_equal(adjusted.mpc.v_solution, base.mpc.v_solution)
  if warm == 8:
    assert changes == 0
  elif bound is None:
    assert changes > 0
