"""Require measured progress across a fused cut-in's full acquisition history."""
import numpy as np
import pytest

from openpilot.starpilot.longitudinal.sonata_approach import SonataApproach
from openpilot.starpilot.longitudinal.tests.test_sonata_approach import sample, started_response


def update(owner, i, drop, target=-.1, *, shift=0.):
  sm, now = sample(i, braking=i >= 14)
  if i >= 14:
    lead = sm['radarState'].leadOne
    lead.dRel = 55. - drop
    lead.yRel = shift
  return owner.limit(sm, target, -.1, now, 1, active=True, preview_accel=.6)


@pytest.mark.parametrize('step', [.01, .05, .1])
@pytest.mark.parametrize('shift', [0., -.25, .25])
def test_small_individually_plausible_range_steps_cannot_fake_fast_closing(step, shift):
  owner = SonataApproach()
  for i in range(28):
    assert update(owner, i, (i - 14) * step, shift=shift) == -.1
    assert not owner.responding
  assert update(owner, 28, 14 * step, -3.5, shift=shift) == -3.5


@pytest.mark.parametrize('shift', [-3.4, 0., 3.4])
def test_one_late_scan_and_range_rounding_keep_real_cut_in_timing(shift):
  owner = SonataApproach()
  for i in range(24):
    k = max(0, i - 14)
    t = k * .05
    drop = round(8.8 * t + 2. * t**2, 1) - (.3 if k else 0.)
    assert (update(owner, i, drop, shift=shift) < -.1) == (i >= 17 and not shift)


def test_inconsistent_motion_cannot_reconcile_an_existing_response():
  owner = started_response(.6)
  d = owner.history[-1][2]
  for i in range(17, 20):
    sm, now = sample(i, braking=True)
    sm['radarState'].leadOne.dRel = d - .05 * (i - 16)
    ref = np.ones(5)
    history = tuple(owner.history)
    owner.align_reference(sm, now, 1, -.1, np.arange(5) * .2, ref)
    assert tuple(owner.history) == history
    if i == 19:
      np.testing.assert_array_equal(ref, np.ones(5))
    output = owner.limit(sm, -.1, -.1, now, 1, active=True, preview_accel=.6)
    if i == 19:
      assert output == -.1
      assert not owner.responding
