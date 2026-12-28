"""Guard the distinction between first radar sighting and selection as a primary lead."""
import pytest

from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.starpilot.longitudinal.sonata_approach import SonataApproach
from openpilot.starpilot.longitudinal.tests.test_sonata_approach import sample, step


def acquire(prior, *, repeat=False, offset=0., mirrored=False, braking=4.):
  # The lead already has its own radar history before being assigned to the primary slot.
  owner = SonataApproach()
  for i in range(5):
    assert step(owner, *sample(i), target=.05, previous=.05) == .05
  track = Track(9, 25. - 7. * prior, KalmanParams(.05))
  for j in range(-140, 0):
    t = j * .05
    speed = 25. + prior * t
    # Shift in over three seconds with zero lateral rate at both ends.
    u = min(1., -t / 3.)
    lateral = offset if offset else (-3. if mirrored else 3.) * u**2 * (3. - 2. * u)
    track.update(45. - 5. * t + .5 * prior * t**2, lateral, speed - 30., speed)

  samples = []
  for j in range(8):
    sm, now = sample(j + 5, braking=True, y=offset)
    t = .05 if repeat and j == 2 else j * .05
    speed = 25. - braking * t
    track.update(45. - 5. * t - .5 * braking * t**2, offset, speed - 30., speed)
    lead = sm['radarState'].leadOne
    for key, value in track.get_RadarState(.99).items():
      setattr(lead, key, value)
    result = step(owner, sm, now, target=.05, previous=.05)
    samples.append((lead.aLeadK, owner.fused_confirmed, owner.responding, result))
  return samples


@pytest.mark.parametrize('prior', [-.6, 0., .5, 1.])
def test_prior_track_does_not_count_as_braking_evidence(prior):
  samples = acquire(prior)
  assert samples[0][0] == pytest.approx(prior, abs=.001)
  assert all(not hard and not responding and out == .05 for _, hard, responding, out in samples[:3])
  assert all(not hard or acc < -.2 for acc, hard, _, _ in samples)
  assert all(not responding or (hard and out < .05) for _, hard, responding, out in samples)
  if prior <= 0:
    assert samples[3][1:3] == (True, True)


@pytest.mark.parametrize('prior', [-.6, .5])
def test_same_measurement_in_new_report_cannot_complete_a_window(prior):
  samples = acquire(prior, repeat=True)
  assert all(not hard and not responding and out == .05 for _, hard, responding, out in samples[:4])


@pytest.mark.parametrize('offset', [-3., 3.])
def test_adjacent_pretracked_lead_cannot_start_the_helper(offset):
  samples = acquire(-.6, offset=offset)
  assert all(not hard and not responding and out == .05 for _, hard, responding, out in samples)


@pytest.mark.parametrize('braking', [0., 4.])
def test_old_deceleration_is_not_new_slowing_even_if_the_track_changes_lanes(braking):
  samples = acquire(-.6, braking=braking)
  assert samples == acquire(-.6, mirrored=True, braking=braking)
  if not braking:
    assert samples[0][0] < -.2
    assert all(not confirmed and not responding and request == .05 for _, confirmed, responding, request in samples)
  else:
    assert any(confirmed and responding and request < .05 for _, confirmed, responding, request in samples)
