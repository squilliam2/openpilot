"""Fast Auto Tune on the main tracking path: Off keeps upstream's single 0.005 step; On sizes the step from
the conservative end of the measured evidence, on a fixed ladder, never above the 4 % per-drive ceiling."""
import pytest

from openpilot.starpilot.flm import fast_tune
from openpilot.starpilot.flm.canonical_surface_adapter import NAMES
from openpilot.starpilot.flm.offroad_tracking import TrackingEstimate, fast_step, suggest

PREVIOUS = dict.fromkeys(NAMES, 0.0)


def observed(gain=(0.80, 0.86), lag_ns=(0, 0), residual=(0.0, 0.0), reversal=0.0, reference=1.0):
  return TrackingEstimate('ctx', 'lateral_acceleration', '1:left:steady', sum(gain) / 2, sum(lag_ns) // 2, 0.0, gain, lag_ns,
                          (0.0, 0.0), reference, 0.01, ('a', 'b', 'c'), 'd' * 64, reversal, 0.0, 0.0, residual)


def test_ladder():
  assert fast_step(0.001, 0.04) == 0.005 and fast_step(0.012, 0.04) == 0.01 and fast_step(0.03, 0.04) == 0.02
  assert fast_step(0.5, 0.04) == 0.04 and fast_step(0.5, 0.01) == 0.01


def test_off_is_upstreams_single_step(monkeypatch):
  monkeypatch.setenv('FAST_AUTO_TUNE', '0'); fast_tune.invalidate()
  assert suggest(observed(), PREVIOUS, side='left', phase='steady')['delta'] == pytest.approx(0.005)
  over = suggest(observed(gain=(1.2, 1.3)), PREVIOUS, side='left', phase='steady')
  assert over['delta'] == pytest.approx(-0.005)
  assert suggest(observed(lag_ns=(400_000_000, 500_000_000)), PREVIOUS, side='left', phase='turn_in')['delta'] == pytest.approx(0.005)


@pytest.mark.fast_auto_tune
def test_on_sizes_steps_from_evidence_within_the_ceiling():
  assert fast_tune.rate() == fast_tune.FAST
  # 14 % shortfall at the conservative end -> half of it, capped at the 4 % ceiling.
  assert suggest(observed(gain=(0.80, 0.86)), PREVIOUS, side='left', phase='steady')['delta'] == pytest.approx(0.04)
  # 4 % shortfall -> 0.02; a marginal 2-2.5 % shortfall -> 0.01.
  assert suggest(observed(gain=(0.90, 0.96)), PREVIOUS, side='left', phase='steady')['delta'] == pytest.approx(0.02)
  assert suggest(observed(gain=(0.95, 0.975)), PREVIOUS, side='left', phase='steady')['delta'] == pytest.approx(0.01)
  assert suggest(observed(gain=(0.96, 0.979)), PREVIOUS, side='left', phase='steady')['delta'] == pytest.approx(0.01)
  assert suggest(observed(gain=(1.10, 1.20)), PREVIOUS, side='left', phase='steady')['delta'] == pytest.approx(-0.04)
  # Turn-in lag 400 ms (lower bound) -> 0.02; unwind lag 150 ms -> 0.005.
  assert suggest(observed(lag_ns=(400_000_000, 600_000_000), gain=(0.9, 1.0)), PREVIOUS, side='left', phase='turn_in')['delta'] == pytest.approx(0.02)
  assert suggest(observed(lag_ns=(150_000_000, 200_000_000), gain=(0.9, 1.0)), PREVIOUS, side='left', phase='unwind')['delta'] == pytest.approx(0.005)
  # A cap from the independent replication is honoured, and coordinate bounds still apply.
  assert suggest(observed(), PREVIOUS, side='left', phase='steady', max_step=0.01)['delta'] == pytest.approx(0.01)
  for gain in ((0.1, 0.2), (0.5, 0.6), (0.9, 0.97)):
    assert 0 < suggest(observed(gain=gain), PREVIOUS, side='left', phase='steady')['delta'] <= fast_tune.MAX_ROUTE_STEP_ANY + 1e-12
