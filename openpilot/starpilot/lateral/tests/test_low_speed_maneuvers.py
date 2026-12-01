"""The 5/10 mph lateral maneuvers never block the standard suite and stay realistic for the steering wheel."""
from openpilot.common.constants import CV
from openpilot.tools.lateral_maneuvers.lateral_maneuversd import MANEUVERS


def test_standard_suite_runs_first_and_low_speed_ones_are_driver_held():
  low = [i for i, m in enumerate(MANEUVERS) if m.initial_speed < 20 * CV.MPH_TO_MS - 0.1]
  standard = [i for i, m in enumerate(MANEUVERS) if i not in low]
  assert low and standard and max(standard) < min(low)
  assert all(MANEUVERS[i].pedal_speed for i in low)
  assert not any(MANEUVERS[i].pedal_speed for i in standard)


def test_low_speed_curvature_stays_in_a_normal_steering_range():
  for maneuver in MANEUVERS:
    peak = max(abs(a) for action in maneuver.actions for a in action.accel_bp)
    curvature = peak / maneuver.initial_speed ** 2
    if maneuver.pedal_speed:
      assert curvature <= 0.031, maneuver.description  # ~30 m radius or wider
