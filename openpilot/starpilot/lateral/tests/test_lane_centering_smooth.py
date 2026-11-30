"""Sonata smooth lane centering: continuous, rate-bounded, same direction as the standard controller."""
import numpy as np

from openpilot.starpilot.lateral import lane_centering as lc
from openpilot.starpilot.lateral.lane_centering import LaneCenteringController, LaneCenteringSettings
from openpilot.starpilot.lateral.lane_runtime import sonata_centering
from openpilot.starpilot.lateral.tests.test_lane_centering import model, observation


def run(controller, source, ticks=600):
  return np.array([controller.update(source).correction for _ in range(ticks)])


def test_soft_deadband_is_continuous_and_never_amplifies():
  xs = np.linspace(-0.5, 0.5, 2001)
  ys = np.array([lc._soft_deadband(x, lc.SMOOTH_DEADBAND) for x in xs])
  assert lc._soft_deadband(0.0, lc.SMOOTH_DEADBAND) == 0.0
  assert np.all(np.abs(ys) <= np.abs(xs) + 1e-15) and np.all(np.sign(ys) == np.sign(xs))
  assert np.max(np.abs(np.diff(ys))) < 1.01 * (xs[1] - xs[0])  # no step anywhere (hard deadband jumps at its edge)
  assert abs(lc._soft_deadband(0.5, lc.SMOOTH_DEADBAND) - (0.5 - lc.SMOOTH_DEADBAND)) < 0.005


def test_smooth_correction_is_rate_bounded_and_starts_gently():
  source = observation(model(left=-1.5, right=2.1))  # lane center 0.3 m to the right of the car
  smooth = run(LaneCenteringController(smooth=True), source)
  standard = run(LaneCenteringController(), source)
  speed, dt = source.speed_mps if hasattr(source, 'speed_mps') else 20.0, 0.01
  assert np.max(np.abs(np.diff(smooth))) <= lc.SMOOTH_MAX_CORRECTION_JERK * dt / speed**2 + 1e-12
  assert abs(smooth[0]) < abs(standard[0])  # low-passed target: no first-tick kick
  assert np.sign(smooth[-1]) == np.sign(standard[-1]) != 0  # centers the same way
  assert 0.3 < abs(smooth[-1]) / abs(standard[-1]) < 1.5


def test_centered_car_requests_almost_nothing():
  centered = run(LaneCenteringController(smooth=True), observation(model(left=-1.8, right=1.8)))
  offset = run(LaneCenteringController(smooth=True), observation(model(left=-1.5, right=2.1)))
  assert abs(centered[-1]) < 0.05 * abs(offset[-1])


def test_sonata_transform_turns_centering_on_with_limited_model_authority():
  off = LaneCenteringSettings(False, 0.0, 1.0, True)
  forced = sonata_centering(off)
  assert forced.enabled and forced.e2e_authority == lc.SMOOTH_E2E_AUTHORITY
  low = sonata_centering(LaneCenteringSettings(True, 0.0, 0.1, True))
  assert low.e2e_authority == 0.1  # never raises the model's authority


def test_smooth_centering_holds_the_lane_in_slow_traffic():
  from dataclasses import replace
  slow = replace(observation(model(left=-1.5, right=2.1)), speed_mps=1.8)  # ~4 mph traffic
  smooth = run(LaneCenteringController(smooth=True), slow)
  standard = run(LaneCenteringController(), slow)
  assert abs(smooth[-1]) > 0 and np.all(standard == 0.0)  # below the standard 5 m/s floor only smooth mode centers
  assert np.max(np.abs(np.diff(smooth))) <= lc.SMOOTH_MAX_CORRECTION_JERK * 0.01 / 1.8**2 + 1e-12
  assert abs(smooth[-1]) <= lc.MAX_CORRECTION
  crawl = replace(slow, speed_mps=lc.SMOOTH_MIN_SPEED - 0.1)
  assert np.all(run(LaneCenteringController(smooth=True), crawl, ticks=50) == 0.0)
