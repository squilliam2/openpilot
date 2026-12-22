"""Sonata Hybrid stop signs: the braking request must not pulse with the car's own measured acceleration.

Route 00000038 137:17-137:23, a stop sign with no car ahead: the request turned round 11 times between -0.4 and -1.7 m/s^2.
The waypoint stop fed the measured acceleration, which trails the request, back into its distance formula.
"""
from dataclasses import replace
import math
import unittest

from openpilot.starpilot.longitudinal.enhanced_stop import MODEL_SIGN_APPROACH_DECEL, EnhancedStop, StopFrame, StopTune, vehicle_tune

BASE = 100_000_000_000
TICK = 50_000_000
SONATA = vehicle_tune('HYUNDAI_SONATA_HYBRID')


def frame(tick, speed, distance, acceleration=-.8, **changes):
  now = BASE + tick * TICK
  return replace(StopFrame(now, speed, 40., False, False, False, speed < .01, True, False, False, False, 200., 0., False, 0.,
                           False, 0., sign=True, acceleration_mps2=acceleration, actuator_delay_s=.5, acceleration_ns=now,
                           sample_ns=now, model_sign_waypoint=True, slow_point_m=distance, model_acceleration_mps2=-.3), **changes)


def drive(tune, speed, line, swing=0.):
  """Point mass with 0.1 s dead time and 0.15 s lag; swing: ripple on the measured acceleration (m/s^2)."""
  owner, sent, requests, position, accel = EnhancedStop(), [0.] * 2, [], 0., 0.
  for tick in range(600):
    ripple = swing * math.sin(tick * TICK * 1e-9 * 2 * math.pi / .7)
    plan = owner.step(frame(tick, speed, max(line - position, .01), accel + ripple), tune)
    request = min(-.3, plan.model_sign_accel) if plan.model_sign_accel is not None else -.3
    sent.append(request)
    if speed > .5:
      requests.append(request)
    for _ in range(5):
      accel += (sent[-3] - accel) * .01 / .15
      before, speed = speed, max(0., speed + accel * .01)
      position += .5 * (before + speed) * .01
    if speed <= 0.:
      break
  return position - line, requests


def turns(values, dead=.05):
  count, extreme, up = 0, values[0], None
  for value in values:
    if up is None:
      if abs(value - values[0]) > dead:
        up, extreme = value > values[0], value
    elif (value > extreme) == up:
      extreme = value
    elif abs(value - extreme) > dead:
      count, up, extreme = count + 1, not up, value
  return count


class SonataSignBrakingTests(unittest.TestCase):
  def test_only_the_sonata_hybrid_brakes_from_speed_and_distance_alone(self):
    self.assertEqual(SONATA, StopTune(sign_brake_lag_s=.1))
    for car in ('FORD_F_150_LIGHTNING_MK1', 'HYUNDAI_IONIQ_6', 'HYUNDAI_IONIQ_5_PE', 'KIA_CARNIVAL_HEV_4TH_GEN', 'TOYOTA_CAMRY_TSS2',
                'HYUNDAI_ELANTRA_2021', 'HYUNDAI_SANTA_FE_2022', 'HYUNDAI_SONATA', 'TOYOTA_COROLLA'):
      self.assertIsNone(vehicle_tune(car).sign_brake_lag_s, car)

  def test_measured_acceleration_does_not_move_the_request(self):
    def request(tune, measured):
      owner = EnhancedStop()
      for tick in range(20):
        plan = owner.step(frame(tick, 4., 10., measured), tune)
      return plan
    plan = request(SONATA, -.2)
    self.assertEqual(plan, request(SONATA, -1.6))
    self.assertAlmostEqual(plan.model_sign_accel, -16. / (2 * (plan.tracked_distance_m - .1 * 4.)))
    self.assertGreater(abs(request(StopTune(), -.2).model_sign_accel - request(StopTune(), -1.6).model_sign_accel), .1)

  def test_a_ripple_in_the_measurement_makes_no_pulses(self):
    for speed, line in ((5., 14.), (7., 26.), (9., 42.)):
      _, requests = drive(SONATA, speed, line, swing=.3)
      _, others = drive(StopTune(), speed, line, swing=.3)
      self.assertLessEqual(turns(requests), 2, (speed, line))
      self.assertGreater(turns(others), turns(requests) + 2, (speed, line))

  def test_the_car_does_not_stop_later_than_before(self):
    for speed, line in ((5., 10.), (5., 18.), (7., 22.), (7., 32.), (10., 45.), (13., 75.)):
      new, _ = drive(SONATA, speed, line)
      before, _ = drive(StopTune(), speed, line)
      self.assertLess(new - before, .3, (speed, line))
      self.assertLess(abs(new), 1.2, (speed, line))

  def test_a_line_right_ahead_stays_within_the_usual_limit(self):
    owner = EnhancedStop()
    for tick in range(40):
      plan = owner.step(frame(tick, 6., .01), SONATA)
      if plan.model_sign_accel is not None:
        self.assertTrue(-MODEL_SIGN_APPROACH_DECEL - 1e-9 <= plan.model_sign_accel <= 0.)


if __name__ == '__main__':
  unittest.main()
