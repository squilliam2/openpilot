"""Replay the same observed torque stream through both stages of Sonata delay compensation."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.starpilot.lateral import sonata_shaping as shaping
from openpilot.starpilot.lateral.controller_selection import ControllerMode
from openpilot.starpilot.lateral.tests.test_sonata_auto_priority import saved
from openpilot.starpilot.lateral.tests.test_torque_runtime import LearnedFrame
from openpilot.starpilot.lateral.torque_runtime import TorqueHost
from openpilot.starpilot.lateral.torque_tuning import TorqueSource


@pytest.mark.parametrize('speed', (2.2, 4.5, 9., 19., 30.))
def test_live_calibration_changes_request_without_rewriting_measured_response(speed):
  # Replay identical sensor inputs. Only one controller receives the updated total steering delay.
  with saved(factor=None, friction=None) as (cp, params):
    host = TorqueHost(params, cp, allow_learning=True)
    ci = interfaces[cp.carFingerprint](cp)
    vm = VehicleModel(cp)
    live, fixed = (LatControlTorque(cp.as_reader(), ci, DT_CTRL, controller_mode=ControllerMode.SONATA) for _ in range(2))
    cs = structs.CarState.new_message()
    cs.vEgo = speed
    lp = SimpleNamespace(roll=0., angleOffsetDeg=0.)
    factor, friction = host.vehicle.lat_accel_factor, host.vehicle.friction
    outputs, predictions = [], []
    for k in range(300):
      now = 2_000_000_000 + k * 10_000_000
      # The native learner publishes at 4 Hz. Simulate convergence and loss of validity on the same drive.
      if k % 25 == 0:
        message = LearnedFrame(now, factor=.96 * factor, friction=1.08 * friction, offset=.025, valid=75 <= k < 225)
      tune = host.sample(message, now_ns=now, lat_active=True)
      host.apply(live, tune)
      fixed.update_torque_parameters(*tune.upstream_update())
      if k in (74, 199, 299):
        learned = k == 199
        assert tune.source == (TorqueSource.LEARNED if learned else TorqueSource.VEHICLE)
        assert live.torque_params.latAccelFactor == pytest.approx(factor * (.96 if learned else 1.) * shaping.SONATA_BASE_LAT_ACCEL_FACTOR_MULT)
        assert live.torque_params.friction == pytest.approx(friction * (1.08 if learned else 1.))
        assert live.torque_params.latAccelOffset == pytest.approx(.025 if learned else host.vehicle.lat_accel_offset)

      cs.steeringAngleDeg = 1.2 * math.sin(.064 * k)
      live.reported_steering_torque = fixed.reported_steering_torque = .07 * math.sin(.064 * k + .7)
      curvature = .08 * math.sin(.064 * k) / speed**2
      a, _, log_a = live.update(True, cs, vm, lp, False, curvature, False, .34 if k >= 100 else .30)
      b, _, log_b = fixed.update(True, cs, vm, lp, False, curvature, False, .30)
      assert math.isfinite(a) and abs(a) <= live.steer_max
      expected = -vm.calc_curvature(math.radians(cs.steeringAngleDeg), cs.vEgo, 0.) * cs.vEgo**2
      assert log_a.actualLateralAccel == log_b.actualLateralAccel == pytest.approx(expected, abs=1e-6)
      outputs.append((a, b))
      predictions.append((log_a.desiredLateralAccel, log_b.desiredLateralAccel))

    # Delay must change the controller setpoint and output. The identified physical torque lag is separate.
    for trace in (outputs, predictions):
      actual, reference = np.array(trace).T
      np.testing.assert_array_equal(actual[:100], reference[:100])
      assert np.max(np.abs(actual[100:] - reference[100:])) > 1e-5
    predictor, reference_predictor = (ctl.starpilot_extension.policy.predictor for ctl in (live, fixed))
    assert predictor.delayed_fast == reference_predictor.delayed_fast
    assert predictor.delayed_slow == reference_predictor.delayed_slow
