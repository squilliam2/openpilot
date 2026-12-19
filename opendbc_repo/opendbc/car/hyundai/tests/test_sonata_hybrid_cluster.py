"""Cluster speed and wheel speed are independent on the classic Sonata Hybrid."""
import math

import pytest

from opendbc.can import CANPacker
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR


@pytest.mark.parametrize('imperial', [False, True])
@pytest.mark.parametrize('switch_at', [1, 7, 20, 21])
def test_cluster_units_never_reinterpret_the_previous_number(imperial, switch_at):
  ci = CarInterface(CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID))
  packer = CANPacker('hyundai_can_generated')
  wheels = {f'WHL_SPD_{corner}': 100 for corner in ('FL', 'FR', 'RL', 'RR')}
  ci.update([(990_000_000, [])])  # initialize lazy parser subscriptions
  for tick in range(-20, switch_at + 4):
    mph = imperial if tick < switch_at or tick >= switch_at + 2 else not imperial
    frames = [
      packer.make_can_msg('WHL_SPD11', 0, wheels),
      packer.make_can_msg('CLU11', 0, {'CF_Clu_SPEED_UNIT': int(mph)}),
    ]
    if tick in (-20, 0):
      # CLU15 remains in km/h, and updates independently of the unit bit.
      frames.append(packer.make_can_msg('CLU15', 0, {'CF_Clu_VehicleSpeed': 100}))
    state = ci.update([(1_000_000_000 + tick * 10_000_000, frames)])
    if tick < 0:
      continue
    assert state.vEgoRaw == pytest.approx(100 * CV.KPH_TO_MS)
    expected = math.floor(101 * CV.KPH_TO_MPH) * CV.MPH_TO_MS if mph else 100 * CV.KPH_TO_MS
    assert state.vEgoCluster == pytest.approx(expected)
