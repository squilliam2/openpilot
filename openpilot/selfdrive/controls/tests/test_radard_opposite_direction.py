"""A radar return coming toward the car is not the camera's lead when the camera sees that lead driving away.

Dec 14, route 27 at 357.2 s (right turn at 10.7 mph): the camera lead was 11.5 m ahead driving away at 14.5 mph and
was paired with radar return 148449, 2 m to the side and coming toward the car at 5.9 mph; the plan braked to
-1.5 m/s^2. The numbers below are the recorded ones.
"""
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.toyota.interface import CarInterface as ToyotaInterface
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.radard import KalmanParams, RadarD, Track, get_lead, match_vision_to_track
from openpilot.selfdrive.controls.tests.test_adjacent_radar_transport import Captured
from openpilot.selfdrive.controls.tests.test_radard_turn_override import turning_source

MPH = 0.44704
V_EGO = 10.7 * MPH


def track(d, y, v_lead):
  t = Track(148449, v_lead, KalmanParams(.05))
  t.update(d, y, v_lead - V_EGO, v_lead)
  return t


def camera(x=11.5, y=2.0, v=14.5 * MPH):
  return NS(x=[x] * 6, y=[y] * 6, v=[v] * 6, a=[0.] * 6, xStd=[2.] * 6, yStd=[2.] * 6, vStd=[2.] * 6, aStd=[1.] * 6)


def lead(tracks, vision, guard):
  return get_lead(V_EGO, True, tracks, vision, V_EGO, 0.52, low_speed_override=False, reject_opposite_direction=guard)


def test_recorded_turn_pairs_the_oncoming_return_without_the_guard_and_uses_the_camera_with_it():
  tracks = {148449: track(11.3, -2.0, -5.9 * MPH)}
  old = lead(tracks, camera(), False)
  assert old['radar'] and old['vLead'] < -2.5, 'upstream pairing: the lead is the return coming toward the car'
  new = lead(tracks, camera(), True)
  assert new['present'] and not new['radar']
  assert new['vLead'] == pytest.approx(14.5 * MPH) and new['dRel'] == pytest.approx(11.5 - radard.RADAR_TO_CAMERA)


@pytest.mark.parametrize("v_lead_mph", [14.0, 2.0, 0.0, -2.0])
def test_returns_moving_away_stopped_or_creeping_back_still_pair(v_lead_mph):
  tracks = {1: track(11.3, -2.0, v_lead_mph * MPH)}
  assert match_vision_to_track(V_EGO, camera(), tracks, reject_opposite_direction=True) is tracks[1]


@pytest.mark.parametrize("camera_mph", [6.5, 0.0, -5.0])
def test_a_camera_lead_that_is_slow_stopped_or_approaching_still_pairs_with_an_oncoming_return(camera_mph):
  tracks = {1: track(11.3, -2.0, -5.9 * MPH)}
  assert match_vision_to_track(V_EGO, camera(v=camera_mph * MPH), tracks, reject_opposite_direction=True) is tracks[1]


def test_the_guard_is_off_by_default():
  tracks = {1: track(11.3, -2.0, -5.9 * MPH)}
  assert match_vision_to_track(V_EGO, camera(), tracks) is tracks[1]
  assert not RadarD().opposite_direction_guard


@pytest.mark.parametrize("cp, expected", [
  (lambda: interfaces[HYUNDAI.HYUNDAI_SONATA_HYBRID].get_non_essential_params(HYUNDAI.HYUNDAI_SONATA_HYBRID), True),
  (lambda: interfaces[HYUNDAI.HYUNDAI_SONATA].get_non_essential_params(HYUNDAI.HYUNDAI_SONATA), False),
  (lambda: ToyotaInterface.get_non_essential_params(TOYOTA.TOYOTA_COROLLA_TSS2), False),
])
def test_main_turns_the_guard_on_only_for_the_sonata_hybrid(cp, expected):
  cp = cp()
  cp.radarDelay, cp.radarUnavailable, cp.openpilotLongitudinalControl = 0., False, True
  source = turning_source()
  source.update = Mock(side_effect=(None, StopIteration))
  instances = []

  def create(*args, **kwargs):
    instances.append(RadarD(*args, **kwargs))
    return instances[-1]

  with patch.object(radard, 'Params', return_value=NS(get=lambda *args, **kwargs: b'cp')), \
       patch.object(radard, 'config_realtime_process'), patch.object(radard, 'set_core_affinity'), \
       patch.object(radard, 'feature_enabled', return_value=False), \
       patch.object(radard, 'voacc_selected', return_value=False), \
       patch.object(radard.messaging, 'log_from_bytes', return_value=cp), \
       patch.object(radard.messaging, 'SubMaster', return_value=source), \
       patch.object(radard.messaging, 'PubMaster', return_value=Captured()), \
       patch.object(radard, 'RadarD', side_effect=create):
    with pytest.raises(StopIteration):
      radard.main()
  assert instances[0].opposite_direction_guard is expected
  assert instances[0].sonata_fusion_log is expected
