import pytest

from opendbc.car.hyundai.sonata_longitudinal import LongCtrlState, SonataSoftStop


@pytest.mark.parametrize("speeds", [[.31] * 36, [.29, .31] * 20, [.19, .21, .25]])
def test_route29_stall_or_rebound_retains_hold_until_exit(speeds):
  policy = SonataSoftStop()
  for speed in speeds:
    policy.update(-2., speed, False, LongCtrlState.stopping, True)
  assert policy.stop_request(True)
  policy.update(-2., .41, False, LongCtrlState.stopping, True)
  assert policy.stop_request(True)
  policy.update(0., .41, False, LongCtrlState.pid, True)
  assert not policy.stop_request(False)
  policy.update(-.8, .45, False, LongCtrlState.stopping, True)
  assert not policy.stop_request(True)


def test_progress_does_not_trigger_crawl_hold():
  policy = SonataSoftStop()
  for tick in range(150):
    policy.update(-2., .5 - tick * .0025, False, LongCtrlState.stopping, True)
    assert not policy.stop_request(True)
