import lzma
import json
from pathlib import Path

import pytest
from openpilot.starpilot.conditional_mode.tests import test_stop_commit_transport as transport
from openpilot.starpilot.longitudinal.enhanced_stop import STANDSTILL_HOLD_NS
from openpilot.starpilot.longitudinal.enhanced_stop_hold import KEY as ALWAYS_HOLD_KEY
from openpilot.starpilot.longitudinal.tests import green_release as green
from openpilot.starpilot.tests.ford_lifecycle_helpers import FORD_FACTORIES, ford_joined as ford_joined
from openpilot.starpilot.tests.test_ford_recorded_departure import _motion_payloads
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner


@pytest.mark.parametrize('geometry', ['recorded', 'shifted-origin', 'late-backtrack'])
@pytest.mark.parametrize('identity', [FORD_FACTORIES[11]])
@pytest.mark.parametrize('alpha', [True])
@pytest.mark.parametrize('hands_free', [True])
@pytest.mark.parametrize('always_hold', [False, True])
def test_captured_green_forecast_and_enhanced_stop_deadline(ford_joined, monkeypatch, geometry, always_hold):
  samples = json.loads(lzma.decompress((Path(__file__).parent / 'testdata/ford_mache_green_origin.json.xz').read_bytes()))['frames']
  case = green.StopCaller(methodName='runTest')
  case.setUp()
  case.cp = ford_joined.host.CP
  case.planner = LongitudinalPlanner(case.cp, init_v=4.27)
  observer = transport.TestStopCommitTransport(methodName='runTest')
  observer.setUp()
  try:
    case.params.put_bool(ALWAYS_HOLD_KEY, always_hold, block=True)
    case.prime()
    observer.prime()
    original = green.serialized_scene
    current = [None]
    monkeypatch.setattr(green, 'serialized_scene', lambda **kwargs: _motion_payloads(original(**kwargs), current[0]))
    plans, committed = [], []
    for sample in samples:
      if geometry == 'shifted-origin':
        sample['model']['position']['x'][0] = .001
      elif geometry == 'late-backtrack':
        sample['model']['position']['x'][-2] = sample['model']['position']['x'][-3] - .1
      current[0] = sample
      held, plan = case.cycle(stopped=True, position=sample['model']['position']['x'],
        velocity=sample['model']['velocity']['x'], should_stop=sample['model']['action']['shouldStop'],
        desired_accel=sample['model']['action']['desiredAcceleration'], lead=False)
      plans.append((held, plan.shouldStop, plan.aTarget))
      # The stationary detector tolerates recorded near-zero launch noise.
      # It is an independent observer, not an override of Enhanced Stops.
      _, result = observer.sample(cp=case.cp, standstill=True, ego_speed=sample['car']['vEgo'],
        model_position=sample['model']['position']['x'], model_velocity=sample['model']['velocity']['x'],
        model_should_stop=sample['model']['action']['shouldStop'])
      assert result.accepted
      committed.append(observer.host.projector.stop_detector.committed)
    assert case.owner.plan.model_ns - case.hold_start_ns < STANDSTILL_HOLD_NS
    assert committed[0]
    if geometry == 'recorded':
      assert not any(committed[-4:]), committed
    else:
      assert all(committed), committed

    # The live planner uses strict spatial geometry. The recorded prefix
    # does not satisfy it. A malformed path must keep the stop held even
    # past the normal deadline. The unmodified forecast can still time out.
    invalid_path = geometry != 'recorded'
    assert all(held and stop and target <= 0 for held, stop, target in plans), plans
    for _ in range(8):
      held, plan = case.cycle(stopped=True, position=sample['model']['position']['x'],
        velocity=sample['model']['velocity']['x'], should_stop=sample['model']['action']['shouldStop'],
        desired_accel=sample['model']['action']['desiredAcceleration'], lead=False)
      if invalid_path or always_hold or case.owner.plan.model_ns - case.hold_start_ns < STANDSTILL_HOLD_NS:
        assert held and plan.shouldStop and plan.aTarget <= 0
      else:
        assert not held
    if not always_hold and not invalid_path:
      assert not plan.shouldStop and plan.aTarget > 0
  finally:
    observer.doCleanups()
    case.doCleanups()
