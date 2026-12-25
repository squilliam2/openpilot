"""Record which radar observation actually accompanied a Sonata Hybrid plan."""
from unittest.mock import patch

import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import road, sonata


def publish(planner, sm, now):
  sent = {}
  original = messaging.new_message

  def build(service):
    msg = original(service)
    msg.logMonoTime = now
    return msg

  class Capture:
    def send(self, service, event):
      sent[service] = messaging.log_from_bytes(event.to_bytes())

  with patch.object(messaging, 'new_message', side_effect=build):
    planner.publish(sm, Capture())
  return sent['longitudinalPlan'], sent['starpilotLongitudinalPlan']


def test_sonata_plan_uses_radar_publication_time_even_if_older_than_model():
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  sm, now = road(0)
  stamp = now - 54_000_000
  for i in range(3):
    sm, now = road(i)
    if i == 2:
      stamp = now - 4_000_000
    sm.logMonoTime['radarState'] = stamp
    sm['radarState'].mdMonoTime = stamp - 6_000_000
    planner.update(sm, now_ns=now, drive_id=1)
    plan, companion = publish(planner, sm, now + 20_000_000)
    assert plan.valid and companion.valid
    assert plan.longitudinalPlan.deprecated.radarStateMonoTime == stamp
    assert plan.longitudinalPlan.modelMonoTime == sm.logMonoTime['modelV2']
    assert plan.longitudinalPlan.aTarget == pytest.approx(planner.output_a_target)
    assert companion.starpilotLongitudinalPlan.sourcePlanMonoTime == plan.logMonoTime


@pytest.mark.parametrize('case', ['missing', 'future', 'changed_model', 'no_radar'])
def test_sonata_radar_timestamp_does_not_leak_across_updates(case):
  cp = sonata()
  cp.radarUnavailable = case == 'no_radar'
  planner = LongitudinalPlanner(cp, init_v=20.)
  sm, now = road(0)
  planner.update(sm, now_ns=now, drive_id=1)
  sm, now = road(1)
  if case == 'missing':
    del sm.logMonoTime['radarState']
  if case == 'future':
    sm.logMonoTime['radarState'] = now + 1
  planner.update(sm, now_ns=now, drive_id=1)
  if case == 'changed_model':
    sm.logMonoTime['modelV2'] += 1
  plan, _ = publish(planner, sm, now + 20_000_000)
  assert plan.longitudinalPlan.deprecated.radarStateMonoTime == 0
  assert plan.longitudinalPlan.aTarget == pytest.approx(planner.output_a_target)


def test_later_radar_publication_cannot_be_attributed_to_an_earlier_solve():
  planner = LongitudinalPlanner(sonata(), init_v=20.)
  sm, now = road(0)
  stamp = sm.logMonoTime['radarState']
  planner.update(sm, now_ns=now, drive_id=1)
  sm.logMonoTime['radarState'] = now + 4_000_000
  plan, _ = publish(planner, sm, now + 20_000_000)
  assert plan.longitudinalPlan.deprecated.radarStateMonoTime == stamp
