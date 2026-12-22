"""Sonata Hybrid: firmer braking for half a second after the planner's own collision warning, never before it."""
from collections import deque
import math

import pytest

from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.lead_transition import LeadTransition, eligible
from openpilot.starpilot.longitudinal.tests.test_sonata_hybrid_traffic import road, sonata, cut_in

DT = .05


def test_only_sonata_hybrid_with_radar_and_openpilot_long():
  cp = sonata()
  assert eligible(cp)
  cp.radarUnavailable = True
  assert not eligible(cp)
  cp.radarUnavailable = False
  cp.openpilotLongitudinalControl = False
  assert not eligible(cp)
  cp.openpilotLongitudinalControl = True
  cp.carFingerprint = CAR.HYUNDAI_SONATA
  assert not eligible(cp)


def simulate(seconds, *, delay=.1, lag=.3, gap=32., lead_speed=18.5, warnings=None, lead_transition=True):
  speed, acceleration = 20., 0.
  planner = LongitudinalPlanner(sonata(), init_v=speed)
  if not lead_transition:
    planner.lead_transition = None
  queue = deque([0.] * round(delay / DT))
  merge = round(seconds / DT)
  commands = []
  minimum = gap
  for i in range(merge + 160):
    sm, now = road(i)
    car, model = sm['carState'], sm['modelV2']
    car.vCruise, car.vEgo, car.aEgo = 72., speed, acceleration
    sm['selfdriveState'].personality = 'standard'
    model.action.desiredAcceleration = .05
    model.velocity.x = [speed] * 33
    if i >= merge:
      cut_in(sm, gap, lead_speed - speed, 9)
      lead = sm['radarState'].leadOne
      lead.vLead = lead.vLeadK = lead_speed
    planner.update(sm, now_ns=now, drive_id=1, experimental_speed_nudge=True)
    assert planner.mpc.solution_status == 0
    commands.append(float(planner.output_a_target))
    if warnings is not None and planner.fcw:
      warnings.append(i)
    if i == merge:
      assert planner.encouragement.boost == 0.
      assert commands[-1] <= .05001
    queue.append(commands[-1])
    acceleration += (queue.popleft() - acceleration) * (1. - math.exp(-DT / lag))
    gap += (lead_speed - speed) * DT - acceleration * DT**2 / 2.
    minimum = min(minimum, gap)
    speed += acceleration * DT
    if gap <= 0.:
      break
  return minimum, commands


def test_close_lead_responds_only_after_native_warning():
  # At set speed (no extra boost) a car cuts in 28 m ahead, 7 m/s slower.
  warnings = []
  clearance, commands = simulate(2., gap=28., lead_speed=13., warnings=warnings)
  plain, reference = simulate(2., gap=28., lead_speed=13., lead_transition=False)
  # The ordinary planner owns the warning and every command up to it.
  assert warnings and warnings[0] == 42
  assert commands[:43] == reference[:43]
  assert -3.5 <= min(commands) < min(reference)
  assert clearance > plain > 0.


@pytest.mark.parametrize('case', ['confirmed', 'unfused', 'unmatched', 'parallel', 'single', 'switched', 'old_radar', 'old_model',
                                  'new_drive', 'disabled', 'brake', 'gas', 'turn', 'error', 'receding', 'jump', 'far', 'nan',
                                  'existing', 'interrupted', 'no_lead', 'no_path', 'off_path', 'duplicate_fusion',
                                  'no_warning', 'earlier_warning', 'track_loss', 'pedal_after_warning'])
def test_only_fresh_confirmed_new_lead_can_drop_forecast(case):
  gate = LeadTransition()
  fired = []
  for i in range(24):
    sm, now = road(i)
    car, radar = sm['carState'], sm['radarState']
    radar.mdMonoTime = sm.logMonoTime['modelV2']
    if case == 'existing' or (case != 'no_lead' and i >= 10):
      cut_in(sm, 10. - .2 * i, -4., 9)
    if i == 11:
      lead = radar.leadOne
      if case == 'unfused':
        lead.radar = False
      elif case == 'unmatched':
        lead.modelProb = .7
      elif case == 'parallel':
        lead.yRel = 3.5
      elif case == 'single':
        lead.present = False
      elif case == 'switched':
        lead.radarTrackId = 10
      elif case == 'old_radar':
        sm.logMonoTime['radarState'] -= 300_000_000
      elif case == 'old_model':
        sm.valid['modelV2'] = False
      elif case == 'brake':
        car.brakePressed = True
      elif case == 'gas':
        car.gasPressed = True
      elif case == 'turn':
        car.leftBlinker = True
      elif case == 'error':
        sm.freq_ok['radarState'] = False
      elif case == 'receding':
        lead.vRel = 1.
      elif case == 'jump':
        lead.dRel = 3.
      elif case == 'far':
        lead.dRel = 45.
      elif case == 'nan':
        lead.vLead = math.nan
      elif case == 'no_path':
        sm['modelV2'].position.x = []
      elif case == 'off_path':
        sm['modelV2'].position.y = [3.] * 33
      elif case == 'duplicate_fusion':
        radar.mdMonoTime -= 50_000_000
    if case == 'interrupted' and i == 10:
      sm.valid['carState'] = False
    if i == 16:
      if case == 'track_loss':
        radar.leadOne.present = False
      elif case == 'pedal_after_warning':
        car.brakePressed = True
    drive = 2 if case == 'new_drive' and i >= 11 else 1
    warning = {'earlier_warning': 9, 'no_warning': -1}.get(case, 13)
    weight = gate.change_weight(sm, enabled=case != 'disabled', now_ns=now, drive_id=drive, previous_fcw=i == warning)
    assert .6 <= weight <= 1.
    if weight < 1.:
      fired.append(i)
  if case in ('track_loss', 'pedal_after_warning'):
    assert fired == [13, 14, 15]
  else:
    assert fired == (list(range(13, 23)) if case == 'confirmed' else [])


@pytest.mark.parametrize('gap,lead_speed', [(24., 12.), (28., 13.), (30., 12.)])
@pytest.mark.parametrize('delay,lag', [(.1, .2), (.1, .3), (.2, .45), (.5, .3)])
def test_preserve_warning_on_rapid_closure(gap, lead_speed, delay, lag):
  warnings = []
  simulate(2., gap=gap, lead_speed=lead_speed, delay=delay, lag=lag, warnings=warnings)
  assert warnings and warnings[0] == round(2. / DT) + 2
