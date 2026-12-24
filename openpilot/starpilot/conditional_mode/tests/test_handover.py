"""A cold small model's short path is not a stop (conditional_mode/handover.py)."""
import math
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.starpilot.conditional_mode.handover import SETTLE_S, SettledHorizon

DT = .05


def model(big, end_speed=30.):
  return SimpleNamespace(big=big, velocity=SimpleNamespace(x=[30., end_speed]))


def drive(settled, seconds, *, big, horizon, end_speed=30., speed=30., start=0.):
  out = []
  for k in range(round(seconds / DT)):
    out.append(settled.step(model(big, end_speed), horizon, speed, start + k * DT))
  return out


def test_the_short_path_of_a_cold_small_model_is_not_a_stop():
  settled = SettledHorizon()
  assert drive(settled, 1., big=True, horizon=300.) == [300.] * 20
  after = drive(settled, 2.5, big=False, horizon=225., start=1.)
  settle = round(SETTLE_S / DT)
  assert after[:settle - 1] == pytest.approx([300.] * (settle - 1))
  assert after[settle + 1:] == [225.] * (len(after) - settle - 1)


def test_a_stop_the_large_model_saw_keeps_coming_closer():
  settled = SettledHorizon()
  settled.step(model(True, 0.), 60., 12., .45)
  after = drive(settled, 1., big=False, horizon=150., speed=12., start=.5)
  assert after[0] == pytest.approx(60. - 12. * DT) and after[-1] == pytest.approx(60. - 12. * 1.)


def test_only_a_change_of_model_counts():
  settled = SettledHorizon()
  assert drive(settled, 2., big=False, horizon=40.) == [40.] * 40


@pytest.mark.parametrize("speed,stamp", [(None, 1.05), (30., .9), (30., 9.)])
def test_without_a_continuous_drive_the_models_own_path_counts(speed, stamp):
  settled = SettledHorizon()
  drive(settled, 1., big=True, horizon=300.)
  settled.last_s = settled.big_s = 1.
  assert settled.step(model(False), 40., speed, stamp) == 40.
  assert settled.step(model(False), 40., 30., stamp + DT) == 40.


def test_an_unusable_path_stays_unusable():
  settled = SettledHorizon()
  drive(settled, 1., big=True, horizon=300.)
  assert settled.step(model(False), None, 30., 1.) is None
  assert settled.step(model(False), 225., 30., 1. + DT) == pytest.approx(300.)
  assert settled.step(model(True), None, 30., 1. + 2 * DT) is None
  assert settled.step(model(False), 225., 30., 1. + 3 * DT) == 225.


def test_a_red_light_the_small_model_sees_counts_at_once():
  settled = SettledHorizon()
  drive(settled, 1., big=True, horizon=140., end_speed=14., speed=14.)
  assert settled.step(model(False, 3.6), 75., 14., 1.) == 75.
  # and only the shorter of the two paths: a stop that is already under way does not move away
  settled = SettledHorizon()
  settled.step(model(True, 2.), 48., 11., .95)
  assert settled.step(model(False, 2.), 60., 11., 1.) == pytest.approx(48. - 9. * DT)


def test_a_repeated_answer_of_the_large_model_does_not_hold_the_stop_point_still():
  settled = SettledHorizon()
  first = settled.step(model(True, 0.), 60., 12., 0.)
  again = [settled.step(model(True, 0.), 60., 12., k * DT) for k in range(1, 9)]
  assert first == 60. and again[-1] == pytest.approx(60. - 12. * .4)
  assert settled.step(model(True, 0.), 55., 12., .45) == 55.


@pytest.mark.parametrize("end_speed", [math.nan, math.inf])
def test_an_unusable_end_speed_is_not_a_stop(end_speed):
  settled = SettledHorizon()
  drive(settled, 1., big=True, horizon=300.)
  assert settled.step(model(False, end_speed), 100., 30., 1.) == pytest.approx(300.)
  assert settled.step(model(True, end_speed), 100., 30., 1. + DT) == 100. and settled.reach is None


def test_an_empty_message_does_not_stop_the_planner():
  empty = log.ModelDataV2.new_message().as_reader()
  settled = SettledHorizon()
  drive(settled, 1., big=True, horizon=300.)
  assert settled.step(empty, None, 30., 1.) is None
  assert settled.step(empty, 100., 30., 1. + DT) == pytest.approx(300.)
  empty_big = log.ModelDataV2.new_message(big=True).as_reader()
  assert settled.step(empty_big, 100., 30., 1. + 2 * DT) == 100.
