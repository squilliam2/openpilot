"""Sonata Hybrid reset timing for route 13 segment 4.

The frame after a pulse is held until 12.5 ms after the pulse's second frame (reset_pulse_pacing.py has the evidence);
nothing else about the frames, the pulse schedule or other cars changes.
"""
import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import reset_pulse_pacing
from opendbc.car.hyundai.carcontroller import MAX_ANGLE_FRAMES, MAX_ANGLE_CONSECUTIVE_FRAMES
from opendbc.car.hyundai.reset_pulse_pacing import RESUME_GAP_NS, ResetPulsePacing
from opendbc.car.hyundai.tests.test_elantra_long_aol_dash import controller
from opendbc.car.hyundai.values import CAR, DBC

MS = 1_000_000


class Clock:
  def __init__(self):
    self.now, self.sleeps = 0, []

  def __call__(self):
    return self.now

  def sleep(self, seconds):
    self.sleeps.append(round(seconds * 1e9))
    self.now += round(seconds * 1e9)


def paced(frames):
  """Publishes frames at the given times (ms) and returns each frame's publish time and hold."""
  clock = Clock()
  pacing = ResetPulsePacing(clock, clock.sleep)
  out = []
  for at, pulse, lat in frames:
    clock.now = max(clock.now, at * MS)
    before = len(clock.sleeps)
    pacing.before_publish(pulse, resume=lat)
    out.append((clock.now, clock.sleeps[before:]))
    pacing.after_publish(pulse)
  return out


def test_the_frame_after_a_pulse_waits_until_twelve_and_a_half_ms_after_it():
  # Route 13 segment 4, 281.6 s: pulse frames at 0 and 11.4 ms, the next frame 8.3 ms later; the MDPS missed it.
  out = paced([(0, True, True), (11.4, True, True), (19.7, False, True), (29.7, False, True)])
  assert out[2] == (round(11.4 * MS) + RESUME_GAP_NS, [RESUME_GAP_NS - round(8.3 * MS)])
  assert out[3][1] == [], 'only the frame right after the pulse waits'


@pytest.mark.parametrize('gap', [12.5, 13, 20])
def test_a_frame_already_late_enough_is_not_held(gap):
  out = paced([(0, True, True), (10, True, True), (10 + gap, False, True)])
  assert out[2] == (round((10 + gap) * MS), [])


def test_frames_without_a_pulse_or_without_lateral_control_are_never_held():
  assert all(not held for _, held in paced([(n * 10, False, True) for n in range(200)]))
  # Lateral control ended right after the pulse: there is no request to resume, so nothing waits.
  assert paced([(0, True, True), (10, True, True), (12, False, False)])[2][1] == []


def test_a_hold_never_exceeds_the_gap_even_if_the_clock_steps_back():
  clock = Clock()
  pacing = ResetPulsePacing(clock, clock.sleep)
  clock.now = 50 * MS
  pacing.after_publish(True)
  clock.now = 0
  pacing.before_publish(False, resume=True)
  assert clock.sleeps == [RESUME_GAP_NS]


def test_publish_delay_cannot_shorten_the_gap():
  clock = Clock()
  pacing = ResetPulsePacing(clock, clock.sleep)
  pacing.before_publish(True, resume=True)
  clock.now = 4 * MS  # Time spent encoding and sending the pulse in card.
  pacing.after_publish(True)
  clock.now = 10 * MS
  pacing.before_publish(False, resume=True)
  assert clock.now == 4 * MS + RESUME_GAP_NS


def drive(identity, *, angle=95.0, frames=400, pacing=True):
  """A long turn held past 90 degrees at full torque, as on route 13 segment 4."""
  ci = controller(identity=identity, marked=False, experience=0)
  clock = Clock()
  if ci.CC.reset_pulse_pacing is not None:
    if pacing:
      ci.CC.reset_pulse_pacing = ResetPulsePacing(clock, clock.sleep)
    else:
      ci.CC.reset_pulse_pacing = None
  ci.CS.out.steeringAngleDeg = angle
  can = CANParser(DBC[identity][Bus.pt], [('LKAS11', 0)], 0)
  cc = structs.CarControl(enabled=True, latActive=True)
  cc.actuators.torque = 1.0
  rows = []
  for frame in range(frames):
    stamp = 10_000_000_000 + frame * 10_000_000
    clock.now = max(clock.now, stamp)
    held = len(clock.sleeps)
    _, packets = ci.CC.update(cc.as_reader(), ci.CS, stamp)
    if ci.CC.reset_pulse_pacing is not None:
      ci.CC.reset_pulse_pacing.before_publish(ci.CC.reset_pulse, resume=cc.latActive)
    can.update((stamp, packets))
    if ci.CC.reset_pulse_pacing is not None:
      ci.CC.reset_pulse_pacing.after_publish(ci.CC.reset_pulse)
    rows.append((sorted(packets), int(can.vl['LKAS11']['CF_Lkas_ActToi']), int(can.vl['LKAS11']['CF_Lkas_ToiFlt']),
                 len(clock.sleeps) > held))
  return ci, rows


def test_sonata_hybrid_sends_the_same_bytes_on_the_same_pulse_schedule():
  ci, rows = drive(CAR.HYUNDAI_SONATA_HYBRID)
  assert ci.CC.reset_pulse_pacing is not None
  _, plain = drive(CAR.HYUNDAI_SONATA_HYBRID, pacing=False)
  assert [row[0] for row in rows] == [row[0] for row in plain], 'every packet byte-for-byte as without pacing'
  pulses = [n for n, row in enumerate(rows) if row[1] == 0]
  # The shared schedule: two frames without the request bit after every 89 with it.
  period = MAX_ANGLE_FRAMES + MAX_ANGLE_CONSECUTIVE_FRAMES
  assert pulses == [n for n in range(len(rows)) if n % period in (period - 2, period - 1)]
  assert len(pulses) == 8 and all(rows[n][2] == 1 for n in pulses), 'torque held through each pulse, as before'


def test_held_frames_are_exactly_the_ones_right_after_each_pulse():
  _, rows = drive(CAR.HYUNDAI_SONATA_HYBRID)
  pulses = {n for n, row in enumerate(rows) if row[1] == 0}
  held = [n for n, row in enumerate(rows) if row[3]]
  # Frames are produced every 10 ms here, so each resume frame comes 10 ms after the pulse and waits 2.5 ms.
  assert held == sorted(n + 1 for n in pulses if n + 1 not in pulses and n + 1 < len(rows))
  assert len(held) == 4


@pytest.mark.parametrize('identity', [CAR.HYUNDAI_SONATA, CAR.KIA_NIRO_EV, CAR.HYUNDAI_KONA_EV, CAR.HYUNDAI_ELANTRA_2021])
def test_other_cars_are_unchanged(identity):
  ci = controller(identity=identity, marked=False, experience=0)
  assert ci.CC.reset_pulse_pacing is None


def test_no_pulse_below_85_degrees_means_nothing_is_held():
  _, rows = drive(CAR.HYUNDAI_SONATA_HYBRID, angle=80.0)
  assert all(row[1] == 1 for row in rows[1:]) and not any(row[3] for row in rows)


def test_the_module_states_the_gap_it_was_measured_with():
  assert RESUME_GAP_NS == 12_500_000
  assert '12.5 ms' in reset_pulse_pacing.__doc__
