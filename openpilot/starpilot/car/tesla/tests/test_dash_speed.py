"""Tesla dash speed match: learned per car, so the dash shows the set speed on any Tesla."""
import copy
import json
import math
import random

import pytest

from openpilot.starpilot.car.tesla import dash_speed as ds
from openpilot.starpilot.car.tesla.dash_speed import MIN_SAMPLES, MPH_TO_MS, DashSpeed


def dash_mph(true_mph, ratio, rounding):
  shown = true_mph * (1 + ratio)
  return math.floor(shown) if rounding == 'floor' else math.floor(shown + .5)


def drive(learner, set_mph, ratio, rounding, seconds=60, rng=None):
  """Hold the learner's target at a set speed for a while, as cruise does: a little wander around the target."""
  rng = rng or random.Random(1)
  for _ in range(int(seconds * 20)):
    true_mph = learner.planner_target(set_mph * MPH_TO_MS) / MPH_TO_MS + rng.uniform(-0.6, 0.6)
    learner.observe(true_mph * MPH_TO_MS, dash_mph(true_mph, ratio, rounding) * MPH_TO_MS, 0.0)


def shown_at_target(learner, set_mph, ratio, rounding):
  return dash_mph(learner.planner_target(set_mph * MPH_TO_MS) / MPH_TO_MS, ratio, rounding)


def test_nothing_changes_before_anything_is_learned(tmp_path):
  learner = DashSpeed('TESLA_MODEL_3', tmp_path / 'd.json')
  for mph in (5, 20, 45, 77, 90):
    assert learner.planner_target(mph * MPH_TO_MS) == mph * MPH_TO_MS
  assert learner.overread_mps(30.) == 0.


def test_measured_model_3_77_set_is_76_1_true(tmp_path):
  # A measured Model 3 over-read: +0.93 mph at 77 (+0.87 mph over 70-79 mph).
  learner = DashSpeed('TESLA_MODEL_3', tmp_path / 'd.json')
  drive(learner, 77, 0.012, 'round', seconds=120)
  target_mph = learner.planner_target(77 * MPH_TO_MS) / MPH_TO_MS
  assert 75.9 < target_mph < 76.4
  assert shown_at_target(learner, 77, 0.012, 'round') == 77


@pytest.mark.parametrize('ratio', [0.005, 0.012, 0.025])
@pytest.mark.parametrize('rounding', ['round', 'floor'])
def test_any_car_ends_up_showing_the_set_speed(tmp_path, ratio, rounding):
  # Each car's over-read and the dash's rounding are unknown to the learner; after some driving at each speed the
  # dash shows the set speed (the closed loop of hold -> dash -> learn).
  learner = DashSpeed('TESLA_MODEL_3', tmp_path / 'd.json')
  rng = random.Random(7)
  speeds = (25, 30, 40, 50, 60, 70, 77, 80)
  for _ in range(3):
    for mph in speeds:
      drive(learner, mph, ratio, rounding, seconds=40, rng=rng)
  for mph in speeds:
    assert shown_at_target(learner, mph, ratio, rounding) == mph, (mph, ratio, rounding)


def test_never_raises_the_speed_and_is_capped(tmp_path):
  learner = DashSpeed('TESLA_MODEL_3', tmp_path / 'd.json')
  # a dash under-reading (impossible on a real car) teaches nothing that raises the speed
  for _ in range(2000):
    learner.observe(30.0, 29.8, 0.0)
  assert learner.planner_target(30.0) == 30.0
  # a wildly over-reading dash is rejected sample by sample
  learner = DashSpeed('TESLA_MODEL_Y', tmp_path / 'e.json')
  for _ in range(2000):
    learner.observe(30.0, 33.0, 0.0)
  assert learner.learned() == []
  # within the sample gate, the correction is still capped at 3 % + 1 mph
  band = ds._band(30.0)
  assert band is not None
  learner.bands[band] = [ds.MIN_SAMPLES, 30.0, 5.0]
  assert learner.planner_target(30.0) >= 30.0 - (ds.MAX_RATIO * 30.0 + ds.MAX_EXTRA_MPS) - 1e-6


def test_only_steady_driving_counts(tmp_path):
  learner = DashSpeed('TESLA_MODEL_3', tmp_path / 'd.json')
  for _ in range(5000):
    learner.observe(30.0, 30.4, 0.5)                  # accelerating
    learner.observe(30.0, 30.4, 0.0, standstill=True)
    learner.observe(30.0, 30.0, 0.0)                  # the port's fallback (dash unknown): exactly vEgo
    learner.observe(1.0, 1.5, 0.0)                    # below the lowest band
  assert learner.learned() == []


def test_a_band_needs_half_a_minute(tmp_path):
  learner = DashSpeed('TESLA_MODEL_3', tmp_path / 'd.json')
  for _ in range(ds.MIN_SAMPLES - 1):
    learner.observe(30.0, 30.4, 0.0)
  assert learner.learned() == []
  learner.observe(30.0, 30.4, 0.0)
  assert learner.learned() == [(pytest.approx(30.0), pytest.approx(0.4))]


def test_low_speed_is_left_alone(tmp_path):
  learner = DashSpeed('TESLA_MODEL_3', tmp_path / 'd.json')
  for _ in range(ds.MIN_SAMPLES):
    learner.observe(6.0, 6.2, 0.0)
  assert learner.planner_target(9 * MPH_TO_MS) == 9 * MPH_TO_MS


def test_saved_per_car(tmp_path):
  path = tmp_path / 'd.json'
  learner = DashSpeed('TESLA_MODEL_3', path, now_s=0.)
  drive(learner, 60, 0.012, 'round')
  assert not learner.maybe_save(10.), 'not saved more often than every two minutes'
  assert learner.maybe_save(200.)
  again = DashSpeed('TESLA_MODEL_3', path)
  assert again.learned() == learner.learned()
  other_car = DashSpeed('TESLA_MODEL_Y', path)
  assert other_car.learned() == [], 'another car starts afresh'


def test_a_damaged_file_is_ignored(tmp_path):
  path = tmp_path / 'd.json'
  path.write_text('{"version": 1, "car": "TESLA_MODEL_3", "bands": [[1, 2]]}')
  assert DashSpeed('TESLA_MODEL_3', path).learned() == []
  path.write_text('not json')
  assert DashSpeed('TESLA_MODEL_3', path).learned() == []


def test_a_saved_band_outside_its_speeds_is_ignored(tmp_path):
  path = tmp_path / 'd.json'
  good = [[MIN_SAMPLES, ds.BAND_MIN_MPS + (i + .5) * ds.BAND_MPS, 0.1] for i in range(ds.BANDS)]
  path.write_text(json.dumps({'version': ds.VERSION, 'car': 'TESLA_MODEL_3', 'bands': good}))
  assert len(DashSpeed('TESLA_MODEL_3', path).learned()) == ds.BANDS
  # a mean speed of 0, or two bands at one speed (12 m/s, the edge between bands 1 and 2): a division by zero when used
  for band, mean in ((1, 0.0), (1, 12.0)):
    bad = copy.deepcopy(good)
    bad[band][1] = mean
    path.write_text(json.dumps({'version': ds.VERSION, 'car': 'TESLA_MODEL_3', 'bands': bad}))
    learner = DashSpeed('TESLA_MODEL_3', path)
    assert learner.learned() == []
    assert learner.planner_target(30.) == 30.


def test_without_a_fingerprint_nothing_is_read_or_saved(tmp_path):
  path = tmp_path / 'd.json'
  learner = DashSpeed('TESLA_MODEL_3', path, now_s=0.)
  drive(learner, 60, 0.012, 'round')
  assert learner.maybe_save(200.)
  blank = DashSpeed('', path, now_s=0.)
  assert blank.learned() == [], "another car's file is never read"
  drive(blank, 60, 0.012, 'round')
  assert blank.learned() and not blank.maybe_save(1000.)


def test_only_the_modern_tesla_port_with_comma_speed_control():
  class CP:
    carFingerprint = 'TESLA_MODEL_3'
    openpilotLongitudinalControl = True
  assert ds.enabled(CP)
  CP.openpilotLongitudinalControl = False
  assert not ds.enabled(CP)
  CP.openpilotLongitudinalControl, CP.carFingerprint = True, 'TESLA_MODEL_S_HW1'
  assert not ds.enabled(CP)


def test_sonata_hybrid_matches_its_cluster_too():
  """Route 0000003d: the true speed sat at the set speed (78.3 for 78) and the cluster read 80, about 2.2 % over."""
  class CP:
    carFingerprint = 'HYUNDAI_SONATA_HYBRID'
    openpilotLongitudinalControl = True
  assert ds.enabled(CP)
  CP.openpilotLongitudinalControl = False
  assert not ds.enabled(CP), "stock cruise holds the dash speed itself"
  CP.openpilotLongitudinalControl, CP.carFingerprint = True, 'HYUNDAI_SONATA'
  assert not ds.enabled(CP)
  learner = DashSpeed('', None, now_s=0.)
  mph = ds.MPH_TO_MS
  for i in range(2000):  # about 76 to 79 mph, the cluster at 2.2 % over, shown in whole mph
    true = (76.0 + 3.0 * (i % 100) / 100) * mph
    learner.observe(true, round(true / mph * 1.022) * mph, 0.0)
  held = learner.planner_target(78 * mph)
  assert abs(round(held / mph * 1.022) - 78) < 1e-9, held / mph
  assert 76.0 * mph < held < 76.6 * mph


def test_the_file_is_kept_per_fingerprint_whatever_the_vin():
  class CP:
    carFingerprint = 'TESLA_MODEL_3'
  for vin in ('5YJ3E1EA0KF000001', '0' * 17, ''):  # openpilot reports 17 zeros when the car doesn't answer the VIN query
    CP.carVin = vin
    assert ds.car_key(CP) == 'TESLA_MODEL_3', vin
  CP.carFingerprint = 'TESLA_MODEL_Y'
  assert ds.car_key(CP) == 'TESLA_MODEL_Y', 'another model starts afresh'


def test_planner_checks_compare_with_the_dash_corrected_speed():
  """On a Tesla the dash correction moves v_cruise below v_cruise_kph * KPH_TO_MS, so a planner check for "the target
  is the driver's own speed" must compare with selected_mps, or it never passes on a Tesla."""
  import inspect
  from openpilot.selfdrive.controls.lib import longitudinal_planner
  source = inspect.getsource(longitudinal_planner)
  assert 'v_cruise == v_cruise_kph * CV.KPH_TO_MS' not in source, 'compare with selected_mps instead'


def test_a_test_that_names_no_file_never_reads_or_writes_the_cars_file(monkeypatch, tmp_path):
  # route replays and planner tests build Sonata Hybrid planners on machines that have a /data: what one learned must
  # not change the next (PYTEST_CURRENT_TEST is set by pytest itself)
  monkeypatch.delenv('STARPILOT_DASH_SPEED_PATH', raising=False)
  assert ds.default_path() is None
  learner = DashSpeed('HYUNDAI_SONATA_HYBRID', now_s=0.)
  drive(learner, 78, .022, 'round', seconds=60)
  assert learner.learned()
  assert not learner.maybe_save(1_000., force=True)
  monkeypatch.setenv('STARPILOT_DASH_SPEED_PATH', str(tmp_path / 'd.json'))
  assert ds.default_path() == tmp_path / 'd.json'


SONATA = 'HYUNDAI_SONATA_HYBRID'


def seed_mph(true_mph):
  slope, offset = ds.SEEDS[SONATA]
  return (slope - 1.) * true_mph + offset


def test_the_sonata_starts_from_its_measured_line(tmp_path):
  learner = DashSpeed(SONATA, tmp_path / 'd.json')
  assert len(learner.learned()) == ds.BANDS
  for mph in range(20, 95):
    assert learner.overread_mps(mph * MPH_TO_MS) / MPH_TO_MS == pytest.approx(seed_mph(mph), abs=.02), mph
  # What the eight drives taught an empty table, per band: true m/s, over-read m/s
  for true, over in ((14.09, .191), (18.01, .286), (22.02, .403), (25.85, .490), (30.18, .601), (33.91, .708), (36.61, .784)):
    assert abs(learner.overread_mps(true) - over) < .015
  for i, band in enumerate(learner.bands):
    assert ds._valid_band(i, band), "or a saved table would be thrown away"
  assert not learner.dirty and not learner.maybe_save(1_000., force=True), 'only what the car measured is written'
  # Never above the set speed, and no step anywhere in it
  held = [learner.planner_target(tenth / 10 * MPH_TO_MS) / MPH_TO_MS for tenth in range(110, 901)]
  assert all(.05 < b - a < .15 for a, b in zip(held, held[1:], strict=False))
  assert all(h <= tenth / 10 + 1e-9 for h, tenth in zip(held, range(110, 901), strict=True))


def test_only_the_sonata_is_seeded(tmp_path):
  for car in ('TESLA_MODEL_3', 'TESLA_MODEL_Y', 'TESLA_MODEL_X', 'HYUNDAI_SONATA', ''):
    assert DashSpeed(car, tmp_path / 'd.json').learned() == []


def test_a_learned_sonata_file_stays_authoritative(tmp_path):
  path = tmp_path / 'd.json'
  bands = [[5_000., 6. + 4. * i, .012 * (6. + 4. * i)] for i in range(ds.BANDS)]  # other tires: 1.2 % over, not 2 %
  path.write_text(json.dumps({'version': ds.VERSION, 'car': SONATA, 'bands': bands}))
  learner = DashSpeed(SONATA, path)
  assert learner.bands == bands
  assert learner.planner_target(77 * MPH_TO_MS) / MPH_TO_MS == pytest.approx(77 / 1.012, abs=.01)


def test_a_half_learned_sonata_file_keeps_its_own_bands_and_does_not_step(tmp_path):
  path = tmp_path / 'd.json'
  bands = [[0., 0., 0.] for _ in range(ds.BANDS)]
  bands[1], bands[2], bands[3] = [2_113., 9.8, .10], [900., 14.1, .20], [MIN_SAMPLES - 1., 17.6, .10]
  path.write_text(json.dumps({'version': ds.VERSION, 'car': SONATA, 'bands': bands}))
  learner = DashSpeed(SONATA, path)
  assert learner.bands[1:3] == bands[1:3]
  assert learner.bands[3][0] == MIN_SAMPLES and learner.bands[3] != bands[3]
  # Driving on at a set 77 mph: the band that was empty adjusts from the seed without a jump
  previous = learner.planner_target(77 * MPH_TO_MS) / MPH_TO_MS
  assert previous == pytest.approx(77 - seed_mph(75.4), abs=.05)
  for _ in range(4_000):
    true = learner.planner_target(77 * MPH_TO_MS)
    learner.observe(true, dash_mph(true / MPH_TO_MS, .025, 'round') * MPH_TO_MS, 0.)
    now = learner.planner_target(77 * MPH_TO_MS) / MPH_TO_MS
    assert abs(now - previous) < .005
    previous = now


def test_the_first_band_learned_no_longer_steps_the_speed(tmp_path):
  """An empty table stepped 1 to 2 mph in the frame a band reached MIN_SAMPLES."""
  steps = {}
  for name, car in (('empty', 'TESLA_MODEL_3'), ('seeded', SONATA)):
    learner = DashSpeed(car, tmp_path / f'{name}.json')
    rng, previous, biggest = random.Random(3), learner.planner_target(77 * MPH_TO_MS), 0.
    for _ in range(MIN_SAMPLES + 200):
      true = previous + rng.uniform(-.2, .2)
      learner.observe(true, dash_mph(true / MPH_TO_MS, .0205, 'round') * MPH_TO_MS, 0.)
      target = learner.planner_target(77 * MPH_TO_MS)
      biggest, previous = max(biggest, abs(target - previous) / MPH_TO_MS), target
    steps[name] = biggest
  assert steps['empty'] > .8 and steps['seeded'] < .01


def test_a_seeded_table_still_learns_another_tire(tmp_path):
  learner = DashSpeed(SONATA, tmp_path / 'd.json')
  for _ in range(3):
    drive(learner, 77, .005, 'round', seconds=240)
  assert shown_at_target(learner, 77, .005, 'round') == 77
  assert learner.maybe_save(1_000., force=True)
  again = DashSpeed(SONATA, tmp_path / 'd.json')
  assert again.bands == learner.bands


def test_which_cars_take_the_dash_number_on_set():
  class CP:
    carFingerprint = SONATA
    openpilotLongitudinalControl = True
    pcmCruise = False
  assert ds.set_from_dash(CP)
  CP.pcmCruise = True
  assert not ds.set_from_dash(CP)
  CP.pcmCruise, CP.carFingerprint = False, 'TESLA_MODEL_3'
  assert not ds.set_from_dash(CP), "a Tesla's own cruise picks its set speed"


@pytest.mark.parametrize('true,dash,ok', [(75., 77., True), (75., 79.2, True), (75., 79.3, False), (75., 71., True), (75., 70., False),
                                          (30., 0., False), (30., -5., False), (30., math.nan, False), (math.nan, 30., False)])
def test_a_dash_number_set_may_take(true, dash, ok):
  assert ds.readable(true * MPH_TO_MS, dash * MPH_TO_MS) is ok
