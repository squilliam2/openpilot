"""The wheel chatter veto blames a center trial only for a rise beyond ordinary drive-to-drive differences, on one recorded driving model."""
import bz2
import json

import pytest

from openpilot.cereal import log
from openpilot.starpilot.flm.sonata_wheel_review import (MARGIN, MIN_MINUTES, NO_MATCHED_RISE, NO_RISE, STRATUM_MINUTES, STRATUM_SHARE,
                                                          TOO_FEW_MINUTES, VETO, WITHIN_DRIVE_SPREAD, _t95, check_model, compare, driving_model,
                                                          model_receipt, training_support)
from openpilot.starpilot.models.receipt import recorded_model_message
from openpilot.starpilot.models.status import ModelLoad, ModelVariant

NAME, ZONE = 'center_deadband_highway_deg', (15., 1000.)
SHA = '84905ee2bbbbb042' + '0' * 48
COMMA = 'small:ch3:84905ee2bbbbb042'  # the identity modeld recorded on the owner's drives
OTHER = 'small:cheddar:0123456789abcdef'  # another small model
BIG = 'chestnut:tee-time:abababababababab'  # a big model whose identity modeld recorded


def drive(flags, *, minutes=12, checks=1, mph=56., model=COMMA, start=0, change='other', demand=.05):
  """`flags` flagged checks per one-minute segment: an int for every minute, or one count per minute."""
  per = [flags] * minutes if isinstance(flags, int) else list(flags)
  extra = () if model is False else (model,)  # False: a row saved before the driving model was recorded
  return [(start + m, i * 8_000_000_000, i * 8_000_000_000 + 7_950_000_000, mph * .44704, demand, change, i < per[m], *extra)
          for m in range(len(per)) for i in range(checks)]


def spread(rate, minutes, checks):
  """Flags spread as evenly as possible over minutes: `rate` of all checks."""
  total = round(rate * minutes * checks)
  return [total // minutes + (m < total % minutes) for m in range(minutes)]


def counted(result):
  return {k: result[k] for k in ('before_checks', 'before_flags', 'after_checks', 'after_flags', 'before_minutes', 'after_minutes')}


def test_a_clear_rise_on_the_same_recorded_model_vetoes():
  result = compare(drive(0), drive([1] * 9 + [0] * 3), NAME, ZONE)
  assert result['reject'] and result['verdict'] == VETO and result['policy'] == 'recorded_model_matched_rate_margin_v3'
  assert counted(result) == {'before_checks': 12, 'before_flags': 0, 'after_checks': 12, 'after_flags': 9, 'before_minutes': 12, 'after_minutes': 12}
  assert result['rise'] == result['matched_rise'] == .75 and min(result['lower_bound'], result['matched_lower_bound']) >= MARGIN == result['margin']
  # Fewer than MIN_MINUTES minutes of the model on either side never vote; the counts are still reported.
  short = MIN_MINUTES - 1
  for before, after in ((drive(0, minutes=short), drive(1)), (drive(0), drive(1, minutes=short))):
    result = compare(before, after, NAME, ZONE)
    assert not result['reject'] and result['verdict'] == TOO_FEW_MINUTES and result['rise'] is None
    assert {result['before_minutes'], result['after_minutes']} == {short, 12}
  assert compare(drive(0, minutes=MIN_MINUTES), drive(1, minutes=MIN_MINUTES), NAME, ZONE)['reject']


@pytest.mark.parametrize('minutes', [20, 60, 240, 2400])
def test_the_owner_between_drive_spread_never_vetoes_however_long_the_drives(minutes):
  # Same code and tune, comma model: route 38 flagged 5% and route 32 16-18% of highway-zone checks (by setting).
  before, after = drive(spread(.05, minutes, 5), minutes=minutes, checks=5), drive(spread(.18, minutes, 5), minutes=minutes, checks=5)
  result = compare(before, after, NAME, ZONE)
  assert .12 <= result['rise'] <= .14 and not result['reject'] and result['verdict'] == WITHIN_DRIVE_SPREAD
  # A larger rise from the same starting drive still vetoes.
  assert compare(before, drive(spread(.40, minutes, 5), minutes=minutes, checks=5), NAME, ZONE)['reject']


def cut48(scale=1):
  """Route 38 cut after its 48th recorded segment, later part before, earlier part after, tune unchanged (the verifier's case),
  stratum by stratum: Jetlink's big model (here given a recorded identity), flagged/checks in minutes. `scale` repeats every minute."""
  strata = (  # mph, change, before (flags, checks, minutes), after (flags, checks, minutes)
    (56., 'other', (7, 51, 17), (4, 7, 2)), (70., 'other', (0, 4, 2), (33, 96, 24)),
    (70., 'speeding_up', (0, 3, 1), (7, 32, 15)), (70., 'slowing_down', (0, 1, 1), (2, 5, 4)))
  sides = [[], []]
  for mph, change, *counts in strata:
    for side, (flags, checks, minutes) in zip(sides, counts, strict=True):
      for copy in range(scale):
        for m in range(minutes):
          n = checks // minutes + (m < checks % minutes)
          f = flags // minutes + (m < flags % minutes)
          side += [(1000 * copy + 100 * len(side) + m, i * 8_000_000_000, i * 8_000_000_000 + 7_950_000_000, mph * .44704, .05, change,
                    i < f, BIG) for i in range(n)]
  return sides


def test_a_few_minutes_of_one_condition_never_decide_a_veto():
  # The previous rule took this case to a lower bound of .125 against the .15 margin from two minutes of 70 mph cruising
  # before (none of 4 checks flagged) and two of 56 mph after (4 of 7). Here the model's whole rate rose 12% -> 33%,
  # mostly because the earlier part drove faster, and no condition holds STRATUM_MINUTES minutes on both drives.
  before, after = cut48()
  result = compare(before, after, NAME, ZONE)
  assert not result['reject'] and result['verdict'] == TOO_FEW_MINUTES and result['matched_rise'] is None
  assert result['rise'] > .2 and result['lower_bound'] < MARGIN  # the whole rate alone would not have vetoed either
  # The same drives three times as long (every minute repeated) still compare nothing: the conditions one drive barely
  # drove stay under STRATUM_SHARE of its checks however long the drives are.
  result = compare(*cut48(3), NAME, ZONE)
  assert not result['reject'] and result['matched_rise'] is None and result['lower_bound'] >= MARGIN


def test_a_condition_votes_only_with_enough_minutes_and_share_of_both_drives():
  cruise = {'mph': 70., 'change': 'other'}
  # 70 mph cruising: none flagged before, every check flagged after; 56 mph: the bulk of both drives, unchanged.
  base = drive([1] * 6 + [0] * 24, minutes=30, checks=4)
  for minutes, checks, votes in ((STRATUM_MINUTES - 1, 4, False), (STRATUM_MINUTES, 4, True), (STRATUM_MINUTES, 2, False)):
    share = minutes * checks / (minutes * checks + 120)
    assert (share >= STRATUM_SHARE) == (checks == 4)
    before = base + drive(0, minutes=minutes, checks=checks, start=100, **cruise)
    after = base + drive(checks, minutes=minutes, checks=checks, start=100, **cruise)
    result = compare(before, after, NAME, ZONE)
    assert (result['matched_rise'] > .1) == votes and (votes or result['matched_rise'] == 0.)
    assert not result['reject'] and result['lower_bound'] < MARGIN  # the model's whole rate barely moved


def test_a_rise_from_a_different_mix_of_conditions_alone_never_vetoes():
  # Same rate in each condition (5% cruising at 56 mph, 50% at 70 mph); the trial drive simply drove more 70 mph.
  def mixed(slow, fast):
    return drive(spread(.05, slow, 5), minutes=slow, checks=5) + drive(spread(.5, fast, 5), minutes=fast, checks=5, start=slow, mph=70.)
  result = compare(mixed(50, 10), mixed(10, 50), NAME, ZONE)
  assert result['rise'] > .25 and result['lower_bound'] >= MARGIN and abs(result['matched_rise']) < .01
  assert not result['reject'] and result['verdict'] == NO_MATCHED_RISE
  # A rise inside both conditions vetoes.
  assert compare(mixed(50, 10), drive(spread(.4, 10, 5), minutes=10, checks=5) + drive(spread(.8, 50, 5), minutes=50, checks=5, start=10, mph=70.),
                 NAME, ZONE)['reject']


def test_a_driving_model_switch_never_vetoes_and_mixed_drives_compare_one_model_at_a_time():
  # Jetlink flagged 27% and the comma model 5% on the same road and tune; two small models can differ as much.
  for other in (OTHER, BIG):
    assert compare(drive(0), drive(1, model=other), NAME, ZONE) == compare([], [], NAME, ZONE)
  mixed = drive(0) + drive(1, model=OTHER, start=12)
  result = compare(mixed, drive(1, model=OTHER) + drive(0, start=12), NAME, ZONE)
  assert not result['reject'] and result['rise'] == 0. and result['verdict'] == NO_RISE and result['before_checks'] == result['after_checks'] == 24
  result = compare(mixed, drive(1, model=OTHER) + drive(1, start=12), NAME, ZONE)
  assert result['reject'] and result['before_flags'] == 12 and result['after_flags'] == 24
  # A model only one drive used is not counted.
  result = compare(drive(0) + drive(1, model=OTHER, start=12), drive(0), NAME, ZONE)
  assert result['before_checks'] == result['after_checks'] == 12 and result['before_flags'] == 0
  # Galaxy shows the counts beside the verdict: a shared model with too few minutes for the whole-model test is left
  # out of them, so a falling rate on it cannot sit beside "ordinary drives can differ this much" or a rising one
  # beside "no rise".
  short = MIN_MINUTES - 1
  result = compare(drive(0) + drive(1, model=OTHER, start=12, minutes=short), drive(0) + drive(0, model=OTHER, start=12, minutes=short), NAME, ZONE)
  assert result['verdict'] == NO_RISE and counted(result) == {'before_checks': 12, 'before_flags': 0, 'after_checks': 12, 'after_flags': 0,
                                                              'before_minutes': 12, 'after_minutes': 12}
  # With too few minutes on every model, every recorded model both drives share is counted (Galaxy names the minutes).
  result = compare(drive(0, minutes=short) + drive(1, model=OTHER, start=12, minutes=short), drive(1, minutes=short), NAME, ZONE)
  assert result['verdict'] == TOO_FEW_MINUTES and result['before_minutes'] == result['after_minutes'] == short


@pytest.mark.parametrize('saved', [False, None, 1., True, 'small', 'big', 'jetlink', ['small'], COMMA.upper(), COMMA[:-1], f'{COMMA} ',
                                   'medium:ch3:84905ee2bbbbb042', 'small:c h3:84905ee2bbbbb042'])
def test_only_a_recorded_model_identity_compares(saved):
  # Rows written before this change have seven fields; a bare family ('small', 'big') names no exact model.
  old = drive(0, model=saved)
  for before, after in ((old, drive(1)), (drive(0), drive(1, model=saved)), (old, drive(1, model=saved))):
    result = compare(before, after, NAME, ZONE)
    assert not result['reject'] and result['before_checks'] == result['after_checks'] == 0 and result['verdict'] == TOO_FEW_MINUTES


@pytest.mark.parametrize('after', [{'mph': 40.}, {'change': 'slowing_down'}, {'change': 'speeding_up'}, {'demand': .2}])
def test_speed_band_speed_change_and_steering_demand_never_mix(after):
  # Highway cruising, 40 mph roads, braking and curves are different exposures, and drives mix them differently.
  result = compare(drive(0, mph=70.), drive(1, **{'mph': 70., **after}), NAME, ZONE)
  assert not result['reject'] and result['verdict'] == TOO_FEW_MINUTES and result['matched_rise'] is None and result['rise'] == 1.
  assert compare(drive(0, **{'mph': 70., **after}), drive(1, **{'mph': 70., **after}), NAME, ZONE)['reject']


def test_checks_outside_the_setting_zone_never_count():
  assert compare(drive(0, mph=30.), drive(1, mph=30.), NAME, ZONE)['after_checks'] == 0


def test_the_one_minute_segment_is_the_sampling_unit():
  before = drive(0, minutes=20, checks=3)
  even = compare(before, drive([1] * 18 + [0] * 2, minutes=20, checks=3), NAME, ZONE)
  bunched = compare(before, drive([3] * 6 + [0] * 14, minutes=20, checks=3), NAME, ZONE)
  assert even['rise'] == bunched['rise'] == .3
  assert even['reject'] and not bunched['reject'] and bunched['lower_bound'] < even['lower_bound']


def test_a_physical_regression_never_grants_acceptance_and_a_drop_is_not_a_veto():
  result = compare(drive(1), drive(0), NAME, ZONE)
  assert not result['reject'] and result['rise'] == -1. and result['verdict'] == NO_RISE


def test_few_minutes_widen_the_bound():
  # One-sided 95% Student t quantiles: the minutes of each side, not its checks, set the degrees of freedom.
  assert [round(_t95(df), 3) for df in (4, 9, 10, 20, 30, 1000)] == [2.132, 1.833, 1.812, 1.725, 1.697, 1.646]


def test_the_driving_model_family_of_a_check_needs_one_family_for_the_whole_check():
  stamps = [1_000_000_000 + i * 50_000_000 for i in range(200)]
  first, last = stamps[10], stamps[169]
  assert driving_model(stamps, [False] * 200, first, last) == 'small'
  assert driving_model(stamps, [True] * 200, first, last) == 'big'
  assert driving_model(stamps, [i == 90 for i in range(200)], first, last) is None  # a link drop or join inside the check
  assert driving_model(stamps, [True] * 10 + [False] * 190, first, last) == 'small'  # a switch just before it
  gap = [s for s in stamps if not 3_000_000_000 <= s < 8_000_000_000]
  assert driving_model(gap, [False] * len(gap), first, last) is None  # modeld stopped for five seconds
  assert driving_model([], [], first, last) is None
  # The mean is still above 10 Hz with any one of these two-second outages.
  for start in (10, 70, 130):
    hole = stamps[:start] + stamps[start + 40:]
    assert driving_model(hole, [True] * len(hole), first, last) is None
  # One skipped frame may still identify the family. Duplicate or invalid samples do not.
  skip = stamps[:80] + stamps[81:]
  assert driving_model(skip, [True] * len(skip), first, last) == 'big'
  duplicate = stamps[:80] + stamps[79:]
  assert driving_model(duplicate, [True] * len(duplicate), first, last) is None
  assert driving_model(stamps, [None] * len(stamps), first, last) is None
  assert driving_model(stamps, [False] * 100 + [None] + [False] * 99, first, last) is None


def loaded(model='ch3', variant=ModelVariant.SMALL, digest=SHA, pid=2041):
  return recorded_model_message(ModelLoad(pid, 7, 5_000_000_000, model, variant, digest))


def test_modeld_load_receipts_name_the_exact_model_and_everything_else_ends_or_ignores_it():
  assert model_receipt(loaded()) == COMMA
  assert model_receipt(loaded('cheddar', digest='0123456789abcdef' + '1' * 48)) == OTHER
  assert model_receipt(loaded('tee-time', ModelVariant.CHESTNUT, 'ab' * 32)) == BIG
  # Lines that end the identity in effect: an unknown identity (e.g. Jetlink's big model), a laboratory pair, a restart, a handover,
  # and receipts the models package's reader refuses (malformed digest, a model this device's catalog does not know, a variant the
  # model's hardware cannot run, a process that is not the one that loaded it).
  for ended in ({'msg': {'event': 'modeld.identity-unavailable', 'sinceMonoNs': 5}}, {'msg': {'event': 'modeld.loaded_pair'}},
                {'msg': {'event': 'modeld.loaded_jetlink', 'version': 1, 'loadedMonoNs': 5, 'sha256': SHA}},
                {'msg': 'modeld init', 'module': 'modeld'}, {'msg': {'event': 'jetlinkHandover', 'state': 'running', 'handovers': 9}}):
    assert model_receipt(json.dumps(ended)) is None
  for bad in (loaded(digest='84905EE2BBBBB042' + '0' * 48), loaded(digest=SHA[:-1]), loaded(model='ch2'), loaded(model='c h3'),
              loaded('tee-time'), loaded(variant=ModelVariant.CHESTNUT)):
    assert model_receipt(bad) is None
  for change in ({'variant': 'medium'}, {'process': 2042}):
    bad = json.loads(loaded())
    (bad['msg'] if 'variant' in change else bad).update(change)
    assert model_receipt(json.dumps(bad)) is None
  # Jetlink's hello names the server's engine before it picks a stand-in or builds the pick: not the model that drives.
  for other in ('{"msg": "jetlink: RTX trt 11.3.0.99, engine none, loaded 1c0b59d6b9e5a499"}', '{"msg": "x", "ctx": {"daemon": "modeld"}}',
                '{"msg": {"event": "modeld.loaded"', 'modeld ' + 'x' * 8192, '[1, 2]', 'not json'):
    assert model_receipt(other) is False


def test_a_check_has_a_recorded_model_only_when_one_fresh_receipt_covers_it():
  stamps = [1_000_000_000 + i * 50_000_000 for i in range(400)]
  first, last = 9_000_000_000, 16_950_000_000
  small = stamps, [False] * 400

  def model(times, names, plans=small):
    return check_model(plans, (times, names), first, last)
  assert model([5_000_000_000, 10_000_000_000, 15_000_000_000], [COMMA] * 3) == COMMA
  assert model([-1_500_000_000], [COMMA]) == 'small'  # older than ten seconds: no longer in effect
  assert model([5_000_000_000], [COMMA]) == 'small'  # in effect at the start, but not republished: stale by the end
  # A receipt may be fresh at both ends but expire before the next heartbeat.
  assert model([1_000_000_000, 11_000_000_001], [COMMA, COMMA]) == 'small'
  assert model([1_000_000_000, 11_000_000_000], [COMMA, COMMA]) == COMMA
  assert model([], []) == 'small'  # a drive recorded without receipts keeps only the family
  assert model([5_000_000_000, 12_000_000_000], [COMMA, OTHER]) == 'small'  # changed inside the check
  assert model([5_000_000_000, 12_000_000_000], [COMMA, None]) == 'small'
  assert model([5_000_000_000, 12_000_000_000], [None, COMMA]) == 'small'
  assert model([5_000_000_000, 10_000_000_000, 17_000_000_000], [COMMA, COMMA, OTHER]) == COMMA  # changed just after it
  big = stamps, [True] * 400
  every = [5_000_000_000, 10_000_000_000, 15_000_000_000]
  assert model(every, [COMMA] * 3, big) == 'big'  # a small model's receipt never names a big model
  assert model(every, [None] * 3, big) == 'big'  # Jetlink: identity unavailable
  assert model(every, [BIG] * 3, big) == BIG
  assert model(every, [COMMA] * 3, (stamps, [i == 250 for i in range(400)])) is None


def test_spare_training_checks_accept_rows_with_a_driving_model():
  windows = [{'identity': i, 'segment': i, 'route': 'drive', 'start_ns': 0, 'end_ns': 2_000_000_000} for i in (0, 1)]
  group = {'selected_original_windows': windows}
  cohort = {'training': {'windows': [0]}, 'heldout': {'windows': [1]}}
  rows = [(n, 0, 7_950_000_000, 16., .05, 'speeding_up', True, model) for n, model in ((1, COMMA), (2, 'big'), (3, None))]
  assert training_support(rows, 'center_deadband_fast_deg', (10., 25.), group, cohort, 'drive', (10., 20.)) == 2


def test_parked_review_rows_record_the_driving_model_of_each_check():
  from openpilot.starpilot.flm.tests.test_uncalibrated_evidence import collect, sonata_baseline

  def rows(plans, receipts=None, samples=(2000,)):
    inputs = collect(('calibrated',) * len(samples), samples=samples, live_baseline=sonata_baseline, plans=plans, receipts=receipts)
    return [row for group in inputs.state['wheel_review'].values() for row in group['rows']]

  # Two eight-second checks: 1-9 s and 9-17 s. modeld republishes its receipt every five seconds.
  assert [r[-1] for r in rows(lambda stamp: False, lambda stamp: loaded())] == [COMMA, COMMA]
  assert [r[-1] for r in rows(lambda stamp: False)] == ['small', 'small']  # no receipt recorded: the family only
  assert [r[-1] for r in rows(lambda stamp: True, lambda stamp: loaded())] == ['big', 'big']
  unavailable = json.dumps({'msg': {'event': 'modeld.identity-unavailable', 'sinceMonoNs': 5}})
  assert [r[-1] for r in rows(lambda stamp: True, lambda stamp: unavailable)] == ['big', 'big']
  other = loaded('cheddar', digest='0123456789abcdef' + '1' * 48)
  assert [r[-1] for r in rows(lambda stamp: False, lambda stamp: loaded() if stamp < 12_000_000_000 else other)] == [COMMA, 'small']
  assert [r[-1] for r in rows(lambda stamp: stamp >= 12_000_000_000, lambda stamp: loaded())] == [COMMA, None]
  assert [r[-1] for r in rows(None, lambda stamp: loaded())] == [None, None]  # no drivingModelData recorded
  outage = rows(lambda stamp: None if 4_000_000_000 <= stamp < 6_000_000_000 else False, lambda stamp: loaded())
  assert [r[-1] for r in outage] == [None, COMMA]
  assert [r[:7] for r in outage] == [r[:7] for r in rows(None)]  # physical checks survive a provenance gap
  assert [r[:7] for r in rows(None)] == [r[:7] for r in rows(lambda stamp: False, lambda stamp: loaded())]  # nothing else changes
  # The last receipt of a segment stays in effect into the next (checks at 1-9 s, then 11-19 s and 19-27 s of the next segment,
  # whose first receipt here comes at 16 s).
  def carried(first_segment):
    return [r[-1] for r in rows(lambda stamp: False, lambda stamp: loaded() if stamp >= 16_000_000_000 or first_segment and stamp < 10_000_000_000
                                else None, samples=(900, 2000))]
  assert carried(True) == [COMMA, COMMA, COMMA] and carried(False) == ['small', 'small', COMMA]


@pytest.mark.parametrize('partial', [False, True])
def test_whole_drive_readers_pass_plans_and_receipts_through_without_changing_the_receipt(tmp_path, partial):
  from openpilot.starpilot.flm.offroad_partial import partial_inventory, walk_partial_route
  from openpilot.starpilot.flm.offroad_route import route_inventory, walk_completed_route
  from openpilot.starpilot.flm.tests.test_offroad_fault_isolation import recording

  def read(root, extra):
    name, path, raw = recording(root, 8, closed=not partial)
    messages = bz2.decompress(raw)
    if partial:
      closing = log.Event.new_message(logMonoTime=1_500_000_000, valid=True)
      closing.init('sentinel').type = 'endOfSegment'
      messages += closing.to_bytes()
    for stamp in extra:  # outside every other recorded service, on both sides
      messages += log.Event.new_message(logMonoTime=stamp, valid=True, drivingModelData={'big': True}).to_bytes()
      messages += log.Event.new_message(logMonoTime=stamp, valid=True, logMessage=loaded()).to_bytes()
    path.write_bytes(bz2.compress(messages))
    kinds = []
    def consume(number, events):
      kinds.extend(event.which() for event in events)
    if partial:
      receipt = walk_partial_route(root, partial_inventory(root, name, permitted=lambda: True), permitted=lambda: True, consume=consume)
    else:
      receipt = walk_completed_route(root, route_inventory(root)['routes'][0], permitted=lambda: True, consume=consume)
    return receipt, kinds

  plain, kinds = read(tmp_path / 'plain', ())
  receipt, planned = read(tmp_path / 'planned', (900_000_000, 1_700_000_000))
  assert 'drivingModelData' not in kinds and 'logMessage' not in kinds
  assert planned.count('drivingModelData') == planned.count('logMessage') == 2
  assert (receipt.original_start_ns, receipt.original_end_ns) == (plain.original_start_ns, plain.original_end_ns) == (1_000_000_000, 1_500_000_000)


def test_parked_report_shows_the_comparison_and_still_reads_counts_saved_by_the_paired_comparison(tmp_path):
  from openpilot.starpilot.flm.offroad_daemon import StatusReport
  from openpilot.starpilot.flm.sonata_chatter import add_counts
  from openpilot.starpilot.flm.tests.test_sonata_chatter import segment

  def details(trial):
    counts = {}
    add_counts(counts, *segment(70.))
    report = StatusReport(path=tmp_path / 'review.json')
    report.set({'status': 'accepted_after_drive', 'reason': 'independent_actual_tracking_improved', 'completed_route': 'example',
                'analysis_counts': {**counts, **trial}})
    report.publish()
    return json.loads(report.path.read_bytes())['current']['details']

  fields = ('before_checks', 'before_flags', 'after_checks', 'after_flags', 'before_minutes', 'after_minutes', 'verdict')
  new = details({f'wheel_trial_{k}': v for k, v in zip(fields, (120, 6, 2, 2, 12, 2, WITHIN_DRIVE_SPREAD), strict=True)})
  assert new['Wheel chatter trial comparison'] == [120, 6, 2, 2, 12, 2, WITHIN_DRIVE_SPREAD] and 'Wheel chatter trial' not in new
  # Too few minutes to compare (for example a model switch) is reported too.
  none = details({f'wheel_trial_{k}': 0 for k in fields})
  assert none['Wheel chatter trial comparison'] == [0] * 7 and 'Wheel chatter trial' not in none
  old = details({'wheel_trial_pairs': 12, 'wheel_trial_before': 0, 'wheel_trial_after': 9})
  assert old['Wheel chatter trial'] == [12, 0, 9] and 'Wheel chatter trial comparison' not in old
