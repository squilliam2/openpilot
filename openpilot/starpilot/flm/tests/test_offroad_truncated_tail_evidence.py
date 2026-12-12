"""A drive whose final log was cut off: its readable records count, and its intact sections join the evidence history."""
from dataclasses import replace
import tempfile
from pathlib import Path

import pytest
import zstandard as zstd

from openpilot.cereal import log
from openpilot.starpilot.flm.log_decode import LogDecodeError, TruncatedLogFrame, decode_full_rlog_segment, decode_truncated_rlog_tail
from openpilot.starpilot.flm.offroad_route import RETAIN, PartialRouteReceipt
from openpilot.starpilot.flm.tests.test_offroad_backend import values
from openpilot.starpilot.flm.tests import test_offroad_coordinate_policy as fixtures
from openpilot.starpilot.flm.tests import test_offroad_fault_isolation as fault_isolation

ALL = frozenset(RETAIN | {'initData', 'sentinel', 'clocks', 'carParams'})


def records(complete):
  messages = [event.as_builder().to_bytes() for event in log.Event.read_multiple_bytes(zstd.ZstdDecompressor().decompress(complete))]
  ends, total = [], 0
  for message in messages:
    total += len(message)
    ends.append(total)
  return b''.join(messages), ends


def cut_off(body, length):
  """What a logger leaves when power is lost: flushed blocks, no frame footer."""
  encoder = zstd.ZstdCompressor().compressobj()
  return encoder.compress(body[:length]) + encoder.flush(zstd.COMPRESSOBJ_FLUSH_BLOCK)


def kinds(events):
  return [(event.which(), int(event.logMonoTime)) for event in events]


@pytest.fixture
def recording():
  with tempfile.TemporaryDirectory() as directory:
    _, _, complete = fault_isolation.TestPartialDriveReview().segment(Path(directory), 18, 3, ending='endOfRoute')
    yield records(complete)


class TestReadUpToTheBreak:
  def test_complete_records_before_a_mid_record_break_are_read_and_the_broken_record_is_dropped(self, recording):
    body, ends = recording
    keep = len(ends) * 2 // 3
    cut = ends[keep - 1] + (ends[keep] - ends[keep - 1]) // 2  # the break lands inside record number `keep`
    raw = cut_off(body, cut)
    with pytest.raises(TruncatedLogFrame):
      decode_full_rlog_segment(raw, 'zst', cancelled=lambda: False, retain=ALL)
    salvaged = decode_truncated_rlog_tail(raw, 'zst', cancelled=lambda: False, retain=ALL)
    whole_records = decode_full_rlog_segment(zstd.ZstdCompressor().compress(body[:ends[keep - 1]]), 'zst', cancelled=lambda: False, retain=ALL)
    assert len(salvaged) == keep
    assert kinds(salvaged) == kinds(whole_records)

  def test_a_break_exactly_between_records_keeps_every_record(self, recording):
    body, ends = recording
    raw = cut_off(body, ends[-1])
    assert len(decode_truncated_rlog_tail(raw, 'zst', cancelled=lambda: False, retain=ALL)) == len(ends)

  def test_a_complete_or_unrelated_log_is_not_a_cut_off_tail(self, recording):
    body, _ = recording
    with pytest.raises(LogDecodeError, match='not truncated'):
      decode_truncated_rlog_tail(zstd.ZstdCompressor().compress(body), 'zst', cancelled=lambda: False, retain=ALL)
    with pytest.raises(LogDecodeError):
      decode_truncated_rlog_tail(b'not a zstd frame', 'zst', cancelled=lambda: False, retain=ALL)
    with pytest.raises(LogDecodeError, match='only a zstd'):
      decode_truncated_rlog_tail(b'', 'bz2', cancelled=lambda: False, retain=ALL)

  def test_a_malformed_record_before_the_break_rejects_the_whole_tail(self, recording):
    body, ends = recording
    # A valid frame header that claims one segment of 4 words, followed by bytes that are not a Cereal Event.
    junk = (0).to_bytes(4, 'little') + (4).to_bytes(4, 'little') + b'\xff' * 32
    raw = cut_off(body[:ends[3]] + junk + body[ends[3]:], ends[-1] // 2)
    with pytest.raises(LogDecodeError):
      decode_truncated_rlog_tail(raw, 'zst', cancelled=lambda: False, retain=ALL)

  def test_nothing_complete_before_the_break_is_not_a_readable_tail(self, recording):
    body, ends = recording
    with pytest.raises(LogDecodeError, match='no complete record'):
      decode_truncated_rlog_tail(cut_off(body, ends[0] - 1), 'zst', cancelled=lambda: False, retain=ALL)


def record(root, tail_fraction, sections=3):
  maker = fault_isolation.TestPartialDriveReview()
  route_id, _, _ = maker.segment(root, 18, 0)
  for number in range(1, sections - 1):
    maker.segment(root, 18, number)
  _, tail, complete = maker.segment(root, 18, sections - 1, ending='endOfRoute')
  # A real log records the wall clock throughout the drive; this recording only does so at its end,
  # so add one wall-clock record at 80% of the section (before the break).
  events = list(log.Event.read_multiple_bytes(zstd.ZstdDecompressor().decompress(complete)))
  clock = next(event for event in events if event.which() == 'clocks').as_builder()
  position = int(len(events) * .8)
  clock.logMonoTime = int(events[position - 1].logMonoTime)
  messages = [event.as_builder().to_bytes() for event in events]
  messages.insert(position, clock.to_bytes())
  ends = [sum(map(len, messages[:n + 1])) for n in range(len(messages))]
  length = ends[int(len(ends) * tail_fraction)] - 3  # the break lands inside a record
  tail.write_bytes(cut_off(b''.join(messages), length))
  return route_id, tail


def drive(root, tail_fraction):
  from openpilot.starpilot.flm.offroad_partial import partial_inventory, walk_partial_route

  route_id, _ = record(root, tail_fraction)
  inventory = partial_inventory(root, route_id, permitted=lambda: True)
  consumed = []
  receipt = walk_partial_route(root, inventory, permitted=lambda: True, consume=lambda number, events: consumed.append((number, len(events))))
  return receipt, inventory, consumed


class TestCutOffFinalSection:
  def test_the_readable_part_of_the_final_section_is_reviewed(self, tmp_path):
    receipt, _, consumed = drive(tmp_path, .9)
    assert receipt.truncated_tail
    assert receipt.decoded_segments == (0, 1, 2)
    assert [number for number, _ in consumed] == [0, 1, 2]
    assert consumed[2][1] < consumed[1][1]  # only the records before the break
    assert receipt.omitted_segments == ((2, 'Final log cut off. Complete records before the break were read.'),)
    assert receipt.completed_wall_ns == 0 and receipt.last_intact_wall_ns > 0

  def test_too_little_before_the_break_leaves_the_section_out_as_before(self, tmp_path):
    receipt, _, consumed = drive(tmp_path, .02)
    assert receipt.truncated_tail
    assert receipt.decoded_segments == (0, 1)
    assert [number for number, _ in consumed] == [0, 1]
    assert receipt.omitted_segments[0][0] == 2 and 'zstd' in receipt.omitted_segments[0][1]

  def test_checks_reread_the_salvaged_section_the_same_way(self, tmp_path):
    from openpilot.starpilot.flm.offroad_route import decode_receipt_segment, salvaged_tail

    receipt, inventory, consumed = drive(tmp_path, .9)
    assert salvaged_tail(receipt, 2) and not salvaged_tail(receipt, 1)
    raw = (tmp_path / inventory['segments'][2]['segmentName'] / 'rlog.zst').read_bytes()
    events = decode_receipt_segment(receipt, 2, raw, 'zst', cancelled=lambda: False, retain=RETAIN)
    assert len(events) == consumed[2][1]
    with pytest.raises(TruncatedLogFrame):
      decode_receipt_segment(replace(receipt, truncated_tail=False), 2, raw, 'zst', cancelled=lambda: False, retain=RETAIN)

  def test_stored_history_rechecks_the_salvaged_section_against_the_original_bytes(self, tmp_path):
    from openpilot.starpilot.flm.offroad_history import _verify_partial_history_source

    receipt, inventory, _ = drive(tmp_path, .9)
    _verify_partial_history_source(tmp_path, {'inventory': inventory}, receipt, lambda: True, {1, 2})
    tail = tmp_path / inventory['segments'][2]['segmentName'] / 'rlog.zst'
    tail.write_bytes(tail.read_bytes()[:-1] + bytes([tail.read_bytes()[-1] ^ 1]))
    with pytest.raises(ValueError, match='changed'):
      _verify_partial_history_source(tmp_path, {'inventory': inventory}, receipt, lambda: True, {2})

  def test_the_worker_gives_a_cut_off_drive_the_evidence_history(self, tmp_path):
    from unittest.mock import patch
    from openpilot.starpilot.flm import offroad_partial

    route_id, _ = record(tmp_path / 'logs', .9, sections=2)
    _, worker = fault_isolation.TestRouteFaultIsolation().setup_worker(str(tmp_path), route_id)
    calls = []
    original = offroad_partial.analyze_partial

    def analyze(*args, **kwargs):
      calls.append(kwargs)
      return original(*args, **kwargs)

    with patch.object(offroad_partial, 'analyze_partial', analyze):
      result = worker.run_once()
    assert result['partial_drive'] and result['truncated_tail'] and result['partial_segments'] == [2, 2]
    assert calls and calls[0]['evidence_bank'] is worker.evidence_bank and callable(calls[0]['history_identity'])


def partial_drive(number, *, truncated_tail=True, decoded=(0, 1)):
  collected, inventory = fixtures.TestCrossDriveEvidence.inputs(number)
  r = collected.receipt
  receipt = PartialRouteReceipt(r.route_id, r.source_sha256, r.segments, r.cp_sha256, r.original_start_ns, r.original_end_ns, 0,
                                r.original_controller_contexts, decoded, ((1, 'Final log cut off. Complete records before the break were read.'),),
                                number * 10_000_000_000, truncated_tail)
  return replace(collected, receipt=receipt), inventory


class TestCutOffDrivesShareEvidence:
  def test_a_cut_off_drive_is_added_to_and_pooled_from_the_evidence_history(self, tmp_path):
    from openpilot.starpilot.flm.offroad_history import EvidenceBank, combine

    bank = EvidenceBank(tmp_path)
    for number in (1, 2):
      collected, inventory = partial_drive(number)
      history = bank.retain(collected, inventory, 'same-settings', permitted=lambda: True)
    complete, complete_inventory = fixtures.TestCrossDriveEvidence.inputs(3)
    history = bank.retain(complete, complete_inventory, 'same-settings', permitted=lambda: True)
    assert [row['receipt']['route_id'] for row in history] == [f'{n:08x}--aaaaaaaaaa' for n in (1, 2, 3)]
    assert [row.get('partial_tail', False) for row in history] == [True, True, False]
    pooled, sources, order = combine(complete, complete_inventory, history)
    assert set(sources) == {f'{n:08x}--aaaaaaaaaa' for n in (1, 2, 3)}
    assert type(sources['00000001--aaaaaaaaaa'].receipt) is PartialRouteReceipt
    assert order['00000001--aaaaaaaaaa'] == 10_000_000_000 < order['00000002--aaaaaaaaaa'] < order['00000003--aaaaaaaaaa']
    assert sum(map(len, pooled.windows.values())) == 6

  def test_a_cut_off_drive_is_reviewed_with_the_history(self, tmp_path):
    from openpilot.starpilot.flm.offroad_history import EvidenceBank
    from openpilot.starpilot.flm.offroad_processor import _assess_inputs, pool_history

    bank = EvidenceBank(tmp_path)
    for number in (1, 2):
      collected, inventory = fixtures.TestCrossDriveEvidence.inputs(number)
      bank.retain(collected, inventory, 'same-settings', permitted=lambda: True)
    collected, inventory = partial_drive(3)
    single = _assess_inputs(inventory, collected, values(), permitted=lambda: True)
    assert single.counts.get('evidence_drives', 0) == 0
    pooled = pool_history(inventory, collected, single, values(), bank, lambda cp: 'same-settings', root=None, permitted=lambda: True)
    assert pooled.counts['evidence_drives'] == 3
    assert pooled.single_drive is single
    assert len(bank.read('same-settings')) == 3

  def test_other_partial_reviews_and_windows_outside_intact_sections_stay_out(self, tmp_path):
    from openpilot.starpilot.flm.offroad_history import EvidenceBank

    bank = EvidenceBank(tmp_path)
    collected, inventory = partial_drive(1, truncated_tail=False)
    with pytest.raises(ValueError, match='Partial reviews'):
      bank.retain(collected, inventory, 'same-settings', permitted=lambda: True)
    collected, inventory = partial_drive(1, decoded=(0,))
    with pytest.raises(ValueError, match='intact sections'):
      bank.retain(collected, inventory, 'same-settings', permitted=lambda: True)
    assert bank.revision() is None

  def test_a_stored_cut_off_drive_read_again_whole_replaces_its_entry_but_changed_recordings_are_refused(self, tmp_path):
    from openpilot.starpilot.flm.offroad_history import EvidenceBank

    bank = EvidenceBank(tmp_path)
    collected, inventory = partial_drive(1)
    tail = collected.receipt.segments[1]
    collected = replace(collected, receipt=replace(collected.receipt, segments=(collected.receipt.segments[0], (tail[0], 'c' * 64, 1)),
                                                   source_sha256='d' * 64))
    bank.retain(collected, inventory, 'same-settings', permitted=lambda: True)
    whole, whole_inventory = fixtures.TestCrossDriveEvidence.inputs(1)
    history = bank.retain(whole, whole_inventory, 'same-settings', permitted=lambda: True)
    assert len(history) == 1 and 'partial_tail' not in history[0]
    changed = replace(collected, receipt=replace(collected.receipt, segments=(('x', 'e' * 64, 1), collected.receipt.segments[1]),
                                                 source_sha256='f' * 64))
    with pytest.raises(ValueError, match='changed'):
      bank.retain(changed, inventory, 'same-settings', permitted=lambda: True)
