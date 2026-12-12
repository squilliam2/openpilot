from pathlib import Path
from types import SimpleNamespace

import pytest
import zstandard as zstd

from openpilot.starpilot.flm import offroad_checks
from openpilot.starpilot.flm.offroad_partial import partial_inventory, walk_partial_route
from openpilot.starpilot.flm.offroad_worker import POLICY, assess_next_drive
from openpilot.starpilot.flm.tests.test_offroad_backend import scope, values
from openpilot.starpilot.flm.tests.test_offroad_fault_isolation import TestPartialDriveReview as RecordingMaker


def read_tail(root, *, fault='truncated', earlier_gap=True):
  maker = RecordingMaker()
  route_id, _, _ = maker.segment(root, 18, 0)
  if not earlier_gap:
    maker.segment(root, 18, 1)
  maker.segment(root, 18, 2)
  _, tail, full = maker.segment(root, 18, 3, ending='endOfRoute', fault=fault)
  if fault == 'truncated':
    encoder = zstd.ZstdCompressor().compressobj()
    tail.write_bytes(encoder.compress(zstd.ZstdDecompressor().decompress(full)) + encoder.flush(zstd.COMPRESSOBJ_FLUSH_BLOCK))
  elif fault == 'trailing':
    tail.write_bytes(full + full)
  inventory = partial_inventory(root, route_id, permitted=lambda: True)
  receipt = walk_partial_route(root, inventory, permitted=lambda: True, consume=lambda *_: None)
  return receipt, inventory


def test_native_checks_score_each_intact_segment_and_skip_missing_preroll_segment(tmp_path, monkeypatch):
  receipt, inventory = read_tail(tmp_path)
  # The cut-off final log (3) is read up to its break; the missing section (1) stays out.
  assert receipt.truncated_tail and receipt.decoded_segments == (0, 2, 3)
  assert [number for number, _ in receipt.omitted_segments] == [1, 3]
  assessment = SimpleNamespace(receipt=receipt, source_inventory=inventory, cp=object())
  windows = [
    dict(identity=wid, route=receipt.route_id, segment=segment, start_ns=number, end_ns=number + 1)
    for segment in (0, 2) for number in range(3) for wid in (f'{segment}:{number}',)
  ]
  roles = {name: {'windows': tuple(w['identity'] for w in windows if w['segment'] == segment)}
           for name, segment in (('training', 0), ('heldout', 2))}
  monkeypatch.setattr(offroad_checks, 'original_checkpoint', lambda *args: 0)
  monkeypatch.setattr(offroad_checks, 'check_candidate', lambda *args, **kwargs: {'qualified': True, 'changed_frames': 1})
  monkeypatch.setattr(offroad_checks, 'check_original_native', lambda *args, **kwargs: {'qualified': True, 'candidate_changed_emissions': 1})
  checked = offroad_checks.qualify(assessment, {'selected_original_windows': windows}, roles, values(), Path(tmp_path), permitted=lambda: True)
  assert checked['qualified']
  assert [row['window'] for row in checked['windows']] == [row['identity'] for row in windows]

  # A window in the cut-off final section (3) is re-read up to the break and scored like the others.
  tail_windows = windows + [dict(identity=f'3:{n}', route=receipt.route_id, segment=3, start_ns=n, end_ns=n + 1) for n in range(3)]
  tail_roles = dict(roles, heldout={'windows': roles['heldout']['windows'] + tuple(f'3:{n}' for n in range(3))})
  checked = offroad_checks.qualify(assessment, {'selected_original_windows': tail_windows}, tail_roles, values(), Path(tmp_path), permitted=lambda: True)
  assert checked['qualified'] and {row['window'] for row in checked['windows']} >= {'3:0', '3:1', '3:2'}

  windows[0]['segment'] = 1
  with pytest.raises(ValueError, match='intact sections'):
    offroad_checks.qualify(assessment, {'selected_original_windows': windows}, roles, values(), Path(tmp_path), permitted=lambda: True)


@pytest.mark.parametrize('fault', ['trailing', 'cereal', 'empty'])
def test_unverified_tail_does_not_enable_native_trials(tmp_path, fault):
  receipt, inventory = read_tail(tmp_path, fault=fault)
  assert receipt.decoded_segments == (0, 2)
  assert not receipt.truncated_tail
  assessment = SimpleNamespace(receipt=receipt, source_inventory=inventory)
  with pytest.raises(ValueError, match='Partial reviews'):
    offroad_checks._original_results(assessment, [], [], values(), tmp_path, permitted=lambda: True)


def test_inconclusive_truncated_followup_does_not_consume_a_trial_review(tmp_path):
  receipt, _ = read_tail(tmp_path)
  assessment = SimpleNamespace(receipt=receipt, quality_stop_markers=(), groups=())
  trial = {'kind': 'next_drive_trial', 'policy': POLICY, 'configured_after_route': '00000011--aaaaaaaaaa',
           'original_metadata': {}, 'values': values(), 'before': {'training': {}}}
  outcome = assess_next_drive(trial, assessment, scope())
  assert outcome['outcome'] == 'pending' and not outcome['counts_as_new_drive']
