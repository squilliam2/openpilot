"""Route history saved by the chat branch stays readable on besttest, archived and never applied."""
import json
from pathlib import Path

import pytest

from openpilot.starpilot.flm.learned_lifecycle import decode, encode
from openpilot.starpilot.flm.offroad_store import NAMESPACE
from openpilot.starpilot.flm.sonata_archive import INACTIVE, route_count, split_rows

FIXTURE = Path(__file__).parent / 'fixtures' / 'chat_route_history_starpilot.json'


def test_a_chat_row_for_another_controller_is_archived_not_fatal():
  raw = json.loads(FIXTURE.read_text())['AutomaticSteeringProfiles'].encode()
  saved = json.loads(raw)['routeSurfaces']
  assert {row['scope']['controller_mode'] for row in saved.values()} == {'starpilot'}
  doc = decode(raw)
  assert doc[NAMESPACE] == {} and doc[INACTIVE].keys() == saved.keys()
  assert route_count(doc) == len(saved)
  assert encode(doc) == raw  # kept byte for byte


def test_invalid_row_does_not_partially_archive_saved_history():
  doc = json.loads(json.loads(FIXTURE.read_text())['AutomaticSteeringProfiles'])
  doc[NAMESPACE]['invalid'] = {}
  before = json.dumps(doc)
  with pytest.raises(ValueError):
    split_rows(doc)
  assert json.dumps(doc) == before


@pytest.mark.parametrize('field', ['values', 'previous'])
def test_missing_half_of_archived_pair_is_invalid(field):
  doc = json.loads(json.loads(FIXTURE.read_text())['AutomaticSteeringProfiles'])
  row = next(iter(doc[NAMESPACE].values()))
  row[field] = None
  with pytest.raises(ValueError):
    split_rows(doc)
  assert INACTIVE not in doc
