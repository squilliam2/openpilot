"""Route history saved by the chat branch stays readable on besttest, archived and never applied."""
import json
from pathlib import Path

from openpilot.starpilot.flm.learned_lifecycle import decode, encode
from openpilot.starpilot.flm.offroad_store import NAMESPACE
from openpilot.starpilot.flm.sonata_archive import INACTIVE, route_count

FIXTURE = Path(__file__).parent / 'fixtures' / 'chat_route_history_starpilot.json'


def test_a_chat_row_for_another_controller_is_archived_not_fatal():
  raw = json.loads(FIXTURE.read_text())['AutomaticSteeringProfiles'].encode()
  saved = json.loads(raw)['routeSurfaces']
  assert {row['scope']['controller_mode'] for row in saved.values()} == {'starpilot'}
  doc = decode(raw)
  assert doc[NAMESPACE] == {} and doc[INACTIVE].keys() == saved.keys()
  assert route_count(doc) == len(saved)
  assert encode(doc) == raw  # kept byte for byte
