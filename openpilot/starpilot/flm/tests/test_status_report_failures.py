"""A skipped or failed recording writes no tune, so the published review keeps the saved state it was shown with."""
from pathlib import Path

import pytest

from openpilot.starpilot.flm.canonical_surface_adapter import NAMES
from openpilot.starpilot.flm.offroad_daemon import StatusReport
from openpilot.starpilot.flm.training_report import read_report

A, S = 'b' * 64, 'a' * 64
SAVED = dict.fromkeys(NAMES, 0.) | {'ff_gain_right': .0753}


def review():
  return {'status': 'collecting', 'reason': 'bounded_trial_configured_for_next_drive', 'completed_route': '00000032',
          'vehicle': 'HYUNDAI_SONATA_HYBRID', 'source_sha256': S, 'assessment_sha256': A, 'saved_adjustments': 1,
          'recommendations': [{'parameter': 'ff_gain_right', 'baseline': .0753, 'target': .0853, 'whole_windows': 23,
                               'reason': 'recorded_candidate_requires_automatic_checks'}],
          'recommendation_assessments': [['ff_gain_right', A, S]], 'configuration_state': 'ready_for_next_drive',
          'configured_values': SAVED, 'configuration_changed': True, 'qualification_summary': {'passed': 6, 'required': 6, 'refusals': []}}


@pytest.mark.parametrize('failure', [
  {'status': 'collecting', 'reason': 'skipped_unreadable_historical_drive', 'skipped_routes': [['00000035', 'unreadable']],
   'configuration_changed': False},
  {'status': 'unavailable', 'reason': 'Recorded drive could not be decoded', 'skipped_routes': [], 'configuration_changed': False},
])
def test_failed_recording_keeps_the_saved_next_drive_state(tmp_path: Path, failure):
  status = StatusReport(path=tmp_path / 'report.json', clock_ns=lambda: 10_000_000_000)
  status.set(review())
  status.publish()
  before = read_report(status.path, now_ns=10_000_000_000)['current']['details']
  status.set(failure)
  status.next_ns = 0
  status.publish()
  details = read_report(status.path, now_ns=10_000_000_000)['current']['details']
  assert details['Completed drive analyzed'] == '00000032'
  assert details['Recorded suggestion assessments'] == before['Recorded suggestion assessments']
  for key in ('Saved route configuration state', 'Full surface coordinates', 'Controller and encoder check windows'):
    assert details[key] == before[key], key
  assert details['Automatic configuration changed'] is False, 'the failure itself saved nothing'
  assert status.previous['assessment_sha256'] == A


def test_a_drive_that_fails_after_it_was_read_shows_the_review_as_an_earlier_drive(tmp_path: Path):
  # The worker's failure after reading a drive carries that drive's route but no assessment.
  status = StatusReport(path=tmp_path / 'report.json', clock_ns=lambda: 10_000_000_000)
  status.set(review())
  status.set({'status': 'unavailable', 'reason': 'Source or settings changed after fitting', 'completed_route': '00000039',
              'vehicle': 'HYUNDAI_SONATA_HYBRID', 'source_sha256': 'c' * 64, 'source_is_latest': True, 'skipped_routes': [],
              'configuration_changed': False})
  status.next_ns = 0
  status.publish()
  details = read_report(status.path, now_ns=10_000_000_000)['current']['details']
  assert details['Completed drive analyzed'] == '00000032'
  assert details['Earlier completed drive reviewed'] is True
  assert details['Latest completed recording reviewed'] == '00000039'
  assert details['Findings retained from earlier drive'] == '00000032'
  assert details['Original completed route hash'] == S, 'the failed drive never replaces the review it is shown beside'
  assert status.previous['assessment_sha256'] == A
