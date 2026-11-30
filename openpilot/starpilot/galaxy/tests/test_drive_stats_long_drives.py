"""Long drives: the analysis budget scales with length and a time-out never hides a drive."""
from types import SimpleNamespace

from openpilot.starpilot.galaxy import drive_analysis, drive_stats
from openpilot.starpilot.galaxy.drive_stats import DriveStatsOwner, retry_stopped


def test_budget_scales_with_drive_length():
  assert drive_analysis.analysis_budget_seconds(1) == drive_analysis.MIN_ROUTE_ANALYSIS_SECONDS
  assert drive_analysis.analysis_budget_seconds(300) == 300 * drive_analysis.SECONDS_PER_SEGMENT  # five-hour drive: one hour
  assert drive_analysis.analysis_budget_seconds(600) == 600 * drive_analysis.SECONDS_PER_SEGMENT  # ten hours: two hours
  assert drive_analysis.analysis_budget_seconds(10**6) == drive_analysis.MAX_ROUTE_ANALYSIS_SECONDS


def failure(reason, attempts, age):
  return {'reason': reason, 'attempts': attempts, 'firstAt': 0.0, 'retryAt': 0.0, 'signature': 's'}, age


def test_time_limited_drives_keep_retrying_regardless_of_age():
  late = drive_stats.MAX_RETRY_AGE_SECONDS * 10
  assert not retry_stopped(*failure(drive_analysis.TIME_LIMIT_REASON, 1, late))
  assert retry_stopped(*failure('Decode failed', 1, late))
  assert retry_stopped(*failure(drive_analysis.TIME_LIMIT_REASON, drive_stats.MAX_RETRY_ATTEMPTS, 1))
  assert retry_stopped(*failure(next(iter(drive_stats.SOURCE_LIMITATIONS)), 1, 1))


def test_repeated_time_outs_never_reach_the_attempt_cap():
  owner = SimpleNamespace(clock=lambda: 100.0)
  previous = None
  for _ in range(4 * drive_stats.MAX_RETRY_ATTEMPTS):
    previous = DriveStatsOwner._failure(owner, 'sig', previous, drive_analysis.TIME_LIMIT_REASON)
    assert previous['attempts'] < drive_stats.MAX_RETRY_ATTEMPTS
    assert not retry_stopped(previous, 100.0 + drive_stats.MAX_RETRY_AGE_SECONDS * 5)
  hard = None
  for _ in range(drive_stats.MAX_RETRY_ATTEMPTS):
    hard = DriveStatsOwner._failure(owner, 'sig', hard, 'Decode failed')
  assert retry_stopped(hard, 100.0)
