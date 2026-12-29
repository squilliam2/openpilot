"""The temporary review during a new fit is useful only for the selected steering setup."""
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import pytest

from openpilot.starpilot.flm import offroad_runtime
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, context
from openpilot.starpilot.flm.offroad_daemon import StatusReport
from openpilot.starpilot.flm.offroad_findings import ZERO
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.review_display import VEHICLE
from openpilot.starpilot.flm.review_settings import review_settings
from openpilot.starpilot.flm.tests.test_failed_review import fault
from openpilot.starpilot.flm.tests.test_historical_reviews import assess, checkpoint
from openpilot.starpilot.flm.tests.test_overall_review import review  # noqa: F401
from openpilot.starpilot.flm.tests.test_sonata_recovered_scope import hybrid  # noqa: F401
from openpilot.starpilot.flm.training_report import read_report
from openpilot.starpilot.lateral.controller_selection import ControllerMode, replace_mode
from openpilot.starpilot.lateral.learning_preferences import KEY as CHOICE, replace_preference
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, FieldChoice, PlatformProfile, serialize_document
from openpilot.starpilot.schema_cache import put_cache


@pytest.fixture
def parked(hybrid, review):  # noqa: F811
  cp, params = hybrid
  params.put_bool('IsOffroad', True, block=True)
  Path(params.get_param_path(CHOICE)).write_bytes(replace_preference(None, cp, True))
  put_cache(params, 'CarParamsPersistent', cp)
  review.origin = offroad_runtime.current_scope(cp, params)
  review.cp, review.parked = cp, params
  return review


def drive(f, n=1, names=ROUTE_NAMES[:26], *, old=False, partial=False, accepted=None):
  scope = replace(f.origin, controller_revision='old:sonata-03d2755007de50cc') if old else f.origin
  result = assess(f, n, scope.controller_revision, names, partial=partial)
  data = f.cache.get(result['assessment_sha256'])
  data['assessment'].update(current_scope=scope.document(), review_settings_sha256=review_settings(f.cp, f.parked))
  route = data['assessment']['route']
  route.update(cp_sha256=scope.cp_sha256, original_start_ns=1, original_end_ns=1001)
  if partial:
    route['truncated_tail'] = result['truncated_tail'] = True
    result.update(partial_segments=[1, 2], omitted_segments=[[1, 'truncated']])
  result.update(assessment_sha256=f.cache.put(data), review_values=ZERO, manual_locked_parameters=[], accepted_at_ns=accepted or {})
  return checkpoint(f, result)


def restore(f):
  status = StatusReport(path=Path(f.directory) / 'status.json', clock_ns=lambda: 10**9, params=f.parked)
  before = {p.name: p.stat().st_mtime_ns for p in f.cache.directory.iterdir()}
  status.restore(f.cache)
  status.analyzing({'reason': 'analyzing_last_completed_drive'})
  status.publish()
  assert before == {p.name: p.stat().st_mtime_ns for p in f.cache.directory.iterdir()}
  current = read_report(status.path, now_ns=10**9, expected_vehicle=VEHICLE)['current']
  assert current['status'] == 'fitting' and not current['application']['applied']
  assert len(current['details'].get('Recorded coordinate recommendations', ())) == len(status.previous.get('recommendations', ()))
  return status


@pytest.mark.parametrize('partial', [False, True])
def test_restart_keeps_current_checkpoints_across_out_of_order_refresh(parked, partial):
  f = parked
  drive(f, 8, old=True)
  assert not restore(f).previous
  result = drive(f, 7, partial=partial)
  with patch.object(offroad_runtime, 'current_scope', wraps=offroad_runtime.current_scope) as check:
    active = restore(f).previous
    assert check.call_count == 1
  assert len(active['recommendations']) == 26
  assert active['recommendation_assessments'] == result['recommendation_assessments']
  assert active['completed_route'] == result['completed_route']
  assert not (f.cache.directory / 'last-display.json').exists()


@pytest.mark.parametrize('change', ['settings', 'controller', 'disabled', 'reset', 'corrupt', 'concurrent'])
def test_matching_controller_name_cannot_borrow_another_setup(parked, change):
  f = parked
  drive(f)
  p = f.parked
  if change == 'settings':
    p.put_bool('TurnAssist', True, block=True)
  if change == 'controller':
    Path(p.get_param_path('LateralControllerSelection')).write_bytes(replace_mode(None, f.cp, ControllerMode.STANDARD))
  if change == 'disabled':
    p.put_bool('OpenpilotEnabledToggle', False, block=True)
  if change == 'reset':
    Path(p.get_param_path('AutoSteeringLearningReset')).write_bytes(b'1')
  if change == 'corrupt':
    Path(p.get_param_path('CarParamsPersistent')).write_bytes(b'{}')
  read = offroad_runtime.current_scope
  def selected(cp, params):
    scope = read(cp, params)
    if change == 'concurrent':
      p.put_bool('TurnAssist', True, block=True)
    return scope
  with patch.object(offroad_runtime, 'current_scope', side_effect=selected):
    assert not restore(f).previous


@pytest.mark.parametrize('old', [False, True])
def test_failure_after_eight_unreadable_drives_rechecks_display_copy(parked, old):
  f = parked
  drive(f, old=old)
  for n in range(2, 10):
    failure = fault(f, n)
  assert 'pending_review' in failure
  assert len(restore(f).previous.get('recommendations', ())) == (0 if old else 26)
  f.parked.put_bool('TurnAssist', True, block=True)
  status = restore(f)
  assert not status.previous
  status.set(failure)
  assert not status.current.get('recommendations')


def set_value(f, name, value, *, accepted):
  cp = f.cp
  basis = cp.lateralTuning.torque
  values = dict(ZERO) | {name: value}
  manual = ManualCoordinates(context(cp, 'sonata', recovered=True), tuple(values.items()), '',
                             (name,) if accepted else (), 'a' * 32 if accepted else '', ((name, 2_000_000_000),) if accepted else ()).validate()
  profile = PlatformProfile((basis.latAccelFactor, basis.latAccelOffset, basis.friction), FieldChoice(), FieldChoice(), manual_coordinates=manual)
  Path(f.parked.get_param_path(DOCUMENT_KEY)).write_bytes(serialize_document({VEHICLE: profile}))


@pytest.mark.parametrize('accepted', [False, True])
def test_one_edited_or_accepted_setting_does_not_consume_the_remaining_review(parked, accepted):
  f = parked
  result = drive(f)
  name = result['recommendations'][0]['parameter']
  set_value(f, name, 0. if accepted else .002, accepted=accepted)
  active = restore(f).previous
  assert active['recommendations'] == result['recommendations'][1:]
  assert active['recommendation_assessments'] == result['recommendation_assessments'][1:]
  assert active['recommendation_sources'] == result['recommendation_sources'][1:]
  assert f.cache.latest()['result']['recommendations'] == result['recommendations']


@pytest.mark.parametrize('source', ['prior_revision', 'wrong_basis', 'missing_settings'])
def test_named_law_alone_is_insufficient_for_the_temporary_display(parked, source):
  f = parked
  if source == 'prior_revision':
    f.origin = replace(f.origin, controller_revision='prior' + f.origin.controller_revision)
  if source == 'wrong_basis':
    f.origin = replace(f.origin, baseline_revision='a' * 64)
  with patch(__name__ + '.review_settings', return_value=None if source == 'missing_settings' else review_settings(f.cp, f.parked)):
    drive(f)
  assert not restore(f).previous


def test_newer_valid_finding_after_acceptance_survives_checkpoint_eviction(parked):
  f = parked
  name = 'ff_gain_left'
  set_value(f, name, 0., accepted=True)
  f.origin = offroad_runtime.current_scope(f.cp, f.parked)
  accepted = {name: 2_000_000_000}
  result = drive(f, 3, [name], accepted=accepted)
  assert result['recommendations'][0]['parameter'] == name
  for n in range(4, 12):
    fault(f, n)
  assert restore(f).previous['recommendations'] == result['recommendations']


def test_unchanged_recording_cannot_lend_a_newer_digest_an_earlier_review_epoch(parked):
  f = parked
  name = 'ff_gain_left'
  before = drive(f, 3, [name])
  set_value(f, name, 0., accepted=True)
  f.origin = offroad_runtime.current_scope(f.cp, f.parked)
  after = drive(f, 3, [name], accepted={name: 2_000_000_000})
  assert before['source_sha256'] == after['source_sha256'] and before['assessment_sha256'] != after['assessment_sha256']
  assert restore(f).previous['recommendations'] == after['recommendations']
  # Editing a second dial must not suppress the first dial's post-acceptance review.
  set_value(f, 'ff_gain_right', .002, accepted=False)
  assert restore(f).previous['recommendations'] == after['recommendations']


def test_startup_does_not_hold_decoded_windows_across_reads(parked):
  import weakref

  class Windows:
    pass

  drive(parked, 1)
  drive(parked, 2)
  read = parked.cache.get
  first = None

  def read_once(key):
    nonlocal first
    if first is not None:
      assert first() is None
    document = read(key)
    windows = document['assessment']['unused_windows'] = Windows()
    first = weakref.ref(windows)
    return document

  with patch.object(parked.cache, 'get', side_effect=read_once):
    assert len(restore(parked).previous['recommendations']) == 26


@pytest.mark.parametrize('state', ['accepted_after_drive', 'retained_after_drive', 'rolled_back', 'ready_for_next_drive'])
def test_a_new_automatic_map_only_retires_incompatible_dials(parked, state):
  from openpilot.starpilot.flm.offroad_store import KEY, remember

  f = parked
  left, right = 'ff_gain_left', 'ff_gain_right'
  result = drive(f, 3, [left, right])
  row = {'scope': f.origin.document(), 'values': dict(ZERO, ff_gain_left=.004), 'previous': ZERO, 'state': state,
         'route_sha256s': ['c' * 64], 'source_start_ns': 1, 'source_end_ns': 2, 'analysis_sha256': 'd' * 64,
         'completed_wall_ns': 4_000_000_000, 'sequence': 1}
  saved = remember(None, row)
  f.parked.put(KEY, saved, block=True)
  assert offroad_runtime.current_scope(f.cp, f.parked) == f.origin
  active = restore(f).previous
  expected = [left, right] if state == 'ready_for_next_drive' else [right]
  assert [r['parameter'] for r in active['recommendations']] == expected
  assert [r[0] for r in active['recommendation_assessments']] == expected
  assert f.cache.latest()['result']['recommendations'] == result['recommendations']
  assert Path(f.parked.get_param_path(KEY)).read_bytes() == saved
