"""A backed-up Sonata tune built from accepted findings restores after a software update (besttest).

Every update changes the steering source revision. A tune built from accepted findings has no compatibility
token and keeps loading on the device after an update, so its backup must restore too. A tune bound to one
controller revision (recovered from an Auto Learn setup) is still refused.
"""
import copy
from dataclasses import replace
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, baseline_settings, context, load, selected_manual
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.runtime_adapter_registry import digest
from openpilot.starpilot.flm.tests.test_combined_limit import OWNER_TUNE
from openpilot.starpilot.galaxy.flm_backup import BackupRefused
from openpilot.starpilot.galaxy.tests import test_flm_acceptance_combined_limit as combined  # module import: its tests run in their own file
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, FieldChoice, PlatformProfile, serialize_document

OLD = 'selected-steering-compatibility-v1:' + 'a' * 64
NEW = 'selected-steering-compatibility-v1:' + '9' * 64


class TestBackupAcrossUpdate(unittest.TestCase):
  def setUp(self):
    self.limit = combined.TestCombinedLimitAcceptance('test_sonata_saves_the_full_turn_in_and_unwind_findings')
    self.limit.setUp()
    self.addCleanup(self.limit.doCleanups)
    self.limit.select_sonata()
    self.fixture = self.limit.base.fixture
    self.cp, self.params = self.limit.base.cp, self.fixture.params
    self.patches = []
    self.build(OLD)

  def build(self, revision):
    """The device's steering source revision, as after a software update."""
    for active in self.patches:
      active.stop()
    self.fixture.scope = replace(self.fixture.scope, controller_revision=revision)
    compatible = {key: value for key, value in self.fixture.scope.document().items() if key not in ('persistent_source_epoch', 'reset_generation')}
    compatible['settings_sha256'] = baseline_settings(self.cp, self.params)
    self.compatible = compatible
    self.patches = [patch('openpilot.starpilot.galaxy.flm_backup.current_compatibility', return_value=compatible),
                    patch('openpilot.starpilot.flm.offroad_runtime.current_compatibility', return_value=compatible),
                    patch('openpilot.starpilot.galaxy.flm_backup.current_scope', return_value=self.fixture.scope),
                    patch('openpilot.starpilot.flm.runtime_adapter_registry.compatibility_for',
                          return_value={key: value for key, value in compatible.items() if key != 'settings_sha256'})]
    for active in self.patches:
      active.start()
      self.addCleanup(active.stop)

  def restore(self, backup, mode):
    preview = self.fixture.owner.preview(backup, mode, self.fixture.identity, authorized=lambda: True)
    return self.fixture.owner.confirm(preview['intent'], self.fixture.identity, authorized=lambda: True)

  def test_sonata_backup_confirmation_displays_physical_sides_without_changing_keys(self):
    for name in ('ff_gain_left', 'ff_gain_right'):
      self.limit.accept(name, OWNER_TUNE[name])
    backup = self.fixture.owner.export()
    original = copy.deepcopy(backup)
    Path(self.params.get_param_path(DOCUMENT_KEY)).unlink()
    for mode in ('manual', 'recovery'):
      owner = self.fixture.owner
      preview = owner.preview(backup, mode, self.fixture.identity, authorized=lambda: True)
      shown = {name: value for name, _, value in preview['changes']}
      self.assertEqual(shown['Ff gain right'], OWNER_TUNE['ff_gain_left'])
      self.assertEqual(shown['Ff gain left'], OWNER_TUNE['ff_gain_right'])
      self.assertIn('Auto Learn can adjust', preview['question'])
      changes = owner.pending[preview['intent']]['plan']['changes']
      self.assertIn(['ff_gain_left', 0, OWNER_TUNE['ff_gain_left']], changes)
      self.assertEqual(backup, original)

  def test_an_accepted_findings_tune_restores_exactly_after_an_update(self):
    self.limit.next_review()
    original_drive = self.limit.wall
    for name, value in OWNER_TUNE.items():
      if value:
        self.limit.accept(name, value)
    backup = self.fixture.owner.export()
    for mode in ('manual', 'recovery'):
      with self.subTest(mode=mode):
        Path(self.params.get_param_path(DOCUMENT_KEY)).unlink()  # Reset manual tune
        self.build(NEW)
        self.restore(backup, mode)
        effect, status = load(self.cp, 'sonata', self.params)
        self.assertEqual(status, 'configured')
        self.assertEqual(dict(effect.profile.values), OWNER_TUNE)
        self.assertEqual(effect.profile.compatibility, '')  # still portable, not bound to the new build
        self.assertEqual(dict(effect.profile.accepted_at_ns)['turn_in_boost_left'], original_drive)
        self.limit.next_review(completed=original_drive)
        before = self.limit.base.raw()
        with self.assertRaisesRegex(ValueError, 'Drive again'):
          self.limit.accept('turn_in_boost_left', .087)
        self.assertEqual(self.limit.base.raw(), before)
        self.limit.next_review()
        self.assertEqual(self.limit.accept('turn_in_boost_left', .087)['status'], 'saved')
        self.build(OLD)
    # A different vehicle is still refused.
    other = copy.deepcopy(backup)
    other['vehicle'] = 'HYUNDAI_SONATA'
    self.fixture.seal(other)
    with self.assertRaisesRegex(BackupRefused, 'different vehicle'):
      self.fixture.owner.preview(other, 'manual', self.fixture.identity, authorized=lambda: True)

  def test_it_also_restores_when_the_update_changed_the_car_parameters(self):
    for name, value in OWNER_TUNE.items():
      if value:
        self.limit.accept(name, value)
    backup = self.fixture.owner.export()
    Path(self.params.get_param_path(DOCUMENT_KEY)).unlink()
    self.build(NEW)
    changed = 'e' * 64
    with patch('openpilot.starpilot.galaxy.flm_backup.car_params_digest', return_value=changed), \
         patch('openpilot.starpilot.flm.runtime_adapter_registry.car_params_digest', return_value=changed):
      self.restore(backup, 'manual')
      effect, status = load(self.cp, 'sonata', self.params)
      self.assertEqual(status, 'configured')
      self.assertEqual(effect.profile.context[0], changed)  # rebound to the car's current parameters
      self.assertEqual(dict(effect.profile.values), OWNER_TUNE)
      # Auto Learn setups stay bound to the exact car parameters.
      with self.assertRaisesRegex(BackupRefused, 'different vehicle'):
        self.fixture.owner.preview(backup, 'learned', self.fixture.identity, authorized=lambda: True)

  def test_a_tune_bound_to_one_controller_revision_is_still_refused_after_an_update(self):
    tune = self.cp.lateralTuning.torque
    manual = ManualCoordinates(context(self.cp, 'sonata', recovered=True), tuple((name, OWNER_TUNE[name]) for name in ROUTE_NAMES),
                               digest(self.compatible)).validate()
    profile = PlatformProfile((float(tune.latAccelFactor), float(tune.latAccelOffset), float(tune.friction)), FieldChoice(), FieldChoice(),
                              manual_coordinates=manual)
    self.params.put(DOCUMENT_KEY, json.loads(serialize_document({str(self.cp.carFingerprint): profile})), block=True)
    self.assertEqual(selected_manual(self.cp, self.params).compatibility, digest(self.compatible))
    backup = self.fixture.owner.export()
    Path(self.params.get_param_path(DOCUMENT_KEY)).unlink()
    self.build(NEW)
    with self.assertRaisesRegex(BackupRefused, 'No saved setup matches the current steering implementation'):
      self.fixture.owner.preview(backup, 'recovery', self.fixture.identity, authorized=lambda: True)

  def branch_switch(self, *, epoch_only=False):
    from openpilot.starpilot.flm.sonata_archive import _GROUPS
    self.limit.build_left_side()
    backup = self.fixture.owner.export()
    self.build(NEW)
    path = Path(self.params.get_param_path(DOCUMENT_KEY))
    doc = json.loads(path.read_bytes())
    manual = doc['vehicles'][backup['vehicle']]['manualCoordinates']
    manual['acceptanceEpoch'] = 'e' * 32
    manual['values']['ff_gain_left'] = .11
    if not epoch_only:
      for group in _GROUPS:
        manual['values'].update(dict.fromkeys(group, 0.))
      self.assertEqual(len(manual['values']), 126)
      manual['values']['center_response_45_mph'] = .02
      manual['automatic'].append('center_response_45_mph')
    path.write_bytes(json.dumps(doc).encode())
    return backup, path

  def test_local_delay_profile_is_archivable_only_with_both_bounded_fields(self):
    from openpilot.starpilot.flm.sonata_archive import archived_names
    backup, path = self.branch_switch()
    doc = json.loads(path.read_bytes())
    values = doc['vehicles'][backup['vehicle']]['manualCoordinates']['values']
    values['sonata_delay_1_mph'] = .01
    with self.assertRaises(ValueError):
      archived_names(values)
    values['sonata_delay_5_mph'] = .11
    with self.assertRaises(ValueError):
      archived_names(values)
    values['sonata_delay_5_mph'] = -.01
    self.assertEqual(len(archived_names(values)), 128)
    path.write_bytes(json.dumps(doc).encode())
    before = path.read_bytes()
    preview = self.fixture.owner.preview(backup, 'recovery', self.fixture.identity, authorized=lambda: True)
    self.assertIn('archived', preview['question'])
    self.assertEqual(path.read_bytes(), before)

  def test_branch_switch_archives_exact_settings_and_preserves_full_history(self):
    from openpilot.starpilot.flm.learned_lifecycle import decode, encode
    from openpilot.starpilot.flm.offroad_cache import AssessmentCache, directory_for_params
    from openpilot.starpilot.flm.offroad_saved_history import SavedHistory
    from openpilot.starpilot.flm.offroad_store import KEY, NAMESPACE, startup_row, validate_rows, RouteStorage
    backup, path = self.branch_switch()
    original = path.read_bytes()
    values = dict.fromkeys(json.loads(original)['vehicles'][backup['vehicle']]['manualCoordinates']['values'], 0.)
    scopes = [replace(self.fixture.scope, controller_revision=OLD, reset_generation=str(i)) for i in range(8)]
    rows = {s.key(): dict(self.fixture.row, scope=s.document(), previous=values, values=dict(values, center_response_45_mph=.02))
            for s in scopes}
    with self.assertRaises(ValueError):
      validate_rows(rows)  # cannot be submitted as a qualified setup on this build
    raw = json.dumps({'version': 3, 'profiles': {}, 'fullSurfaces': {}, 'routeSurfaces': rows}).encode()
    self.assertGreater(len(raw), 32768)
    self.params.put(KEY, raw, block=True)
    self.assertFalse(decode(raw)[NAMESPACE])
    self.assertEqual(json.loads(encode(decode(raw))), json.loads(raw))
    self.assertIsNone(startup_row(self.params, scopes[0])[0])
    history = SavedHistory(self.params)
    history.preserve(raw)
    snapshots = history.read()
    preview = self.fixture.preview(backup, 'manual')
    self.assertIn('archived', preview['question'])
    self.assertEqual(path.read_bytes(), original)
    self.fixture.confirm(preview)
    self.assertEqual(selected_manual(self.cp, self.params).document(), json.loads(backup['recovery']['manualProfile']))
    self.assertEqual(self.fixture.stored(), raw)
    self.assertEqual(history.read(), snapshots)
    directory = directory_for_params(self.params)
    cache = AssessmentCache(directory.with_name(directory.name + '-backups'))
    records = [cache.get(p.stem) for p in cache.directory.glob('*.json')]
    self.assertTrue(any(r.get('manualDocument') == original.decode() and r.get('automaticDocument') == raw.decode() for r in records))
    self.assertEqual(self.fixture.owner.export()['learned'], {})
    trial = dict(self.fixture.row, scope=self.fixture.scope.document(), state='ready_for_next_drive')
    self.assertTrue(RouteStorage(self.params).save(trial, expected=raw, authorized=lambda: True))
    self.assertEqual(startup_row(self.params, self.fixture.scope)[0], trial)
    self.assertEqual(len(json.loads(self.fixture.stored())[NAMESPACE]), 8)
    self.assertIn(raw.decode(), history.read().values())

  def test_epoch_only_and_unchanged_shared_coordinates_still_allow_recovery(self):
    backup, path = self.branch_switch(epoch_only=True)
    doc = json.loads(path.read_bytes())
    doc['vehicles'][backup['vehicle']]['manualCoordinates']['values']['ff_gain_left'] = .17
    path.write_bytes(json.dumps(doc).encode())
    self.restore(backup, 'recovery')
    self.assertEqual(selected_manual(self.cp, self.params).document(), json.loads(backup['recovery']['manualProfile']))

  def test_branch_switch_never_overwrites_a_changed_or_unarchived_tune(self):
    from openpilot.starpilot.galaxy.settings import SettingsChanged
    backup, path = self.branch_switch()
    raw = path.read_bytes()
    preview = self.fixture.preview(backup, 'manual')
    path.write_bytes(raw + b' ')
    with self.assertRaises(SettingsChanged):
      self.fixture.confirm(preview)
    self.assertEqual(path.read_bytes(), raw + b' ')
    with patch('openpilot.starpilot.galaxy.flm_backup.AssessmentCache.get', return_value={}):
      with self.assertRaises(SettingsChanged):
        self.restore(backup, 'manual')
    self.assertEqual(path.read_bytes(), raw + b' ')
    doc = json.loads(raw)
    doc['vehicles'][backup['vehicle']]['manualCoordinates']['values']['unknown'] = .03
    path.write_bytes(json.dumps(doc).encode())
    with self.assertRaisesRegex(BackupRefused, 'unknown format'):
      self.restore(backup, 'manual')
    self.assertEqual(json.loads(path.read_bytes()), doc)


if __name__ == '__main__':
  unittest.main()
