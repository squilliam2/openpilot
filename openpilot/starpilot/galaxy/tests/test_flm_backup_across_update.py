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

  def test_an_accepted_findings_tune_restores_exactly_after_an_update(self):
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


if __name__ == '__main__':
  unittest.main()
