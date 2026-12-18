from pathlib import Path
from unittest import mock
from unittest.mock import Mock
import tempfile
import unittest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.params import Params
from openpilot.starpilot.flm import fast_tune
from openpilot.starpilot.kept_settings import kept
from openpilot.starpilot.galaxy.settings import AuthorityContext, ContextSource, SettingsGateway, _projection
from openpilot.starpilot.galaxy.setting_descriptions import description
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import row_change


class TestFastAutoTuneRow(unittest.TestCase):
  def setUp(self):
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.params = Params(self.temp.name)
    self.cp = interfaces[HYUNDAI.HYUNDAI_SONATA_HYBRID].get_non_essential_params(HYUNDAI.HYUNDAI_SONATA_HYBRID)
    self.owner = FeatureSettingsOwner(self.params, lambda group: group == 'preferences',
                                      vehicle_fingerprint=lambda: str(self.cp.carFingerprint),
                                      vehicle_params=lambda: self.cp)
    patcher = mock.patch('openpilot.common.params.Params', return_value=self.params)
    patcher.start()
    self.addCleanup(patcher.stop)
    fast_tune.invalidate()
    self.addCleanup(fast_tune.invalidate)

  def row(self):
    state = self.owner.snapshot('torque', parked=False, system_long=False, lateral_context=False, metric=False)
    rows = [row for row in state.rows if row.key == 'FastAutoTune']
    self.assertEqual(len(rows), 1)
    return rows[0]

  def path(self):
    kept(self.params).ensure_folder()
    return Path(kept(self.params).get_param_path('FastAutoTune'))

  def test_default_on_and_runtime_fast(self):
    row = self.row()
    self.assertEqual((row.label, row.value, row.choices), ('Fast Auto Tune', 'On', ('Off', 'On')))
    self.assertTrue(row.available)
    self.assertIsNone(row.source)
    self.assertFalse(self.path().exists())
    self.assertTrue(fast_tune.rate().fast)
    self.assertEqual(fast_tune.rate().route_step, 0.04)

  def test_toggle_off_and_on_writes_file_and_runtime_follows(self):
    request = row_change(self.row())
    assert request is not None
    self.assertEqual(request.value, 'Off')
    self.assertTrue(self.owner.apply(request))
    self.assertEqual(self.path().read_bytes(), b'0')
    self.assertEqual(self.row().value, 'Off')
    self.assertEqual(fast_tune.rate(), fast_tune.NORMAL)
    request = row_change(self.row())
    assert request is not None
    self.assertEqual(request.value, 'On')
    self.assertTrue(self.owner.apply(request))
    self.assertEqual(self.path().read_bytes(), b'1')
    self.assertEqual(fast_tune.rate(), fast_tune.FAST)

  def test_off_survives_reboots(self):
    # Dec 5: a loose FastAutoTune params file is outside the native key table, so the manager's startup cleanup
    # deleted it at every boot and an Off choice came back On.
    from openpilot.starpilot.tests.manager_start import manager_start
    request = row_change(self.row())
    assert request is not None
    self.assertTrue(self.owner.apply(request))
    self.assertFalse(Path(self.params.get_param_path('FastAutoTune')).exists())  # never a loose params file
    for _ in range(3):
      manager_start(self.params)
      fast_tune.invalidate()
      self.assertEqual(self.path().read_bytes(), b'0')
      self.assertEqual(self.row().value, 'Off')
      self.assertEqual(fast_tune.rate(), fast_tune.NORMAL)

  def test_stale_request_rejected(self):
    request = row_change(self.row())
    assert request is not None
    self.path().write_bytes(b'0')
    self.assertFalse(self.owner.apply(request))
    self.assertEqual(self.path().read_bytes(), b'0')

  def test_galaxy_page_preview_and_confirm(self):
    context = Mock(spec=ContextSource, sample=lambda: AuthorityContext(False, self.cp, b'cp'))
    gateway = SettingsGateway(self.params, context, clock=lambda: 10)
    page = gateway.page('torque', 'session', b'generation')
    index = next(i for i, row in enumerate(page['rows']) if row['label'] == 'Fast Auto Tune')
    self.assertEqual(page['rows'][index]['value'], 'On')
    intent = gateway.preview(page['view'], index, 0, 'session', b'generation', value='Off')
    self.assertTrue(gateway.confirm(intent['intent'], 'session', b'generation'))
    self.assertEqual(self.path().read_bytes(), b'0')
    self.assertEqual(gateway.page('torque', 'session', b'generation')['rows'][index]['value'], 'Off')
    self.assertEqual(_projection(self.row())['reason'], description(self.row()))
    self.assertIn('4%', description(self.row()))


if __name__ == '__main__':
  unittest.main()
