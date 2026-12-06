"""Sonata Hybrid: controlsd ignores Highway Smoothing on the Sonata controller, so the row must not look editable."""
import tempfile

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.params import Params
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner


@pytest.fixture
def owner():
  with tempfile.TemporaryDirectory() as root:
    params = Params(root)
    cp = interfaces[HYUNDAI.HYUNDAI_SONATA_HYBRID].get_non_essential_params(HYUNDAI.HYUNDAI_SONATA_HYBRID)
    yield params, FeatureSettingsOwner(params, lambda group: True, vehicle_fingerprint=lambda: str(cp.carFingerprint),
                                       vehicle_params=lambda: cp)


def select(params, mode):
  params.put('LateralControllerSelection',
             {'vehicles': {'HYUNDAI_SONATA_HYBRID': {'brand': 'hyundai', 'mode': mode}}, 'version': 1}, block=True)


@pytest.mark.parametrize('mode', [None, 'sonata'])
def test_sonata_controller_row_is_not_editable_and_says_why(owner, mode):
  params, feature = owner
  if mode is not None:
    select(params, mode)   # None: the Sonata controller is the Sonata Hybrid's default
  row = feature._highway_smoothing_row(True)
  assert not row.available
  assert 'Sonata controller' in row.reason


@pytest.mark.parametrize('mode', ['starpilot', 'standard'])
def test_other_controllers_keep_the_setting(owner, mode):
  params, feature = owner
  select(params, mode)
  row = feature._highway_smoothing_row(True)
  assert row.available
  assert 'Sonata' not in row.reason
