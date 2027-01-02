"""Galaxy global boolean preferences share saved Params and fresh authority."""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.starpilot import saved_document
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsChanged, SettingsGateway
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner


@pytest.fixture(params=[
  ("LeadApproachBuffer", "Approaching lead buffer", "Off"),
  ("FasterLeadTakeoff", "Faster Takeoffs", "Off"),
  ("ConvergeToSetSpeed", "Add Extra Boost", "On"),
  ("LowSpeedCruiseOnSet", "Low-Speed Cruise Start", "Off"),
  ("DisengageOnAccelerator", "Disengage on Accelerator Pedal", "Off"),
])
def setup(tmp_path, request):
  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  assert cp.openpilotLongitudinalControl and cp.pcmCruise
  key, label, default = request.param
  current = SimpleNamespace(parked=True, cp=cp, raw=b"current-honda-cp", key=key, label=label, default=default)
  context = SimpleNamespace(sample=lambda: AuthorityContext(current.parked, current.cp, current.raw))
  return params, current, SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)


def page_row(gateway, label, section=None):
  section = section or "profiles"
  page = gateway.page(section, "session", b"generation")
  index = next(index for index, row in enumerate(page["rows"]) if row["label"] == label)
  return page, index, page["rows"][index]


def test_galaxy_get_select_apply_without_cp_or_profile_health(setup):
  params, current, gateway = setup
  current.cp = None
  current.raw = None
  Path(params.get_param_path("LongitudinalPersonalityProfiles")).write_bytes(b"{invalid")
  Path(params.get_param_path("CustomPersonalities")).write_bytes(b"invalid")
  page, index, row = page_row(gateway, current.label)
  assert row["value"] == current.default and row["defaultValue"] == current.default
  assert row["available"] and row["choices"] == ["Off", "On"]
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  assert intent["proposed"] == "On"
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"1"
  page, index, row = page_row(gateway, current.label)
  assert row["value"] == "On"
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="Off")
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"0"
  assert not params.get_bool("OnroadCycleRequested")


@pytest.mark.parametrize("field,value", [("openpilotLongitudinalControl", False), ("passive", True),
                                          ("dashcamOnly", True), ("notCar", True), ("carFingerprint", "")])
def test_galaxy_saved_preference_remains_editable_with_unqualified_cp(setup, field, value):
  params, current, gateway = setup
  setattr(current.cp, field, value)
  page, index, row = page_row(gateway, current.label)
  assert row["available"]
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"1"


def test_galaxy_intent_rechecks_context_session_and_exact_saved_source(setup):
  params, current, gateway = setup
  path = Path(params.get_param_path(current.key))
  for revocation in ("context", "session", "source"):
    page, index, _ = page_row(gateway, current.label)
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
    if revocation == "context":
      current.raw = b"different-car-source"
      with pytest.raises(SettingsChanged):
        gateway.confirm(intent["intent"], "session", b"generation")
      current.raw = b"current-honda-cp"
    elif revocation == "session":
      with pytest.raises(SettingsChanged):
        gateway.confirm(intent["intent"], "session", b"generation", session_valid=lambda: False)
    else:
      path.write_bytes(b"0")
      assert not gateway.confirm(intent["intent"], "session", b"generation")
      path.unlink()
    assert not path.exists()


def test_saved_global_preference_remains_editable_onroad(setup):
  params, current, gateway = setup
  page, index, _ = page_row(gateway, current.label)
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  current.parked = False
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"1"


def test_native_parameter_changes_are_visible_in_galaxy(setup):
  params, current, gateway = setup
  for desired in (True, False):
    params.put_bool(current.key, desired, block=True)
    _, _, row = page_row(gateway, current.label)
    assert row["value"] == ("On" if desired else "Off")


def test_invalid_saved_preference_is_not_editable(setup):
  params, current, gateway = setup
  path = Path(params.get_param_path(current.key))
  path.write_bytes(b"invalid")
  page, index, row = page_row(gateway, current.label)
  assert not row["available"] and not row["choices"]
  with pytest.raises(SettingsChanged):
    gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  assert path.read_bytes() == b"invalid"


def test_session_rechecked_after_parameter_lock(setup):
  params, current, gateway = setup
  page, index, _ = page_row(gateway, current.label)
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  authorized = True
  acquire = saved_document.acquire_native_lock

  def revoke(fd):
    nonlocal authorized
    acquire(fd)
    authorized = False

  with patch.object(saved_document, "acquire_native_lock", side_effect=revoke):
    assert not gateway.confirm(intent["intent"], "session", b"generation", session_valid=lambda: authorized)
  assert not Path(params.get_param_path(current.key)).exists()


@pytest.mark.parametrize("galaxy", [False, True])
def test_accelerator_row_is_only_added_to_galaxy(tmp_path, galaxy):
  params = Params(str(tmp_path))
  owner = FeatureSettingsOwner(params, lambda _: True, vehicle_fingerprint=lambda: None, galaxy=lambda: galaxy)
  rows = owner.snapshot("profiles", parked=True, system_long=False, lateral_context=False, metric=False).rows
  assert any(row.key == "DisengageOnAccelerator" for row in rows) == galaxy


def test_galaxy_boost_slider_round_trip_and_planner_preference(tmp_path):
  from openpilot.starpilot.longitudinal.encouragement import BOOST_KEYS, BOOST_STRENGTH_KEYS, NudgePreferences

  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  context = SimpleNamespace(sample=lambda: AuthorityContext(True, cp, b"current-honda-cp"))
  gateway = SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)
  viewer = NudgePreferences(params)
  assert not viewer.sample(1_000_000_000)
  assert viewer.boost_scales == {"relaxed": 0., "standard": .5, "aggressive": 1., "traffic": 2.}
  params.put(BOOST_KEYS["standard"], 150., block=True)
  _, _, legacy = page_row(gateway, "End to End Boost Strength", "standard")
  assert float(legacy["value"]) == 75.0
  viewer.sample(2_000_000_000)
  assert viewer.boost_scales["standard"] == .75
  params.remove(BOOST_KEYS["standard"])
  for name, default, chosen in (("relaxed", 0, 100), ("standard", 50, 100), ("aggressive", 100, 100), ("traffic", 200, 100)):
    page, index, row = page_row(gateway, "End to End Boost Strength", name)
    assert (float(row["value"]), float(row["defaultValue"]), row["minimum"], row["maximum"], row["step"], row["unit"]) == (default, default, 0, 200, 5, "%")
    assert row["available"] and row["level"] == "advanced"
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value=str(chosen))
    assert gateway.confirm(intent["intent"], "session", b"generation")
    assert params.get(BOOST_STRENGTH_KEYS.get(name, BOOST_KEYS[name])) == chosen
  _, _, nudge = page_row(gateway, "Add Extra Boost")
  assert nudge["level"] == "simple" and nudge["value"] == nudge["defaultValue"] == "On"
  assert not viewer.sample(3_000_000_000)
  assert viewer.boost_scales == dict.fromkeys(BOOST_KEYS, 1.)
  for name, default in (("relaxed", 0), ("standard", 50), ("aggressive", 100)):
    params.put(BOOST_STRENGTH_KEYS[name], float(default), block=True)
  assert not viewer.sample(4_000_000_000)
  assert viewer.boost_scales == {"relaxed": 0., "standard": .5, "aggressive": 1., "traffic": 1.}
  Path(params.get_param_path(BOOST_STRENGTH_KEYS["relaxed"])).write_bytes(b"201")
  assert not viewer.sample(5_000_000_000)
  assert viewer.boost_scales["relaxed"] == 0.


def test_sonata_boost_help_follows_current_car_without_changing_settings(tmp_path):
  from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
  from opendbc.car.hyundai.values import CAR as HYUNDAI

  params = Params(str(tmp_path))
  current = SimpleNamespace(cp=HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_SONATA_HYBRID))
  current.cp.openpilotLongitudinalControl = True
  gateway = SettingsGateway(params, SimpleNamespace(
    sample=lambda: AuthorityContext(True, current.cp, str(current.cp.carFingerprint).encode())), clock=lambda: 10.)
  cases = (
    ("standard", "End to End Boost Strength", "usual return-to-speed ramp"),
    ("relaxed", "End to End Boost Strength", "Relaxed starts at 0%"),
    ("traffic", "End to End Boost Strength", "limits this setting to 100%"),
    (None, "Add Extra Boost", "arrow shows sustained extra help"),
    (None, "Faster Takeoffs", "low-speed limit on acceleration"),
  )
  initial = {}
  for section, label, text in cases:
    _, _, row = page_row(gateway, label, section)
    assert text in row["reason"]
    initial[section, label] = row
  current.cp = HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_SONATA)
  current.cp.openpilotLongitudinalControl = True
  for section, label, text in cases:
    _, _, row = page_row(gateway, label, section)
    assert text not in row["reason"]
    if section == "standard":
      assert "100% matches the Aggressive default" in row["reason"]
    for key in ("value", "defaultValue", "available", "choices", "step", "minimum", "maximum"):
      if label == "Add Extra Boost" and key == "value":
        assert initial[section, label][key] == "Off" and row[key] == "On"
      else:
        assert initial[section, label][key] == row[key]


def test_sonata_extra_boost_agrees_with_planner_when_not_yet_saved(tmp_path):
  from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
  from opendbc.car.hyundai.values import CAR as HYUNDAI
  from openpilot.starpilot.longitudinal.encouragement import KEY, NudgePreferences

  params = Params(str(tmp_path))
  cp = HyundaiInterface.get_non_essential_params(HYUNDAI.HYUNDAI_SONATA_HYBRID)
  cp.openpilotLongitudinalControl = True
  gateway = SettingsGateway(params, SimpleNamespace(
    sample=lambda: AuthorityContext(True, cp, str(cp.carFingerprint).encode())), clock=lambda: 10.)
  viewer = NudgePreferences(params)
  assert not viewer.sample(1_000_000_000)
  page, index, row = page_row(gateway, "Add Extra Boost")
  assert row["value"] == "Off"
  assert not Path(params.get_param_path(KEY)).exists()
  for tick, desired in enumerate(("On", "Off"), 2):
    action = gateway.preview(page["view"], index, 0, "session", b"generation", value=desired)
    assert gateway.confirm(action["intent"], "session", b"generation")
    page, index, row = page_row(gateway, "Add Extra Boost")
    assert row["value"] == desired
    assert viewer.sample(tick * 1_000_000_000) == (desired == "On")
