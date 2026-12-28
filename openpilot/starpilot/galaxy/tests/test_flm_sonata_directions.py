"""Surface coordinate names are legacy policy signs. Only the visible direction changes."""
from types import SimpleNamespace
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.flm.canonical_surface_adapter import NAMES
from openpilot.starpilot.galaxy.flm_training_results import FlmTrainingResults
from openpilot.starpilot.galaxy.setting_descriptions import FLM_DESCRIPTIONS
from openpilot.starpilot.galaxy.settings import _projection
from openpilot.starpilot.galaxy.test_flm_training_results import ChoiceParams
from openpilot.starpilot.lateral.controller_selection import DOCUMENT_KEY, ControllerMode, replace_mode
from openpilot.starpilot.lateral.learning_preferences import KEY, replace_preference
from openpilot.starpilot.schema_cache import put_cache
from openpilot.starpilot.ui.torque_feature import TorqueFeature


def config(root, parked, mode, model=CAR.HYUNDAI_SONATA_HYBRID):
  cp = interfaces[model].get_non_essential_params(model)
  p = ChoiceParams(root)
  p.put('IsOffroad', b'1' if parked else b'0')
  p.put(KEY, replace_preference(None, cp, True))
  if parked:
    put_cache(p, 'CarParamsPersistent', cp)
  else:
    p.put('CarParams', cp.to_bytes())
  if mode is not None:
    p.put(DOCUMENT_KEY, replace_mode(None, cp, mode))
  return p, cp


@pytest.mark.parametrize('parked', [False, True])
@pytest.mark.parametrize('mode', [None, ControllerMode.SONATA, ControllerMode.STANDARD, ControllerMode.STARPILOT])
def test_directional_text_only(tmp_path, mode, parked):
  p, cp = config(tmp_path, parked, mode)
  before = {f.name: f.read_bytes() for f in tmp_path.iterdir()}
  sonata = mode in (None, ControllerMode.SONATA)
  pref = FlmTrainingResults(tmp_path / 'missing', params=p).snapshot()['preference']
  assert pref['valid'] and pref['controller'] == 'torque'
  assert pref.get('sonataController', False) is sonata
  owner = SimpleNamespace(params=p, authority=None, vehicle_fingerprint=cp.carFingerprint,
                          vehicle_params=lambda: cp, _capability=lambda: None, _readable=lambda k: True,
                          _raw=lambda k: before.get(k), _dependents=lambda *args: ())
  capability = (cp.carFingerprint, cp.brand, '', 'torque', '', 1., 0., .1)
  rows = TorqueFeature(owner).manual_rows(capability, True)
  assert len(rows) == len(NAMES)
  for name, row in zip(NAMES, rows, strict=True):
    shown = name
    if sonata and name.endswith(('_left', '_right')):
      shown = name.rsplit('_', 1)[0] + ('_right' if name.endswith('_left') else '_left')
    view = _projection(row)
    assert view['id'] == row.key == 'torque:surface:' + name and view['coordinate'] == name
    assert view['label'] == shown.replace('_', ' ').capitalize()
    assert view.get('displayCoordinate', name) == shown
    assert ('displayCoordinate' in view) == (name != shown)
    assert view['reason'].startswith(FLM_DESCRIPTIONS[shown])
    assert row.available and float(row.value) == 0.
  assert before == {f.name: f.read_bytes() for f in tmp_path.iterdir()}


def test_malformed_mode_is_not_a_direction_signal(tmp_path):
  p, _ = config(tmp_path, True, ControllerMode.SONATA)
  p.put(DOCUMENT_KEY, b'bad')
  assert 'sonataController' not in FlmTrainingResults(tmp_path / 'missing', params=p).preference()


def test_other_hyundai_unchanged(tmp_path):
  p, _ = config(tmp_path, True, ControllerMode.STARPILOT, CAR.HYUNDAI_IONIQ_6)
  assert 'sonataController' not in FlmTrainingResults(tmp_path / 'missing', params=p).preference()


def test_mode_change_does_not_set_direction_flag(tmp_path, monkeypatch):
  import openpilot.starpilot.saved_source as training
  p, cp = config(tmp_path, True, ControllerMode.SONATA)
  read = training.read_saved
  modes = iter((ControllerMode.SONATA, ControllerMode.STANDARD))

  def swapped(params, key, bound):
    if key == DOCUMENT_KEY:
      return replace_mode(None, cp, next(modes)), True
    return read(params, key, bound)

  monkeypatch.setattr(training, 'read_saved', swapped)
  assert 'sonataController' not in FlmTrainingResults(tmp_path / 'missing', params=p).preference()


@pytest.mark.parametrize('parked', [False, True])
def test_history_uses_recorded_controller(tmp_path, parked, monkeypatch):
  from openpilot.starpilot.galaxy import flm_saved_settings as saved
  p, cp = config(tmp_path, parked, ControllerMode.STANDARD)
  pref = FlmTrainingResults(tmp_path / 'missing', params=p).preference()
  assert 'sonataController' not in pref
  before = {f.name: f.read_bytes() for f in tmp_path.iterdir()}
  fingerprint = saved.car_params_digest(cp)
  values = {'ff_gain_left': .05, 'ff_gain_right': .09}
  data = {idx: {'scope': {'cp_sha256': fingerprint, 'controller_mode': mode},
               'completed_wall_ns': idx * 1_000_000, 'state': 'accepted', 'values': values.copy()}
          for idx, mode in enumerate(('starpilot', 'sonata'), 1)}
  monkeypatch.setattr(saved, 'decode', lambda _: {saved.NAMESPACE: data})
  profiles = saved.snapshot(p, pref)
  assert profiles['status'] == 'readable'
  old = {'state': 'accepted', 'values': [['ff_gain_left', .05], ['ff_gain_right', .09]]}
  assert profiles['profiles'] == [dict(old, completedAt=2, sonataController=True), dict(old, completedAt=1)]
  assert all(row['values'] == values for row in data.values())
  # Same values and timestamp do not imply the same physical sides across controllers.
  data[1]['completed_wall_ns'] = data[2]['completed_wall_ns']
  data[3] = data[1].copy()
  assert saved.snapshot(p, pref)['profiles'] == [dict(old, completedAt=2), dict(old, completedAt=2, sonataController=True)]
  assert before == {f.name: f.read_bytes() for f in tmp_path.iterdir()}


@pytest.mark.parametrize('stored', (ControllerMode.SONATA, ControllerMode.STANDARD, ControllerMode.STARPILOT))
@pytest.mark.parametrize('selected', (ControllerMode.SONATA, ControllerMode.STANDARD, ControllerMode.STARPILOT))
@pytest.mark.parametrize('accepted', [False, True])
def test_manual_values_keep_their_original_side_after_a_controller_change(tmp_path, stored, selected, accepted):
  from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, context
  from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
  from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY as TORQUE_KEY, FieldChoice, PlatformProfile, serialize_document

  params, cp = config(tmp_path, True, selected)
  tune = cp.lateralTuning.torque
  basis = (float(tune.latAccelFactor), float(tune.latAccelOffset), float(tune.friction))
  key = 'ff_gain_left'
  values = tuple((name, .004 if name == key else 0.) for name in (ROUTE_NAMES if accepted else NAMES))
  manual = ManualCoordinates(context(cp, stored, recovered=accepted), values, automatic=(key,) if accepted else None).validate()
  profile = PlatformProfile(basis, FieldChoice(), FieldChoice(), manual_coordinates=manual)
  params.put(TORQUE_KEY, serialize_document({str(cp.carFingerprint): profile}))
  before = {f.name: f.read_bytes() for f in tmp_path.iterdir()}
  owner = SimpleNamespace(params=params, authority=None, vehicle_fingerprint=cp.carFingerprint, vehicle_params=lambda: cp,
                          _capability=lambda: None, _readable=lambda k: True, _raw=lambda k: before.get(k), _dependents=lambda *args: ())
  capability = (cp.carFingerprint, cp.brand, '', 'torque', '', *basis)
  row = next(_projection(r) for r in TorqueFeature(owner).manual_rows(capability, True) if r.key == 'torque:surface:' + key)
  shown = 'ff_gain_right' if stored == ControllerMode.SONATA else key
  assert row['coordinate'] == key and row.get('displayCoordinate', key) == shown
  assert row['label'] == shown.replace('_', ' ').capitalize() and float(row['value']) == .4
  assert row['available'] == (stored == selected)
  assert before == {f.name: f.read_bytes() for f in tmp_path.iterdir()}


@pytest.mark.parametrize('parked', [False, True])
@pytest.mark.parametrize('mode', [ControllerMode.SONATA, ControllerMode.STANDARD])
def test_foreign_report_cannot_inherit_the_current_hybrid_labels_or_saved_state(tmp_path, parked, mode):
  from openpilot.starpilot.flm.offroad_store import KEY as SAVED
  from openpilot.starpilot.galaxy.test_flm_training_results import NOW, report, saved_route, write

  params, cp = config(tmp_path, parked, mode)
  params.put(SAVED, saved_route(cp))
  path = tmp_path / 'training.json'
  owner = FlmTrainingResults(path, clock=lambda: NOW, params=params)
  before = owner.snapshot()
  assert before['preference']['valid'] and before['savedHistory']['profiles']

  other = report()
  other['current']['details'] = {'Completed drive analyzed': 'other-car', 'Analysis decision': 'available_for_review',
                                 'Recorded steering observations': 810}
  write(path, other)
  files = {p.name: (p.read_bytes(), p.stat().st_mtime_ns) for p in tmp_path.iterdir()}
  assert owner.snapshot() == before
  assert {p.name: (p.read_bytes(), p.stat().st_mtime_ns) for p in tmp_path.iterdir()} == files

  other['vehicle'] = str(cp.carFingerprint)
  write(path, other)
  matching = owner.snapshot()
  assert matching['current']['details'] == other['current']['details'] and matching['history'] == other['history']
  assert matching['savedHistory'] == before['savedHistory']
  assert 'vehicle' not in matching and 'session' not in matching

  other['vehicle'] = ''
  other['current'].update(status='collecting', reason='waiting_for_completed_drive', application=None, details={})
  write(path, other)
  assert owner.snapshot()['current']['reason'] == 'waiting_for_completed_drive'
