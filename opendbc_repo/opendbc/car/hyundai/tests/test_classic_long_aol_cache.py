import warnings
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai import classic_long_aol as cla
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR


def params(identity=CAR.HYUNDAI_SONATA_HYBRID, *, marked=True, lda=True):
  fingerprint = gen_empty_fingerprint()
  if lda:
    fingerprint[0][0x391] = 8
  cp = CarInterface.get_params(identity, fingerprint, [], True, False, False)
  if marked and cp.openpilotLongitudinalControl and not cp.pcmCruise:
    cp.safetyConfigs[0].safetyParam = cla.aol_word(cp)
    cp.alternativeExperience = cla.AOL_EXPERIENCE
  return cp


def uncached(cp):
  return tuple(f(cp, marked_only=m) for f in (cla._qualified_uncached, cla._independent_buttons_qualified_uncached) for m in (False, True))


def cached(cp):
  return tuple(f(cp, marked_only=m) for f in (cla.qualified, cla.independent_buttons_qualified) for m in (False, True))


@pytest.fixture(autouse=True)
def clear_cache():
  cla._for_bytes.cache_clear()
  yield
  cla._for_bytes.cache_clear()


@pytest.mark.parametrize('identity', sorted(cla.CLASSIC_LONG_IDS | cla.REFRESH_LONG_IDS, key=str))
@pytest.mark.parametrize('marked', (False, True))
@pytest.mark.parametrize('lda', (False, True))
def test_cached_matches_original_for_every_classic_profile(identity, marked, lda):
  cp = params(identity, marked=marked, lda=lda)
  expected = uncached(cp)
  for _ in range(3):
    assert cached(cp) == expected
    assert cached(cp.as_reader()) == expected


def test_owner_profile_is_qualified_and_evaluated_once():
  cp = params()
  assert cla.independent_buttons_qualified(cp)
  before = cp.to_dict()
  with patch.object(cla, '_independent_buttons_qualified_uncached', wraps=cla._independent_buttons_qualified_uncached) as evaluate:
    for _ in range(50):
      assert cla.independent_buttons_qualified(cp)
      assert cla.independent_buttons_qualified(cp.as_reader())
    assert evaluate.call_count == 0  # already cached by the first call above
  cla._for_bytes.cache_clear()
  with patch.object(cla, '_independent_buttons_qualified_uncached', wraps=cla._independent_buttons_qualified_uncached) as evaluate:
    for _ in range(50):
      assert cla.independent_buttons_qualified(cp)
    assert evaluate.call_count == 1
  # The caller's builder is never serialized or changed.
  assert cp.to_dict() == before
  with warnings.catch_warnings():
    warnings.simplefilter("error", UserWarning)  # FastCapnp warns on a second serialization.
    cp.to_bytes()


def _mutate(cp, field):
  if field in ('passive', 'dashcamOnly', 'notCar', 'pcmCruise', 'openpilotLongitudinalControl', 'alphaLongitudinalAvailable'):
    setattr(cp, field, not getattr(cp, field))
  elif field == 'flags':
    cp.flags = int(cp.flags) ^ 1
  elif field == 'hasLdaFlag':
    from opendbc.car.hyundai.values import HyundaiFlags
    cp.flags = int(cp.flags) ^ int(HyundaiFlags.HAS_LDA_BUTTON)
  elif field == 'alternativeExperience':
    cp.alternativeExperience = 0 if cp.alternativeExperience else cla.AOL_EXPERIENCE
  elif field == 'safetyParam':
    cp.safetyConfigs[0].safetyParam ^= 1
  elif field == 'aolMarker':
    cp.safetyConfigs[0].safetyParam ^= cla.AOL_MARKER
  elif field == 'safetyModel':
    cp.safetyConfigs[0].safetyModel = 'noOutput'
  elif field == 'safetyConfigs':
    cp.safetyConfigs = [cp.safetyConfigs[0].as_reader(), cp.safetyConfigs[0].as_reader()]
  elif field == 'steerControlType':
    cp.steerControlType = 'angle'
  elif field == 'carFingerprint':
    cp.carFingerprint = CAR.HYUNDAI_SONATA
  elif field == 'brand':
    cp.brand = 'kia'
  elif field == 'mass':
    cp.mass += 1
  else:
    raise AssertionError(field)


FIELDS = ('passive', 'dashcamOnly', 'notCar', 'pcmCruise', 'openpilotLongitudinalControl', 'alphaLongitudinalAvailable', 'flags',
          'hasLdaFlag', 'alternativeExperience', 'safetyParam', 'aolMarker', 'safetyModel', 'safetyConfigs', 'steerControlType',
          'carFingerprint', 'brand', 'mass')


@pytest.mark.parametrize('field', FIELDS)
def test_any_change_on_the_same_builder_is_requalified(field):
  cp = params()
  assert cached(cp) == uncached(cp)
  assert cla.independent_buttons_qualified(cp)
  _mutate(cp, field)
  assert cached(cp) == uncached(cp)
  assert cached(cp.as_reader()) == uncached(cp)
  if field not in ('mass', 'carFingerprint'):
    # Every identity, mode or safety field the predicate reads must drop the qualification.
    assert not cla.independent_buttons_qualified(cp), field


def test_duck_typed_params_are_never_cached():
  cp = params()
  duck = SimpleNamespace(**{k: getattr(cp, k) for k in ('carFingerprint', 'openpilotLongitudinalControl', 'pcmCruise', 'brand', 'flags',
                                                        'passive', 'notCar', 'dashcamOnly', 'steerControlType',
                                                        'alphaLongitudinalAvailable', 'alternativeExperience')},
                         safetyConfigs=[SimpleNamespace(safetyModel=structs.CarParams.SafetyModel.hyundai,
                                                        safetyParam=int(cp.safetyConfigs[0].safetyParam))])
  with patch.object(cla, '_independent_buttons_qualified_uncached', wraps=cla._independent_buttons_qualified_uncached) as evaluate:
    for _ in range(3):
      assert cla.independent_buttons_qualified(duck) == cla._independent_buttons_qualified_uncached(duck)
    assert evaluate.call_count == 6
  assert cla._for_bytes.cache_info().currsize == 0
