import pytest


@pytest.fixture(scope='session')
def subaru_pandad_bridge(tmp_path_factory):
  from openpilot.starpilot.car.subaru.tests.native_fixture import build_subaru_pandad_bridge

  return build_subaru_pandad_bridge(tmp_path_factory)
