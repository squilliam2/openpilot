import pytest


@pytest.fixture(scope='session')
def toyota_host_peer(tmp_path_factory):
  from openpilot.starpilot.car.toyota.tests.test_toyota_cpp_transport import build_toyota_host_peer

  return build_toyota_host_peer(tmp_path_factory)
