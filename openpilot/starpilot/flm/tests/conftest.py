import pytest


@pytest.fixture(autouse=True)
def conservative_auto_tune_rate(request, monkeypatch):
  """Upstream FLM tests specify StarPilot's original (conservative) Auto Learn rate.

  The device default is Fast Auto Tune; tests marked `fast_auto_tune` run with it instead.
  """
  from openpilot.starpilot.flm import fast_tune
  monkeypatch.setenv('FAST_AUTO_TUNE', '1' if request.node.get_closest_marker('fast_auto_tune') else '0')
  fast_tune.invalidate()
  yield
  fast_tune.invalidate()


def pytest_configure(config):
  config.addinivalue_line('markers', 'fast_auto_tune: run with the Fast Auto Tune policy (device default)')
