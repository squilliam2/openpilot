"""Settings that must survive a reboot but have no key in the native Params table.

The manager calls Params.clear_all() on every start, and it deletes each file in the params folder that the
compiled key table does not list. This branch ships that table prebuilt (libparams_c.so), so it cannot gain keys,
and a setting saved as a loose file in the params folder is gone after every reboot. Dec 5: that is how the Sonata
torque-learner marker and the Fast Auto Tune switch were lost on each boot.

clear_all() leaves folders alone, so these settings live in one folder inside the params folder. They are kept
across reboots and still go away with the params folder itself (a settings reset or a fresh install).
"""
import os
from pathlib import Path

FOLDER = '.kept'


class KeptParams:
  """Stands in for Params in read_saved() and commit_exact(), which only ask for get_param_path()."""

  def __init__(self, params):
    self.params = params

  def folder(self) -> Path:
    # Asked by name, like any key: Params gives <params>/d/.kept, and stand-ins that only resolve keys work too.
    return Path(self.params.get_param_path(FOLDER))

  def get_param_path(self, key: str = '') -> str:
    return str(self.folder() / key) if key else str(self.folder())

  def lock_root(self) -> Path:
    """The folder that holds the native Params lock (.lock), the same one an ordinary key's write takes."""
    return self.folder().parent.parent

  def ensure_folder(self) -> None:
    self.folder().mkdir(mode=0o775, exist_ok=True)


def kept(params) -> KeptParams:
  return params if isinstance(params, KeptParams) else KeptParams(params)


def write_atomic(params, key: str, raw: bytes) -> None:
  store = kept(params)
  store.ensure_folder()
  path = store.get_param_path(key)
  temporary = path + '.tmp'
  with open(temporary, 'wb') as sink:
    sink.write(raw)
    sink.flush()
    os.fsync(sink.fileno())
  os.replace(temporary, path)
  directory = os.open(store.folder(), os.O_RDONLY)
  try:
    os.fsync(directory)
  finally:
    os.close(directory)


def remove(params, key: str) -> None:
  try:
    os.remove(kept(params).get_param_path(key))
  except FileNotFoundError:
    pass
