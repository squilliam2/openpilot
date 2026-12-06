"""What the manager does to the params folder on every start (system/manager/manager.py, manager_init).

Params.clear_all() is the native cleanup: it deletes each params file the compiled key table does not list, plus the
listed keys carrying the given flag. Then every absent key with a default gets its default.
"""
import os

from openpilot.common.params import ParamKeyFlag

FLAGS = (ParamKeyFlag.CLEAR_ON_MANAGER_START, ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION,
         ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_IGNITION_ON)


def manager_start(params) -> None:
  for flag in FLAGS:
    params.clear_all(flag)
  for key in params.all_keys():
    default = params.get_default_value(key)
    if default is not None and not os.path.lexists(params.get_param_path(key)):
      params.put(key, default, block=True)
