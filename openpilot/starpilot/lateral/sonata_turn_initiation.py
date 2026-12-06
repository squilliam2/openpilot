"""Sonata Hybrid: undo the old Automatic Turn Initiation startup default, once.

Until Dec 5 a startup default turned Automatic Turn Initiation on for the Sonata Hybrid "once". The marker meant to
record that lived in the params folder outside the native key table, and the manager's startup cleanup deletes such
files at every boot, so it turned the setting back on at every boot, over the owner's choice. The owner wants it off.

This turns it off a single time. The record of that lives in the kept folder (kept_settings.py), which survives
reboots, so afterwards only the owner's own choice in Galaxy (Lane Change > Automatic Turn Initiation) changes it.
"""
import os

from openpilot.common.swaglog import cloudlog

KEY = 'AutomaticTurnInitiation'
MARKER = 'SonataTurnInitiationReset'


def undo_old_default_once(params, CP) -> bool:
  from openpilot.starpilot.kept_settings import kept, write_atomic
  from openpilot.starpilot.lateral.controller_selection import policy_for

  try:
    if policy_for(CP) != 'sonata_hybrid' or os.path.lexists(kept(params).get_param_path(MARKER)):
      return False
    params.put_bool(KEY, False, block=True)
    write_atomic(params, MARKER, b'1')
    return True
  except (OSError, AttributeError, TypeError, ValueError):
    cloudlog.exception('Sonata Hybrid: Automatic Turn Initiation reset failed')
    return False
