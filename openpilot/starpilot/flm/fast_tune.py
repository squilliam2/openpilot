"""Fast Auto Tune: larger, earlier steps toward the final StarPilot Auto Learn tune.

Default On. The "Fast Auto Tune" row (Galaxy and device Steering & Torque page) writes 1/0 to the
FastAutoTune file in the params folder's kept folder (kept_settings.py); Off restores the original
conservative policy (0.5 % symptom steps, 1 % per drive, three agreeing windows).

On, each drive may move a coordinate up to 4 % (four times the original), a
symptom vote is worth four times as much, and two agreeing independent windows
are enough to propose a change. Every other safety bound is unchanged: the same
coordinate envelopes, sign-agreement rule, controller/native replay checks,
rollback and per-drive provenance still apply.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
import time


KEY = 'FastAutoTune'
MAX_BYTES = 8
# Hard ceiling used to validate stored per-drive rows regardless of the toggle,
# so a saved fast step stays valid if the toggle is later turned off.
MAX_ROUTE_STEP_ANY = 0.04


@dataclass(frozen=True)
class TuneRate:
  fast: bool
  route_step: float
  vote_strength: float
  min_windows: int


NORMAL = TuneRate(False, 0.01, 0.005, 3)
FAST = TuneRate(True, MAX_ROUTE_STEP_ANY, 0.02, 2)

_CACHE: tuple[float, TuneRate] | None = None
_REFRESH_S = 5.0


def enabled_from_raw(raw: bytes | None) -> bool:
  """Absent or anything other than an explicit off value means On (the default)."""
  if raw is None:
    return True
  return bytes(raw).strip() not in (b'0', b'false', b'False')


def _read_raw() -> tuple[bytes | None, bool]:
  # The key is not in the native key table (prebuilt releases cannot add keys). A loose file in the params folder
  # is deleted at every boot, which turned an Off choice back On (Dec 5), so the Galaxy/device row saves it in the
  # kept folder and it is read from there.
  try:
    from openpilot.common.params import Params
    from openpilot.starpilot.kept_settings import kept
    from openpilot.starpilot.saved_source import read_saved
    return read_saved(kept(Params()), KEY, MAX_BYTES)
  except Exception:
    try:
      from openpilot.starpilot.kept_settings import FOLDER
      with open(os.path.join(os.getenv('PARAMS_ROOT', '/data/params'), 'd', FOLDER, KEY), 'rb') as source:
        return source.read(MAX_BYTES + 1), True
    except FileNotFoundError:
      return None, True
    except OSError:
      return None, False


def _read_enabled() -> bool:
  override = os.getenv('FAST_AUTO_TUNE')
  if override in ('0', '1'):
    return override == '1'
  raw, readable = _read_raw()
  if not readable or (raw is not None and len(raw) > MAX_BYTES):
    return True
  return enabled_from_raw(raw)


def invalidate() -> None:
  global _CACHE
  _CACHE = None


def rate() -> TuneRate:
  global _CACHE
  now = time.monotonic()
  if _CACHE is not None and now - _CACHE[0] < _REFRESH_S:
    return _CACHE[1]
  value = FAST if _read_enabled() else NORMAL
  _CACHE = (now, value)
  return value
