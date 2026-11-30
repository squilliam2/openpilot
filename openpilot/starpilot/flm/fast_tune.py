"""Fast Auto Tune: larger, earlier steps toward the final StarPilot Auto Learn tune.

Default On. Write 0 to /data/params/d/FastAutoTune to turn it off; that restores the original conservative
policy (0.5 % symptom steps, 1 % per drive, three agreeing windows).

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


def _read_enabled() -> bool:
  override = os.getenv('FAST_AUTO_TUNE')
  if override in ('0', '1'):
    return override == '1'
  raw = None
  try:
    from openpilot.common.params import Params
    raw = Params().get(KEY)
  except Exception:
    # Prebuilt releases do not register this key natively; read the param file directly.
    try:
      with open(os.path.join(os.getenv('PARAMS_ROOT', '/data/params'), 'd', KEY), 'rb') as source:
        raw = source.read(8).strip()
    except OSError:
      return True
  if raw is None:
    return True
  if isinstance(raw, (bytes, bytearray)):
    return raw not in (b'0', b'false', b'False')
  return bool(raw)


def rate() -> TuneRate:
  global _CACHE
  now = time.monotonic()
  if _CACHE is not None and now - _CACHE[0] < _REFRESH_S:
    return _CACHE[1]
  value = FAST if _read_enabled() else NORMAL
  _CACHE = (now, value)
  return value
