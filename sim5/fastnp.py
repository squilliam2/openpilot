"""Simulator-only speed-up: scalar fast paths for np.interp / np.clip inside the controller modules.
Same arithmetic as numpy's C implementation, so results are identical; arrays still go to numpy."""
import bisect, sys, types
import numpy as _np

_scalar = (float, int, _np.floating, _np.integer)

def interp(x, xp, fp, left=None, right=None, period=None):
  if period is None and left is None and right is None and isinstance(x, _scalar) and type(xp) in (list, tuple) and type(fp) in (list, tuple):
    x = float(x); n = len(xp)
    if any(xp[i] >= xp[i + 1] for i in range(n - 1)):
      return _np.interp(x, xp, fp)
    if x != x:
      return _np.interp(x, xp, fp)
    if x <= xp[0]:
      return _np.float64(fp[0])
    if x >= xp[-1]:
      return _np.float64(fp[-1])
    j = bisect.bisect_right(xp, x) - 1
    x0, x1, f0, f1 = float(xp[j]), float(xp[j + 1]), float(fp[j]), float(fp[j + 1])
    slope = (f1 - f0) / (x1 - x0)
    r = slope * (x - x0) + f0
    if r != r:
      r = slope * (x - x1) + f1
      if r != r and f0 == f1:
        r = f0
    return _np.float64(r)
  return _np.interp(x, xp, fp, left=left, right=right, period=period)

def clip(a, a_min=None, a_max=None, *args, **kw):
  if not args and not kw and isinstance(a, _scalar) and isinstance(a_min, _scalar) and isinstance(a_max, _scalar):
    v = a
    if v < a_min: v = a_min
    if v > a_max: v = a_max
    return _np.float64(v)
  return _np.clip(a, a_min, a_max, *args, **kw)

class _FastNP(types.ModuleType):
  def __getattr__(self, name):
    return getattr(_np, name)
FAST = _FastNP('numpy_fast'); FAST.interp = interp; FAST.clip = clip

def install():
  for name, mod in list(sys.modules.items()):
    if mod is None or not name.startswith(('openpilot.starpilot.lateral', 'openpilot.common.pid', 'openpilot.selfdrive.controls', 'closed', 'harness', 'lowspeed')):
      continue
    if getattr(mod, 'np', None) is _np:
      mod.np = FAST
