"""Round 8 parameterisation: opt14 plus damping near 22 mph (KD knot at 10 m/s), a curve-only look-ahead, and
smoothing of the final torque at a crawl. x = (opt14 coordinates, then 8 new ones starting at 0 = off)."""
import sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import opt14 as O14
NAMES = list(O14.NAMES) + ['kd1', 'cl0', 'cl1', 'cl2', 'cl3', 'os0', 'os1', 'os2']

def overrides(x):
  x = np.asarray(x, dtype=float)
  n = len(O14.NAMES)
  out = O14.overrides(x[:n])
  d = dict(zip(NAMES, x))
  clip = lambda v, lo, hi: float(min(max(v, lo), hi))
  kd = list(out['SONATA_KD'])
  kd[1] = clip(0.01 * d['kd1'], 0.0, 0.1)
  out['SONATA_KD'] = kd
  out['SONATA_CURVE_LEAD'] = [clip(0.01 * d['cl%d' % i], 0.0, 0.5) for i in range(4)]
  out['SONATA_OUTPUT_SMOOTH'] = [clip(0.02 * d['os%d' % i], 0.0, 0.3) for i in range(3)]
  return out
