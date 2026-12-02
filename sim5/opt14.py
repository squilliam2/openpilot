"""Round 7 parameterisation: opt13 plus the response predictor's near-straight scale (around 10 mph) and the
echo-smoothing lead. x = (round-6-relative opt13 coordinates, then 8 new ones at their round-7 starting values)."""
import math, sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import frame as F, opt13 as O13
B = F.B
NAMES = list(O13.NAMES) + ['pss0', 'pss1', 'pss2', 'lead0', 'lead1', 'lead2', 'lead3', 'pscurv']
PSS0 = [1.0, 0.3, 1.0]           # SONATA_PREDICTOR_SPEEDS knots 1, 4.5, 7 m/s; faster knots stay 1 (no change)
LEAD0 = [0.0, 0.35, 0.25, 0.0]   # SONATA_EXPECTED_SMOOTH_SPEEDS knots 3, 8, 14, 25 m/s

def overrides(x):
  x = np.asarray(x, dtype=float)
  n = len(O13.NAMES)
  out = O13.overrides(x[:n])
  d = dict(zip(NAMES, x))
  clip = lambda v, lo, hi: float(min(max(v, lo), hi))
  out['SONATA_PREDICTOR_STRAIGHT_SCALE'] = [clip(PSS0[i] + 0.15 * d['pss%d' % i], 0.0, 1.0) for i in range(3)] + [1.0, 1.0, 1.0]
  out['SONATA_EXPECTED_LEAD'] = [clip(LEAD0[i] + 0.1 * d['lead%d' % i], 0.0, 1.5) for i in range(4)]
  out['SONATA_PREDICTOR_STRAIGHT_CURV'] = clip(0.012 * math.exp(0.2 * d['pscurv']), 0.003, 0.05)
  return out
