"""Round 6 parameterisation: opt11 (centred on the shipped round-5 values) plus the turn demand boost."""
import math, sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import frame as F, opt11 as O
B = F.B
NAMES = list(O.NAMES) + ['tdb%d' % i for i in range(6)] + ['tdl'] + ['jr', 'jh', 'jc', 'jt']

def overrides(x):
  x = np.asarray(x, dtype=float)
  out = O.overrides(x[:len(O.NAMES)])
  d = dict(zip(NAMES, x))
  clip = lambda v, lo, hi: float(min(max(v, lo), hi))
  out['SONATA_TURN_DEMAND_BOOST'] = [clip(B['SONATA_TURN_DEMAND_BOOST'][i] + 0.1 * d['tdb%d' % i], 0.0, 1.0) for i in range(6)]
  out['SONATA_TURN_DEMAND_LAT'] = clip(B['SONATA_TURN_DEMAND_LAT'] * math.exp(0.2 * d['tdl']), 0.4, 2.0)
  # Bump guard: off at jr <= 0, otherwise a rate threshold from 0.5 m/s^3 up (the measured rate is clipped at 2.5).
  out['SONATA_JOLT_RATE'] = 0.0 if d['jr'] <= 0 else clip(0.5 + 0.25 * d['jr'], 0.5, 2.4)
  out['SONATA_JOLT_HOLD'] = clip(B['SONATA_JOLT_HOLD'] * math.exp(0.3 * d['jh']), 0.15, 2.0)
  out['SONATA_JOLT_FEEDBACK_CUT'] = clip(0.15 * d['jc'], 0.0, 0.9)
  out['SONATA_JOLT_REQUEST_TAU'] = clip(0.04 * d['jt'], 0.0, 0.3)
  # Interpolation tables must stay increasing (an inverted pair turns a smooth blend into a hard switch).
  for key in ('SONATA_REQUEST_CENTER_LAT', 'SONATA_REQUEST_JERK'):
    lo, hi = out[key]
    out[key] = [min(lo, hi - 0.02), hi]
  return out
