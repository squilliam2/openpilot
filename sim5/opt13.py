"""Round 6 parameterisation: opt11 (centred on the shipped round-5 values) plus the turn demand boost."""
import math, sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import frame as F, opt11 as O
B = F.B
NAMES = list(O.NAMES) + ['tdb%d' % i for i in range(6)] + ['tdl'] + ['es%d' % i for i in range(4)] + ['lsfs']

def overrides(x):
  x = np.asarray(x, dtype=float)
  out = O.overrides(x[:len(O.NAMES)])
  d = dict(zip(NAMES, x))
  clip = lambda v, lo, hi: float(min(max(v, lo), hi))
  out['SONATA_TURN_DEMAND_BOOST'] = [clip(B['SONATA_TURN_DEMAND_BOOST'][i] + 0.1 * d['tdb%d' % i], 0.0, 1.0) for i in range(6)]
  out['SONATA_TURN_DEMAND_LAT'] = clip(B['SONATA_TURN_DEMAND_LAT'] * math.exp(0.2 * d['tdl']), 0.4, 2.0)
  # Setpoint echo smoothing per speed knot (0 = StarPilot's predictive setpoint, 1 = fully smoothed).
  # Floor 0.5: the owner's drive shows the setpoint echo is what shakes the wheel (-75 % setpoint chatter with
  # full smoothing on the real requests), and the simulator agrees (steering torque activity -30..-58 %).
  out['SONATA_EXPECTED_SMOOTH'] = [clip(B['SONATA_EXPECTED_SMOOTH'][i] + 0.08 * d['es%d' % i], 0.5, 1.0) for i in range(4)]
  out['SONATA_LOW_SPEED_FACTOR_SCALE'] = clip(math.exp(0.2 * d['lsfs']), 0.3, 2.0)
  # Interpolation tables must stay increasing (an inverted pair turns a smooth blend into a hard switch).
  for key in ('SONATA_REQUEST_CENTER_LAT', 'SONATA_REQUEST_JERK'):
    lo, hi = out[key]
    out[key] = [min(lo, hi - 0.02), hi]
  return out
