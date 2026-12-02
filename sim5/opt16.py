"""Round 9 parameterisation: opt15 plus two extra steering-strength set points, at 10 mph (4.5 m/s) and 16 mph
(7 m/s). Before, everything between 0 and 22 mph was a straight blend of the 0 and 22 mph settings, so tuning
10-27 mph also moved 1-10 mph. Each new value starts at that blend (all zeros = identical to opt15) and moves from it:
strength and catch-up as a percentage, steadying as an added amount. Shorter x (an opt15 point) is padded with zeros."""
import sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import opt15 as O15
OLD_SPEEDS = [0.0, 10.0, 20.0, 30.0]
SPEEDS = [0.0, 4.5, 7.0, 10.0, 20.0, 30.0]
NEW = [('SONATA_KP', 'kp', 'mult', 0.05), ('SONATA_KI', 'ki', 'mult', 0.08), ('SONATA_KD', 'kd', 'add', 0.015)]
NAMES = list(O15.NAMES) + [f'{nm}_{tag}' for _, nm, _, _ in NEW for tag in ('10mph', '16mph')]

def pad(x):
  x = [float(v) for v in x]
  return x + [0.0] * (len(NAMES) - len(x))

def overrides(x):
  x = pad(x)
  out = O15.overrides(x[:len(O15.NAMES)])
  assert 'SONATA_GAIN_SPEEDS' not in out
  d = dict(zip(NAMES, x))
  for key, nm, kind, scale in NEW:
    v = [float(u) for u in np.interp(SPEEDS, OLD_SPEEDS, out[key])]
    for j, tag in ((1, '10mph'), (2, '16mph')):
      u = d[f'{nm}_{tag}']
      v[j] = v[j] * (1.0 + scale * u) if kind == 'mult' else max(v[j] + scale * u, 0.0)
    out[key] = v
  out['SONATA_GAIN_SPEEDS'] = list(SPEEDS)
  return out
