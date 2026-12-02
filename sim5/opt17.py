"""Round 10 parameterisation (finer speed bands): opt16 plus steering-strength set points at 34 mph (15 m/s) and
56 mph (25 m/s), so each new band from 27 to 65 mph can be tuned on its own. Each new value starts at the blend of its
neighbours (all zeros = identical to opt16). Shorter x is padded with zeros."""
import sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import opt16 as O16
SPEEDS = [0.0, 4.5, 7.0, 10.0, 15.0, 20.0, 25.0, 30.0]
NEW = [('SONATA_KP', 'kp', 'mult', 0.05), ('SONATA_KI', 'ki', 'mult', 0.08), ('SONATA_KD', 'kd', 'add', 0.015)]
TAGS = ((4, '34mph'), (6, '56mph'))
NAMES = list(O16.NAMES) + [f'{nm}_{tag}' for _, nm, _, _ in NEW for _, tag in TAGS]

def pad(x):
  x = [float(v) for v in x]
  return x + [0.0] * (len(NAMES) - len(x))

def overrides(x):
  x = pad(x)
  out = O16.overrides(x[:len(O16.NAMES)])
  assert out['SONATA_GAIN_SPEEDS'] == O16.SPEEDS
  d = dict(zip(NAMES, x))
  for key, nm, kind, scale in NEW:
    v = [float(u) for u in np.interp(SPEEDS, O16.SPEEDS, out[key])]
    for j, tag in TAGS:
      u = d[f'{nm}_{tag}']
      v[j] = v[j] * (1.0 + scale * u) if kind == 'mult' else max(v[j] + scale * u, 0.0)
    out[key] = v
  out['SONATA_GAIN_SPEEDS'] = list(SPEEDS)
  return out
