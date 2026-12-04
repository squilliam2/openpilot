"""Round 11 parameterisation: at most 6 steering-strength set points (the car's live-learning check takes at most 32
numbers: flm/runtime_adapter_registry.BASELINE_MAX). Set points at 0, 16, 34, 45, 56 and 67 mph (0, 7, 15, 20, 25 and
30 m/s), each with its own strength, catch-up and steadying, starting from the series-v result (v002b) sampled at those
speeds. Every other setting is opt17's, unchanged. x = (opt17's non-gain settings, then 18 gain settings, 0 = start)."""
import json, sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import opt17 as O17
SPEEDS = [0.0, 7.0, 15.0, 20.0, 25.0, 30.0]
TAGS = ['0mph', '16mph', '34mph', '45mph', '56mph', '67mph']
GAIN = lambda n: n.startswith(('kp', 'ki', 'kd'))
KEEP = [n for n in O17.NAMES if not GAIN(n)]
NAMES = KEEP + [f'{k}_{t}' for k in ('kp', 'ki', 'kd') for t in TAGS]
_ref = json.load(open('/home/claude/sim5/opt18_ref.json'))  # v002b: its x (opt17) and 8-point gain tables
REF_X = _ref['x']
BASE = {key: [float(u) for u in np.interp(SPEEDS, _ref['speeds'], _ref[key])] for key in ('SONATA_KP', 'SONATA_KI', 'SONATA_KD')}

def pad(x):
  x = [float(v) for v in x]
  return x + [0.0] * (len(NAMES) - len(x))

def from_opt17(x17):
  d = dict(zip(O17.NAMES, O17.pad(x17)))
  return [d[n] for n in KEEP] + [0.0] * (len(NAMES) - len(KEEP))

def overrides(x):
  x = [float(v) for v in x] + [0.0] * (len(NAMES) - len(x))
  d = dict(zip(NAMES, x))
  x17 = [d[n] if n in d else REF_X[i] for i, n in enumerate(O17.NAMES)]  # gain settings frozen at v002b
  out = O17.overrides(x17)
  for key, nm, kind, scale in (('SONATA_KP', 'kp', 'mult', 0.05), ('SONATA_KI', 'ki', 'mult', 0.08), ('SONATA_KD', 'kd', 'add', 0.015)):
    v = list(BASE[key])
    for j, t in enumerate(TAGS):
      u = d[f'{nm}_{t}']
      v[j] = v[j] * (1.0 + scale * u) if kind == 'mult' else max(v[j] + scale * u, 0.0)
    out[key] = v
  out['SONATA_GAIN_SPEEDS'] = list(SPEEDS)
  assert 7 + 4 * len(SPEEDS) <= 32
  return out
