import sys, json, itertools
import numpy as np
from multiprocessing import Pool
sys.path.insert(0, '/home/claude/sim5')
import frame as F, lowspeed as L
L.PLANTS.update({'g1.3+late': {'gain_scale': 1.3, 'delay_add': 0.08}, 'g1.3+snappy': {'gain_scale': 1.3, 'slow_tau_scale': 0.6},
                 'late+snappy': {'delay_add': 0.08, 'slow_tau_scale': 0.6}, 'g0.7+creep2': {'gain_scale': 0.7, 'slow_tau_scale': 1.8},
                 'g1.5+late': {'gain_scale': 1.5, 'delay_add': 0.10}})
SP = [0.45, 1.0, 2.5, 4.5, 7.0, 9.0, 12.0, 25.0, 37.0]
CASES = [(v, r, p, 0.15, 0.0, i % 7) for i, (v, r, p) in enumerate(itertools.product(SP, ['straight', 's', 'left'], list(L.PLANTS)[-5:]))]
if __name__ == '__main__':
  over = json.load(open(sys.argv[1]))['overrides']
  pool = Pool(2)
  sp = F.evaluate(pool, CASES, 'old', coords=F.STARPILOT_COORDS)
  cur = F.evaluate(pool, CASES, 'sonata')
  new = F.evaluate(pool, CASES, 'sonata', over=over)
  print('lane departures (>1.5 m) starpilot/shipped/candidate:', [sum(m['center_peak'] > 1.5 for m in x) for x in (sp, cur, new)])
  for plant in list(L.PLANTS)[-5:]:
    for label, x in (('shipped', cur), ('candidate', new)):
      t = F.table([m for m, c in zip(x, CASES) if c[2] == plant], [m for m, c in zip(sp, CASES) if c[2] == plant], [c for c in CASES if c[2] == plant])
      worst = max(t.items(), key=lambda kv: kv[1])
      print(f'{plant:12s} {label:9s} worst vs StarPilot {worst[0]} {100*(worst[1]-1):+.1f}%   median {100*(np.median(list(t.values()))-1):+.1f}%')
