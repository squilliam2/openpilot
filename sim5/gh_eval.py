"""GitHub worker: evaluate this chunk's share of a round (sim-lab).
Round file: {"round": id, "mode": "base" | "eval", "sets": "ALL" | "SUB", "candidates": [{"id", "x"}]}"""
import sys, os, json, time
sys.path.insert(0, '/home/claude/sim5')
from multiprocessing import Pool
import cd14, frame as F, opt18 as O

import lowspeed as L
# Extreme plants for validation; registered before the worker pool starts so every worker has them.
L.PLANTS.update({'g0.7': {'gain_scale': 0.7}, 'g1.3': {'gain_scale': 1.3}, 'late': {'delay_add': 0.08},
                 'creep2': {'slow_tau_scale': 1.8}, 'snappy': {'slow_tau_scale': 0.6}})

def validation_sets():
  import combo as C, turns as TS, scenarios as SC
  return {'full': F.FULL_CASES, 'extreme': F.make_cases(['g0.7', 'g1.3', 'late', 'creep2', 'snappy'], [0.15]),
          'combo': C.CASES, 'turns': TS.CASES, 'scen': SC.SCEN}

def main(round_path, chunk, chunks, out):
  rd = json.load(open(round_path)); t0 = time.time()
  pool = Pool(os.cpu_count())
  if rd['mode'] == 'validate':
    sets = validation_sets()
    flat = [(c, t, i) for c in rd['candidates'] for t in sets for i in range(len(sets[t]))]
    mine = flat[chunk::chunks]
    def unit(c, t, i):
      kind = 'old' if c.get('kind') == 'old' else 'sonata'
      over = None if kind == 'old' else (c['over'] if 'over' in c else O.overrides(c['x']))
      coords = F.STARPILOT_COORDS if kind == 'old' else None
      tag = {'turns': 'stress', 'scen': 'scen'}.get(t, 'full')
      return (tag, kind, over, coords, sets[t][i])
    res = pool.map(cd14.job, [unit(c, t, i) for c, t, i in mine], chunksize=2)
    keep = ('center_peak', 'center_rms', 'curve_drift', 'pingpong', 'wobble', 'track_rms', 'torque_rate', 'wide', 'torque_mean_turn', 'at_limit',
            'bump_peak', 'bump_wheel_rate', 'bump_torque_rate')
    result = {'units': [[c['id'], t, i, {k: m[k] for k in keep if k in m}] for (c, t, i), m in zip(mine, res)]}
  elif rd['mode'] == 'base':
    flat = [(t, i) for t in cd14.SETS for i in range(len(cd14.SETS[t]))]
    mine = flat[chunk::chunks]
    res = pool.map(cd14.job, [(t, 'old', None, F.STARPILOT_COORDS, cd14.SETS[t][i]) for t, i in mine], chunksize=2)
    result = {'base': [[t, i, m] for (t, i), m in zip(mine, res)]}
  else:
    base = {t: {int(i): m for i, m in d.items()} for t, d in json.load(open('/home/claude/sim5/' + rd.get('base_file', 'base16.json'))).items()}
    idx = cd14.ALL if rd.get('sets', 'ALL') == 'ALL' else cd14.SUB
    mine = rd['candidates'][chunk::chunks]
    rows = []
    for cand in mine:
      over = cand['over'] if 'over' in cand else O.overrides(cand['x'])  # a round may give the settings directly
      r = cd14.run_sets(pool, [over], idx)[0]
      f, tab, pen = cd14.score(r, base, idx)
      rows.append({'id': cand['id'], 'f': f, 'pen': pen, 'tab': [[*k, v] for k, v in tab.items()],
                   'unstable': sum(m['center_peak'] >= 1e3 for m in r['full'].values())})
    result = {'candidates': rows}
  result.update(round=rd['round'], chunk=chunk, seconds=time.time() - t0, cpus=os.cpu_count())
  os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
  json.dump(result, open(out, 'w'))

if __name__ == '__main__':
  main(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
