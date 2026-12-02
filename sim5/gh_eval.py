"""GitHub worker: evaluate this chunk's share of a round (sim-lab).
Round file: {"round": id, "mode": "base" | "eval", "sets": "ALL" | "SUB", "candidates": [{"id", "x"}]}"""
import sys, os, json, time
sys.path.insert(0, '/home/claude/sim5')
from multiprocessing import Pool
import cd14, frame as F, opt13 as O

def main(round_path, chunk, chunks, out):
  rd = json.load(open(round_path)); t0 = time.time()
  pool = Pool(os.cpu_count())
  if rd['mode'] == 'base':
    flat = [(t, i) for t in cd14.SETS for i in range(len(cd14.SETS[t]))]
    mine = flat[chunk::chunks]
    res = pool.map(cd14.job, [(t, 'old', None, F.STARPILOT_COORDS, cd14.SETS[t][i]) for t, i in mine], chunksize=2)
    result = {'base': [[t, i, m] for (t, i), m in zip(mine, res)]}
  else:
    base = {t: {int(i): m for i, m in d.items()} for t, d in json.load(open('/home/claude/sim5/base14.json')).items()}
    idx = cd14.ALL if rd.get('sets', 'ALL') == 'ALL' else cd14.SUB
    mine = rd['candidates'][chunk::chunks]
    rows = []
    for cand in mine:
      r = cd14.run_sets(pool, [O.overrides(cand['x'])], idx)[0]
      f, tab, pen = cd14.score(r, base, idx)
      rows.append({'id': cand['id'], 'f': f, 'pen': pen, 'tab': [[*k, v] for k, v in tab.items()],
                   'unstable': sum(m['center_peak'] >= 1e3 for m in r['full'].values())})
    result = {'candidates': rows}
  result.update(round=rd['round'], chunk=chunk, seconds=time.time() - t0, cpus=os.cpu_count())
  os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
  json.dump(result, open(out, 'w'))

if __name__ == '__main__':
  main(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
