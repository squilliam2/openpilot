"""Round 6, faster: everything cd13 checks plus the new road scenarios (lane changes, roundabouts, hairpins,
tightening ramps, winding roads, crosswind gusts, banked curves). Speed-ups: scalar fast paths in the
simulator (identical results) and screening (a move is first scored on about a third of the cases and
only fully scored when it is not worse there)."""
import sys, os, json, time, pickle, hashlib
import numpy as np
from multiprocessing import Pool
sys.path.insert(0, '/home/claude/sim5')
import frame as F, opt13 as O, combo as C, turns as TS, scenarios as SC, fastnp
fastnp.install()
PL = ['g1.3+late', 'g1.5+late', 'late+snappy', 'g1.3+snappy']
SETS = {'full': F.FULL_CASES, 'robust': [c for c in C.CASES if c[2] in PL and c[0] <= 12.0],
        'stress': [tuple(c) for c in json.load(open('/home/claude/sim5/stress_cases.json'))], 'scen': SC.SCEN}
SUB = {'full': list(range(0, len(SETS['full']), 3)), 'robust': list(range(len(SETS['robust']))),
       'stress': list(range(0, len(SETS['stress']), 2)), 'scen': list(range(0, len(SETS['scen']), 2))}
ALL = {k: list(range(len(v))) for k, v in SETS.items()}

def job(a):
  tag, kind, over, coords, case = a
  if tag == 'stress':
    return TS.job((kind, over, coords, case))
  if tag == 'scen':
    return SC.job((kind, over, coords, case))
  TS.CUR['radius'], TS.CUR['cap'] = 14.0, 1.6
  return F.run1((kind, over, coords, case))

def run_sets(pool, overs, idx, kind='sonata', coords=None):
  jobs = [(t, kind, o, coords, SETS[t][i]) for o in overs for t in SETS for i in idx[t]]
  res = pool.map(job, jobs, chunksize=4)
  n = sum(len(idx[t]) for t in SETS); out = []
  for j in range(len(overs)):
    r = res[j * n:(j + 1) * n]; d = {}; p = 0
    for t in SETS:
      d[t] = dict(zip(idx[t], r[p:p + len(idx[t])])); p += len(idx[t])
    out.append(d)
  return out

def score(r, base, idx):
  g = lambda t, src: [src[t][i] for i in idx[t]]
  cases = lambda t: [SETS[t][i] for i in idx[t]]
  tab = F.table(g('full', r), g('full', base), cases('full'))
  rows = {}
  for c, a, b in zip(cases('stress'), g('stress', r), g('stress', base)):
    k = ('turns-stress' if c[0] == 'turn' else 'curves-stress', '1-10mph' if c[1] < 5 else '10-27mph' if c[1] < 12.1 else '27-45mph' if c[1] < 20 else '45-72mph')
    rows.setdefault(k, []).append((min(a['center_peak'], 3.0) + 0.05) / (min(b['center_peak'], 3.0) + 0.05))
  tab.update({(k[1], k[0], 'peak_error'): float(np.exp(np.mean(np.log(v)))) for k, v in rows.items()})
  tab.update(SC.table(g('scen', r), g('scen', base), cases('scen')))
  unstable = sum(m['center_peak'] >= 1e3 for m in g('full', r)) - sum(b['center_peak'] >= 1e3 for b in g('full', base))
  pen = float(sum(max(0.0, min(a['center_peak'], 3.0) - max(1.3, b['center_peak'])) for a, b in zip(g('robust', r), g('robust', base))))
  for a, b in list(zip(g('stress', r), g('stress', base))) + list(zip(g('scen', r), g('scen', base))):
    a, b = min(a['center_peak'], 3.0), min(b['center_peak'], 3.0)
    # Leaving the lane where StarPilot stays in it counts fully; where both leave it (past the torque
    # limit), going further than StarPilot counts a quarter.
    pen += max(0.0, a - 0.9) if b <= 0.9 else 0.25 * max(0.0, a - b)
  # Every area worse than StarPilot is pushed hard toward parity or better.
  above = float(sum(max(v - 1.0, 0.0) for v in tab.values()))
  count = sum(v > 1.0 for v in tab.values())
  # Owner's targets (Dec 2): every area at least 5 % better than StarPilot where possible, never less than 2 %.
  short5 = float(np.mean([max(v - 0.95, 0.0) for v in tab.values()]))
  short2 = float(sum(max(v - 0.98, 0.0) for v in tab.values()))
  return F.objective(tab, max(unstable, 0)) + 5.0 * above + 0.03 * count + 2.0 * pen + 2.0 * short5 + 3.0 * short2, tab, pen

if __name__ == '__main__':
  pool = Pool(2)
  bp = '/home/claude/sim5/base14_%s.pkl' % hashlib.sha256(repr(SETS).encode()).hexdigest()[:12]
  if os.path.exists(bp):
    base = pickle.load(open(bp, 'rb'))
  else:
    base = run_sets(pool, [None], ALL, kind='old', coords=F.STARPILOT_COORDS)[0]; pickle.dump(base, open(bp, 'wb'))
  CK = '/home/claude/sim5/cd14_state.json'
  if os.path.exists(CK):
    st = json.load(open(CK)); x = np.array(st['x']); steps = np.array(st['steps']); sweep = st['sweep']; pos = st.get('pos', 0)
  else:
    src = '/home/claude/sim5/cd13_state.json'
    x = np.array(json.load(open(src))['x']); steps = np.full(len(x), 0.5); sweep = 0; pos = 0
    steps[O.NAMES.index('tdl')] = 1.0
    for i in range(6): steps[O.NAMES.index('tdb%d' % i)] = 1.5
  rx = run_sets(pool, [O.overrides(x)], ALL)[0]
  f, tab, pen = score(rx, base, ALL); fs = score(rx, base, SUB)[0]
  print('start', round(f, 4), 'penalty', round(pen, 3), 'worst', max(tab.items(), key=lambda kv: kv[1]), flush=True)
  print('areas worse than StarPilot:', sorted([(k, round(v, 3)) for k, v in tab.items() if v > 1], key=lambda kv: -kv[1]), flush=True)
  t0 = time.time()
  first = ['tdb5', 'tdb4', 'tdb1', 'tdb2', 'tdb3', 'tdb0', 'tdl', 'ffk5', 'ffk4', 'ffk1', 'ffk0', 'tin_l', 'tin_r', 'kp0', 'ki0', 'kp3', 'ki3',
           'pw1', 'chatter', 'lowtaper', 'rcl0', 'ki1', 'kp1', 'pw2', 'pw0', 'rj0', 'outtaper', 'mct0', 'ctaper',
           'pw3', 'pw4', 'pw5', 'ffr_l', 'ffr_r', 'ffk2', 'ffk3', 'kp2', 'ki2', 'rcl1', 'rj1', 'mct1', 'mct2', 'unw_l', 'unw_r', 'laf']
  order = [O.NAMES.index(n) for n in first]
  screened = full_evals = 0
  while sweep < int(os.environ.get('SWEEPS', '20')):
    improved = 0
    for oi in range(pos, len(order)):
      i = order[oi]
      lim = 10 if O.NAMES[i].startswith('tdb') else 4
      cand = []
      for sgn in (+1, -1):
        y = x.copy(); y[i] = np.clip(y[i] + sgn * steps[i], -lim, lim); cand.append(y)
      rs = run_sets(pool, [O.overrides(y) for y in cand], SUB)
      sub = [score(r, base, SUB)[0] for r in rs]; screened += 2
      j = int(np.argmin(sub)); accepted = False
      if sub[j] < fs + 0.002:
        full_evals += 1
        ry = run_sets(pool, [O.overrides(cand[j])], ALL)[0]
        fn, tabn, penn = score(ry, base, ALL)
        if fn < f - 1e-4:
          x, f, tab, pen, rx = cand[j], fn, tabn, penn, ry; fs = score(rx, base, SUB)[0]; accepted = True
          steps[i] *= 1.3; improved += 1
          worst = max(tab.items(), key=lambda kv: kv[1])
          print(f'  {O.NAMES[i]:8s} -> {x[i]:+.2f}  objective {f:.4f}  penalty {pen:.3f}  worst {worst[0]} {100 * (worst[1] - 1):+.2f}%  areas worse {sum(v > 1 for v in tab.values())}  t {time.time() - t0:.0f}s', flush=True)
          json.dump({'best': f, 'x': x.tolist(), 'overrides': O.overrides(x)}, open('/home/claude/sim5/cd14_best.json', 'w'), indent=1)
      if not accepted:
        steps[i] *= 0.6
      json.dump({'x': x.tolist(), 'steps': steps.tolist(), 'f': f, 'sweep': sweep, 'pos': oi + 1}, open(CK + '.tmp', 'w')); os.replace(CK + '.tmp', CK)
    pos = 0; sweep += 1
    print(f'sweep {sweep} done: objective {f:.4f}, {improved} improvements, screened {screened}, full {full_evals}, t {time.time() - t0:.0f}s', flush=True)
    if improved == 0 and steps.max() < 0.05: break
  print('DONE', flush=True)
