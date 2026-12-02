"""Joint optimisation of the Sonata controller against the StarPilot controller, minimax over every
speed band x road type x metric (centering, curve drift, ping-pong, wobble, tracking, torque smoothness)."""
import sys, os, json, math, time, pickle, hashlib
import numpy as np
from multiprocessing import Pool
sys.path.insert(0, '/home/claude/sim5')
import frame as F
B = F.B
G = [0.0, 10.0, 20.0, 30.0]
PRED_SPEEDS = [1.0, 4.5, 7.0, 12.0, 20.0, 30.0]
FF_SPEEDS = [5.0, 8.0, 12.0, 18.0, 24.0, 30.0]
FF_PHYSICS = [1.20, 1.13, 1.05, 0.73, 0.67, 0.74]

NAMES = (['kp%d' % i for i in range(4)] + ['ki%d' % i for i in range(4)] + ['kd1', 'kd2', 'kd3'] +
         ['ffk%d' % i for i in range(6)] + ['ffr_l', 'ffr_r'] + ['pw%d' % i for i in range(5)] +
         ['rcl0', 'rcl1', 'rj0', 'rj1'] + ['tau%d' % i for i in range(3)] + ['ctaper', 'lowtaper', 'outtaper', 'chatter'] +
         ['tin_l', 'tin_r', 'unw_l', 'unw_r', 'laf', 'pwc', 'mct0', 'mct1', 'mct2', 'mctlat'])

def overrides(x):
  d = dict(zip(NAMES, x))
  e = lambda k, s: math.exp(s * d[k])
  clip = lambda v, lo, hi: float(min(max(v, lo), hi))
  pw0 = [1.0, 0.0, 0.0, 0.0, 0.0]
  return {
    'SONATA_KP': [B['SONATA_KP'][i] * e('kp%d' % i, 0.3) for i in range(4)],
    'SONATA_KI': [B['SONATA_KI'][i] * e('ki%d' % i, 0.35) for i in range(4)],
    'SONATA_KD': [0.0, clip(0.02 * d['kd1'], 0, 0.1), clip(B['SONATA_KD'][2] + 0.03 * d['kd2'], 0, 0.2),
                  clip(B['SONATA_KD'][3] + 0.03 * d['kd3'], 0, 0.2)],
    # Feed-forward gain by speed: starts from the identified plant (controller factor / steady-state gain).
    'SONATA_FF_GAIN_SPEEDS': list(FF_SPEEDS),
    'SONATA_FF_GAIN': [FF_PHYSICS[i] * e('ffk%d' % i, 0.12) for i in range(6)],
    'SONATA_FF_REDUCTION_LEFT': [r * clip(1 + 0.5 * d['ffr_l'], 0, 2.5) for r in B['SONATA_FF_REDUCTION_LEFT']],
    'SONATA_FF_REDUCTION_RIGHT': [r * clip(1 + 0.5 * d['ffr_r'], 0, 2.5) for r in B['SONATA_FF_REDUCTION_RIGHT']],
    'SONATA_PREDICTOR_SPEEDS': list(PRED_SPEEDS),
    'SONATA_PREDICTOR_WEIGHT': [clip(clip(pw0[0] + 0.35 * d['pw0'], 0, 1.2) + 0.35 * d['pwc'], 0, 1.2)]
                               + [clip(pw0[i] + 0.35 * d['pw%d' % i], 0, 1.2) for i in range(5)],
    'SONATA_REQUEST_CENTER_LAT': [B['SONATA_REQUEST_CENTER_LAT'][0] * e('rcl0', 0.4), B['SONATA_REQUEST_CENTER_LAT'][1] * e('rcl1', 0.4)],
    'SONATA_REQUEST_JERK': [B['SONATA_REQUEST_JERK'][0] * e('rj0', 0.4), B['SONATA_REQUEST_JERK'][1] * e('rj1', 0.4)],
    'SONATA_REQUEST_TAU': [clip(0.08 * d['tau%d' % i], 0, 0.35) for i in range(3)],
    'SONATA_CENTER_TAPER_MAX': clip(B['SONATA_CENTER_TAPER_MAX'] + 0.04 * d['ctaper'], 0, 0.2),
    'SONATA_LOW_SPEED_CENTER_TAPER_MAX': clip(B['SONATA_LOW_SPEED_CENTER_TAPER_MAX'] + 0.05 * d['lowtaper'], 0, 0.2),
    'SONATA_CENTER_OUTPUT_TAPER_MAX': clip(B['SONATA_CENTER_OUTPUT_TAPER_MAX'] + 0.03 * d['outtaper'], 0, 0.15),
    'SONATA_CHATTER_THRESHOLD_CENTER': clip(B['SONATA_CHATTER_THRESHOLD_CENTER'] + 0.08 * d['chatter'], 0.05, 0.5),
    'SONATA_TURN_IN_BOOST_LEFT': clip(B['SONATA_TURN_IN_BOOST_LEFT'] + 0.05 * d['tin_l'], 0, 0.35),
    'SONATA_TURN_IN_BOOST_RIGHT': clip(B['SONATA_TURN_IN_BOOST_RIGHT'] + 0.05 * d['tin_r'], 0, 0.35),
    'SONATA_UNWIND_TAPER_LEFT': clip(B['SONATA_UNWIND_TAPER_LEFT'] + 0.06 * d['unw_l'], 0, 0.4),
    'SONATA_UNWIND_TAPER_RIGHT': clip(B['SONATA_UNWIND_TAPER_RIGHT'] + 0.06 * d['unw_r'], 0, 0.4),
    'SONATA_BASE_LAT_ACCEL_FACTOR_MULT': B['SONATA_BASE_LAT_ACCEL_FACTOR_MULT'] * e('laf', 0.05),
    'SONATA_MID_CENTER_TAPER_SPEEDS': [6.0, 9.0, 14.0, 20.0, 24.0],
    'SONATA_MID_CENTER_TAPER_MAX': [0.0] + [clip(0.05 * d['mct%d' % i], 0, 0.3) for i in range(3)] + [0.0],
    'SONATA_MID_CENTER_TAPER_LAT': clip(0.14 * math.exp(0.3 * d['mctlat']), 0.05, 0.4),
  }

def x_current():
  x = np.zeros(len(NAMES))  # pw0 = 1 at 4.5 m/s, others 0 -> identical to the shipped predictor? (7 m/s knot 0)
  return x

def score_cases(pool, cases, overs, base):
  jobs = [('sonata', o, None, c) for o in overs for c in cases]
  res = pool.map(F.run1, jobs, chunksize=3)
  out = []
  for i in range(len(overs)):
    ms = res[i * len(cases):(i + 1) * len(cases)]
    tab = F.table(ms, base, cases)
    unstable = sum(m['center_peak'] >= 1e3 for m in ms) - sum(b['center_peak'] >= 1e3 for b in base)
    out.append((F.objective(tab, max(unstable, 0)), tab))
  return out

if __name__ == '__main__':
  pool = Pool(2)
  cases = F.OPT_CASES
  key = hashlib.sha256(repr(cases).encode()).hexdigest()[:12]
  bp = f'/home/claude/sim5/base_{key}.pkl'
  if os.path.exists(bp):
    base = pickle.load(open(bp, 'rb'))
  else:
    base = F.evaluate(pool, cases, 'old', coords=F.STARPILOT_COORDS); pickle.dump(base, open(bp, 'wb'))
  n = len(NAMES); CK = os.environ.get('CK', '/home/claude/sim5/opt6_state.json')
  rng = np.random.default_rng(11)
  mean = x_current(); sigma = float(os.environ.get('SIGMA', '0.45')); diagC = np.ones(n)
  if os.environ.get('START'):
    seed = json.load(open(os.environ['START']))
    for i, name in enumerate(NAMES):
      if name in seed: mean[i] = seed[name]
  lam = 10; mu = 5; w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1)); w /= w.sum(); mueff = 1 / np.sum(w**2)
  cs = (mueff + 2) / (n + mueff + 5); ds = 1 + cs; cc = 4 / (n + 4); c1 = 2 / ((n + 1.3)**2 + mueff) * (n + 2) / 3
  cmu = min(1 - c1, 2 * (mueff - 2 + 1 / mueff) / ((n + 2)**2 + mueff)) * (n + 2) / 3
  ps = np.zeros(n); pc = np.zeros(n); chiN = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
  g0 = 0; hist = []
  if os.path.exists(CK):
    st = json.load(open(CK)); mean = np.array(st['mean']); sigma = st['sigma']; diagC = np.array(st['diagC']); ps = np.array(st['ps'])
    pc = np.array(st['pc']); best = (st['best'], np.array(st['bestx'])); hist = st['hist']; g0 = st['g'] + 1
    rng = np.random.default_rng(1000 + g0); print('resumed at gen', g0, 'best', round(best[0], 4), flush=True)
    if best[0] >= 1e8:  # case set changed: re-score the previous best on it
      fb, tb = score_cases(pool, cases, [overrides(best[1])], base)[0]
      best = (fb, best[1]); print('previous best re-scored on the new cases', round(fb, 4), 'worst', round(max(tb.values()), 3), flush=True)
  else:
    f0, tab0 = score_cases(pool, cases, [overrides(mean)], base)[0]
    best = (f0, mean.copy()); print('start objective', round(f0, 4), 'worst', round(max(tab0.values()), 3), flush=True)
  t0 = time.time(); gens = int(os.environ.get('GENS', '60'))
  for g in range(g0, gens):
    z = rng.standard_normal((lam, n)); X = np.clip(mean + sigma * z * np.sqrt(diagC), -3, 3)
    scored = score_cases(pool, cases, [overrides(x) for x in X], base)
    f = np.array([s[0] for s in scored]); idx = np.argsort(f)
    if f[idx[0]] < best[0]:
      best = (float(f[idx[0]]), X[idx[0]].copy())
      worst_area = max(scored[idx[0]][1].items(), key=lambda kv: kv[1])
      print('   new best; worst area', worst_area[0], round(100 * (worst_area[1] - 1), 1), '%', flush=True)
    old = mean.copy(); mean = np.sum(w[:, None] * X[idx[:mu]], axis=0)
    y = (mean - old) / sigma
    ps = (1 - cs) * ps + math.sqrt(cs * (2 - cs) * mueff) * y / np.sqrt(diagC)
    hs = np.linalg.norm(ps) / math.sqrt(1 - (1 - cs)**(2 * (g + 1))) < (1.4 + 2 / (n + 1)) * chiN
    pc = (1 - cc) * pc + hs * math.sqrt(cc * (2 - cc) * mueff) * y
    Y = (X[idx[:mu]] - old) / sigma
    diagC = (1 - c1 - cmu) * diagC + c1 * pc**2 + cmu * np.sum(w[:, None] * Y**2, axis=0)
    sigma *= math.exp((cs / ds) * (np.linalg.norm(ps) / chiN - 1))
    hist.append((g, float(f[idx[0]]), float(np.median(f)), best[0]))
    print(f'gen {g} best {f[idx[0]]:.4f} med {np.median(f):.4f} overall {best[0]:.4f} sigma {sigma:.3f} t {time.time()-t0:.0f}s', flush=True)
    json.dump({'mean': mean.tolist(), 'sigma': sigma, 'diagC': diagC.tolist(), 'ps': ps.tolist(), 'pc': pc.tolist(), 'best': best[0],
               'bestx': best[1].tolist(), 'hist': hist, 'g': g}, open(CK + '.tmp', 'w')); os.replace(CK + '.tmp', CK)
    json.dump({'best': best[0], 'x': best[1].tolist(), 'names': NAMES, 'overrides': overrides(best[1])},
              open(os.environ.get('OUT', '/home/claude/sim5/opt6_best.json'), 'w'), indent=1)
  print('DONE', flush=True)
