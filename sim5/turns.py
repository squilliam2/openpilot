"""Turn and curve stress test: Sonata vs the StarPilot controller (your Auto Learn values).
Intersection turns of 8-30 m radius (demand up to 4 m/s^2, past the torque limit at low speed) and road curves
of 1.5-3 m/s^2 at 20-72 mph, on the nominal, heavy and light plants. Reports success (stays within 0.5 m of the
path), lane departures (> 0.9 m), going wide, torque used and time at the torque limit."""
import sys, json, math, itertools
import numpy as np
from multiprocessing import Pool
sys.path.insert(0, '/home/claude/sim5'); sys.path.insert(0, '/home/claude/sim4')
import frame as F, lowspeed as L
C = L.C
CUR = {'radius': 14.0, 'cap': 1.6}

def turn_profile(sign, v, T, radius=None, start=5.0, ramp=0.8):
  radius = CUR["radius"]; t = np.arange(int(T / C.DT)) * C.DT
  peak = min(v * v / radius, CUR['cap'])
  hold = max((math.pi / 2 * radius) / v - ramp, 0.5)
  x = np.clip((t - start) / ramp, 0, 1); y = np.clip((start + ramp + hold + ramp - t) / ramp, 0, 1)
  s = np.minimum(x, y)
  return sign * peak * (3 * s**2 - 2 * s**3)
L.turn_profile = turn_profile

_metrics = C.metrics
def metrics(ys, acts, dess, tqs, road, skip=4.0):
  m = _metrics(ys, acts, dess, tqs, road, skip)
  k = int(skip / C.DT); y, u, r, a = ys[k:], tqs[k:], road[k:], acts[k:]
  big = np.abs(r) > 0.3 * max(np.abs(r).max(), 1e-6)
  m['wide'] = float(np.max(-np.sign(r[big]) * y[big])) if big.any() else 0.0
  m['torque_peak'] = float(np.max(np.abs(u)))
  m['torque_mean_turn'] = float(np.mean(np.abs(u[big]))) if big.any() else 0.0
  m['at_limit'] = float(np.mean(np.abs(u[big]) > 0.97)) if big.any() else 0.0
  m['delivered'] = float(np.sum(np.abs(a[big])) / max(np.sum(np.abs(r[big])), 1e-9)) if big.any() else 1.0
  CUR['last'] = dict(m)
  return m
C.metrics = metrics

TURNS = [(v, R, side, plant) for v, R, side, plant in itertools.product([1.5, 2.5, 3.5, 4.5, 6.0, 7.5], [8, 10, 14, 20, 30],
         ['turn_left', 'turn_right'], ['nominal', 'heavy', 'light']) if v * v / R >= 0.25]
CURVES = list(itertools.product([9.0, 12.0, 18.0, 25.0, 32.0], ['left', 'right', 's'], [1.5, 2.0, 2.5, 3.0], ['nominal', 'heavy', 'light']))

def job(a):
  m = _job(a)
  if m['center_peak'] >= 1e3 and 'last' in CUR and np.isfinite(CUR['last']['center_peak']):
    m = dict(CUR['last'], unstable=float(not all(np.isfinite(list(CUR['last'].values())))))
  return m

def _job(a):
  CUR.pop('last', None)
  kind, over, coords, case = a
  if case[0] == 'turn':
    _, v, R, side, plant = case
    CUR['radius'], CUR['cap'] = float(R), 4.0
    hold = max((math.pi / 2 * R) / v - 0.8, 0.5)
    T = float(max(20, math.ceil(5.0 + hold + 1.6 + 5.0)))
    return L.run(over, v, side, plant=plant, plan_lag=0.15, seed=3, peak=1.5, T=T, laf=F.LAF, kind=kind, coordinates=coords)
  _, v, road, pk, plant = case
  return L.run(over, v, road, plant=plant, plan_lag=0.15, seed=3, peak=pk, T=24.0, laf=F.LAF, kind=kind, coordinates=coords)

CASES = [('turn',) + c for c in TURNS] + [('curve',) + c for c in CURVES]

def evaluate(pool, kind, over=None, coords=None):
  return pool.map(job, [(kind, over, coords, c) for c in CASES], chunksize=2)

def summary(ms, cases=CASES):
  out = {}
  for group in ('turn', 'curve'):
    sel = [(c, m) for c, m in zip(cases, ms) if c[0] == group]
    pk = np.array([m['center_peak'] for _, m in sel]); wide = np.array([m['wide'] for _, m in sel])
    out[group] = {'n': len(sel), 'success_0.5m': float(np.mean(pk < 0.5)), 'departures_0.9m': int(np.sum(pk > 0.9)),
                  'mean_peak_error_m': float(np.mean(np.minimum(pk, 3))), 'mean_going_wide_m': float(np.mean(np.clip(wide, 0, 3))),
                  'mean_torque_in_turn': float(np.mean([m['torque_mean_turn'] for _, m in sel])),
                  'mean_time_at_limit': float(np.mean([m['at_limit'] for _, m in sel])),
                  'mean_delivered': float(np.mean([min(m['delivered'], 2) for _, m in sel]))}
  return out

if __name__ == '__main__':
  pool = Pool(2)
  runs = {'starpilot': evaluate(pool, 'old', coords=F.STARPILOT_COORDS), 'sonata_round5': evaluate(pool, 'sonata')}
  for path in sys.argv[1:]:
    runs[path] = evaluate(pool, 'sonata', over=json.load(open(path))['overrides'])
  json.dump({'cases': CASES, 'runs': runs}, open('/home/claude/sim5/turns_out.json', 'w'))
  for name, ms in runs.items():
    print(name, json.dumps(summary(ms), indent=None))
