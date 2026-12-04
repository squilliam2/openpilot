"""Sonata controller vs the StarPilot controller (as you drove it) in the simulator fitted to your logs."""
import sys, json, itertools, math
import numpy as np
sys.path.insert(0, '/home/claude/sim4')
import lowspeed as L
C = L.C
# The search's settings are offsets from these values. Frozen (Dec 2) at the controller the search started from, so a
# point means the same controller after new values are written into the car's file.
B = json.load(open('/home/claude/sim5/param_base.json'))

# Your StarPilot Auto Learn values (Galaxy, Nov 30 / Dec 1 export).
STARPILOT_COORDS = dict(C.USER_COORDINATES)
STARPILOT_COORDS.update({'ff_gain_right': 0.045, 'turn_in_boost_left': 0.055, 'turn_in_boost_right': 0.04,
                         'unwind_taper_left': 0.06, 'unwind_taper_right': 0.065, 'center_taper_max': 0.012,
                         'highway_center_taper_max': 0.005, 'deadband_low': 0.006, 'deadband_mid': 0.01138,
                         'deadband_fast': 0.017, 'deadband_highway': 0.021, 'friction_threshold_low': 0.002,
                         'friction_threshold_mid': 0.004, 'friction_threshold_fast': 0.005, 'friction_threshold_highway': 0.006})
LAF = 2.465  # learned factor in Galaxy now

SPEEDS = [0.45, 1.0, 2.5, 4.5, 7.0, 9.0, 12.0, 18.0, 25.0, 32.0, 37.0, 40.2]  # 1 to 90 mph
ROADS = ['straight', 'left', 'right', 's', 'gentle']
TURN_SPEEDS = [2.5, 3.5, 4.5]

def peak(v): return min(1.5 if v < 30 else 1.0, 0.1 * v * v, 0.8 * C.deliverable(v))  # a road the car can steer at all

def make_cases(plants, lags, seeds=1, turns=True):
  out = []
  i = 0
  for v, road, plant, lag in itertools.product(SPEEDS, ROADS, plants, lags):
    for s in range(seeds):
      out.append((v, road, plant, lag, 0.0, (i + s) % 7)); i += 1
  for v, plant in itertools.product(SPEEDS, plants):
    out.append((v, 'straight', plant, lags[-1], 0.03, i % 7)); i += 1  # road crown push
  if turns:
    for v, road, plant, lag in itertools.product(TURN_SPEEDS, ('turn_left', 'turn_right'), plants, lags):
      out.append((v, road, plant, lag, 0.0, i % 7)); i += 1
  return out

OPT_CASES = make_cases(['nominal', 'slowfast', 'heavy', 'light'], [0.15])
FULL_CASES = make_cases(['nominal', 'heavy', 'light', 'slowfast', 'creep'], [0.0, 0.15])

# Dec 2 (owner): narrower speed bands, each with at least two test speeds, so no speed range can hide behind a better
# one in the same band. Added after the original cases so their order (and the stored StarPilot results) is kept.
EXTRA_SPEEDS = [5.5, 6.5, 8.0, 10.5, 13.5, 15.0, 20.0, 21.5, 24.0, 28.0, 30.5]  # 12, 15, 18, 23, 30, 34, 45, 48, 54, 63, 68 mph
EXTRA_TURN_SPEEDS = [5.5, 6.5]  # turns taken at 12 and 15 mph (common in the owner's drives)

def make_extra(plants, lags, start):
  out = []
  i = start
  for v, road, plant, lag in itertools.product(EXTRA_SPEEDS, ROADS, plants, lags):
    out.append((v, road, plant, lag, 0.0, i % 7)); i += 1
  for v, plant in itertools.product(EXTRA_SPEEDS, plants):
    out.append((v, 'straight', plant, lags[-1], 0.03, i % 7)); i += 1
  for v, road, plant, lag in itertools.product(EXTRA_TURN_SPEEDS, ('turn_left', 'turn_right'), plants, lags):
    out.append((v, road, plant, lag, 0.0, i % 7)); i += 1
  return out

FULL_CASES = FULL_CASES + make_extra(['nominal', 'heavy', 'light', 'slowfast', 'creep'], [0.0, 0.15], len(FULL_CASES))

def run1(a):
  kind, over, coords, (v, road, plant, lag, bias, seed) = a
  T = 20.0
  m = L.run(over, v, road, plant=plant, plan_lag=lag, bias=bias, seed=seed, peak=peak(v), T=T, laf=LAF,
            kind=kind, coordinates=coords)
  return m

def evaluate(pool, cases, kind='sonata', over=None, coords=None):
  return pool.map(run1, [(kind, over, coords, c) for c in cases], chunksize=3)

METRICS = ('center_rms', 'curve_drift', 'pingpong', 'wobble', 'track_rms', 'torque_rate')
EPS = {'center_rms': 0.005, 'curve_drift': 0.01, 'pingpong': 0.002, 'wobble': 0.003, 'track_rms': 0.01, 'torque_rate': 0.05}

BANDS = [(2.25, '1-5mph'), (4.6, '5-10mph'), (6.75, '10-15mph'), (9.1, '15-20mph'), (12.1, '20-27mph'), (15.7, '27-35mph'),
         (20.2, '35-45mph'), (24.6, '45-55mph'), (29.1, '55-65mph'), (33.6, '65-75mph'), (float('inf'), '75-90mph')]

def band_of(v):
  return next(name for top, name in BANDS if v < top)

def kind_of(road):
  return 'straight' if road == 'straight' else 'turns' if road.startswith('turn') else 'curves'

def table(new, base, cases):
  rows = {}
  for m, b, c in zip(new, base, cases):
    if m['center_peak'] > 1.5 and b['center_peak'] > 1.5:
      continue  # both left the lane (torque limit on a too-weak car): no controller can be compared there
    key = (band_of(c[0]), kind_of(c[1]))
    rows.setdefault(key, []).append({k: (m[k] + EPS[k]) / (b[k] + EPS[k]) for k in METRICS})
  out = {}
  for key, rs in rows.items():
    for k in METRICS:
      if k == 'curve_drift' and key[1] == 'straight':
        continue
      out[(key[0], key[1], k)] = float(np.exp(np.mean(np.log([r[k] for r in rs]))))
  return out

def objective(tab, unstable=0):
  vals = np.array(list(tab.values()))
  # smooth maximum (log-sum-exp, 2 % temperature) so the optimiser sees every area that is close to the worst
  worst = float(0.02 * np.log(np.sum(np.exp((vals - vals.max()) / 0.02))) + vals.max())
  # minimax: push the worst area under 1, then everything down; soft penalty for any area above 0.97
  return worst + 0.5 * float(np.mean(vals)) + 2.0 * float(np.mean(np.maximum(vals - 0.97, 0))) + 10.0 * unstable

def show(tab, top=None):
  items = sorted(tab.items(), key=lambda kv: -kv[1])
  for (band, kind, k), r in (items[:top] if top else items):
    print(f'  {band:9s} {kind:8s} {k:12s} {100 * (r - 1):+6.1f}%')
