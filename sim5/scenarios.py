"""More road scenarios: highway lane changes, roundabouts, hairpins, tightening ramps, winding roads,
crosswind gusts and banked/crowned curves. Each is a lateral-acceleration demand profile (and, for gusts and
banking, a road push on the car) run through the same simulator as everything else."""
import sys, math, itertools
import numpy as np
sys.path.insert(0, '/home/claude/sim5'); sys.path.insert(0, '/home/claude/sim4')
import frame as F, lowspeed as L, turns as TS
C = L.C
DT = C.DT

def _smooth(s):
  s = np.clip(s, 0, 1); return 3 * s**2 - 2 * s**3

def _arc(t, start, dur, level, ramp=0.6):
  return level * np.minimum(_smooth((t - start) / ramp), _smooth((start + dur - t) / ramp))

def profile(kind, v, T, p):
  t = np.arange(int(T / DT)) * DT
  if kind == 'lane_change':
    D, sign = p['dur'], p['sign']; s = np.clip((t - 5.0) / D, 0, 1)
    a = 3.6 * (60 * s - 180 * s**2 + 120 * s**3) / D**2
    return sign * np.where((t >= 5.0) & (t <= 5.0 + D), a, 0.0)
  if kind == 'roundabout':
    Re, Rc = 12.0, 18.0
    t1 = (math.radians(30) * Re) / v; t2 = (math.radians(270) * Rc) / v
    out = -_arc(t, 5.0, t1 + 0.6, min(v * v / Re, 3.0))
    out += _arc(t, 5.0 + t1, t2 + 0.6, min(v * v / Rc, 3.0))
    out += -_arc(t, 5.0 + t1 + t2, t1 + 0.6, min(v * v / Re, 3.0))
    return out
  if kind == 'hairpin':
    R = p['R']; th = (math.pi * R) / v; lev = min(v * v / R, 3.0)
    return _arc(t, 5.0, th + 0.8, lev, 0.8) - _arc(t, 5.0 + th + 1.8, th + 0.8, lev, 0.8)
  if kind == 'ramp':
    sign = p['sign']; top = p['top']
    up = np.interp(t, [5.0, 5.8, 11.8, 14.8, 16.8], [0.0, 0.5, top, top, 0.0])
    return sign * up
  if kind == 'winding':
    per, amp = p['period'], p['amp']
    env = np.minimum(_smooth((t - 4.0) / 1.0), _smooth((4.0 + 4 * per - t) / 1.0))
    return amp * np.sin(2 * math.pi * (t - 4.0) / per) * env
  if kind in ('gusts', 'banked'):
    if kind == 'gusts':
      return np.zeros_like(t)
    return p['sign'] * _arc(t, 5.0, 10.0, 1.5, 1.0)
  raise ValueError(kind)

def bias_schedule(kind, v, T, p, prof):
  n = int(T / DT); t = np.arange(n) * DT
  if kind == 'gusts':
    rng = np.random.default_rng(p['seed']); b = np.zeros(n)
    for k, start in enumerate(np.arange(5.0, T - 3.0, 4.0)):
      b += rng.choice([-1, 1]) * 0.04 * np.minimum(_smooth((t - start) / 0.3), _smooth((start + 1.5 - t) / 0.3))
    return b
  if kind == 'banked':
    return p['push'] * np.abs(prof) / 1.5 * np.sign(prof + 1e-12)
  return None

class SchedPlant(C.Plant2):
  def __init__(self, *a, **k):
    super().__init__(*a, **k); self._k = 0
  def step(self, u, v):
    sched = TS.CUR.get('bias')
    if sched is not None:
      self.bias = float(sched[min(self._k, len(sched) - 1)])
    self._k += 1
    return super().step(u, v)
C.Plant2 = SchedPlant

_turn_profile = TS.turn_profile
def turn_profile(sign, v, T, *a, **k):
  prof = TS.CUR.get('prof')
  return prof if prof is not None else _turn_profile(sign, v, T, *a, **k)
L.turn_profile = turn_profile

PLANTS = ['nominal', 'heavy', 'light']
SCEN = []
for v, sign, dur, pl in itertools.product([18.0, 25.0, 32.0], [1, -1], [3.5, 5.0], PLANTS):
  SCEN.append(('lane_change', v, {'sign': sign, 'dur': dur}, pl))
for v, pl in itertools.product([4.0, 5.5, 7.0], PLANTS):
  SCEN.append(('roundabout', v, {}, pl))
for v, R, pl in itertools.product([4.5, 6.0, 8.0], [12.0, 18.0], PLANTS):
  SCEN.append(('hairpin', v, {'R': R}, pl))
for v, top, sign, pl in itertools.product([12.0, 16.0, 20.0], [2.0, 2.6], [1, -1], PLANTS):
  SCEN.append(('ramp', v, {'top': top, 'sign': sign}, pl))
for v, per, amp, pl in itertools.product([12.0, 18.0, 25.0], [4.0, 7.0], [1.0, 1.8], PLANTS):
  SCEN.append(('winding', v, {'period': per, 'amp': amp}, pl))
for v, seed, pl in itertools.product([25.0, 32.0, 38.0], [1, 2], PLANTS):
  SCEN.append(('gusts', v, {'seed': seed}, pl))
for v, sign, push, pl in itertools.product([12.0, 20.0, 28.0], [1, -1], [0.03, -0.03], PLANTS):
  SCEN.append(('banked', v, {'sign': sign, 'push': push}, pl))

def T_of(kind, v, p):
  if kind == 'roundabout':
    return float(math.ceil(5 + (2 * math.radians(30) * 12 + math.radians(270) * 18) / v + 8))
  if kind == 'hairpin':
    return float(math.ceil(5 + 2 * (math.pi * p['R']) / v + 8))
  if kind == 'winding':
    return float(math.ceil(4 + 4 * p['period'] + 6))
  return 24.0

def job(a):
  kind_ctrl, over, coords, case = a
  kind, v, p, plant = case
  T = T_of(kind, v, p)
  prof = profile(kind, v, T, p)
  TS.CUR['prof'] = prof
  TS.CUR['bias'] = bias_schedule(kind, v, T, p, prof)
  try:
    TS.CUR.pop('last', None)
    m = L.run(over, v, 'turn_left', plant=plant, plan_lag=0.15, seed=5, peak=1.5, T=T, laf=F.LAF, kind=kind_ctrl, coordinates=coords)
    if m['center_peak'] >= 1e3 and 'last' in TS.CUR and np.isfinite(TS.CUR['last']['center_peak']):
      m = dict(TS.CUR['last'])
    return m
  finally:
    TS.CUR['prof'] = None; TS.CUR['bias'] = None

def table(ms, base, cases=SCEN):
  rows = {}
  for c, a, b in zip(cases, ms, base):
    if a['center_peak'] > 1.5 and b['center_peak'] > 1.5:
      continue
    for metric, eps in (('peak_error', 0.05), ('pingpong', 0.002), ('wobble', 0.003)):
      key = 'center_peak' if metric == 'peak_error' else metric
      rows.setdefault((c[0], metric), []).append((min(a[key], 3) + eps) / (min(b[key], 3) + eps))
  return {(k[0], 'scenario', k[1]): float(np.exp(np.mean(np.log(v)))) for k, v in rows.items()}

def penalty(ms, base):
  return float(sum(max(0.0, min(a['center_peak'], 3.0) - max(0.9, b['center_peak'])) for a, b in zip(ms, base)))
