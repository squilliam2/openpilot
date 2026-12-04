"""Round 4: Sonata controller without lane centering. Low/all-speed authority study.
Adds a model-latency planner variant (the planner sees the car's state plan_lag seconds late, uncompensated),
which is what makes city wander appear; the round-1 planner compensated its delay perfectly."""
import math, sys, types, json, time
import numpy as np
from multiprocessing import Pool
sys.path.insert(0, '/home/claude/sim')
import closed as C
import harness

PLANTS = {'nominal': {}, 'heavy': {'gain_scale': 0.85}, 'light': {'gain_scale': 1.15},
          'slowfast': {'fast_scale': 0.6, 'delay_add': 0.04}, 'creep': {'slow_tau_scale': 1.4}}

from openpilot.starpilot.lateral import sonata_hybrid_shaping as HYB
HYB_DEFAULTS = {k: (list(v) if isinstance(v, list) else v) for k, v in vars(HYB).items() if k.startswith('SONATA_HYBRID_')}


def turn_profile(sign, v, T, radius=14.0, start=5.0, ramp=0.8):
  """A 90 degree intersection turn (14 m radius), demand capped at 1.6 m/s^2 (inside the torque limit)."""
  t = np.arange(0, T, C.DT)
  peak = min(v * v / radius, 1.6)
  hold = max((math.pi / 2 * radius) / v - ramp, 0.5)
  x = np.clip((t - start) / ramp, 0, 1); y = np.clip((start + ramp + hold + ramp - t) / ramp, 0, 1)
  s = np.minimum(x, y)
  return sign * peak * (3 * s**2 - 2 * s**3)


def run(over, v, road, *, plant='nominal', Tp=1.8, plan_lag=0.0, bias=0.0, seed=0, T=30.0, peak=1.5, laf=2.6, delay=0.33,
        kind='sonata', hyb=None, coordinates=None):
  rng = np.random.default_rng(seed)
  if road.startswith('turn'):
    prof = turn_profile(+1 if road == 'turn_left' else -1, v, T)
  else:
    prof = C.road_profile(road, v, T, peak)
  for k, val in HYB_DEFAULTS.items():
    setattr(HYB, k, list(val) if isinstance(val, list) else val)
  for k, val in (hyb or {}).items():
    setattr(HYB, k, list(val) if isinstance(val, (list, tuple)) else val)
  p, pol = C.make_controller(kind, over, laf)
  if coordinates:
    p.route_flm_effects = C.route_effects(coordinates, 'sonata' if kind == 'sonata' else 'starpilot')
  P = C.Plant2(**PLANTS[plant]); P.bias = bias
  lim = C.HyundaiLimiter(); vm = harness.VM()
  params = types.SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  n = int(T / C.DT)
  jitter = C.shaped_noise(n // 5 + 2, C.NOISE_BANDS['low' if v < 20 else 'high'], rng, scale=1.0)
  y = psi = 0.0; curv_cmd = 0.0; L = max(v * Tp, 8.0)
  cf = 1.0 / (1 + 0.0012 * v * v)
  q = math.radians(0.1) * v * v / (14.8 * 2.84) * cf
  lagk = int(round(plan_lag / C.DT)); hist = [(0.0, 0.0, 0.0)] * (lagk + 1)
  ys = np.zeros(n); acts = np.zeros(n); dess = np.zeros(n); tqs = np.zeros(n)
  for k in range(n):
    if k % 5 == 0:
      yo, po, ao = hist[0]
      kr = prof[min(k + int(delay / C.DT), n - 1)] / v**2
      dk = ao / v**2 - prof[k] / v**2
      y_p = yo + v * po * delay + 0.5 * v * v * dk * delay**2
      psi_p = po + v * dk * delay
      curv_cmd = kr - 2.0 * (y_p + L * psi_p) / L**2 + jitter[k // 5] / v**2
    meas = round(P.a / q) * q
    angle = meas / (v**2) / vm.K * (1 + 0.0012 * v * v)
    cs = types.SimpleNamespace(vEgo=v, aEgo=0.0, steeringAngleDeg=math.degrees(angle), steeringPressed=False,
                               leftBlinker=False, rightBlinker=False)
    effects = getattr(p, 'route_flm_effects', None)
    if effects is not None:
      effects.source.begin_frame(1_000_000_000 + k * 10_000_000)
    torque, _, _ = pol.update(True, cs, vm, params, False, curv_cmd, False, delay)
    u = lim.step(-torque)
    p.reported_steering_torque = -u  # the car reports the torque it actually sent (the Sonata predictor reads it)
    a = P.step(u, v)
    dk = a / v**2 - prof[k] / v**2
    psi += v * dk * C.DT; y += v * psi * C.DT
    hist.append((y, psi, a)); hist.pop(0)
    ys[k] = y; acts[k] = a; dess[k] = curv_cmd * v * v; tqs[k] = u
  m = C.metrics(ys, acts, dess, tqs, prof)
  k0 = int(4.0 / C.DT)
  m['deliver'] = float(np.sum(acts[k0:] * dess[k0:]) / max(np.sum(dess[k0:] ** 2), 1e-9))
  if not all(np.isfinite(list(m.values()))) or m['center_peak'] > 5:
    m = {k: 1e3 for k in m}
  return m

def job(a):
  name, over, v, road, plant, Tp, lag, seed = a
  return (name, v, road, plant, Tp, lag, seed), run(over, v, road, plant=plant, Tp=Tp, plan_lag=lag, seed=seed)

if __name__ == '__main__':
  t = time.time(); print(run(None, 4.5, 'straight', plan_lag=0.15), time.time() - t)
