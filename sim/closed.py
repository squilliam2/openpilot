"""Closed-loop lateral simulator for the Sonata Hybrid.

road curvature -> delay-compensated pure-pursuit planner (stand-in for the driving model, 20 Hz, colored jitter)
 -> real StarPilot policy code (100 Hz) -> Hyundai CAN torque rate/driver limits -> identified steering plant
 -> vehicle-in-lane kinematics -> back to the planner.
Plant: a'' = K*(u + bias - (a)/G(v) - c*a' - Fc*tanh(a'/0.05)), fitted on 23 rlog segments (held-out VAF ~0.91).
"""
import math, types, json, sys
import numpy as np
sys.path.insert(0, '/home/claude/sim')
import harness  # installs stubs
from openpilot.starpilot.lateral import sonata_shaping as shaping
import importlib as _il
_stub = sys.modules['openpilot.starpilot.flm.torque_stages']
for _k in [k for k in list(sys.modules) if k.startswith('openpilot.starpilot.flm')]:
  del sys.modules[_k]
_real = _il.import_module('openpilot.starpilot.flm.torque_stages')
for _name in ('apply_stages', 'apply_selected_friction', 'apply_selected_deadzone'):
  setattr(_stub, _name, getattr(_real, _name))  # policies hold the stub module: route their hooks to the real code
from openpilot.starpilot.flm.offroad_runtime import RouteEffects
from openpilot.starpilot.flm.offroad_store import RouteScope
from openpilot.starpilot.flm.offroad_surface import NAMES as ROUTE_NAMES_ALL
from openpilot.starpilot.flm.offroad_runtime import NAMES as ROUTE_NAMES

# The user's saved Auto Learn coordinates with the StarPilot controller (route 28 learningEvidence, route.configured.*)
USER_COORDINATES = {'ff_gain_right': 0.04, 'turn_in_boost_left': 0.05, 'turn_in_boost_right': 0.04, 'unwind_taper_left': 0.055,
                    'unwind_taper_right': 0.06, 'center_taper_max': 0.012, 'highway_center_taper_max': 0.005,
                    'center_deadband_low_deg': 0.006, 'center_deadband_mid_deg': 0.01138, 'center_deadband_fast_deg': 0.017,
                    'center_deadband_highway_deg': 0.021, 'friction_threshold_low': 0.002, 'friction_threshold_mid': 0.004,
                    'friction_threshold_fast': 0.005, 'friction_threshold_highway': 0.006}


RouteScope.validate = lambda self: self  # sim only: identity bookkeeping, not part of the effect math


def route_effects(coordinates, mode='starpilot'):
  values = tuple((n, float(coordinates.get(n, 0.0))) for n in ROUTE_NAMES)
  scope = RouteScope('a' * 64, 'sim-controller', 'b' * 64, 'c' * 64, '0', 'native', 'torque')  # label only; effects identical
  owner = RouteEffects(scope, values, ())
  owner.frame_allowed = True
  return owner

DT = 0.01
PLANT = json.load(open('/home/claude/sysid/plant_lin.json'))
SHAPING_DEFAULTS = {k: (list(v) if isinstance(v, list) else v) for k, v in vars(shaping).items() if k.startswith('SONATA_')}


class Plant:
  def __init__(self, G_knots, K, damp, Fc, bias=0.0):
    self.VK = np.array(PLANT['VK']); self.G = np.array(G_knots); self.K, self.c, self.Fc, self.bias = K, damp, Fc, bias
    self.a = 0.0; self.r = 0.0
  def step(self, u, v, dt=DT):
    G = float(np.interp(v, self.VK, self.G))
    acc = self.K * (u + self.bias - self.a / G - self.c * self.r - self.Fc * math.tanh(self.r / 0.05))
    self.r += acc * dt; self.a += self.r * dt
    return self.a


PLANT2 = json.load(open('/home/claude/sysid/plant2.json'))


# Dec 4 check against the owner's Dec 3 drives (76,000 engaged frames, no driver steering): the car's own logged torque
# replayed through this plant, compared with how the car actually responded. Per speed, the ratio real / simulated.
# Below 15 mph the plant above overstated the car's response 1.3 to 3.5 times (it held the 11 mph gain constant down
# to a standstill), which made turns look far easier in the simulator than on the road. Set REAL_GAIN = False to
# reproduce the earlier (uncorrected) results.
REAL_GAIN = True
MEASURED_GAIN_SPEEDS = [1.0, 2.5, 3.5, 4.5, 5.6, 6.4, 8.0, 11.0, 13.5, 16.0, 18.0, 20.0, 23.0, 26.0, 30.0, 32.0, 35.0]
MEASURED_GAIN = [0.15, 0.28, 0.37, 0.52, 0.76, 0.90, 1.05, 1.0, 0.97, 0.89, 0.80, 0.72, 0.86, 1.0, 1.05, 1.2, 1.35]


def measured_gain(v):
  return float(np.interp(v, MEASURED_GAIN_SPEEDS, MEASURED_GAIN)) if REAL_GAIN else 1.0


def deliverable(v):
  """Steady lateral acceleration (m/s^2) the car reaches at full torque (nominal plant), for keeping test roads possible."""
  mid, high = PLANT2['mid'], PLANT2['high']
  return float(np.interp(v, Plant2.DC_SPEEDS, [2.1, 2.4, mid[0] + mid[2], high[0] + high[2]])) * measured_gain(v)


class Plant2:
  """Frequency-response-fitted plant: dead time, then a fast path in parallel with a slow (~1 s) creep.
  Fitted to the indirect torque->lateral-accel response measured on the logged drives (0.05-1.5 Hz)."""
  DC_SPEEDS = [5.0, 12.0, 21.0, 31.0]
  def __init__(self, gain_scale=1.0, fast_scale=1.0, slow_tau_scale=1.0, delay_add=0.0, bias=0.0):
    self.mid = PLANT2['mid']; self.high = PLANT2['high']
    self.gain_scale, self.fast_scale, self.slow_tau_scale, self.delay_add, self.bias = gain_scale, fast_scale, slow_tau_scale, delay_add, bias
    self.xf = self.xs = 0.0; self.buf = [0.0] * 64; self.a = 0.0
  def _params(self, v):
    w = float(np.clip((v - 21.0) / 10.0, 0.0, 1.0))
    Gf, tf, Gs, ts, d = [(1 - w) * m + w * h for m, h in zip(self.mid, self.high)]
    dc_mid = self.mid[0] + self.mid[2]
    dc = float(np.interp(v, self.DC_SPEEDS, [2.1, 2.4, dc_mid, self.high[0] + self.high[2]]))
    k = dc / (Gf + Gs) * self.gain_scale * measured_gain(v)
    return Gf * k * self.fast_scale, max(tf, 0.02), Gs * k, ts * self.slow_tau_scale, d + self.delay_add
  def step(self, u, v, dt=DT):
    Gf, tf, Gs, ts, d = self._params(v)
    self.buf.append(u + self.bias); self.buf.pop(0)
    ud = self.buf[-1 - min(int(round(d / dt)), len(self.buf) - 1)]
    self.xf += (Gf * ud - self.xf) * min(dt / tf, 1.0)
    self.xs += (Gs * ud - self.xs) * dt / ts
    self.a = self.xf + self.xs
    return self.a


class HyundaiLimiter:
  MAX, UP, DOWN = 384, 3, 7
  def __init__(self): self.last = 0
  def step(self, torque_norm):
    want = int(round(float(np.clip(torque_norm, -1, 1)) * self.MAX))
    last = self.last
    if last > 0:
      want = int(np.clip(want, max(last - self.DOWN, -self.UP), last + self.UP))
    else:
      want = int(np.clip(want, last - self.UP, min(last + self.DOWN, self.UP)))
    self.last = want
    return want / self.MAX


def colored_noise(n, sigma, corner_hz, rng, dt=0.05):
  a = math.exp(-2 * math.pi * corner_hz * dt)
  w = rng.standard_normal(n); x = np.zeros(n)
  for k in range(1, n): x[k] = a * x[k - 1] + w[k]
  return x / (np.std(x) + 1e-9) * sigma


NOISE_BANDS = {  # model request jitter (m/s^2 RMS per band), calibrated on the 23 logged segments
  'high': {(0.15, 0.4): 0.030, (0.4, 1.0): 0.028, (1.0, 3.0): 0.011},
  'low': {(0.15, 0.4): 0.027, (0.4, 1.0): 0.010, (1.0, 3.0): 0.0055},
}


def shaped_noise(n, bands, rng, dt=0.05, scale=1.0):
  f = np.fft.rfftfreq(n, dt); spec = np.zeros(len(f), complex)
  for (lo, hi), rms in bands.items():
    m = (f >= lo) & (f < hi)
    if not m.any():
      continue
    ph = rng.uniform(0, 2 * math.pi, m.sum())
    spec[m] = np.exp(1j * ph)
    x = np.fft.irfft(np.where(m, spec, 0), n)
    spec[m] *= scale * rms / (np.std(x) + 1e-12)
  return np.fft.irfft(spec, n)


def road_profile(kind, v, T, peak):
  """Lateral accel of the road (m/s^2, +left) as a function of time."""
  t = np.arange(0, T, DT)
  ramp = 1.6 if v < 12 else 2.5
  def bump(t0, hold, sgn):
    x = np.clip((t - t0) / ramp, 0, 1); y = np.clip((t0 + ramp + hold + ramp - t) / ramp, 0, 1)
    s = np.minimum(x, y)
    return sgn * peak * (3 * s**2 - 2 * s**3)
  if kind == 'straight':
    return np.zeros_like(t)
  if kind == 'left':
    return bump(6.0, 7.0, +1)
  if kind == 'right':
    return bump(6.0, 7.0, -1)
  if kind == 's':
    return bump(5.0, 3.0, +1) + bump(5.0 + 2 * ramp + 3.0 + 0.5, 3.0, -1)
  if kind == 'gentle':
    return 0.25 * peak * np.sin(2 * math.pi * t / 18.0) * (t > 3)
  raise ValueError(kind)


def apply_overrides(over):
  for k, v in SHAPING_DEFAULTS.items():
    setattr(shaping, k, list(v) if isinstance(v, list) else v)
  for k, v in (over or {}).items():
    if k.startswith('SONATA_'):
      setattr(shaping, k, list(v) if isinstance(v, (list, tuple)) else v)


def make_controller(kind, over, laf):
  apply_overrides(over)
  p, pol = harness.make('sonata' if kind == 'sonata' else 'old')
  p.torque_params.latAccelFactor = laf * (getattr(pol, 'FACTOR_MULT', 1.0) if kind != 'sonata' else 1.0)
  if kind == 'sonata':
    kp = [shaping.SONATA_GAIN_SPEEDS, shaping.SONATA_KP]
    p.pid._k_p = [list(kp[0]), list(kp[1])]
    p.pid._k_i = [list(shaping.SONATA_GAIN_SPEEDS), list(shaping.SONATA_KI)]
    p.pid._k_d = [list(shaping.SONATA_GAIN_SPEEDS), list(shaping.SONATA_KD)]
    p.torque_params.latAccelFactor = laf * shaping.SONATA_BASE_LAT_ACCEL_FACTOR_MULT
  p.update_limits()
  return p, pol


def run(kind, v, road, *, over=None, plant=None, Tp=1.8, noise=1.0, bias=0.0, seed=0, T=30.0, laf=2.6, delay=0.33,
        sr=14.8, wb=2.84, record=False, coordinates=None):
  rng = np.random.default_rng(seed)
  p, pol = make_controller(kind, over, laf)
  if coordinates:
    p.route_flm_effects = route_effects(coordinates, 'sonata' if kind == 'sonata' else 'starpilot')
  P = plant or Plant2()
  P.bias = bias
  if isinstance(P, Plant):
    P.a = 0.0; P.r = 0.0
  lim = HyundaiLimiter(); vm = harness.VM()
  params = types.SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  n = int(T / DT); a_road = road
  jitter = shaped_noise(n // 5 + 2, NOISE_BANDS['low' if v < 20 else 'high'], rng, scale=noise)
  y = psi = 0.0; curv_cmd = 0.0
  L = max(v * Tp, 8.0)
  cf = 1.0 / (1 + 0.0012 * v * v)
  q = math.radians(0.1) * v * v / (sr * wb) * cf  # Hyundai SAS 0.1 deg resolution in lat-accel units
  out = np.zeros((n, 6)) if record else None
  ys = np.zeros(n); acts = np.zeros(n); dess = np.zeros(n); tqs = np.zeros(n)
  for k in range(n):
    t = k * DT
    if k % 5 == 0:
      kr = a_road[min(k + int(delay / DT), n - 1)] / v**2
      kc = P.a / v**2
      dk = kc - a_road[k] / v**2
      y_p = y + v * psi * delay + 0.5 * v * v * dk * delay**2
      psi_p = psi + v * dk * delay
      curv_cmd = kr - 2.0 * (y_p + L * psi_p) / L**2 + jitter[k // 5] / v**2
    meas = round(P.a / q) * q
    angle = meas / (v**2) / vm.K * (1 + 0.0012 * v * v)
    cs = types.SimpleNamespace(vEgo=v, aEgo=0.0, steeringAngleDeg=math.degrees(angle), steeringPressed=False, leftBlinker=False,
                               rightBlinker=False)
    effects = getattr(p, 'route_flm_effects', None)
    if effects is not None:
      effects.source.begin_frame(1_000_000_000 + k * 10_000_000)  # the runtime starts every 100 Hz control frame
    torque, _, log = pol.update(True, cs, vm, params, False, curv_cmd, False, delay)
    u = lim.step(-torque)
    a = P.step(u, v)
    dk = a / v**2 - a_road[k] / v**2
    psi += v * dk * DT; y += v * psi * DT
    ys[k] = y; acts[k] = a; dess[k] = curv_cmd * v * v; tqs[k] = u
  return ys, acts, dess, tqs


def band_rms(x, lo, hi, fs=1 / DT):
  x = x - x.mean(); f = np.fft.rfftfreq(len(x), 1 / fs); X = np.fft.rfft(x * np.hanning(len(x)))
  m = (f >= lo) & (f < hi)
  return float(np.sqrt(2 * np.sum(np.abs(X[m])**2)) / len(x) * math.sqrt(8 / 3))


def metrics(ys, acts, dess, tqs, road, skip=4.0):
  k = int(skip / DT)
  y, a, d, u, r = ys[k:], acts[k:], dess[k:], tqs[k:], road[k:]
  curve = np.abs(r) > 0.3 * max(np.abs(r).max(), 1e-6)
  return {
    'center_rms': float(np.sqrt(np.mean(y**2))),
    'center_peak': float(np.max(np.abs(y))),
    'curve_drift': float(np.max(np.abs(y[curve]))) if curve.any() else 0.0,
    'pingpong': band_rms(y, 0.12, 1.0),          # lane-position oscillation (m)
    'wobble': band_rms(a, 0.4, 3.0),             # lateral-accel oscillation felt in the seat (m/s^2)
    'track_rms': float(np.sqrt(np.mean((d - a)**2))),
    'torque_rate': float(np.sqrt(np.mean((np.diff(u) / DT)**2))),
  }
