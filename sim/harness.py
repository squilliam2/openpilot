import sys, types, math, enum
sys.path[:0] = ['/home/claude/openpilot']
import numpy as np
class _Msg: pass
class _NS:
  def __getattr__(self, k):
    if k == 'new_message': return lambda **kw: _Msg()
    v = _NS(); object.__setattr__(self, k, v); return v
def mod(name, **kw):
  m = types.ModuleType(name); m.__dict__.update(kw); m.__path__ = []; sys.modules[name] = m; return m
mod('capnp'); mod('zstandard')
mod('openpilot.cereal', log=_NS(), car=_NS(), custom=_NS())
class SCT(enum.Enum): torque = 'torque'; angle = 'angle'
class CarParams: SteerControlType = SCT
mod('opendbc'); mod('opendbc.car', structs=types.SimpleNamespace(CarParams=CarParams)); mod('opendbc.car.structs', CarParams=CarParams)
class CAR(str, enum.Enum): HYUNDAI_SONATA_HYBRID = 'HYUNDAI_SONATA_HYBRID'; HYUNDAI_IONIQ_6 = 'HYUNDAI_IONIQ_6'
mod('opendbc.car.hyundai'); mod('opendbc.car.hyundai.values', CAR=CAR, HyundaiFlags=types.SimpleNamespace(CANFD=4))
mod('opendbc.car.hyundai.carcontroller', MAX_ANGLE=85)  # the car stops asking for torque past 85 degrees briefly
mod('openpilot.starpilot.flm'); mod('openpilot.starpilot.flm.torque_stages',
    apply_selected_deadzone=lambda parent, cs, vm, dz, curv, **k: dz,
    apply_stages=lambda parent, cs, sp, j, ff, th, **k: (ff, th),
    apply_selected_friction=lambda parent, cs, sp, fr, **k: fr)
mod('openpilot.starpilot.lateral.torque_extension', apply_turn_assist=lambda parent, cs, vm, params, curv, out: out)
from openpilot.common.pid import PIDController
from openpilot.starpilot.lateral.sonata_policy import SonataTorquePolicy
from openpilot.starpilot.lateral.sonata_hybrid_policy import SonataHybridTorquePolicy

def get_friction(err, dz, th, tp):
  if -dz < err < dz: err = 0.
  return float(np.interp(err, [-th, th], [-tp.friction * tp.latAccelFactor, tp.friction * tp.latAccelFactor]))

class TP:  # torque params
  def __init__(s, laf, off, fr): s.latAccelFactor, s.latAccelOffset, s.friction = laf, off, fr
class Parent:
  def __init__(s, laf=2.45, fr=0.085):
    s.dt = 0.01; s.steer_max = 1.0; s.accord_center_friction = False; s.steering_angle_deadzone_deg = 0.0
    s.torque_params = TP(laf, -0.04, fr); s.pid = PIDController(0.6, 0.35, rate=100)
  def update_limits(s): s.pid.set_limits(s.steer_max * s.torque_params.latAccelFactor, -s.steer_max * s.torque_params.latAccelFactor)
  def friction(s, err, dz, th, cs, sp): return get_friction(err, dz, th, s.torque_params)
  def torque_from_lateral_accel(s): pass
  def _check_saturation(s, *a): return False

def make(kind):
  p = Parent()
  p.torque_from_lateral_accel = lambda la, tp: la / tp.latAccelFactor
  cp = types.SimpleNamespace(brand='hyundai', carFingerprint=CAR.HYUNDAI_SONATA_HYBRID, notCar=False, passive=False, dashcamOnly=False,
                             steerControlType=SCT.torque, minSteerSpeed=0.0,
                             lateralTuning=types.SimpleNamespace(which=lambda: 'torque', torque=types.SimpleNamespace(latAccelFactor=2.899, latAccelOffset=0.0, friction=0.09)))
  pol = (SonataTorquePolicy if kind == 'sonata' else SonataHybridTorquePolicy)(p, cp)
  if kind == 'sonata':
    p.pid._k_p = [list(SonataTorquePolicy.KP_TABLE[0]), list(SonataTorquePolicy.KP_TABLE[1])]
  else:
    p.pid._k_p = [[0.0], [0.6]]
  return p, pol

class VM:
  K = 1.0 / 2.84 / 14.5  # curvature per steering rad (wheelbase*ratio)
  def calc_curvature(s, angle, v, roll): return -angle * s.K / (1 + 0.0012 * v * v)

class Plant:
  """Torque -> lateral accel: dead time + first-order lag + Coulomb friction, true LAF."""
  def __init__(s, laf=2.57, fr=0.085, delay=0.30, tau=0.12, v=30.0):
    s.laf, s.fr, s.tau, s.v = laf, fr, tau, v
    s.buf = [0.0] * int(delay / 0.01); s.la = 0.0
  def step(s, torque):
    s.buf.append(torque); t = s.buf.pop(0)
    target = s.laf * t
    # friction: steering does not move until torque overcomes band (in lat accel units)
    band = s.fr * s.laf * 0.5
    d = target - s.la
    if abs(d) < band: d = 0.0
    else: d -= math.copysign(band, d)
    s.la += d * (0.01 / s.tau)
    return s.la

def run(kind, v, desired_fn, T=60.0, seed=0, noise=0.0):
  rng = np.random.default_rng(seed)
  p, pol = make(kind); plant = Plant(v=v); vm = VM()
  params = types.SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  n = int(T / 0.01); out = np.zeros((n, 3)); la = 0.0
  jitter = 0.0
  for k in range(n):
    t = k * 0.01
    if noise and k % 5 == 0:  # model updates at 20 Hz with 0.5-2 Hz jitter
      jitter = noise * (math.sin(2*math.pi*0.8*t + 1) + 0.7*math.sin(2*math.pi*1.4*t) + 0.5*rng.standard_normal())
    des = desired_fn(t) + jitter
    curv = des / v**2
    angle = la / (v**2) / vm.K * (1 + 0.0012 * v * v)
    cs = types.SimpleNamespace(vEgo=v, steeringAngleDeg=math.degrees(angle), steeringPressed=False, leftBlinker=False, rightBlinker=False)
    torque, _, log = pol.update(True, cs, vm, params, False, curv, False, 0.36)
    la = plant.step(-torque)
    out[k] = (des, la, -torque)
  return out

def band_rms(x, lo, hi, fs=100.0):
  x = x - x.mean(); f = np.fft.rfftfreq(len(x), 1/fs); X = np.fft.rfft(x * np.hanning(len(x)))
  m = (f >= lo) & (f < hi); return float(np.sqrt(2 * np.sum(np.abs(X[m])**2)) / len(x))
