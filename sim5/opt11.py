"""Parameterisation centred on the shipped round-5 values: x = 0 reproduces the repo exactly."""
import math, sys
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import frame as F
from opt10 import score_cases  # same scoring
B = F.B
NAMES = (['kp%d' % i for i in range(4)] + ['ki%d' % i for i in range(4)] + ['kd2', 'kd3'] + ['ffk%d' % i for i in range(6)] +
         ['ffr_l', 'ffr_r'] + ['pw%d' % i for i in range(6)] + ['rcl0', 'rcl1', 'rj0', 'rj1'] + ['ctaper', 'lowtaper', 'outtaper', 'chatter'] +
         ['tin_l', 'tin_r', 'unw_l', 'unw_r', 'laf'] + ['mct%d' % i for i in range(3)])

def overrides(x):
  d = dict(zip(NAMES, x))
  e = lambda k, s: math.exp(s * d[k])
  clip = lambda v, lo, hi: float(min(max(v, lo), hi))
  return {
    'SONATA_KP': [B['SONATA_KP'][i] * e('kp%d' % i, 0.2) for i in range(4)],
    'SONATA_KI': [B['SONATA_KI'][i] * e('ki%d' % i, 0.25) for i in range(4)],
    'SONATA_KD': [0.0, 0.0, clip(B['SONATA_KD'][2] + 0.02 * d['kd2'], 0, 0.2), clip(B['SONATA_KD'][3] + 0.02 * d['kd3'], 0, 0.2)],
    'SONATA_FF_GAIN': [B['SONATA_FF_GAIN'][i] * e('ffk%d' % i, 0.08) for i in range(6)],
    'SONATA_FF_REDUCTION_LEFT': [r * clip(1 + 0.4 * d['ffr_l'], 0, 2.5) for r in B['SONATA_FF_REDUCTION_LEFT']],
    'SONATA_FF_REDUCTION_RIGHT': [r * clip(1 + 0.4 * d['ffr_r'], 0, 2.5) for r in B['SONATA_FF_REDUCTION_RIGHT']],
    'SONATA_PREDICTOR_WEIGHT': [clip(B['SONATA_PREDICTOR_WEIGHT'][i] + 0.25 * d['pw%d' % i], 0, 1.5) for i in range(6)],
    'SONATA_REQUEST_CENTER_LAT': [B['SONATA_REQUEST_CENTER_LAT'][i] * e('rcl%d' % i, 0.3) for i in range(2)],
    'SONATA_REQUEST_JERK': [B['SONATA_REQUEST_JERK'][i] * e('rj%d' % i, 0.3) for i in range(2)],
    'SONATA_CENTER_TAPER_MAX': clip(B['SONATA_CENTER_TAPER_MAX'] + 0.04 * d['ctaper'], 0, 0.35),
    'SONATA_LOW_SPEED_CENTER_TAPER_MAX': clip(B['SONATA_LOW_SPEED_CENTER_TAPER_MAX'] + 0.04 * d['lowtaper'], 0, 0.35),
    'SONATA_CENTER_OUTPUT_TAPER_MAX': clip(B['SONATA_CENTER_OUTPUT_TAPER_MAX'] + 0.03 * d['outtaper'], 0, 0.3),
    'SONATA_CHATTER_THRESHOLD_CENTER': clip(B['SONATA_CHATTER_THRESHOLD_CENTER'] + 0.04 * d['chatter'], 0.03, 0.5),
    'SONATA_TURN_IN_BOOST_LEFT': clip(B['SONATA_TURN_IN_BOOST_LEFT'] + 0.04 * d['tin_l'], 0, 0.4),
    'SONATA_TURN_IN_BOOST_RIGHT': clip(B['SONATA_TURN_IN_BOOST_RIGHT'] + 0.04 * d['tin_r'], 0, 0.4),
    'SONATA_UNWIND_TAPER_LEFT': clip(B['SONATA_UNWIND_TAPER_LEFT'] + 0.04 * d['unw_l'], 0, 0.4),
    'SONATA_UNWIND_TAPER_RIGHT': clip(B['SONATA_UNWIND_TAPER_RIGHT'] + 0.04 * d['unw_r'], 0, 0.4),
    'SONATA_BASE_LAT_ACCEL_FACTOR_MULT': B['SONATA_BASE_LAT_ACCEL_FACTOR_MULT'] * e('laf', 0.03),
    'SONATA_MID_CENTER_TAPER_MAX': [0.0] + [clip(B['SONATA_MID_CENTER_TAPER_MAX'][i + 1] + 0.04 * d['mct%d' % i], 0, 0.3) for i in range(3)] + [0.0],
  }
