"""Evidence for the Sonata-only calibration coordinates, from independent original windows."""
from statistics import median

import numpy as np
from scipy.signal import lfilter

from openpilot.starpilot.flm.offroad_surface import LANE_BIAS, PREDICTOR_DELAY, SONATA_CALIBRATION
from openpilot.starpilot.lateral.sonata_shaping import plant_parameters, predictor_weight


def delay_target(samples, current_ms):
  # Work on the 100 Hz original input. Fitting requested-vs-actual lag here
  # would conflate the model, control feedback and the encoder with the EPS.
  if len(samples) < 190 or any(abs(s.sonata_reported_torque) > 1.0 for s in samples):
    return None
  stamps = np.array([s.t for s in samples])
  if np.max(np.abs(np.diff(stamps) - .01)) > .004:
    return None
  speeds = [s.v_ego for s in samples]
  speed = median(speeds)
  if predictor_weight(speed) < .02 or max(speeds) - min(speeds) > 2.0:
    return None
  torque = -np.array([s.sonata_reported_torque for s in samples])
  actual = np.array([s.actual_la for s in samples])[55:]
  if torque.std() < .025 or actual.std() < .04:
    return None
  fast, fast_tau, slow, slow_tau, baseline_delay = plant_parameters(speed)
  baseline_ms = round(baseline_delay / .01) * 10
  ticks = np.arange(len(samples))
  actual -= actual.mean()
  error = []
  offsets = sorted(set(range(-50, 51, 5)) | {current_ms})
  for offset in offsets:
    delayed = np.interp(ticks - (baseline_ms + offset) / 10.0, ticks, torque)
    delta = delayed - torque[0]
    a, b = .01 / fast_tau, .01 / slow_tau
    prediction = (fast * lfilter([a], [1, a - 1], delta) + slow * lfilter([b], [1, b - 1], delta))[55:]
    prediction -= prediction.mean()
    power = prediction @ prediction
    gain = float((actual @ prediction) / max(power, 1e-12))
    error.append(float(np.mean((actual - gain * prediction) ** 2)) if .60 <= gain <= 1.5 else np.inf)
  i = int(np.argmin(error))
  best, present = error[i], error[offsets.index(current_ms)]
  if not np.isfinite(present) or not np.isfinite(best) or best > min(.96 * present, .25 * float(actual.var())):
    return None
  if abs(offsets[i] - current_ms) < 7.5:
    return None
  return offsets[i]


def lane_target(samples):
  if len(samples) < 40:
    return None
  offsets = [s.sonata_lane_center_m for s in samples
             if abs(s.sonata_lane_center_m) <= .60 and abs(s.desired_la) <= .10 and abs(s.desired_jerk) <= .15]
  if len(offsets) < .85 * len(samples):
    return None
  low, center, high = np.quantile(offsets, (.15, .5, .85))
  if high - low > .14 or low < .09 and high > -.09:
    return None
  return float(np.clip(center * 30.0, -10.0, 10.0))


def original_observations(windows, rows, previous):
  observations = []
  for window in windows:
    samples = rows[window]
    current_ms = previous[PREDICTOR_DELAY] * SONATA_CALIBRATION[PREDICTOR_DELAY][0]
    for coordinate, target in ((PREDICTOR_DELAY, delay_target(samples, current_ms)), (LANE_BIAS, lane_target(samples))):
      if target is None:
        continue
      delta = target / SONATA_CALIBRATION[coordinate][0] - previous[coordinate]
      if abs(delta) > .01:
        observations.append((window, {'bucket': coordinate, 'direction': 'increase' if delta > 0 else 'decrease',
                                      'calibration_delta': delta, 'severity': 1.0, 'speed_mps': median(s.v_ego for s in samples)}))
  return observations
