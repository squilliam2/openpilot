"""Evidence for the Sonata-only calibration coordinates, from independent original windows."""
from statistics import median

import numpy as np

from openpilot.starpilot.flm.offroad_surface import (
  LANE_BIAS, PREDICTOR_DELAY, SONATA_CALIBRATION, SONATA_DELAY_NAMES, SONATA_DELAY_SCALE, SONATA_DELAY_SPEEDS, interpolate_curve, timing_weights,
)
from openpilot.starpilot.lateral.sonata_shaping import plant_parameters, predictor_weight


def _lag(alpha, values):
  # First-order lag y[n] = y[n-1] + alpha * (x[n] - y[n-1]) from zero, as the runtime predictor steps it.
  # numpy only: scipy is a developer extra and is not installed on the device.
  out = np.empty(len(values))
  y = 0.0
  for i, x in enumerate(values):
    y += alpha * (x - y)
    out[i] = y
  return out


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
    prediction = (fast * _lag(a, delta) + slow * _lag(b, delta))[55:]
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


def lane_target(samples, current_cm=0.0):
  # The lane center is measured with the current bias already applied, so it is what is left over.
  # Still off center on the bias's own side means the bias is not too strong: never vote it down for that.
  if len(samples) < 40:
    return None
  offsets = [s.sonata_lane_center_m for s in samples
             if abs(s.sonata_lane_center_m) <= .60 and abs(s.desired_la) <= .10 and abs(s.desired_jerk) <= .15]
  if len(offsets) < .85 * len(samples):
    return None
  low, center, high = np.quantile(offsets, (.15, .5, .85))
  if high - low > .14 or low < .09 and high > -.09:
    return None
  target = float(np.clip(center * 30.0, -10.0, 10.0))
  if target * current_cm > 0.0 and abs(target) <= abs(current_cm):
    return None
  return target


def _observation(window, coordinate, delta, speed):
  return window, {'bucket': coordinate, 'direction': 'increase' if delta > 0 else 'decrease',
                  'calibration_delta': delta, 'severity': 1.0, 'speed_mps': speed}


def original_observations(windows, rows, previous):
  observations = []
  delays = []
  all_speeds_agree = True
  global_ms = previous[PREDICTOR_DELAY] * SONATA_CALIBRATION[PREDICTOR_DELAY][0]
  trims = tuple(previous.get(name, 0.0) for name in SONATA_DELAY_NAMES)
  lane_scale = SONATA_CALIBRATION[LANE_BIAS][0]
  current_cm = previous[LANE_BIAS] * lane_scale
  for window in windows:
    samples = rows[window]
    if not samples or any(getattr(s, 'sonata_lane_change', False) or not getattr(s, 'lat_active', True)
                          or getattr(s, 'steering_pressed', False) or getattr(s, 'saturated', False) for s in samples):
      continue
    speed = median(sample.v_ego for sample in samples)
    lane = lane_target(samples, current_cm)
    if lane is not None and abs(lane - current_cm) > .01 * lane_scale:
      observations.append(_observation(window, LANE_BIAS, (lane - current_cm) / lane_scale, speed))
    crawl = .44704 <= speed <= 8.5 * .44704
    if not crawl and timing_weights(speed)[0] < 1.0 - 1e-9:
      continue
    current_ms = global_ms if crawl else global_ms + SONATA_DELAY_SCALE * interpolate_curve(speed, SONATA_DELAY_SPEEDS, trims)
    target = delay_target(samples, current_ms)
    if target is None:
      all_speeds_agree = False
      continue
    index = None if crawl else min(range(len(SONATA_DELAY_SPEEDS)), key=lambda knot: abs(SONATA_DELAY_SPEEDS[knot] - speed))
    delays.append((window, speed, index, target - current_ms))

  if not delays:
    return observations
  corrections = [delta_ms for _, _, _, delta_ms in delays]
  bands = {index for _, _, index, _ in delays}
  # A correction from the local points alone must never move the existing crawl calibration.
  common_delay = (all_speeds_agree and not any(trims) and None in bands and len(bands) >= 3
                  and max(corrections) - min(corrections) <= 5.0)
  for window, speed, index, delta_ms in delays:
    if index is None and not common_delay:
      continue
    coordinate = PREDICTOR_DELAY if common_delay else SONATA_DELAY_NAMES[index]
    observations.append(_observation(window, coordinate, delta_ms / SONATA_DELAY_SCALE, speed))
  return observations
