"""Parked-only evidence of repeated physical motion, independent of the torque PID's tracking error."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True, slots=True)
class CenterMotion:
  yaw_accel: float
  midpoint: float
  width: float


def read_motion(model, control, stamp, speed):
  """Join only fresh steering and paired lane observations from the same segment."""
  if (model is None or not model.valid or not 0 <= stamp - model.logMonoTime <= 110_000_000 or
      control is None or not control.valid or abs(stamp - control.logMonoTime) > 45_000_000):
    return None
  cc, lines = control.carControl, model.modelV2
  if (len(cc.angularVelocity) != 3 or str(lines.meta.laneChangeState) != 'off' or
      len(lines.laneLines) != 4 or len(lines.laneLineProbs) != 4):
    return None
  left, right = lines.laneLines[1], lines.laneLines[2]
  if not len(left.y) or not len(right.y) or not all(.6 < lines.laneLineProbs[k] <= 1 for k in (1, 2)):
    return None
  l, r = float(left.y[0]), float(right.y[0])
  yaw = float(cc.angularVelocity[2]) * speed
  if not (l < 0 < r and 2.6 < r - l < 4.6 and math.isfinite(yaw)):
    return None
  return CenterMotion(yaw, (l + r) / 2, r - l)


def settling_windows(spans, maneuvers):
  """Exclude two seconds before through five seconds after a maneuver, even between source windows."""
  from bisect import bisect_left

  stamps = sorted(maneuvers)
  for key, span in spans:
    index = bisect_left(stamps, span['start_ns'] - 5_000_000_000)
    if index < len(stamps) and stamps[index] <= span['end_ns'] + 2_000_000_000:
      yield key


def _fast_corrections(wheel, yaw):
  """Separate 0.5–2 Hz wheel/yaw chatter from the slower lane excursions.
  Require a full regular series. Never fill a dropout or vote on spectral power alone.
  """
  if len(yaw) != 100:
    return False
  band = (np.fft.rfftfreq(100, .1) >= .5) & (np.fft.rfftfreq(100, .1) <= 2.)
  def component(values):
    return np.fft.irfft(np.fft.rfft((values - np.mean(values)) * np.hanning(100)) * band)
  angle, rotation = component(wheel), component(yaw)
  return bool(np.std(angle) >= .08 and np.std(rotation) >= .025 and
              max(_similarity(-angle[:100 - lag], rotation[lag:]) for lag in range(4)) > .65)


def _reversals(signal, level):
  """Count complete opposite excursions, never zero crossings inside the noise band."""
  evidence = np.sign(signal[np.abs(signal) >= level])
  return int(np.count_nonzero(np.diff(evidence)))


def _slow(signal):
  # Smooth 0.5 s at the policy's actual 10 Hz cadence, then remove linear drift and road crown.
  y = np.convolve(signal, np.ones(5) / 5, mode='valid')
  x = np.arange(len(y)) - (len(y) - 1) / 2
  return y - y.mean() - x * ((x @ y) / (x @ x))


def _similarity(a, b):
  return float((a @ b) / max(math.sqrt((a @ a) * (b @ b)), 1e-12))


def assess_motion(samples):
  """One uninterrupted 10 s near-straight slice. None means no comparable exposure.

  A good tracking gain alone cannot rule out a weave. Require road-relative motion,
  wheel motion and yaw, including at least two opposing excursions in each. A
  directional offset or a single drift has no justified symmetric adjustment.
  """
  if (len(samples) != 100 or any(s.steering_pressed or not s.lat_active or s.saturated or s.v_ego < 1. for s in samples) or
      any(not .04 < b.t - a.t <= .15 or (a.route, a.segment) != (b.route, b.segment)
          for a, b in zip(samples, samples[1:], strict=False))):
    return None
  motion = [s.motion for s in samples]
  indices = [i for i, m in enumerate(motion) if m is not None]
  # Do not fill across dashed markings, jumps or a change in lane geometry.
  if len(indices) < 85 or max(np.diff([-1, *indices, len(samples)])) > 4:
    return None
  available = [m for m in motion if m is not None]
  width = np.array([m.width for m in available])
  lane = np.array([m.midpoint for m in available])
  yaw = np.array([m.yaw_accel for m in available])
  if (not np.isfinite([width, lane, yaw]).all() or np.ptp(np.percentile(width, [5, 95])) > .30
      or np.max(np.abs(np.diff(lane))) > .20):
    return None
  speed = float(np.mean([s.v_ego for s in samples]))
  desired = np.array([s.desired_la for s in samples])
  if speed < 1. or np.mean(abs(desired)) > .35 or np.max(abs(desired)) > .55:
    return None

  # Use simultaneous observations at their original positions on the 10 Hz grid.
  slots = np.array(indices)
  raw_wheel = np.array([s.steering_angle_deg for s in samples])
  wheel = _slow(raw_wheel)
  actual = _slow(np.array([s.actual_la for s in samples]))
  target = _slow(desired)
  centers = slots[(slots >= 2) & (slots < 98)]
  supported = np.isin(slots, centers)
  signal = centers - 2
  # Camera midpoint and yaw come from different sensors than estimated
  # lateral acceleration (derived from the wheel). Do not double-count it.
  midpoint = lane[supported]
  times = centers - centers.mean()
  offset = midpoint - midpoint.mean() - times * ((times @ midpoint) / (times @ times))
  rotational = yaw[supported]
  rotational = rotational - rotational.mean() - times * ((times @ rotational) / (times @ times))
  # The raw yaw sensor can contain much quicker steering chatter. Compare
  # the slow components on the same support when every sample is available.
  if len(indices) == 100:
    rotational = _slow(yaw)
  angle = wheel[signal]
  threshold = min(.045, max(.012, .0006 * speed**2))
  swing = float(np.ptp(np.percentile(offset, [5, 95])))
  metrics = {
    'lane_swing_m': round(swing, 3), 'lane_median_m': round(float(np.median(lane)), 3),
    'persistent_bias': bool(np.mean(lane > .20) >= .90 or np.mean(lane < -.20) >= .90),
    'drift': bool(abs(np.median(lane[-15:]) - np.median(lane[:15])) > .22),
    'fast_corrections': _fast_corrections(raw_wheel, yaw), 'overcorrection': False,
  }
  if (swing < .13 or not 2 <= _reversals(offset, .05) <= 8 or not 2 <= _reversals(angle, .10) <= 8 or
      not 2 <= _reversals(actual, threshold) <= 8 or
      _similarity(rotational, actual[signal]) < .60 or _similarity(rotational, offset) < .35):
    return metrics

  if not 2 <= _reversals(target, threshold) <= 8:
    # A nearly steady target can still produce a controller-driven weave.
    # Require the actuator feedback to reverse *before* the wheel response.
    torque = _slow(np.array([s.out_torque for s in samples]))
    if (np.ptp(target) < threshold and 2 <= _reversals(torque, .02) <= 8 and
        max(_similarity(torque[:-lag], wheel[lag:]) for lag in range(1, 8)) > .75):
      metrics['overcorrection'] = True
    return metrics

  # Reject a weak or ambiguous response, which already has its own opposite
  # correction. Require the logged response to keep up after sensor delay.
  fit = []
  for lag in range(9):
    demand, delivery = target[:len(target) - lag], actual[lag:]
    fit.append((_similarity(demand, delivery), float((demand @ delivery) / max(demand @ demand, 1e-10))))
  correlation, gain = max(fit)
  if correlation > .70 and gain >= .85:
    metrics['overcorrection'] = True
  return metrics


def motion_windows(run, coverage):
  """Use the same fresh, near-straight slices as the controller-response detector."""
  from openpilot.starpilot.flm.offroad_stable_policy import CENTER_WANDER_WINDOW

  n = CENTER_WANDER_WINDOW
  for start in range(1, len(run) - n + 1, 25):
    if not all(index in coverage for index in range(start, start + n)):
      continue
    window = run[start:start + n]
    result = assess_motion(window)
    if result is not None:
      yield start, result
