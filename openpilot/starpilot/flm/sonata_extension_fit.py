"""Evidence for the Sonata extension coordinates, from independent original windows (owner, Dec 11).

Each fit measures one effect the other Auto Tune learners do not, and says so when it explains a window:
  * road tilt: the integral that tracks the recorded road roll on straights (an offset is the intercept, not tilt)
  * lane change: the response ratio inside model lane changes, which every other learner now leaves out
  * curve lead: a time shift of the response with a correct size (a wrong size belongs to the entry/exit points)
  * integral release on exit: an exit overshoot the remaining integral explains (feedforward overshoot is the exit points')
  * acceleration coupling: the curve response ratio's slope against braking or accelerating (its mean is the curve gain's)
  * lane bias by speed: the lane offset measured on straights, by speed (it replaces the single lane bias)
  * integral gain by speed: a curve-hold error that decays slowly (a constant error is the curve gain's) or overshoots
A window whose turn symptom a timing or integral fit explains does not also vote for the entry, exit or curve settings.
"""
import math
from statistics import median

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.starpilot.flm.offroad_surface import (
  ACCEL_COUPLING, LANE_BIAS, LANE_CHANGE_GAIN, ROLL_GAIN, SONATA_CALIBRATION, SONATA_EXTENSION, SONATA_INTEGRAL_NAMES,
  SONATA_INTEGRAL_SPEEDS, SONATA_LANE_BIAS_NAMES, SONATA_LANE_BIAS_SPEEDS, SONATA_LEAD_NAMES, SONATA_LEAD_SPEEDS, UNWIND_RELEASE,
  interpolate_curve, timing_weights,
)

DT = 0.01
STEADY_JERK = 0.15
# Classifier buckets a fit explains in the same window.
TIMING_BUCKETS = frozenset(('late_turn_in', 'early_turn_in', 'unwind_too_slow', 'unwind_too_fast'))
EXIT_BUCKETS = frozenset(('unwind_too_slow', 'unwind_too_fast'))
HOLD_BUCKETS = frozenset(('understeer', 'oversteer'))


def _usable(samples):
  return [s for s in samples if s.lat_active and not s.steering_pressed and not s.saturated]


def _steady(samples):
  from openpilot.starpilot.flm.offroad_stable_policy import lane_change_mask
  return [s for s, changing in zip(samples, lane_change_mask(samples), strict=True) if not changing]


def _even(samples):
  stamps = np.array([s.t for s in samples])
  return len(samples) >= 2 and float(np.max(np.abs(np.diff(stamps) - DT))) <= .004


def roll_target(samples):
  """Share of the road tilt the integral still holds on straights: that much more tilt compensation is needed."""
  rows = [s for s in _steady(_usable(samples)) if s.sonata_roll != 2.0 and abs(s.desired_la) <= .10
          and abs(s.desired_jerk) <= STEADY_JERK and s.v_ego >= 5.0]
  if len(rows) < 300:
    return None
  tilt = np.array([s.sonata_roll * ACCELERATION_DUE_TO_GRAVITY for s in rows])
  integral = np.array([s.i for s in rows])
  if tilt.std() < .03 or max(abs(tilt.max()), abs(tilt.min())) < .10:
    return None
  slope, intercept = np.polyfit(tilt, integral, 1)
  residual = integral - (slope * tilt + intercept)
  r2 = 1.0 - float(residual.var()) / max(float(integral.var()), 1e-12)
  # The runtime subtracts the tilt from feedforward; an integral of -k * tilt is k of the tilt left uncompensated.
  missing = -float(slope)
  if r2 < .30 or abs(missing) < .05:
    return None
  return float(np.clip(missing, -.25, .25))


def lane_change_target(samples, current):
  """Response ratio inside model lane changes; only this learner sees those frames."""
  rows = [s for s in _usable(samples) if s.sonata_inputs_v2 and s.sonata_lane_change and abs(s.desired_la) >= .15]
  if len(rows) < 80:
    return None
  desired = np.array([s.desired_la for s in rows])
  actual = np.array([s.actual_la for s in rows])
  ratio = float(actual @ desired / max(desired @ desired, 1e-12))
  if not .5 <= ratio <= 2.0 or abs(ratio - 1.0) < .10:
    return None
  # Half of the gap per vote: the response is not exactly proportional to feedforward.
  return float(np.clip(((1.0 + current) / ratio - 1.0 - current) * .5, -.25, .25))


def _shift_fit(desired, actual, lag_ticks):
  if lag_ticks >= 0:
    d, a = desired[:len(desired) - lag_ticks], actual[lag_ticks:]
  else:
    d, a = desired[-lag_ticks:], actual[:len(actual) + lag_ticks]
  d = d - d.mean()
  a = a - a.mean()
  gain = float(a @ d / max(d @ d, 1e-12))
  return float(np.mean((a - gain * d) ** 2)), gain


def lead_target(samples):
  """Time by which the response trails the request through curve transitions, when its size is right."""
  rows = _steady(_usable(samples))
  if len(rows) < 250 or len(rows) != len(samples) or not _even(rows):
    return None
  speed = median(s.v_ego for s in rows)
  # The low-speed predictor owns timing where it acts (predictor delay); the lead acts above it.
  if timing_weights(speed)[1] < .5 or max(s.v_ego for s in rows) - min(s.v_ego for s in rows) > 4.0:
    return None
  desired = np.array([s.desired_la for s in rows])
  actual = np.array([s.actual_la for s in rows])
  if desired.std() < .15 or np.max(np.abs([s.desired_jerk for s in rows])) < .25:
    return None
  lags = range(-25, 26, 1)
  fits = [_shift_fit(desired, actual, lag) for lag in lags]
  errors = [error for error, _ in fits]
  best = int(np.argmin(errors))
  lag_s = lags[best] * DT
  error, gain = fits[best]
  present = fits[lags.index(0)][0]
  # A size error is the entry/exit points' to fix: only a timing shift with a right-sized response votes here.
  if not .85 <= gain <= 1.15 or abs(lag_s) < .04 or error > .85 * present or lags[best] in (lags[0], lags[-1]):
    return None
  return lag_s


def release_target(samples):
  """Exit overshoot that the integral still held explains: release the integral faster (or slower)."""
  rows = _steady(_usable(samples))
  exits = [s for s in rows if abs(s.desired_la) > .25 and abs(s.desired_jerk) > .20 and s.desired_la * s.desired_jerk < 0.0]
  if len(exits) < 30:
    return None
  sign = [math.copysign(1.0, s.desired_la) for s in exits]
  over = np.array([(abs(s.actual_la) - abs(s.desired_la)) for s in exits])
  held = np.array([s.i * k for s, k in zip(exits, sign, strict=True)])
  mean_over, mean_held = float(over.mean()), float(held.mean())
  if mean_over > .10 and mean_held > .6 * mean_over:
    return .10
  if mean_over < -.10 and abs(mean_held) < .03:
    return -.10
  return None


def accel_target(samples):
  """Slope of the steady-curve response ratio against longitudinal acceleration (its mean is the curve gain's)."""
  rows = [s for s in _usable(_steady(samples)) if s.sonata_inputs_v2 and abs(s.desired_la) >= .50 and abs(s.desired_jerk) <= .20]
  if len(rows) < 150:
    return None
  accel = np.array([float(np.clip(s.a_ego, -2.5, 2.5)) for s in rows])
  ratio = np.array([s.actual_la / s.desired_la - 1.0 for s in rows])
  if accel.std() < .30 or np.max(np.abs(ratio)) > 1.0:
    return None
  slope, intercept = np.polyfit(accel, ratio, 1)
  residual = ratio - (slope * accel + intercept)
  r2 = 1.0 - float(residual.var()) / max(float(ratio.var()), 1e-12)
  if r2 < .25 or abs(slope) < .02:
    return None
  return float(np.clip(-slope, -.10, .10))  # feedforward fraction per m/s²


def lane_bias_target(samples, current_cm):
  from openpilot.starpilot.flm.sonata_calibration_fit import lane_target
  return lane_target(_usable(_steady(samples)), current_cm)


def integral_target(samples):
  """A curve hold whose error decays slowly needs more integral; one that overshoots through zero needs less."""
  rows = _steady(_usable(samples))
  hold = [s for s in rows if abs(s.desired_la) >= .30 and abs(s.desired_jerk) <= STEADY_JERK]
  if len(hold) < 150 or len(hold) != len(rows) or not _even(hold):
    return None
  if any(s.desired_la * hold[0].desired_la <= 0.0 for s in hold):
    return None
  side = math.copysign(1.0, hold[0].desired_la)
  error = np.array([(s.desired_la - s.actual_la) * side for s in hold])
  start, end = float(np.mean(error[:20])), float(np.mean(error[-20:]))
  crossings = int(np.sum(np.sign(error[1:]) != np.sign(error[:-1])))
  if abs(start) < .08:
    return None
  if crossings == 1 and end * start < 0.0 and abs(end) > .05:
    return -.10
  if crossings == 0 and end * start > 0.0:
    seconds = len(hold) * DT
    remaining = end / start
    # Decaying, but slowly: an error that does not decay at all is the curve gain's, not the integral's.
    if .15 < remaining < .85 and math.log(remaining) / -seconds < .8:
      return .10
  return None


def _nearest(speed, speeds):
  return min(range(len(speeds)), key=lambda i: abs(speeds[i] - speed))


def _observation(window, name, delta, speed):
  return (window, {'bucket': name, 'direction': 'increase' if delta > 0 else 'decrease', 'calibration_delta': delta,
                   'severity': 1.0, 'speed_mps': speed})


def original_observations(windows, rows, previous):
  """(observations, {window: buckets explained}) for the extension coordinates."""
  observations = []
  explained = {}

  def vote(window, name, physical_target, current_physical, speed):
    delta = (physical_target - current_physical) / SONATA_EXTENSION[name][0]
    if abs(delta) > .01:
      observations.append(_observation(window, name, delta, speed))
      return True
    return False

  for window in windows:
    samples = rows[window]
    if not samples:
      continue
    speed = median(s.v_ego for s in samples)
    scale = {name: SONATA_EXTENSION[name][0] for name in SONATA_EXTENSION}
    roll = roll_target(samples)
    if roll is not None:
      vote(window, ROLL_GAIN, (previous[ROLL_GAIN] + roll) * scale[ROLL_GAIN], previous[ROLL_GAIN] * scale[ROLL_GAIN], speed)
    change = lane_change_target(samples, previous[LANE_CHANGE_GAIN])
    if change is not None:
      vote(window, LANE_CHANGE_GAIN, (previous[LANE_CHANGE_GAIN] + change) * scale[LANE_CHANGE_GAIN],
           previous[LANE_CHANGE_GAIN] * scale[LANE_CHANGE_GAIN], speed)
    lag = lead_target(samples)
    if lag is not None:
      name = SONATA_LEAD_NAMES[_nearest(speed, SONATA_LEAD_SPEEDS)]
      current_ms = previous[name] * scale[name]
      if vote(window, name, current_ms + float(np.clip(lag * 1000.0, -25.0, 25.0)), current_ms, speed):
        explained.setdefault(window, set()).update(TIMING_BUCKETS)
    release = release_target(samples) if lag is None else None
    if release is not None:
      current = previous[UNWIND_RELEASE] * scale[UNWIND_RELEASE]
      if vote(window, UNWIND_RELEASE, current + release * 100.0, current, speed):
        explained.setdefault(window, set()).update(EXIT_BUCKETS)
    accel = accel_target(samples)
    if accel is not None:
      current = previous[ACCEL_COUPLING] * scale[ACCEL_COUPLING]
      if vote(window, ACCEL_COUPLING, current + accel * 100.0, current, speed):
        explained.setdefault(window, set()).update(HOLD_BUCKETS)
    name = SONATA_LANE_BIAS_NAMES[_nearest(speed, SONATA_LANE_BIAS_SPEEDS)]
    saved_cm = previous[LANE_BIAS] * SONATA_CALIBRATION[LANE_BIAS][0]
    point_cm = previous[name] * scale[name]
    total_cm = saved_cm + interpolate_curve(speed, SONATA_LANE_BIAS_SPEEDS, [previous[n] * scale[n] for n in SONATA_LANE_BIAS_NAMES])
    target = lane_bias_target(samples, total_cm)
    if target is not None:
      vote(window, name, point_cm + (target - total_cm), point_cm, speed)
    integral = integral_target(samples) if accel is None else None
    if integral is not None:
      name = SONATA_INTEGRAL_NAMES[_nearest(speed, SONATA_INTEGRAL_SPEEDS)]
      current = previous[name] * scale[name]
      if vote(window, name, current + integral * 100.0, current, speed):
        explained.setdefault(window, set()).update(HOLD_BUCKETS)
  return observations, explained


def without_explained(observations, explained):
  """Drop classifier turn and curve votes from windows a timing or integral fit explained."""
  return [(window, row) for window, row in observations if row.get('bucket') not in explained.get(window, ())]
