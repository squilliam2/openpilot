"""Parked Sonata center chatter observations. A flag never supplies a tuning direction."""

import math

import numpy as np

from openpilot.starpilot.flm.offroad_evidence import MAX_GAP_NS

# Non-overlapping eight-second checks, with real rows at 20 Hz. The raw
# source must remain continuous and eligible between the chosen samples.
PERIOD_NS = 50_000_000
SAMPLES = 160
WINDOW_NS = SAMPLES * PERIOD_NS
BANDS = ('below_50', '50_to_65', 'above_65')
CHANGES = ('speeding_up', 'slowing_down', 'mixed', 'other')
_TIME = np.arange(SAMPLES) - (SAMPLES - 1) / 2
_TAPER = np.hanning(SAMPLES)
_FREQ = np.fft.rfftfreq(SAMPLES, PERIOD_NS / 1e9)
_FAST = (_FREQ >= .55) & (_FREQ <= 2.)
_PEAK_BINS = np.fft.rfftfreq(5 * SAMPLES, PERIOD_NS / 1e9)


def _excursions(signal):
  # A zero crossing inside one steering-angle quantization step is noise.
  signs = np.sign(signal[np.abs(signal) >= .1])
  return int(np.count_nonzero(np.diff(signs)))


def _aligned(source, response):
  # Allow up to 350 ms from a request or applied torque to wheel movement.
  # Use actual overlap at each lag, never wrap the end back to the beginning.
  for lag in range(8):
    x, y = source[:SAMPLES - lag], response[lag:]
    power = (x @ x) * (y @ y)
    if power > 0 and x @ y >= .5 * math.sqrt(power):
      return True
  return False


def classify(rows):
  """Return (wheel chatter, matching steering request) for a near-straight check, else None."""
  if len(rows) != SAMPLES:
    return None
  data = np.asarray(rows, dtype=float)
  if data.shape != (SAMPLES, 3) or not np.isfinite(data).all():
    return None
  angle, torque, request = data.T
  if np.mean(np.abs(request)) > .35 or np.max(np.abs(request)) > .7:
    return None
  signals = np.stack((angle, torque, -request))
  signals -= signals.mean(axis=1, keepdims=True)
  signals -= ((signals @ _TIME) / (_TIME @ _TIME))[:, None] * _TIME
  # Require repeated physical excursions on both halves. A lone correction
  # or a sharp lane transition can have high band power on its own.
  local = signals[0] - np.convolve(np.pad(signals[0], 10, mode='edge'), np.ones(21) / 21, mode='valid')
  if any(_excursions(half) < 2 for half in np.split(local, 2)):
    return False, False
  spectrum = np.fft.rfft(signals * _TAPER)
  # Guard against energy leaking in from slow wander and high-frequency noise.
  # Zero padding samples the same spectrum more finely. On the native
  # 0.125 Hz grid, a 0.55 Hz oscillation often peaks in the 0.50 Hz bin.
  local_spectrum = np.abs(np.fft.rfft(local * _TAPER, n=5 * SAMPLES))
  if not .55 <= _PEAK_BINS[np.argmax(local_spectrum)] <= 2.:
    return False, False
  spectrum[:, ~_FAST] = 0.
  fast = np.fft.irfft(spectrum, n=SAMPLES)
  wheel, delivered, desired = fast
  rms = np.sqrt(np.sum(fast ** 2, axis=1) / (_TAPER @ _TAPER))
  # Require a substantial wheel oscillation with corroborating applied torque.
  # A matching request describes association only, never cause.
  if rms[0] < .12 or rms[1] < .005 or not _aligned(delivered, wheel):
    return False, False
  return True, bool(rms[2] >= .005 and _aligned(desired, wheel))


def _speed_change(rows):
  # Average changes over two seconds, using actual sample times. A brake
  # pedal, override or disengagement still excludes the entire window.
  slopes = [(b[3] - a[3]) * 1e9 / (b[4] - a[4]) for a, b in zip(rows[:-40], rows[40:], strict=True)]
  up, down = max(slopes) >= .4, min(slopes) <= -.4
  return 'mixed' if up and down else 'speeding_up' if up else 'slowing_down' if down else 'other'


def checks(points, eligible, steering, *, spans=None):
  """One ordered original segment and controller context, after normal override buffers."""
  if not points or not steering:
    return
  origin = points[0].mono_ns
  start = origin
  rows = []
  previous = None
  invalid = False
  for point in points:
    stamp = point.mono_ns
    if stamp >= start + WINDOW_NS:
      start = origin + (stamp - origin) // WINDOW_NS * WINDOW_NS
      rows = []
      previous = None
      invalid = False
    if invalid:
      continue
    pair = steering.get(stamp)
    if (stamp not in eligible or pair is None or point.emitted_torque is None or
        (previous is not None and not 0 < stamp - previous <= MAX_GAP_NS)):
      invalid = True
      continue
    previous = stamp
    offset = stamp - start
    if offset < len(rows) * PERIOD_NS:
      continue
    if offset >= (len(rows) + 1) * PERIOD_NS:
      invalid = True
      continue
    angle, request = pair
    rows.append((angle, point.emitted_torque, request, point.speed_mps, stamp))
    if len(rows) == SAMPLES:
      invalid = True
      mean_mph = sum(r[3] for r in rows) / SAMPLES / .44704
      if 30 <= mean_mph <= 80:
        result = classify([r[:3] for r in rows])
        if result is not None:
          change = _speed_change(rows)
          if spans is not None:
            demand = sum(abs(r[2]) for r in rows) / SAMPLES
            spans.append((rows[0][4], stamp, mean_mph * .44704, demand, change, result[0]))
          yield start, BANDS[int(mean_mph >= 50) + int(mean_mph >= 65)], change, *result


def add_counts(counts, points, eligible, steering, *, spans=None):
  for _, band, change, chatter, matched in checks(points, eligible, steering, spans=spans):
    for prefix, amount in (('checked', 1), ('flagged', int(chatter)), ('matched', int(matched))):
      key = f'wheel_{prefix}_{band}'
      counts[key] = counts.get(key, 0) + amount
      if prefix != 'matched':
        key = f'wheel_{prefix}_{change}'
        counts[key] = counts.get(key, 0) + amount
