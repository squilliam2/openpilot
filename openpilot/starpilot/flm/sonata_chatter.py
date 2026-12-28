"""Parked Sonata center chatter observations. A flag never supplies a tuning direction."""

import math
from bisect import bisect_left
from operator import attrgetter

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
  return _corroborated(spectrum)


def _corroborated(spectrum):
  fast = np.fft.irfft(spectrum, n=SAMPLES)
  wheel, delivered, desired = fast
  rms = np.sqrt(np.sum(fast ** 2, axis=1) / (_TAPER @ _TAPER))
  # Require a substantial wheel oscillation with corroborating applied torque.
  # A matching request describes association only, never cause.
  if rms[0] < .12 or rms[1] < .005 or not _aligned(delivered, wheel):
    return False, False
  return True, bool(rms[2] >= .005 and _aligned(desired, wheel))


def _higher_rate_check(native):
  """Check the original timestamps independently of the 20 Hz screen.

  Repeats only the in-band rms and alignment test (_corroborated), not classify()'s peak and excursion gates. It
  rejects vibration that aliases at 20 Hz only below half the native rate (about 50 Hz on the Sonata's ~100 Hz
  carState/controls stream); vibration near the native rate itself aliases there too."""
  # Require at least 30 Hz on average. A sparse or invalid recording
  # cannot provide additional confirmation of an eight-second flag.
  if len(native) < SAMPLES * 3 // 2:
    return None
  data = np.asarray(native, dtype=float)
  if not np.isfinite(data).all():
    return None
  offsets, angle, torque, request, _ = data.T
  if np.mean(np.abs(request)) > .35 or np.max(np.abs(request)) > .7:
    return None
  # A 19 Hz vibration can look exactly like 1 Hz when taking one row
  # every 50 ms. Project only the 12 tested Fourier bins using every
  # original timestamp, with elapsed-time weights for uneven spacing.
  t = (offsets - offsets[0]) * 1e-9
  centered = t - t.mean()
  signals = np.stack((angle, torque, -request))
  signals -= signals.mean(axis=1, keepdims=True)
  signals -= ((signals @ centered) / (centered @ centered))[:, None] * centered
  # Same Hann taper, time units and amplitude scale as the 20 Hz FFT.
  period = PERIOD_NS * 1e-9
  taper = np.sin(np.pi * t / ((SAMPLES - 1) * period)) ** 2
  basis = np.exp((-2j * np.pi) * _FREQ[_FAST, None] * t)
  spectrum = np.zeros((3, len(_FREQ)), dtype=complex)
  spectrum[:, _FAST] = (signals * (taper * np.gradient(t) / period)) @ basis.T
  return _corroborated(spectrum)


def _speed_change(rows):
  # Average changes over two seconds, using actual sample times. A brake
  # pedal, override or disengagement still excludes the entire window.
  slopes = [(b[3] - a[3]) * 1e9 / (b[4] - a[4]) for a, b in zip(rows[:-40], rows[40:], strict=True)]
  up, down = max(slopes) >= .4, min(slopes) <= -.4
  return 'mixed' if up and down else 'speeding_up' if up else 'slowing_down' if down else 'other'


def _checks(points, eligible, steering, *, spans=None, counts=None):
  """One ordered original segment and controller context, after normal override buffers."""
  if not points or not steering:
    return
  origin = points[0].mono_ns
  start = origin
  rows = []
  native = []
  previous = None
  invalid = False
  for point in points:
    stamp = point.mono_ns
    if stamp >= start + WINDOW_NS:
      start = origin + (stamp - origin) // WINDOW_NS * WINDOW_NS
      rows = []
      native = []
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
    if counts is not None:
      native.append((offset, pair[0], point.emitted_torque, pair[1], point.speed_mps))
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
          # Display only. Both arbitration and the conservative regression
          # veto must use the same flags and pairs as historical drives.
          if counts is not None and result[0]:
            extra = _higher_rate_check(native)
            if extra is not None:
              for key, amount in (('wheel_rechecked', 1), ('wheel_confirmed', int(extra[0])),
                                  ('wheel_request_confirmed', int(result[1] and extra[1]))):
                counts[key] = counts.get(key, 0) + amount
          yield start, BANDS[int(mean_mph >= 50) + int(mean_mph >= 65)], change, *result, native


def checks(points, eligible, steering, *, spans=None, counts=None):
  for start, band, change, chatter, matched, _ in _checks(points, eligible, steering, spans=spans, counts=counts):
    yield start, band, change, chatter, matched


def _shifted_pair(points, eligible, steering, start, native):
  # Display only. Even the unflagged original interval must show wheel,
  # torque and request agreement at the full recording rate.
  original = _higher_rate_check(native)
  if not original or not original[1]:
    return False
  # Move a quarter window earlier and check two sampling phases a half
  # period apart. Keep the source group and all original eligibility gates.
  stamp = attrgetter('mono_ns')
  target = start - WINDOW_NS // 4
  first = bisect_left(points, target, key=stamp)
  second = bisect_left(points, target + PERIOD_NS // 2, key=stamp)
  if second >= len(points) or points[second].mono_ns >= target + PERIOD_NS:
    return False
  if abs(points[second].mono_ns - points[first].mono_ns - PERIOD_NS // 2) > PERIOD_NS // 4:
    return False
  for index in (first, second):
    stop = bisect_left(points, points[index].mono_ns + WINDOW_NS, lo=index, key=stamp)
    scratch = {}
    next(checks(points[index:stop], eligible, steering, counts=scratch), None)
    if not scratch.get('wheel_request_confirmed'):
      return False
  return True


def add_counts(counts, points, eligible, steering, *, spans=None):
  previous = None
  for start, band, change, chatter, matched, native in _checks(points, eligible, steering, spans=spans, counts=counts):
    # A shifted observation cannot overlap a prior flag or another shifted
    # observation. Never add it to the standard counts or comparison spans.
    if chatter:
      previous = start
    elif (start > points[0].mono_ns and (previous is None or start - previous > WINDOW_NS)
          and _shifted_pair(points, eligible, steering, start, native)):
      counts['wheel_shifted_matches'] = counts.get('wheel_shifted_matches', 0) + 1
      previous = start
    for prefix, amount in (('checked', 1), ('flagged', int(chatter)), ('matched', int(matched))):
      key = f'wheel_{prefix}_{band}'
      counts[key] = counts.get(key, 0) + amount
      if prefix != 'matched':
        key = f'wheel_{prefix}_{change}'
        counts[key] = counts.get(key, 0) + amount
