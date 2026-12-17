"""Parked, observational longitudinal learning. No writes to vehicle settings or controls."""
from __future__ import annotations

from collections import deque
from hashlib import sha256
import math
import re
from statistics import median

# Upper bounds for validating cached observations, never controller targets.
LIMITS = {'braking': 15, 'lead': 15, 'release': 60, 'finish': 15, 'gap': 25, 'launch': 10}
OPTIONS = {'LeadApproachBuffer': 'lead', 'FasterLeadTakeoff': 'launch'}
SETTINGS = {'LongitudinalPersonalityProfiles', 'LongitudinalPersonality',
            'ExperimentalMode', 'AlphaLongitudinalEnabled', 'UseStarPilotLongitudinalPlanner', 'DriveModeDeceleration',
            'DriveModeAcceleration', 'ForceStops', 'ForceStopDistanceOffset', 'DrivingModel', 'ConvergeToSetSpeed'}
SETTINGS.update(personality + suffix for personality in ('Aggressive', 'Standard', 'Relaxed', 'Traffic')
                for suffix in ('Follow', 'FollowHigh', 'JerkAcceleration', 'JerkDanger', 'JerkDeceleration', 'JerkSpeed', 'JerkSpeedDecrease'))
RECORDED = SETTINGS | OPTIONS.keys() | {'LongitudinalMaxOutputAcceleration'}
MAX_EVENTS = 256
MAX_DRIVES = 20


class LongDriveLearner:
  def __init__(self):
    self.samples = {key: deque(maxlen=MAX_EVENTS) for key in LIMITS}
    self.vehicle = self.build = self.config = None
    self.options = {}
    self.conflict = False
    self.control = None
    self._reset()

  def _reset(self):
    self.previous = self.braking = self.pause = self.stopped = self.lead = None
    self.gap_recorded = False
    self.rolling = self.with_lead = False
    self.finish = self.release = 0.
    self.recent = deque(maxlen=60)
    self._reset_lead()

  def _reset_lead(self):
    self.stationary = self.launch = self.last_distance = None
    self.gaps = deque(maxlen=32)

  def observe(self, event, kind: str, t: float):
    if kind == 'initData' and event.valid and self.config is None:
      data = event.initData
      self.build = str(data.gitCommit)[:12]
      entries = {str(item.key): bytes(item.value) for item in data.params.entries if str(item.key) in RECORDED}
      self.options = {key: entries[key] == b'1' for key in OPTIONS if entries.get(key) in (b'0', b'1')}
      settings = sorted((k, v) for k, v in entries.items() if k not in OPTIONS)
      self.config = sha256(repr(settings).encode()).hexdigest()[:16]
    elif kind == 'carParams' and event.valid:
      cp = event.carParams
      name = str(cp.carFingerprint)
      if not cp.openpilotLongitudinalControl or not name or (self.vehicle and name != self.vehicle):
        self.conflict = True
      self.vehicle = name
    elif kind == 'carControl':
      if not event.valid or not event.carControl.longActive or (self.control is not None and not 0 < t - self.control <= .35):
        self._reset()
      self.control = t if event.valid and event.carControl.longActive else None
    elif kind == 'radarState':
      if self.lead and not 0 < t - self.lead[0] <= .55:
        self._reset_lead()
      lead = event.radarState.leadOne
      if (event.valid and lead.present and (lead.radar or lead.modelProb >= .9) and
          0 < lead.dRel <= 25 and abs(lead.yRel) <= 2 and -2 <= lead.vLead <= 40):
        self.lead = (t, lead.dRel, lead.vLead)
      else:
        self.lead = None
        self._reset_lead()
    elif kind == 'carState':
      car = event.carState
      if (not event.valid or not car.canValid or car.gasPressed or car.brakePressed or car.stockAeb or
          self.control is None or abs(t - self.control) > .25 or not 0 <= car.vEgo <= 70 or not abs(car.aEgo) <= 15):
        self._reset()
        return
      if self.previous is not None and not 0 < t - self.previous <= .35:
        self._reset()
      self.previous = t
      self._motion(t, car.vEgo, max(0., -car.aEgo), car.standstill)

  def _motion(self, t, speed, decel, stopped):
    # Separate sustained braking at speed from the final meter per second.
    if speed >= 3 and decel >= .6:
      start, peak = self.braking or (t, 0.)
      if self.lead and abs(t - self.lead[0]) <= .55 and self.lead[2] < speed - .5:
        self.with_lead = True
      self.braking = (start, max(peak, decel))
      self.pause = None
    elif self.braking:
      self.pause = self.pause or t
      if t - self.pause >= .4 or stopped:
        start, peak = self.braking
        if self.pause - start >= .5:
          self.samples['braking'].append(peak)
          if self.with_lead:
            self.samples['lead'].append(peak)
        self.with_lead = False
        self.braking = self.pause = None

    if speed >= 3:
      self.rolling = True
      self.gap_recorded = False
    if speed > 1:
      self.finish = self.release = 0.
      self.recent.clear()
    elif self.rolling:
      if not stopped:
        self.finish = max(self.finish, decel)
      # Use a time window instead of adjacent samples so both log rates work.
      self.recent.append((t, decel))
      while self.recent and t - self.recent[0][0] > .36:
        self.recent.popleft()
      elapsed = t - self.recent[0][0]
      if elapsed >= .25:
        self.release = max(self.release, (self.recent[0][1] - decel) / elapsed)
    if stopped:
      self.stopped = self.stopped or t
      if self.rolling and t - self.stopped >= .5:
        if self.finish > 0:
          self.samples['finish'].append(self.finish)
          if self.release > 0:
            self.samples['release'].append(self.release)
        self.rolling = False
    else:
      self.stopped = None

    if self.lead is None or abs(t - self.lead[0]) > .55:
      self._reset_lead()
      return
    stamp, distance, velocity = self.lead
    if self.last_distance is not None and abs(distance - self.last_distance) > 2.5:
      self._reset_lead()
    self.last_distance = distance
    if stopped and abs(velocity) <= .35:
      if self.launch is not None:
        self._reset_lead()
      self.stationary = self.stationary or t
      self.gaps.append(distance)
      if t - self.stationary >= .7 and not self.gap_recorded:
        self.samples['gap'].append(median(self.gaps))
        self.gap_recorded = True
    elif self.stationary is not None and self.gap_recorded and t - self.stationary >= .7:
      if self.launch is None and velocity >= .6 and speed < .5:
        self.launch = stamp
      if speed >= .5 or (self.launch is not None and t - self.launch > 10):
        if self.launch is not None and 0 < t - self.launch <= 10:
          self.samples['launch'].append(t - self.launch)
        self._reset_lead()
    else:
      self._reset_lead()
    if speed >= .5:
      self._reset_lead()

  def summary(self):
    if self.conflict or not self.vehicle or not self.build or not any(self.samples.values()):
      return None
    result = {'options': self.options, 'vehicle': self.vehicle, 'build': self.build, 'config': self.config,
              'metrics': {k: [len(v), round(median(v), 3)] for k, v in self.samples.items() if v}}
    return result if valid_summary(result) else None


def valid_summary(data):
  if not isinstance(data, dict) or set(data) != {'vehicle', 'build', 'config', 'metrics', 'options'}:
    return False
  for key, pattern in (('vehicle', r'[\w .()-]{1,100}'), ('build', '[a-f0-9]{7,12}'), ('config', '[a-f0-9]{16}')):
    if not isinstance(data[key], str) or not re.fullmatch(pattern, data[key]):
      return False
  if not isinstance(data['options'], dict) or any(k not in OPTIONS or type(v) is not bool for k, v in data['options'].items()):
    return False
  metrics = data['metrics']
  return isinstance(metrics, dict) and bool(metrics) and all(
    k in LIMITS and isinstance(v, list) and len(v) == 2 and type(v[0]) is int and 1 <= v[0] <= MAX_EVENTS and
    type(v[1]) in (float, int) and 0 <= v[1] <= LIMITS[k] and math.isfinite(v[1]) for k, v in metrics.items())


def learned_profile(records):
  """Equal weight per drive. Compare the latest observation with a separate robust baseline."""
  eligible = sorted((r for r in records if not r['ignored'] and (r['complete'] or r.get('partial')) and
                     valid_summary(r.get('longTune'))), key=lambda r: r['startTime'], reverse=True)
  if not eligible:
    return None
  newest = eligible[0]['longTune']
  comparable = [r for r in eligible if all(r['longTune'][k] == newest[k] for k in ('vehicle', 'build', 'config'))]
  drives = [r for r in comparable if r['longTune']['options'] == newest['options']][:MAX_DRIVES]
  earlier = [r for r in eligible if r['longTune']['build'] != newest['build'] and
             all(r['longTune'][k] == newest[k] for k in ('vehicle', 'config', 'options'))]
  prior_build = earlier[0]['longTune']['build'] if earlier else None
  prior = [r for r in earlier if r['longTune']['build'] == prior_build][:MAX_DRIVES]
  metrics = {}
  for key in LIMITS:
    rows = [r['longTune']['metrics'][key] for r in drives if key in r['longTune']['metrics']]
    if not rows:
      continue
    values = [v for _, v in rows]
    count = sum(n for n, _ in rows)
    previous = median(values[1:]) if len(values) >= 3 else None
    metrics[key] = {'events': count, 'drives': len(rows), 'typical': round(median(values), 3),
                    'latest': values[0], 'previous': previous, 'ready': len(rows) >= 2 and count >= 5}
    old = [r['longTune']['metrics'][key] for r in prior if key in r['longTune']['metrics']]
    if metrics[key]['ready'] and len(old) >= 2 and sum(n for n, _ in old) >= 5:
      metrics[key]['priorBuild'] = {'build': prior_build, 'typical': median(v for _, v in old), 'drives': len(old)}
  history = [{'time': r['startTime'], 'partial': bool(r.get('partial')), 'metrics': r['longTune']['metrics']} for r in drives]
  # Learn which recorded setting was associated with a lower typical peak
  # or shorter departure lag. Compare one switch at a time. Traffic is uncontrolled.
  comparisons = {}
  for option, key in OPTIONS.items():
    if newest['options'].keys() != OPTIONS.keys() or not metrics.get(key, {}).get('ready'):
      continue
    other = {**newest['options'], option: not newest['options'][option]}
    alternatives = [r['longTune']['metrics'] for r in comparable if r['longTune']['options'] == other][:MAX_DRIVES]
    rows = [m[key] for m in alternatives if key in m]
    if len(rows) >= 2 and sum(n for n, _ in rows) >= 5:
      comparisons[option] = {'typical': median(value for _, value in rows), 'drives': len(rows)}
  return {'vehicle': newest['vehicle'], 'build': newest['build'], 'history': history, 'metrics': metrics,
          'options': newest['options'], 'comparisons': comparisons}
