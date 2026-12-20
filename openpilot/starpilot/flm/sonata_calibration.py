"""Separate completed Sonata Hybrid calibration handovers for parked review.

Select by source chronology and recorded learner state only. A phase boundary
never splits an original controller window, and never creates another drive.
"""

from dataclasses import replace

from openpilot.starpilot.flm.offroad_evidence import MAX_GAP_NS, MAX_JOIN_NS
from openpilot.starpilot.flm.offroad_findings import calibration_phase

HYBRID = 'HYUNDAI_SONATA_HYBRID'
# Torque and delay estimation can finish independently. Losing either estimate
# is a restart, not evidence that an earlier or later phase was stable.
_PHASES = {'initial_initial': 0, 'initial_estimated': 1, 'learned_initial': 2, 'learned_estimated': 3}


def delay_at(stamp, latest, previous):
  """Use a real preceding estimate when logging orders a future packet first."""
  if latest is None:
    return None
  if stamp < latest[0]:
    if previous is None or previous[1] != latest[1] or latest[0] - stamp > MAX_GAP_NS:
      return None
    latest = previous
  return latest if 0 <= stamp - latest[0] <= 500_000_000 else None


class PhaseCoverage:
  """Keep only continuous, phase-known intervals long enough for a two-second window."""

  def __init__(self):
    self.last = None
    self.transition = None
    self.unstable = False
    self.totals = {}
    self.intervals = {}

  def observe_segment(self, segment, observations):
    start = end = None
    accepted = samples = 0
    spans = []

    def finish():
      nonlocal accepted
      if start is not None and end is not None and end - start >= 2_000_000_000 - MAX_GAP_NS:
        spans.append((start, end))
        accepted += samples

    for stamp, phase in observations:
      if phase is None:
        finish()
        start = end = None
        continue
      self.totals[phase] = self.totals.get(phase, 0) + 1
      if phase != self.last:
        if self.last is not None:
          if _PHASES[self.last] & ~_PHASES[phase]:
            self.unstable = True
          self.transition = segment
          self.intervals.clear()
        self.last = phase
      # Discard the entire handover segment, even its apparently settled tail.
      if self.transition is None or segment <= self.transition:
        continue
      if end is None or stamp - end > MAX_GAP_NS:
        finish()
        start, samples = stamp, 0
      end = stamp
      samples += 1
    finish()
    if spans and self.transition is not None and segment > self.transition:
      self.intervals[segment] = (accepted, spans)

  def covers(self, segment, first, last):
    # Include the same extra controller samples checked by _continuous_span.
    return (self.transition is not None and segment > self.transition and
            any(start <= first - MAX_JOIN_NS and last + MAX_JOIN_NS <= end
                for start, end in self.intervals.get(segment, (0, ()))[1]))

  def select(self, inputs):
    """Return a separate set of original windows or leave the mixed drive ineligible."""
    if (self.unstable or self.transition is None or self.last not in ('initial_estimated', 'learned_estimated')
        or self.totals != inputs.state.get('steering_calibration') or len(self.intervals) < 2
        or str(getattr(inputs.state['cp'], 'carFingerprint', '')) != HYBRID or inputs.quality_stops):
      return None

    def covered(window):
      first, last = window.points[0], window.points[-1]
      return (first.route == last.route == inputs.receipt.route_id and first.segment == last.segment
              and self.covers(first.segment, first.mono_ns, last.mono_ns))

    def select_grid(grid):
      return {key: rows for key, windows in grid.items() if (rows := [w for w in windows if covered(w)])}

    tracking = select_grid(inputs.windows)
    if len({w.points[0].segment for rows in tracking.values() for w in rows}) < 2:
      return None
    stable = select_grid(inputs.stable_windows)
    baseline = select_grid(inputs.baseline_tracking)
    raw = select_grid(inputs.raw_windows)
    raw_ids = {w.identity for rows in raw.values() for w in rows}
    parents = {w.identity for rows in baseline.values() for w in rows}
    # Advisory metadata aggregates have no per-window missing counts. Never
    # apportion an aggregate spanning two phases to one of them. An aggregate
    # wholly after the final handover keeps its proven windows and reports its
    # whole missing count (never fewer missing rows than those windows had):
    # each segment starts before its first delay estimate, so its first window
    # is never proven and would otherwise discard the segment's aggregate.
    observed = {}
    for key in raw:
      observed[key] = []
      for group in inputs.observed_sources.get(key, ()):
        windows = [w for w in group['windows'] if w['identity'] in raw_ids]
        if windows and all(w['route'] == inputs.receipt.route_id and w['segment'] > self.transition for w in group['windows']):
          observed[key].append(group if len(windows) == len(group['windows']) else dict(group, windows=windows))
    wheel = {}
    for key, group in inputs.state.get('wheel_review', {}).items():
      rows = [row for row in group['rows'] if self.covers(*row[:3])]
      if rows:
        wheel[key] = dict(group, rows=rows)
    phase = {self.last: sum(n for n, _ in self.intervals.values())}
    counts = dict(inputs.counts, calibration_handover_segment=self.transition,
                  calibration_tracking_windows=sum(map(len, tracking.values())),
                  calibration_wheel_checks=sum(len(g['rows']) for g in wheel.values()))
    return replace(inputs, state=dict(inputs.state, steering_calibration=phase, wheel_review=wheel),
                   windows=tracking, stable_windows=stable, baseline_tracking=baseline,
                   raw_windows=raw, counts=counts, observed_sources=observed,
                   bookends={k: v for k, v in inputs.bookends.items() if k in parents},
                   center_sources={k: v for k, v in inputs.center_sources.items() if k in raw_ids})


def separate_calibration(collected):
  from openpilot.starpilot.flm.offroad_route import PartialRouteReceipt, RouteReceipt

  coverage = collected.state.get('sonata_phase_coverage')
  if (not isinstance(coverage, PhaseCoverage) or calibration_phase(collected.state.get('steering_calibration')) is not None
      or not (type(collected.receipt) is RouteReceipt
              or type(collected.receipt) is PartialRouteReceipt and collected.receipt.truncated_tail)):
    return None
  return coverage.select(collected)
