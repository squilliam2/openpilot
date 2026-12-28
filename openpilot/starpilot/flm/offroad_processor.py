"""Completed-drive tracking analysis for the parked backend, with original provenance."""

from dataclasses import asdict, dataclass, field, replace
from bisect import bisect_left
import hashlib
import math
from statistics import fmean

from openpilot.starpilot.flm.offroad_analysis import analyze, MAX_WINDOWS, MAX_LONG_HYBRID_WINDOWS, cohort, _spread, MAX_COHORT_WINDOWS
from openpilot.starpilot.flm.offroad_baseline_windows import baseline_windows
from openpilot.starpilot.flm.canonical_surface_adapter import NAMES as AMPLITUDE_NAMES
from openpilot.starpilot.flm.offroad_residual import analyze_stable_windows
from openpilot.starpilot.flm.offroad_evidence import read_point, whole_windows, eligible_points, tracking_metrics, window_demand, MAX_GAP_NS
from openpilot.starpilot.flm.offroad_route import (
  latest_route, walk_completed_route, RouteInputCancelled, RouteReceipt, SelectedSourceReceipt, PartialRouteReceipt, route_permission,
)
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, current_revision
from openpilot.starpilot.flm.sonata_law import recorded_law


# Straights: the slow center-wander detector needs one piece of at least 10 s. Evenly spread 2 s windows are
# almost never adjacent, and slow wander puts most 2 s windows of a straight on one side of center (so they are
# labeled as gentle steady curves). Near-straight driving therefore also contributes a few whole runs of adjacent
# windows, chosen by the requested steering and source position only (never by an error or outcome).
CENTER_RUN_WINDOWS = 12
CENTER_RUNS = 8  # spread over the drive so every speed band can be covered (route 0000001c: 3 runs reached only 21-35 mph)
CENTER_RUN_MINIMUM = 6


def near_straight(window):
  limit = 0.3 if window.domain == 'lateral_acceleration' else 3.0  # cohort()'s center limit
  return max(abs(p.desired) for p in window.points) <= limit


def sonata_fixed_baseline(numeric):
  # runtime_adapter_registry.baseline_values records steer_max, the live torque
  # triplet, deadzone, two derived limits and then the fixed PID tables.
  return (numeric[0], numeric[4], *numeric[7:])


def sonata_recorded_baseline(control, recorded):
  # An original proof supplies an already compact, tagged statistics key.
  # Replay always derives its fixed fields from the complete numeric control.
  # Keep the tag in the independent statistics path only.
  from openpilot.starpilot.flm.native_refinement_wire import FIELD

  tracking = getattr(control, 'tracking_baseline', ())
  numeric = getattr(control, 'baseline_values', () if tracking else recorded)
  if (type(tracking) is not tuple or type(numeric) is not tuple or not 7 <= len(numeric) <= 32
      or any(type(v) is not float or not math.isfinite(v) for v in numeric)
      or recorded != (tracking or numeric)):
    return ()
  fixed = sonata_fixed_baseline(numeric)
  if tracking and (getattr(control, 'native_required', False) is not True or getattr(control, 'native_allowed', False) is not True
                   or getattr(control, 'manual', True) is not False or numeric[1] <= 0
                   or numeric[5:7] != (-numeric[0] * numeric[1], numeric[0] * numeric[1])
                   or tracking[0] != FIELD or len(tracking) != len(fixed) + 1
                   or any(a is not b and (type(a) is not float or a.hex() != b.hex()) for a, b in zip(tracking[1:], fixed, strict=True))):
    return ()
  return fixed


def usable_sonata_projection(metadata):
  # Old double-projected receipts contain a string and omit fixed PID terms.
  # Neither a cached window nor a pending trial can recover the omitted values.
  if metadata.get('controller_mode') != 'sonata' or metadata.get('sonata_live_torque') is not True:
    return True
  fixed = metadata.get('baseline_values')
  return (type(fixed) in (tuple, list) and 2 <= len(fixed) <= 27
          and all(type(v) is float and math.isfinite(v) for v in fixed))


def unobserved_center_windows(windows, sources, reports, observed):
  # An unrelated turn or replayable straight must not hide the rest of the drive.
  # Separate by segment because raw and replay identities can differ on the same road.
  used = {(w['route'], w['segment']) for report in reports for w in report.get('observed_original_windows', ())}
  used.update((w['route'], w['segment']) for source in observed for w in source['windows'])
  return [w for w in windows if w.identity in sources and (w.points[0].route, w.points[0].segment) not in used]


def observed_center_runs(windows):
  ordered = sorted((w for w in windows if near_straight(w)), key=lambda w: (w.points[0].route, w.points[0].segment, w.points[0].mono_ns))
  runs = []
  for window in ordered:
    previous = runs[-1][-1] if runs else None
    first = window.points[0]
    if (
      previous is None or (first.route, first.segment, first.domain) != (previous.points[0].route, previous.points[0].segment, previous.domain)
      or not 0 < first.mono_ns - previous.points[-1].mono_ns <= MAX_GAP_NS
    ):
      runs.append([])
    runs[-1].append(window)
  chosen = []
  for run in _spread([run for run in runs if len(run) >= CENTER_RUN_MINIMUM], CENTER_RUNS):
    start = (len(run) - min(len(run), CENTER_RUN_WINDOWS)) // 2
    chosen.append(run[start:start + CENTER_RUN_WINDOWS])
  return chosen


def observed_selection(windows):
  """The even spread per condition (unchanged), then the whole near-straight runs.

  Returns (rows, runs): rows are (condition, window, run_only) with run-only windows last; only the slow
  center-wander check reads the runs (StableRouteSelector.observe_center_runs).
  """
  conditions = {}
  for window in windows:
    conditions.setdefault(cohort(window) or 'mixed:observed', []).append(window)
  chosen = [(condition, w, False) for condition in sorted(conditions) for w in _spread(conditions[condition], MAX_COHORT_WINDOWS // 2)]
  ids = {w.identity for _, w, _ in chosen}
  runs = observed_center_runs(windows)
  return chosen + [(cohort(w) or 'mixed:observed', w, True) for run in runs for w in run if w.identity not in ids], runs


@dataclass(frozen=True)
class CompletedAssessment:
  receipt: RouteReceipt
  groups: tuple
  counts: dict
  cp: object = field(repr=False, compare=False)
  # Legacy diagnostic slot. Actual qualification rereads every preselected
  # original train/held-out span independently; no diagnostic probe is consumed.
  controller_windows: tuple = field(repr=False, compare=False)
  source_inventory: dict = field(repr=False, compare=False)
  quality_stop_markers: tuple = ()
  diagnostic_groups: tuple = ()
  stable_groups: tuple = ()
  recorded_tracking: dict | None = None
  evidence_sources: dict = field(default_factory=dict, repr=False, compare=False)
  single_drive: object = field(default=None, repr=False, compare=False)
  route_skips: tuple = ()
  # The live learner state is evidence for comparing trials, never part of a saved tune's identity.
  steering_calibration: dict | None = None
  wheel_review: tuple = ()
  # Original mixed measurements can still veto a trial. They never support it.
  full_calibration_drive: "CompletedAssessment | None" = field(default=None, repr=False, compare=False)

  def report(self):
    return {
      'version': 1,
      'route': asdict(self.receipt),
      **({'steering_calibration': self.steering_calibration} if self.steering_calibration else {}),
      **({'all_steering_calibration': self.full_calibration_drive.steering_calibration} if self.full_calibration_drive else {}),
      **({'wheel_review': list(self.wheel_review)} if self.wheel_review else {}),
      'groups': list(self.groups),
      'counts': dict(self.counts),
      'automatically_saved': False,
      'road_improvement_confirmed': False,
      'quality_stop_markers': list(self.quality_stop_markers),
      'diagnostic_groups': list(self.diagnostic_groups),
      'stable_groups': list(self.stable_groups),
      'recorded_tracking': self.recorded_tracking,
      'evidence_sources': [asdict(source.receipt) for _, source in sorted(self.evidence_sources.items())],
      'skipped_routes': [list(row) for row in self.route_skips],
      'source_role': (
        'Intact sections before a truncated tail can qualify independently. Omitted sections provide no evidence.'
        if type(self.receipt) is PartialRouteReceipt and self.receipt.truncated_tail else
        'Partial-drive suggestions only: excluded segments provide no evidence and completion-dependent decisions are disabled.'
        if type(self.receipt) is PartialRouteReceipt else
        'Input-selected original drive sections; not a whole-drive assessment or live permission.'
        if type(self.receipt) is SelectedSourceReceipt
        else 'Historical diagnostic alignment, not a statement of actual Controls consumption or current permission.'
      ),
    }




def _separate_qualification(report, continuous, *, proposal_windows=None, route_order=None, role_windows=None):
  qualification = {}
  spans = {} if proposal_windows is None else {w.identity: w for w in proposal_windows}
  for c in report['cohorts']:
    native = [w for w in continuous if cohort(w) == c['cohort']]
    ordered = sorted(native, key=lambda w: (w.points[0].segment, w.points[0].mono_ns))
    if route_order is not None and role_windows is not None and all(role in c for role in ('training', 'heldout')):
      owners = {w.identity: w.points[0].route for w in role_windows}
      routes = {role: {owners[key] for key in c[role]['windows']} for role in ('training', 'heldout')}
      if routes['training'].isdisjoint(routes['heldout']):
        c['qualification_roles'] = {}
        for role in ('training', 'heldout'):
          chosen = _spread([w for w in ordered if w.points[0].route in routes[role]], MAX_COHORT_WINDOWS // 2)
          c['qualification_roles'][role] = {'windows': tuple(w.identity for w in chosen)}
          qualification.update((w.identity, w) for w in chosen)
        continue
    if proposal_windows is None:
      from openpilot.starpilot.flm.offroad_history import partition_windows

      train, heldout = partition_windows(ordered, route_order)
      c['qualification_roles'] = {role: {'windows': tuple(w.identity for w in rows)} for role, rows in (('training', train), ('heldout', heldout))}
      qualification.update((w.identity, w) for w in (*train, *heldout))
    elif all(role in c for role in ('training', 'heldout')):
      # A native check must stay in the SAME original data role as the
      # corresponding profile. Joining observations never joins holdout data.
      c['qualification_roles'] = {}
      routes = {role: {spans[key].points[0].route for key in c[role]['windows']} for role in ('training', 'heldout')}
      if routes['training'].isdisjoint(routes['heldout']):
        for role in ('training', 'heldout'):
          chosen = _spread([w for w in ordered if w.points[0].route in routes[role]], MAX_COHORT_WINDOWS // 2)
          c['qualification_roles'][role] = {'windows': tuple(w.identity for w in chosen)}
          qualification.update((w.identity, w) for w in chosen)
        continue
      training_end = max((spans[key].points[-1].segment, spans[key].points[-1].mono_ns) for key in c['training']['windows'])
      heldout_start = min((spans[key].points[0].segment, spans[key].points[0].mono_ns) for key in c['heldout']['windows'])
      if training_end >= heldout_start:
        raise ValueError('Original Stable profile roles must not overlap')
      for role in ('training', 'heldout'):
        chosen = _spread([
          w for w in ordered if (
            (w.points[-1].segment, w.points[-1].mono_ns) <= training_end if role == 'training'
            else (w.points[0].segment, w.points[0].mono_ns) >= heldout_start
          )
        ], MAX_COHORT_WINDOWS // 2)
        c['qualification_roles'][role] = {'windows': tuple(w.identity for w in chosen)}
        qualification.update((w.identity, w) for w in chosen)
  report['qualification_original_windows'] = [
    {
      'identity': w.identity,
      'route': w.points[0].route,
      'segment': w.points[0].segment,
      'start_ns': w.points[0].mono_ns,
      'end_ns': w.points[-1].mono_ns,
      'metrics': tracking_metrics(w.points),
      'demand': window_demand(w),
    }
    for w in qualification.values()
  ]


def _repeated_request_span(windows):
  """Find near-center oscillation the car followed in contiguous original windows."""
  section = []
  best = ()
  best_variance = 0.0
  for window in windows:
    points = window.points
    first = points[0]
    if window.domain != 'lateral_acceleration' or any(p.speed_mps < 15 for p in points):
      section.clear()
      continue
    if section:
      last = section[-1][-1]
      if (first.route, first.segment, first.context_key) != (last.route, last.segment, last.context_key) or not (
        0 < first.mono_ns - last.mono_ns <= MAX_GAP_NS
      ):
        section.clear()
    section.append(points)
    if len(section) < 6:
      continue

    span = tuple(p for part in section for p in part)
    section.pop(0)
    start = span[0].mono_ns
    sample = _spread(span, 61)
    if len(sample) != 61 or any(abs(p.mono_ns - start - i * 200_000_000) > MAX_GAP_NS for i, p in enumerate(sample)):
      continue
    desired = [p.desired for p in sample]
    if fmean(map(abs, desired)) > .18 or max(map(abs, desired)) > .35:
      continue

    # Require four alternating excursions with at least 0.6 s between them.
    mean = fmean(desired)
    side = last_change = changes = 0
    for i, value in enumerate(desired):
      if abs(value - mean) >= .025:
        current = 1 if value > mean else -1
        if current != side and (not side or i - last_change >= 3):
          changes += bool(side)
          side, last_change = current, i
    if changes < 3:
      continue

    # Compare to the original request at short, plausible response lags.
    # Neither this observation nor its illustrative lag supplies tuning evidence.
    actual = [p.actual for p in sample[3:]]
    center = fmean(actual)
    variance = fmean((a - center) ** 2 for a in actual)
    if variance < .025 ** 2 or variance <= best_variance:
      continue
    for lag in range(4):
      errors = [a - d for a, d in zip(actual, desired[3 - lag:len(desired) - lag], strict=True)]
      bias = fmean(errors)
      if fmean((e - bias) ** 2 for e in errors) <= .20 * variance:
        best, best_variance = span, variance
        break
  return best


def _recorded_tracking(windows, raw_windows):
  """Measured route summary and one observed section, never a trial result."""
  import math

  ordered = sorted((w for rows in windows.values() for w in rows), key=lambda w: (w.points[0].segment, w.points[0].mono_ns))
  if not ordered or len({w.domain for w in ordered}) != 1:
    return None
  samples = sum(len(w.points) for w in ordered)
  squared_error = sum((p.desired - p.actual) ** 2 for w in ordered for p in w.points)
  raw = sorted((w for rows in raw_windows.values() for w in rows), key=lambda w: (w.points[0].route, w.points[0].segment, w.points[0].mono_ns))
  repeated = _repeated_request_span(raw) if ordered[0].domain == 'lateral_acceleration' else ()
  points = repeated or ordered[0].points
  return {
    'version': 1,
    'domain': points[0].domain,
    'samples': samples,
    'windows': len(ordered),
    'error_rms': math.sqrt(squared_error / samples),
    'route': points[0].route,
    'segment': points[0].segment,
    'source_start_ns': points[0].mono_ns,
    'source_end_ns': points[-1].mono_ns,
    'points': [[p.mono_ns, p.desired, p.actual] for p in _spread(points, 64)],
    'sampling': 'input_ordered_original_endpoints_no_interpolation',
    **({'observation': 'followed_repeated_steering_request'} if repeated else {}),
  }


def _control_source_current(control, stamp):
  return bool(
    control is not None
    and abs(control.control_ns - stamp) <= 30_000_000
    and control.enabled
    and control.active
    and control.valid
    and not (control.manual or control.override or control.fault or control.saturated)
    and 0 < control.state_ns <= control.control_ns <= control.state_ns + 100_000_000
    and 0 < control.source_receipt_ns <= control.control_ns <= control.source_receipt_ns + 500_000_000
    and (
      not control.native_required
      or control.native_allowed
      and 0 < control.native_observed_ns <= control.control_ns <= control.native_expires_ns <= control.native_observed_ns + 200_000_000
    )
  )


def _control_eligible(control, stamp):
  return _control_source_current(control, stamp) and not control.limited


def _control_reconstructible(control, stamp):
  if not _control_source_current(control, stamp):
    return False
  if not control.limited:
    return True
  inputs = dict(getattr(control, 'replay_inputs', ()))
  from openpilot.starpilot.flm.route_recording import schema_base

  schema = getattr(control, 'stage_schema_revision', '')
  schema_kind = schema_base(schema) or schema
  if inputs.get('active') != 1.0 or inputs.get('safety_limited') not in (0.0, 1.0):
    return False
  return schema_kind == 'torque-selected-stage-snapshot-v1' or (
    schema_kind == 'pid-selected-stage-snapshot-v2' and inputs.get('curvature_limited') == 0.0
  )


def continuous_control_window(window, timeline, metadata_for, expected):
  """Check ALL original envelopes, including those between tracking samples."""
  return _continuous_span(window.points[0].mono_ns, window.points[-1].mono_ns, window.domain, timeline, metadata_for, expected)


def _continuous_span(start, end, domain, timeline, metadata_for, expected):
  rows = [(stamp, control) for stamp, control in timeline if start - 30_000_000 <= stamp <= end + 30_000_000]
  return bool(
    rows
    and rows[0][0] <= start
    and rows[-1][0] >= end
    and all(b[0] - a[0] <= 50_000_000 for a, b in zip(rows, rows[1:], strict=False))
    and all(_control_reconstructible(control, stamp) and metadata_for(control, domain) == expected for stamp, control in rows)
  )


def baseline_control_windows(window, timeline, metadata_for, expected):
  """Check the exact observed children; a second clock grid changes maneuvers."""
  if any(value for _, value in expected['route_values']):
    return ()
  return tuple(child for child in whole_windows(window.points) if continuous_control_window(child, timeline, metadata_for, expected))


@dataclass
class RecordedInputs:
  receipt: RouteReceipt
  state: dict
  windows: dict
  stable_windows: dict
  baseline_tracking: dict
  bookends: dict
  raw_windows: dict
  context_metadata: dict
  counts: dict
  quality_stops: list
  observed_sources: dict = field(default_factory=dict)
  center_sources: dict = field(default_factory=dict)


def _long_hybrid(cp, route, baseline):
  # A normal segment can supply at most 30 whole two-second windows.
  # Extend only a long, single Hybrid recording without independent baseline grids.
  return (str(getattr(cp, 'carFingerprint', '')) == 'HYUNDAI_SONATA_HYBRID'
          and len(route.get('segments', ())) * 30 > MAX_WINDOWS and not any(baseline.values()))


def _window_credit(cp, tracking, stable, baseline, raw, *, previous=0, proposal=False, long_hybrid=False):
  """Count only exact six-second views of three retained Hybrid tracking windows once."""
  short, long = sum(map(len, tracking.values())), sum(map(len, stable.values()))
  independent = sum(map(len, baseline.values()))
  total = short + long + (0 if proposal else independent)
  message = 'Whole-drive proposal window bound exceeded' if proposal else 'Whole-drive tracking window bound exceeded'
  limit = MAX_WINDOWS
  if long_hybrid:
    if independent or str(getattr(cp, 'carFingerprint', '')) != 'HYUNDAI_SONATA_HYBRID':
      raise ValueError(message)
    limit = MAX_LONG_HYBRID_WINDOWS
    # Never extend the old bound to oversized sample arrays or a second independent grid.
    for grid, capacity, size in ((tracking, limit, 220), (raw, limit, 220), (stable, limit // 3, 660)):
      if (sum(map(len, grid.values())) > capacity
          or any(len(w.points) > size or w.domain != 'lateral_acceleration' for rows in grid.values() for w in rows)):
        raise ValueError(message)
  if total <= limit:
    return 0

  # Above the usual limit, leave all baseline and unsupported cases on the original path.
  # Bound each grid and the aggregate independently, including unqualified diagnostic rows.
  if (str(getattr(cp, 'carFingerprint', '')) != 'HYUNDAI_SONATA_HYBRID' or independent
      or short > limit or long > limit // 3 or sum(map(len, raw.values())) > limit
      or total > limit + min(long, short // 3)):
    raise ValueError(message)
  # During collection only, previously checked points are immutable and the grids append-only.
  if previous >= total - limit:
    return previous

  shared = 0
  for context, rows in stable.items():
    spans = tracking.get(context, ())
    offsets = {id(w.points[0]): i for i, w in enumerate(spans) if w.points}
    unused = 0
    for window in rows:
      points = window.points
      # Bound the extra tuple slots even for unexpectedly dense recordings.
      if not 120 <= len(points) <= 660 or window.domain != 'lateral_acceleration':
        continue
      index = offsets.get(id(points[0]), -1)
      if index < unused or index + 3 > len(spans):
        continue
      children = spans[index:index + 3]
      if not 6_000_000_000 - MAX_GAP_NS <= points[-1].mono_ns - points[0].mono_ns < 6_000_000_000:
        continue
      if not all(40 <= len(w.points) <= 220 and 2_000_000_000 - MAX_GAP_NS <= w.points[-1].mono_ns - w.points[0].mono_ns < 2_000_000_000
                 for w in children):
        continue
      first, middle, last = children
      combined = first.points + middle.points + last.points
      if len(points) == len(combined) and all(p is q for p, q in zip(points, combined, strict=True)):
        shared += 1
        unused = index + 3
  if total - shared > limit:
    raise ValueError(message)
  return shared


def collect_route_inputs(root, route, *, permitted, walker=None, isolate_segments=False, on_progress=None):
  from openpilot.starpilot.flm.offroad_control_metadata import read_control_metadata as read_control

  # None until the recording reports a calibration state, including legacy logs.
  state: dict = {'cp': None, 'cp_sha': None, 'context': None, 'calibrated': None}
  windows = {}
  stable_windows = {}
  baseline_tracking = {}
  bookends = {}
  raw_windows = {}
  context_metadata = {}
  observed = {}
  center_sources = {}
  counts = {
    'recorded_lateral_request_rows': 0,
    'active_lateral_request_rows': 0,
    'invalid_lateral_request_rows': 0,
    'recorded_tracking': 0,
    'joined_tracking': 0,
    'missing_join': 0,
    'invalid_control_metadata': 0,
    'original_control_metadata_rows': 0,
    'original_applied_envelopes': 0,
    'controller_fit_refusals': 0,
    'omitted_control_metadata': 0,
    'whole_control_window_refusals': 0,
    'uncalibrated_tracking_rows': 0,
  }
  quality_stops = []

  def metadata_for(control, domain):
    from openpilot.starpilot.flm.route_recording import configuration_values

    return {
      'cp_sha256': state['cp_sha'],
      'controller_mode': control.controller_mode,
      'controller_revision': control.controller_revision,
      'baseline_revision': control.baseline_revision,
      'domain': domain,
      'baseline_values': getattr(control, 'tracking_baseline', ()) or control.baseline_values,
      'vehicle_model_anchor': control.vehicle_model_anchor,
      'route_scope': getattr(control, 'route_configuration_scope', ''),
      'route_revision': getattr(control, 'route_effect_revision', ''),
      'route_values': configuration_values(
        getattr(control, 'route_applied_coordinates', ()), getattr(control, 'route_configured_coordinates', ()), getattr(control, 'replay_inputs', ()),
      ),
    }

  def replay_metadata(control, domain):
    metadata = metadata_for(control, domain)
    if (control.controller_mode == 'sonata' and domain == 'lateral_acceleration' and metadata['route_scope']
        and str(getattr(state['cp'], 'carFingerprint', '')) == 'HYUNDAI_SONATA_HYBRID'):
      # Group by fixed setup. The numerical replay still reads each original
      # frame's effective torque parameters and PID limits and verifies output.
      fixed = sonata_recorded_baseline(control, metadata['baseline_values'])
      if not fixed:
        return None
      metadata['baseline_values'] = fixed
      metadata['sonata_live_torque'] = True
    return metadata

  from openpilot.starpilot.flm.sonata_calibration import PhaseCoverage, delay_at

  coverage = PhaseCoverage()
  shared_views = 0

  def consume(segment, events):
    nonlocal shared_views
    if isolate_segments:
      state['context'] = None  # Partial sections cannot inherit metadata across a missing section.
      state['calibrated'] = None
      state.pop('model_receipt', None)
    baseline_qualified = {}
    # Rows recorded while the camera calibration is not complete (fresh install, recalibrating) come from an
    # uncalibrated driving model: they are never tuning evidence, and windows never span such a gap.
    calibration_gap = 0
    gap_of = {}
    segment_windows = {}
    companions = {}
    # Segment-local physical steering observations. Keep these separate from
    # proposal windows, the evidence bank and every controller qualification.
    steering = {}
    # Which driving model planned each moment (drivingModelData.big: the big model, e.g. Jetlink) and
    # modeld's recorded identity of it (its load receipt, republished every 5 s; the last one carries over
    # from the previous segment). Chatter checks compare only within one recorded model; never a tuning input.
    from openpilot.starpilot.flm.sonata_wheel_review import model_receipt, wheel_jetlink_receipt, wheel_model

    plans = []
    jetlink = []  # Segment-local only, even across complete sections.
    receipts = [state['model_receipt']] if 'model_receipt' in state else []
    sonata = str(getattr(state['cp'], 'carFingerprint', '')) == 'HYUNDAI_SONATA_HYBRID'
    rows = {}
    controls = []
    applied_count = 0
    timeline = []
    phase_rows = []
    # Share equal immutable context strings in one segment. Never retain every
    # frame's identical 64-character hashes for the lifetime of a multi-hour review.
    keys = {}
    point_count = 0
    previous_delay = delay = None
    active = False
    for index, event in enumerate(events):
      if index % 128 == 0 and not permitted():
        raise ValueError('Parked analysis cancelled')
      kind = event.which()
      if kind == 'lateralDelay':
        previous_delay, delay = delay, (int(event.logMonoTime), str(event.lateralDelay.status)) if event.valid else None
      if kind == 'carControl':
        active = bool(event.valid and event.carControl.latActive)
        counts['recorded_lateral_request_rows'] += 1
        counts['active_lateral_request_rows'] += bool(event.carControl.latActive)
        counts['invalid_lateral_request_rows'] += not event.valid
      if kind == 'carParams':
        # Own the actual CP reader independently of this segment's byte buffer.
        cp = event.carParams.as_builder().as_reader()
        actual_cp_sha = car_params_digest(cp)
        if state['cp_sha'] is not None and actual_cp_sha != state['cp_sha']:
          raise ValueError('Original vehicle changed')
        state['cp'] = cp
        state['cp_sha'] = actual_cp_sha
        sonata = str(getattr(cp, 'carFingerprint', '')) == 'HYUNDAI_SONATA_HYBRID'
      elif kind in ('carState', 'carControl', 'carOutput'):
        companions[kind] = event
      elif kind == 'starpilotLateralState':
        timeline.append((int(event.logMonoTime), None))
        phase = None
        if event.valid and event.starpilotLateralState.learningEvidence.version == 1:
          try:
            control = read_control(event)
            state['context'] = (control.controller_mode, control.controller_revision, control.baseline_revision)
            if control.controller_mode == 'sonata':
              state.setdefault('sonata_laws', set()).add(recorded_law(control.controller_revision))
            if active and control.controller_mode == 'sonata':
              torque = event.starpilotLateralState.torqueTuning
              known_delay = delay_at(int(event.logMonoTime), delay, previous_delay if sonata else None)
              if torque.version and known_delay is not None:
                # Keep the count bounded to four states. A mixed drive cannot establish a calibration baseline.
                phase = ('learned' if torque.learned else 'initial') + ('_estimated' if known_delay[1] == 'estimated' else '_initial')
                phases = state.setdefault('steering_calibration', {})
                phases[phase] = phases.get(phase, 0) + 1
                if known_delay[1] not in ('unestimated', 'estimated'):
                  phase = None  # An invalid delay cannot establish a handover.
            controls.append(control)
            timeline[-1] = (int(event.logMonoTime), control)
            counts['original_control_metadata_rows'] += 1
          except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
            counts['invalid_control_metadata'] += 1
        else:
          counts['omitted_control_metadata'] += 1
        phase_rows.append((int(event.logMonoTime), phase))
      elif kind == 'drivingModelData':
        plans.append((int(event.logMonoTime), bool(event.drivingModelData.big) if event.valid else None))
      elif kind == 'logMessage':
        raw, stamp = str(event.logMessage), int(event.logMonoTime)
        if event.valid and (identity := model_receipt(raw)) is not False:
          receipts.append((stamp, identity))
        if sonata and (remote := wheel_jetlink_receipt(raw, stamp, event.valid)) is not False:
          jetlink.append((stamp, remote))
      elif kind == 'starpilotCarState':
        if event.valid and event.starpilotCarState.appliedEvidence.version == 1:
          applied_count += 1
          counts['original_applied_envelopes'] += 1
          # Full delivery projections are validated by the unchanged selected-window native reader, not statistics.
      elif kind == 'autoSteeringLearning' and event.valid:
        reason = str(event.autoSteeringLearning.learning.reason)
        if reason.startswith('route_quality_stop:') and reason not in [r['reason'] for r in quality_stops]:
          if len(quality_stops) >= 8:
            raise ValueError('Route quality marker bound')
          quality_stops.append({'original_ns': int(event.logMonoTime), 'reason': reason})
      elif kind in ('extrinsicsCalibration', 'liveCalibration'):
        try:
          state['calibrated'] = bool(event.valid and str(getattr(event, kind).calStatus) == 'calibrated')
        except (AttributeError, TypeError, ValueError):
          state['calibrated'] = False
      elif kind == 'controlsState':
        counts['recorded_tracking'] += 1
        if state['calibrated'] is False:
          counts['uncalibrated_tracking_rows'] += 1
          calibration_gap += 1
          continue
        if state['cp'] is None:
          counts['missing_join'] += 1
          continue
        subtype = event.controlsState.lateralControlState.which()
        context = state['context']
        if subtype == 'pidState' and state['cp'].lateralTuning.which() == 'pid':
          context = ('native', 'original_revision_unrecorded', 'original_baseline_unrecorded') if context is None else context
        if context is None:
          context = ('original_mode_unrecorded', 'original_revision_unrecorded', 'original_baseline_unrecorded')
        key = hashlib.sha256(repr((state['cp_sha'], subtype, context)).encode()).hexdigest()
        key = keys.setdefault(key, key)
        point = read_point(event, companions, route=route['routeId'], segment=segment, context_key=key)
        if point is None:
          counts['missing_join'] += 1
          continue
        counts['joined_tracking'] += 1
        if sonata and subtype == 'torqueState':
          cs = companions['carState'].carState
          command = companions['carControl'].carControl.actuators
          if not cs.leftBlinker and not cs.rightBlinker:
            steering[point.mono_ns] = (float(cs.steeringAngleDeg), float(command.curvature) * point.speed_mps ** 2)
        groups = rows.setdefault(key, [])
        if not groups or point.mono_ns <= groups[-1][-1].mono_ns or gap_of.get(key, calibration_gap) != calibration_gap:
          groups.append([])
        gap_of[key] = calibration_gap
        groups[-1].append(point)
        point_count += 1
        if point_count > 60000:
          raise ValueError('Original segment tracking bound exceeded')
      if len(controls) > 12000 or applied_count > 12000:
        raise ValueError('Original segment controller input bound exceeded')
    if any(b.control_ns <= a.control_ns for a, b in zip(controls, controls[1:], strict=False)):
      raise ValueError('Original controller metadata order changed')
    if any(b[0] <= a[0] for a, b in zip(timeline, timeline[1:], strict=False)):
      raise ValueError('Original controller envelope order changed')
    if sonata:
      coverage.observe_segment(segment, phase_rows)
      state['sonata_phase_coverage'] = coverage
    times = tuple(header for header, _ in timeline)
    plans.sort(key=lambda plan: plan[0])
    plans = [t for t, _ in plans], [big for _, big in plans]
    receipts.sort(key=lambda receipt: receipt[0])
    jetlink.sort(key=lambda receipt: receipt[0])
    if receipts:
      state['model_receipt'] = receipts[-1]
    receipts = [t for t, _ in receipts], [identity for _, identity in receipts]
    for key, groups in rows.items():
      for points in groups:
        raw = whole_windows(tuple(points))
        raw_windows.setdefault(key, []).extend(raw)
        from openpilot.starpilot.flm.offroad_observed import observed_sources, sonata_center_sources

        observed.setdefault(key, []).extend(observed_sources(raw, timeline, metadata_for))
        if raw and str(getattr(state['cp'], 'carFingerprint', '')) == 'HYUNDAI_SONATA_HYBRID':
          center_sources.update(sonata_center_sources(raw, timeline, metadata_for))
        for metadata, window, stamps in baseline_windows(tuple(points), timeline, metadata_for):
          context = hashlib.sha256(repr(metadata).encode()).hexdigest()
          context_metadata[context] = metadata
          baseline_tracking.setdefault(context, []).append(window)
          baseline_qualified.setdefault(context, []).extend(baseline_control_windows(window, timeline, metadata_for, metadata))
          bookends[window.identity] = stamps
        # Apply override buffers to ALL original rows before metadata eligibility
        # can remove any override. Match closest original metadata, never closest
        # passing metadata, and never interpolate missing controller ticks.
        selected = {}
        run_context = None
        spans = []
        eligible = {p.mono_ns for p in eligible_points(tuple(points))}
        if steering and points[0].domain == 'lateral_acceleration':
          from openpilot.starpilot.flm.sonata_chatter import add_counts

          add_counts(counts, points, eligible, steering, spans=spans)
          spans = [(*span, wheel_model(plans, receipts, jetlink, *span[:2])) for span in spans]
        for point in points:
          if point.mono_ns not in eligible:
            run_context = None
            continue
          at = bisect_left(times, point.mono_ns)
          candidates = tuple(i for i in (at - 1, at) if 0 <= i < len(timeline))
          nearest = min(candidates, key=lambda i: abs(times[i] - point.mono_ns)) if candidates else None
          control = None if nearest is None else timeline[nearest][1]
          okay = _control_reconstructible(control, point.mono_ns)
          if not okay:
            counts['controller_fit_refusals'] += 1
            run_context = None
            continue
          # Exact original recorded scope/actual native baseline, not a rebound
          # live identity. Old routes without new metadata retain their old key.
          metadata = replay_metadata(control, point.domain)
          if metadata is None:
            counts['controller_fit_refusals'] += 1
            run_context = None
            continue
          comparison = dict(metadata)
          comparison.pop('route_values')
          comparison.pop('route_revision')
          context = hashlib.sha256(repr(metadata).encode()).hexdigest()
          comparison_key = hashlib.sha256(repr(comparison).encode()).hexdigest()
          comparison_key = keys.setdefault(comparison_key, comparison_key)
          context_metadata[context] = metadata
          if run_context != context:
            selected.setdefault(context, []).append([])
          selected[context][-1].append(replace(point, context_key=comparison_key))
          run_context = context
        for context, runs in selected.items():
          metadata = context_metadata[context]
          for qualified in runs:
            # The displayed counts can include unknown tunes. Only retain original
            # spans covered in full by one reconstructed Sonata configuration.
            if spans and metadata.get('sonata_live_torque'):
              for span in spans:
                first, last = span[:2]
                if (qualified[0].mono_ns <= first and last <= qualified[-1].mono_ns
                    and _continuous_span(first, last, 'lateral_acceleration', timeline, replay_metadata, metadata)):
                  review = state.setdefault('wheel_review', {})
                  review.setdefault(context, {'metadata': metadata, 'rows': []})['rows'].append((segment, *span))
            for duration, destination in ((2_000_000_000, segment_windows), (6_000_000_000, stable_windows)):
              for window in whole_windows(tuple(qualified), duration_ns=duration):
                if continuous_control_window(window, timeline, replay_metadata, context_metadata[context]):
                  destination.setdefault(context, []).append(window)
                else:
                  counts['whole_control_window_refusals'] += 1

    # Prefer checks on the observed baseline grid where the two grids overlap.
    # Keep disjoint continuous windows, including in segments without a six-second baseline.
    for context in baseline_qualified.keys() | segment_windows.keys():
      baseline = baseline_qualified.get(context, ())
      standalone = [
        window for window in segment_windows.get(context, ())
        if all(window.points[-1].mono_ns < child.points[0].mono_ns or child.points[-1].mono_ns < window.points[0].mono_ns
               for child in baseline)
      ]
      windows.setdefault(context, []).extend(sorted([*baseline, *standalone], key=lambda w: w.points[0].mono_ns))
    long_hybrid = _long_hybrid(state['cp'], route, baseline_tracking)
    shared_views = _window_credit(state['cp'], windows, stable_windows, baseline_tracking, raw_windows, previous=shared_views,
                                  long_hybrid=long_hybrid)
    if long_hybrid:
      from openpilot.starpilot.flm.offroad_evidence import compact_segment
      compact_segment(segment, windows, stable_windows, raw_windows)

  progress = {'on_progress': on_progress} if on_progress is not None else {}
  receipt = (walk_completed_route if walker is None else walker)(root, route, permitted=permitted, consume=consume, **progress)
  counts['original_segments_reviewed'] = len(getattr(receipt, 'decoded_segments', receipt.segments))
  counts['original_segments_available'] = len(receipt.segments)
  return RecordedInputs(receipt, state, windows, stable_windows, baseline_tracking, bookends, raw_windows, context_metadata, counts,
                        quality_stops, observed, center_sources)


def collect_latest_steering_inputs(params, root, *, permitted, selected_route=None, on_progress=None):
  route = latest_route(params, root, permitted=permitted) if selected_route is None else selected_route
  import time
  from openpilot.starpilot.flm.offroad_route import MAX_ANALYSIS_SECONDS, LOCAL_ID

  started = time.monotonic()

  def allowed():
    return permitted() and time.monotonic() - started <= MAX_ANALYSIS_SECONDS

  progress = {'on_progress': on_progress} if on_progress is not None else {}
  collected = collect_route_inputs(root, route, permitted=allowed, **progress)
  current_cp = collected.receipt.cp_sha256
  skipped = 0

  def inactive(inputs):
    c = inputs.counts
    return (
      c['recorded_lateral_request_rows'] >= 40 and c['active_lateral_request_rows'] == 0 and c['invalid_lateral_request_rows'] == 0 and not inputs.quality_stops
    )

  if selected_route is None and inactive(collected) and LOCAL_ID.fullmatch(route['routeId']):
    from openpilot.starpilot.flm.offroad_route import route_inventory

    snapshot = route_inventory(root)
    counter = int(route['routeId'].split('--')[0], 16)
    candidates = []
    for candidate in snapshot['routes']:
      if LOCAL_ID.fullmatch(candidate['routeId']):
        distance = (counter - int(candidate['routeId'].split('--')[0], 16)) % 2**32
        if 1 <= distance <= 3 and candidate['segments'] and all(s['files']['rlog'] for s in candidate['segments']):
          candidates.append((distance, candidate['routeId'], candidate))
    for _, _, candidate in sorted(candidates):
      from openpilot.starpilot.flm.offroad_route import RouteInputError

      try:
        earlier = collect_route_inputs(root, candidate, permitted=allowed, **progress)
      except RouteInputError as error:
        import logging

        logging.getLogger(__name__).warning('Skipping earlier steering drive %s: %s', candidate['routeId'], error)
        continue
      if earlier.receipt.cp_sha256 != current_cp:
        continue
      skipped += 1
      if not inactive(earlier):
        route, collected = candidate, earlier
        collected.counts['inactive_recordings_skipped'] = skipped
        break
  return route, collected


def analyze_latest(params, root, previous, *, permitted, selected_route=None, evidence_bank=None, history_identity=None, on_progress=None,
                   on_inputs=None, refresh_inputs=None, fresh_history_after=None):
  permitted = route_permission(permitted)
  progress = {'on_progress': on_progress} if on_progress is not None else {}
  if refresh_inputs is not None:
    from openpilot.starpilot.flm.offroad_route import verify_completed_source, _reading_progress

    if selected_route is None:
      raise ValueError('Selected original route required for evidence refresh')
    route, collected = selected_route, refresh_inputs
    sections = len(collected.receipt.segments)
    _reading_progress(on_progress, 'verifying', sections, sections)
    verify_completed_source(root, route, receipt=collected.receipt, permitted=permitted)
  elif selected_route is None:
    route, collected = collect_latest_steering_inputs(params, root, permitted=permitted, **progress)
  else:
    route, collected = collect_latest_steering_inputs(params, root, permitted=permitted, selected_route=selected_route, **progress)
  if on_inputs is not None:
    on_inputs(collected)
  if on_progress is not None:
    from openpilot.starpilot.flm.offroad_route import _reading_progress
    _reading_progress(on_progress, 'checking', len(collected.receipt.segments), len(collected.receipt.segments))
  single = assess_recording(route, collected, previous, permitted=permitted)
  if evidence_bank is None:
    return single
  if not callable(history_identity):
    raise ValueError('Current source/settings history identity required')
  from openpilot.starpilot.flm.offroad_history import combine

  identity = history_identity(collected.state['cp'])
  if identity is None:
    return replace(single, counts=dict(single.counts, history_skipped_vehicle_identity=1))
  from openpilot.starpilot.flm.sonata_calibration import HYBRID
  from openpilot.starpilot.flm.offroad_findings import calibration_phase

  if str(getattr(single.cp, 'carFingerprint', '')) == HYBRID:
    # Old history does not bind calibration. Split drives keep only their
    # own exact native windows. Independent, same-phase drive votes remain.
    phase = calibration_phase(single.steering_calibration)
    if phase is None or single.full_calibration_drive is not None:
      return single
    identity = hashlib.sha256(repr(('sonata_calibration_v1', identity, phase)).encode()).hexdigest()
  skips = []
  try:
    history = evidence_bank.retain(collected, route, identity, permitted=permitted)
  except RouteInputCancelled:
    raise
  except (ValueError, OSError, KeyError, TypeError, IndexError) as error:
    if not permitted():
      raise
    # Unreadable derived history provides no evidence. The independently
    # complete current recording can still be analyzed without that cache.
    return replace(single, counts=dict(single.counts, history_skipped_cache_error=1), route_skips=(('Stored steering history', str(error)[:160]),))
  if fresh_history_after is not None:
    from openpilot.starpilot.flm.review_settings import review_evidence_start

    cutoff = fresh_history_after()
    if cutoff and review_evidence_start({'route': asdict(collected.receipt)}) > cutoff:
      history = [row for row in history if review_evidence_start({'route': row['receipt']}) > cutoff]
  pooled, sources, order = combine(collected, route, history, root=root, permitted=permitted, on_skip=lambda name, reason: skips.append((name, reason)))
  if skips:
    try:
      evidence_bank.exclude(tuple(name for name, _ in skips), permitted=permitted)
    except RouteInputCancelled:
      raise
    except (ValueError, OSError, KeyError, TypeError) as error:
      if not permitted():
        raise
      skips.append(('Stored steering history', str(error)[:160]))
  result = _assess_inputs(route, pooled, previous, permitted=permitted, sources=sources, route_order=order)
  # The pooled assessment includes the current drive even when it was not retained.
  counts = dict(result.counts, history_current_windows=0)
  if collected.quality_stops:
    counts['history_skipped_quality_stop'] = 1
  elif not any(rows for group in (collected.windows, collected.stable_windows, collected.baseline_tracking) for rows in group.values()):
    counts['history_skipped_no_windows'] = 1
  else:
    current = next((row for row in history if row['receipt']['route_id'] == collected.receipt.route_id), None)
    if current is None:
      counts['history_skipped_capacity'] = 1
    else:
      counts['history_current_windows'] = len(current['windows'])
  return replace(result, counts=counts, single_drive=single, recorded_tracking=single.recorded_tracking, route_skips=tuple(skips))


def assess_recording(route, collected, previous, *, permitted):
  from openpilot.starpilot.flm.sonata_calibration import separate_calibration

  settled = separate_calibration(collected)
  if settled is None:
    return _assess_inputs(route, collected, previous, permitted=permitted)
  if not permitted():
    raise RouteInputCancelled('Parked authority lost before calibration assessment')
  prior = previous(collected.state['cp']) if callable(previous) else previous
  whole = _assess_inputs(route, collected, prior, permitted=permitted)
  selected = _assess_inputs(route, settled, prior, permitted=permitted)
  # Never label a short tail as a new baseline. Existing independent
  # training and validation requirements must hold within this phase.
  if not any(group['original_metadata'].get('controller_mode') == 'sonata'
             and group['original_metadata'].get('domain') == 'lateral_acceleration'
             and all(3 <= len(roles.get(role, {}).get('windows', ())) <= 12
                     for roles in (c, c.get('qualification_roles', c)) for role in ('training', 'heldout'))
             for group in selected.groups for c in group['cohorts']):
    return whole
  return replace(selected, full_calibration_drive=whole)


def _recorded_values(metadata):
  pairs = metadata['route_values']
  if not pairs:
    return dict.fromkeys(ROUTE_NAMES, 0.0) if not metadata['route_revision'] else None
  if not current_revision(metadata['route_revision']) or tuple(n for n, _ in pairs) != ROUTE_NAMES:
    return None
  return dict(pairs)


def _assess_inputs(route, collected, previous, *, permitted, sources=None, route_order=None):
  sources = {} if sources is None else sources
  comparisons = {}
  if len(sources) > 1:
    from openpilot.starpilot.flm.offroad_history import statistical_inputs

    collected, comparisons, _ = statistical_inputs(collected)
  receipt, state = collected.receipt, collected.state
  if type(receipt) not in (RouteReceipt, SelectedSourceReceipt, PartialRouteReceipt):
    raise ValueError('An original whole-drive or explicit input-selected receipt is required')
  windows, stable_windows, baseline_tracking = collected.windows, collected.stable_windows, collected.baseline_tracking
  bookends, raw_windows, context_metadata = collected.bookends, collected.raw_windows, collected.context_metadata
  counts, quality_stops = collected.counts, collected.quality_stops
  if sources:
    driven = {w.points[0].route for kind in (windows, stable_windows, baseline_tracking) for rows in kind.values() for w in rows}
    counts = dict(counts, evidence_drives=len(driven), evidence_windows=sum(map(len, windows.values())))
  if not permitted():
    raise RouteInputCancelled('Parked authority lost after analysis')
  from openpilot.starpilot.flm.offroad_baseline_windows import stable_proposal_windows, tracking_proposal_windows

  proposal_windows, proposal_grades = tracking_proposal_windows(windows, baseline_tracking)
  stable_windows, stable_grades = stable_proposal_windows(stable_windows, baseline_tracking)
  long_hybrid = len(sources) <= 1 and _long_hybrid(state['cp'], route, baseline_tracking)
  _window_credit(state['cp'], proposal_windows, stable_windows, baseline_tracking, raw_windows, proposal=True, long_hybrid=long_hybrid)
  counts['qualified_whole_windows'] = sum(map(len, windows.values()))
  counts['proposal_tracking_whole_windows'] = sum(map(len, proposal_windows.values()))
  if callable(previous):
    previous(state['cp'])
  reports = []
  for key, values in sorted(proposal_windows.items()):
    if not values:
      continue
    recorded = _recorded_values(context_metadata[key])
    if recorded is None:
      continue
    prior_values = {name: recorded[name] for name in AMPLITUDE_NAMES}
    report = analyze(tuple(values), prior_values, permitted=permitted, route_order=route_order, comparison=comparisons.get(key),
                     long_hybrid=long_hybrid)
    if key in proposal_grades:
      report['tracking_source_grade'] = proposal_grades[key]
      _separate_qualification(report, windows.get(key, ()), route_order=route_order, role_windows=values)
    selected_ids = {wid for cohort_row in report['cohorts'] for role in ('training', 'heldout') for wid in cohort_row.get(role, {}).get('windows', ())}
    report.update(
      original_context_sha256=key,
      original_metadata=context_metadata[key],
      selected_original_windows=[
        {
          'identity': w.identity,
          'route': w.points[0].route,
          'segment': w.points[0].segment,
          'start_ns': w.points[0].mono_ns,
          'end_ns': w.points[-1].mono_ns,
          'metrics': tracking_metrics(w.points),
          'demand': window_demand(w),
        }
        for w in values
        if w.identity in selected_ids
      ],
    )
    observed_rows, center_runs = observed_selection(values)
    report['observed_original_windows'] = [
      {
        'identity': w.identity, 'route': w.points[0].route, 'cohort': condition,
        'segment': w.points[0].segment, 'start_ns': w.points[0].mono_ns, 'end_ns': w.points[-1].mono_ns,
        **({'center_run': True} if run_only else {}),
      }
      for condition, w, run_only in observed_rows
    ]
    if center_runs:
      report['observed_center_runs'] = [[w.identity for w in run] for run in center_runs]
    if key in comparisons:
      from openpilot.starpilot.flm.offroad_history import bind_original_contexts

      bind_original_contexts(report, [*values, *windows.get(key, ())], comparisons[key])
    reports.append(report)
  reports = tuple(reports)
  stable = []

  def gross_reference(window):
    # Choose by INPUT only. No error or outcome selects a two-second child.
    target = cohort(window)
    for child in whole_windows(window.points):
      if cohort(child) == target:
        return {
          'identity': child.identity,
          'route': child.points[0].route,
          'parent_identity': window.identity,
          'segment': child.points[0].segment,
          'start_ns': child.points[0].mono_ns,
          'end_ns': child.points[-1].mono_ns,
          'metrics': tracking_metrics(child.points),
          'demand': window_demand(child),
        }
    return None

  stable_count = 0
  for key, values in sorted(stable_windows.items()):
    if not permitted():
      raise RouteInputCancelled('Parked analysis cancelled')
    grade = stable_grades.get(key, 'continuous_original_control_metadata')
    references = {w.identity: gross_reference(w) for w in values}
    if grade != 'bookended_zero_route_tracking':
      # Freeze input-only eligibility before partitioning. A trial needs a
      # comparable two-second revocation reference for every selected parent.
      values = [w for w in values if references[w.identity] is not None]
    if not values:
      continue
    stable_count += len(values)
    report = analyze_stable_windows(tuple(values), permitted=permitted, route_order=route_order, comparison=comparisons.get(key))
    report['tracking_source_grade'] = grade
    if grade == 'bookended_zero_route_tracking':
      _separate_qualification(report, windows.get(key, ()), proposal_windows=values, route_order=route_order)
    selected = {wid for c in report['cohorts'] for role in ('training', 'heldout') for wid in c.get(role, {}).get('windows', ())}
    report.update(
      original_context_sha256=key,
      original_metadata=context_metadata[key],
      selected_original_windows=[
        {
          'identity': w.identity,
          'route': w.points[0].route,
          'segment': w.points[0].segment,
          'start_ns': w.points[0].mono_ns,
          'end_ns': w.points[-1].mono_ns,
          'metrics': tracking_metrics(w.points),
          'demand': window_demand(w),
          'gross_reference': references[w.identity],
          'categorical_bookends_original_ns': bookends.get(w.identity, ()),
        }
        for w in values
        if w.identity in selected
      ],
    )
    if key in comparisons:
      from openpilot.starpilot.flm.offroad_history import bind_original_contexts

      bind_original_contexts(report, [*values, *windows.get(key, ())], comparisons[key])
    stable.append(report)
  counts['stable_qualified_whole_windows'] = stable_count
  diagnostic = []
  from openpilot.starpilot.flm.offroad_observed import merge_sources

  for key, values in sorted(raw_windows.items()):
    if not values:
      continue
    # Without a controller envelope these spans can only describe observed response.
    runs = ()
    center_setup = {}
    if (str(getattr(state['cp'], 'carFingerprint', '')) == 'HYUNDAI_SONATA_HYBRID' and values[0].domain == 'lateral_acceleration'
        and not counts.get('invalid_control_metadata')
        and counts.get('omitted_control_metadata') and not quality_stops):
      if not counts.get('original_control_metadata_rows'):
        runs = observed_center_runs(values)
      else:
        # A changing live torque baseline can prevent even one fixed-baseline
        # 2 s window. Only use this route's own verified, single-setup straights.
        available = unobserved_center_windows(values, collected.center_sources, reports, collected.observed_sources.get(key, ()))
        if available:
          setup = collected.center_sources[available[0].identity]
          if all(collected.center_sources[w.identity] == setup for w in available):
            runs = observed_center_runs(available)
            center_setup = {'tracking_center_scope': setup['route_scope'], 'tracking_center_values': setup['route_values']}
    observed = merge_sources(collected.observed_sources.get(key, ()))
    # An existing adjustment needs coverage at its recorded baseline.
    # Unknown coordinates can still offer a first adjustment from the default.
    covered = {window['identity'] for source in observed for window in source['windows']}
    baselines = {}
    if observed and covered == {window.identity for window in values}:
      baselines = {name: value for name, value in observed[0]['coordinate_baselines'].items()
                   if all(source['coordinate_baselines'].get(name) == value for source in observed[1:])}
    diagnostic.append(
      {
        'original_tracking_context_sha256': key,
        **(center_setup if runs else {}),
        **({'tracking_center_runs': [
          [{'identity': w.identity, 'route': w.points[0].route, 'segment': w.points[0].segment,
            'start_ns': w.points[0].mono_ns, 'end_ns': w.points[-1].mono_ns} for w in run] for run in runs
        ]} if runs else {}),
        **analyze(tuple(values), {name: baselines.get(name, 0.0) for name in AMPLITUDE_NAMES}, permitted=permitted, long_hybrid=long_hybrid),
        'diagnostic_baselines': baselines,
        **({'sonata_laws': sorted(state['sonata_laws'])} if 'sonata_laws' in state else {}),
        'qualification': 'recorded_tracking_only_not_controller_or_native_qualification',
        'automatic_application_allowed': False,
        'observed_sources': observed,
      }
    )
  counts['diagnostic_whole_windows'] = sum(map(len, raw_windows.values()))
  return CompletedAssessment(
    receipt, reports, counts, state['cp'], (), route, tuple(quality_stops), tuple(diagnostic), tuple(stable),
    _recorded_tracking(proposal_windows, raw_windows) or _recorded_tracking(raw_windows, raw_windows), sources,
    steering_calibration=state.get('steering_calibration'),
    wheel_review=tuple(state.get('wheel_review', {}).values()),
  )

