"""Trace planner FCW reads to Sonata Hybrid SCC12 sends in one existing local rlog.

All times are monotonic ns. Returned CAN frames do not measure vehicle response.
An alert can outlast the plan, and a planner flag need not produce a UI alert.
"""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import struct

SERVICES = frozenset(('carParams', 'longitudinalPlan', 'controlsState', 'starpilotLateralState', 'carControl',
                      'carState', 'starpilotCarState', 'carOutput', 'sendcan', 'can', 'selfdriveState'))
PEDAL_SERVICES = SERVICES | {'starpilotLongitudinalPlan'}
FUSION_SERVICES = PEDAL_SERVICES | {'radarState', 'modelV2'}
ECHO_NS = 60_000_000
MAX_LINK_NS = 150_000_000


def _services(pedals, fusion, stops):
  if fusion or stops:
    return FUSION_SERVICES
  return PEDAL_SERVICES if pedals else SERVICES


def _unique(table, key):
  group = table.get(key, ())
  return group[0] if len(group) == 1 and group[0].valid else None


def _index(events, services):
  records = defaultdict(lambda: defaultdict(list))
  sent, seen = defaultdict(list), defaultdict(list)
  for event in events:
    name, stamp = event.which(), event.logMonoTime
    if name == 'can':
      for pkt in event.can:
        if pkt.address == 0x421 and pkt.src in (128, 192):
          seen[bytes(pkt.dat)].append((stamp, pkt.src, event.valid))
      continue
    if name not in services:
      continue
    records[name][stamp].append(event)
    if name == 'sendcan':
      for pkt in event.sendcan:
        if pkt.address == 0x421 and pkt.src == 0:
          sent[bytes(pkt.dat)].append(stamp)
    elif name == 'starpilotLongitudinalPlan':
      records['sourcePlans'][event.starpilotLongitudinalPlan.sourcePlanMonoTime].append(event)
    elif name == 'controlsState':
      records['reads'][event.controlsState.longitudinalPlanMonoTime].append(stamp)
    elif name == 'starpilotLateralState':
      trace = event.starpilotLateralState.sonataSteering
      records['trace'][trace.controlsStateMonoTime].append(event)
      records['command'][trace.carControlMonoTime].append(event)
    elif name == 'starpilotCarState':
      applied = event.starpilotCarState.appliedEvidence
      records['applications'][applied.controlMonoTime].append(applied.appliedMonoTime)
      records['apply'][applied.appliedMonoTime].append(event)
  for table in (sent, seen):
    for values in table.values():
      values.sort()
  return records, sent, seen


def _bus(data, t, sent, seen, row):
  if len(data) != 8 or sum((b & 15) + (b >> 4) for b in data) % 16:
    return 'badScc12'
  bits = int.from_bytes(data, 'little')
  value = ((bits >> 37) & 2047) - 1023
  raw = ((bits >> 24) & 2047) - 1023
  row.update(value=value / 100, raw=raw / 100, mode=(bits >> 13) & 3, stopReq=bool(bits & (1 << 15)))
  if raw != value:
    return 'differentRequests'
  if abs(row['outputAccel'] - row['value']) > .005001:
    return 'outputConflict'
  matches = seen.get(data, ())
  lo, hi = bisect_left(matches, (t,)), bisect_left(matches, (t + ECHO_NS + 1,))
  if hi == lo:
    return 'missingEcho'
  echo, bus, valid = matches[lo]
  sends = sent[data]
  if hi != lo + 1 or bisect_right(sends, echo) - bisect_left(sends, echo - ECHO_NS) != 1:
    return 'ambiguousEcho'
  if not valid or echo <= t:
    return 'invalidEcho'
  row['echo'] = echo
  return 'returned' if bus == 128 else 'rejected'


def _application(index, tick, row, *, pedal_check=False):
  records, sent, seen = index
  event = _unique(records['apply'], tick)
  if not event or _unique(records['starpilotCarState'], event.logMonoTime) is not event:
    return 'missingOrDuplicateApplication'
  applied = event.starpilotCarState.appliedEvidence
  pub = event.starpilotCarState.feedbackPublication
  # Early V1 logs sometimes lack the outer state stamp. The pedal audit
  # requires both inner owner records to name the same exact carState,
  # command and application. Never infer a missing timestamp from proximity.
  source = event.starpilotCarState.sourceCarStateMonoTime
  legacy = pedal_check and pub.version == 1
  earliest_state = row['control'] if pedal_check else row['controlState']
  if not (applied.version == 1 and applied.valid and applied.controlMonoTime == row['control'] and
          (pub.version == 2 or legacy) and pub.outputKnown and pub.outputValid and pub.outputControlMonoTime == row['control'] and
          pub.sourceCarStateMonoTime == applied.sourceStateMonoTime and pub.outputApplyMonoTime == tick and
          row['control'] <= tick < pub.publicationMonoTime <= event.logMonoTime and
          (source == event.logMonoTime or (legacy and source == 0)) and
          0 < earliest_state <= applied.sourceStateMonoTime <= tick and
          event.logMonoTime - min(applied.sourceStateMonoTime, row['control']) <= MAX_LINK_NS):
    return 'invalidApplication'
  if pedal_check and not (0 < applied.carrierFrame == pub.outputCarrierSequence and
                          tick <= applied.carrierObservedMonoTime == pub.carrierObservedMonoTime <= pub.publicationMonoTime):
    return 'inconsistentCarrier'
  current = _unique(records['carState'], applied.sourceStateMonoTime)
  output = _unique(records['carOutput'], pub.publicationMonoTime)
  dispatch = _unique(records['sendcan'], tick)
  if not (current and current.carState.canValid and not current.carState.canTimeout and output and dispatch):
    return 'missingOrInvalidStateOutputOrSend'
  out = output.carOutput.actuatorsOutput.accel
  if not math.isfinite(out):
    return 'invalidOutput'
  row.update(applyState=applied.sourceStateMonoTime, output=pub.publicationMonoTime, outputAccel=out,
             gas=current.carState.gasPressed, brake=current.carState.brakePressed,
             applyPedal=current.carState.gasPressed or current.carState.brakePressed)
  packets = [bytes(p.dat) for p in dispatch.sendcan if p.address == 0x421 and p.src == 0]
  if not packets:
    return 'noScc12'
  if len(packets) != 1:
    return 'duplicateScc12'
  return _bus(packets[0], tick, sent, seen, row)


def _control(records, read, row):
  trace = _unique(records['trace'], read)
  if not trace or _unique(records['starpilotLateralState'], trace.logMonoTime) is not trace:
    return 'missingOrDuplicateTrace'
  a = trace.starpilotLateralState.sonataSteering
  stamp = a.carControlMonoTime
  cc = _unique(records['carControl'], stamp)
  state = _unique(records['carState'], a.carStateMonoTime)
  if not (a.version == 1 and a.steeringDetailVersion == 1 and a.longitudinalPlanMonoTime == row['plan'] and
          _unique(records['command'], stamp) is trace and 0 < a.carStateMonoTime <= read <= stamp <= trace.logMonoTime <= stamp + MAX_LINK_NS and
          stamp - min(a.carStateMonoTime, row['plan']) <= MAX_LINK_NS and cc and state):
    return 'unverifiedControl'
  car, command = state.carState, cc.carControl
  if not car.canValid or car.canTimeout or not math.isfinite(command.actuators.accel):
    return 'invalidControl'
  row.update(control=stamp, controlState=a.carStateMonoTime, command=command.actuators.accel,
             active=bool(command.enabled and command.longActive and not command.cruiseControl.override),
             pedal=bool(car.gasPressed or car.brakePressed))
  return 'matched'


def _gas_handoff(records, row):
  """Compare the exact plan inputs with the later controls and Card samples."""
  trace = _unique(records['command'], row['control'])
  if not trace:
    return 'unverifiedControl'
  a = trace.starpilotLateralState.sonataSteering
  read, stamp = a.controlsStateMonoTime, a.longitudinalPlanMonoTime
  state = _unique(records['controlsState'], read)
  if not (state and 0 < stamp == state.controlsState.longitudinalPlanMonoTime <= read <= stamp + MAX_LINK_NS):
    return 'unverifiedRead'
  row.update(plan=stamp, read=read)
  if _control(records, read, row) != 'matched':
    return 'unverifiedControl'
  if row['pedal'] or not row['active'] or str(state.controlsState.longControlState) != 'pid':
    return 'otherControl'

  event = _unique(records['longitudinalPlan'], stamp)
  companion = _unique(records['starpilotLongitudinalPlan'], stamp)
  if not event or not companion or _unique(records['sourcePlans'], stamp) is not companion:
    return 'unverifiedPlan'
  plan, sp = event.longitudinalPlan, companion.starpilotLongitudinalPlan
  source = sp.sonataApproach
  car = _unique(records['carState'], source.carStateMonoTime)
  command = _unique(records['carControl'], source.carControlMonoTime)
  controls = _unique(records['controlsState'], source.controlsStateMonoTime)
  clocks = (source.carStateMonoTime, source.carControlMonoTime, source.controlsStateMonoTime, sp.modelMonoTime)
  if not (sp.version == source.version == 1 and sp.modelMonoTime == plan.modelMonoTime and math.isfinite(plan.aTarget) and
          0 < sp.driveStartMonoTime < min(clocks) and max(clocks) <= source.sampleMonoTime <= stamp and
          source.sampleMonoTime < row['controlState'] and row['send'] - min(clocks) <= MAX_LINK_NS and
          car and command and controls and car.carState.canValid and not car.carState.canTimeout):
    return 'unverifiedSource'
  cs, cc = car.carState, command.carControl
  if not (cs.gasPressed and not cs.brakePressed and not cc.longActive and str(controls.controlsState.longControlState) == 'off'):
    return 'otherSource'
  row.update(planState=source.carStateMonoTime, planControl=source.carControlMonoTime, planControlsState=source.controlsStateMonoTime,
             planSample=source.sampleMonoTime, planEnabled=cc.enabled, planOverride=cc.cruiseControl.override,
             target=plan.aTarget, shouldStop=plan.shouldStop, fcw=plan.fcw)
  return 'matched'


def _pedal_trace(index, include_rows):
  """Check every send against the pedal sample used by Card, even without a warning.

  A separate handoff count checks the earlier plan and control inputs for active
  mode 1 packets. Main counts cover the encoded packets in all modes, including
  inactive and override. No inference about physical actuation is made.
  """
  records, sent, _ = index
  counts, rows = Counter(sendTimes=0), []
  handoffs, samples = Counter(candidates=0), []
  for tick in sorted({t for stamps in sent.values() for t in stamps}):
    counts['sendTimes'] += 1
    event = _unique(records['apply'], tick)
    if not event:
      counts['missingOrDuplicateApplication'] += 1
      continue
    control = event.starpilotCarState.appliedEvidence.controlMonoTime
    command = _unique(records['carControl'], control)
    if not command or not 0 < control <= tick or not math.isfinite(command.carControl.actuators.accel):
      counts['unverifiedControl'] += 1
      continue
    row = {'control': control, 'send': tick, 'command': command.carControl.actuators.accel}
    cc = command.carControl
    row.update(enabled=cc.enabled, longActive=cc.longActive, override=cc.cruiseControl.override,
               feedbackVersion=event.starpilotCarState.feedbackPublication.version)
    status = _application(index, tick, row, pedal_check=True)
    if status not in ('returned', 'rejected'):
      counts[status] += 1
      continue
    kind = 'positive' if row['value'] > 0 else 'negative' if row['value'] < 0 else 'zero'
    if row['applyPedal']:
      counts[kind + status.capitalize()] += 1
      if include_rows:
        rows.append(dict(row, status=status))
      continue
    counts['pedalClear'] += 1
    if row['mode'] == 1 and cc.enabled and cc.longActive and not cc.cruiseControl.override:
      handoffs['candidates'] += 1
      link = _gas_handoff(records, row)
      if link != 'matched':
        handoffs[link] += 1
      else:
        handoffs[kind + status.capitalize()] += 1
        if include_rows:
          samples.append(dict(row, status=status))
  result = {'counts': dict(counts), 'gasHandoff': {'counts': dict(handoffs)}}
  if include_rows:
    result['rows'] = rows
    result['gasHandoff']['rows'] = samples
  return result


def _fusion(records, stamp, plan):
  """Compare the primary estimates in the exact model frame named by radarState."""
  from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
  from openpilot.starpilot.longitudinal.sonata_radar import at_distance

  companion = _unique(records['starpilotLongitudinalPlan'], stamp)
  if not companion or _unique(records['sourcePlans'], stamp) is not companion:
    return {'status': 'missingOrDuplicateSource'}
  sp = companion.starpilotLongitudinalPlan
  a = sp.sonataApproach
  radar_ns = a.radarStateMonoTime
  model_ns = plan.modelMonoTime
  if not (sp.version == a.version == 1 and sp.modelMonoTime == model_ns and
          plan.deprecated.radarStateMonoTime == radar_ns and
          0 < sp.driveStartMonoTime < model_ns <= a.sampleMonoTime <= stamp and
          sp.driveStartMonoTime < radar_ns <= a.sampleMonoTime and _unique(records['modelV2'], model_ns)):
    return {'status': 'invalidSource'}
  event = _unique(records['radarState'], radar_ns)
  if not event or any(event.radarState.radarErrors.to_dict().values()):
    return {'status': 'unverifiedRadar'}
  radar = event.radarState
  paired_ns = radar.mdMonoTime
  model = _unique(records['modelV2'], paired_ns)
  if not (model and sp.driveStartMonoTime < paired_ns <= min(radar_ns, model_ns) and stamp - paired_ns <= MAX_LINK_NS):
    return {'status': 'unverifiedFusionModel'}
  lead = radar.leadOne
  if not (plan.hasLead and lead.present and lead.radar and lead.radarTrackId >= 0):
    return {'status': 'noRadarPrimary'}
  md = model.modelV2
  # radard only evaluates the primary lead when both model slots are present.
  if not (len(md.leadsV3) > 1 and len(md.leadsV3[0].x) and len(md.leadsV3[0].y)):
    return {'status': 'noCameraPrimary'}
  camera = md.leadsV3[0]
  distance = camera.x[0] - RADAR_TO_CAMERA
  offset = lead.yRel + at_distance(md.position, lead.dRel + RADAR_TO_CAMERA)
  if not (lead.dRel > 0 and distance > 0 and 0 <= camera.prob <= 1 and 0 <= lead.modelProb <= 1 and
          all(map(math.isfinite, (lead.dRel, distance, offset, camera.y[0])))):
    return {'status': 'invalidGeometry'}
  return {'status': 'paired', 'radar': radar_ns, 'planModel': model_ns, 'fusionModel': paired_ns,
          'fusionModelAgeMs': (stamp - paired_ns) / 1e6, 'dRel': lead.dRel, 'yRel': lead.yRel, 'pathOffset': offset,
          'cameraDRel': distance, 'cameraYRel': -camera.y[0], 'cameraProb': camera.prob, 'rangeDelta': distance - lead.dRel}


def _stop_sample(records, stamp):
  """Use the planner's sampled state, never the nearest car or model message."""
  from openpilot.starpilot.conditional_mode.projection import _horizon

  event = _unique(records['longitudinalPlan'], stamp)
  companion = _unique(records['starpilotLongitudinalPlan'], stamp)
  if not event or not companion or _unique(records['sourcePlans'], stamp) is not companion:
    return 'unverifiedPlan', None
  plan, sp = event.longitudinalPlan, companion.starpilotLongitudinalPlan
  a, episode, drive = sp.sonataApproach, sp.forceStopEpisodeMonoTime, sp.driveStartMonoTime
  if not (sp.version == 1 and 0 < drive < sp.modelMonoTime == plan.modelMonoTime <= stamp):
    return 'unverifiedPlan', None
  if not episode:
    return 'noEpisode', None
  model = _unique(records['modelV2'], sp.modelMonoTime)
  state = _unique(records['carState'], a.carStateMonoTime)
  control = _unique(records['carControl'], a.carControlMonoTime)
  clocks = (sp.modelMonoTime, a.carStateMonoTime, a.carControlMonoTime)
  if not (a.version == a.decisionVersion == 1 and a.solverStatus == 0 and drive < episode <= sp.modelMonoTime and
          drive < min(clocks) and max(clocks) <= a.sampleMonoTime <= stamp and stamp - min(clocks) <= MAX_LINK_NS and
          model and state and control and state.carState.canValid and not state.carState.canTimeout):
    return 'unverifiedSource', None
  md, car, cc = model.modelV2, state.carState, control.carControl
  if not (cc.enabled and cc.longActive and not cc.cruiseControl.override and not car.gasPressed and not car.brakePressed):
    return 'inactiveOrOverride', None
  if a.stopObstacle == -1.:
    return 'noObstacle', None
  if not (car.vEgo >= 0. and a.stopObstacle > 0. and
          all(map(math.isfinite, (a.stopObstacle, car.vEgo, a.cruiseCandidate, a.mpcTarget, plan.aTarget))) and
          (not a.modelActive or math.isfinite(a.modelCandidate))):
    return 'invalidDecision', None
  horizon = _horizon(md)
  if not (horizon is not None and len(md.position.y) == len(md.velocity.x) == len(md.position.x) and
          all(map(math.isfinite, md.position.y)) and all(map(math.isfinite, md.velocity.x))):
    return 'invalidTrajectory', None
  return 'paired', {
    'plan': stamp, 'drive': drive, 'episode': episode, 'model': sp.modelMonoTime, 'frame': md.frameId, 'big': md.big,
    'sample': a.sampleMonoTime, 'state': a.carStateMonoTime, 'control': a.carControlMonoTime, 'speed': car.vEgo, 'horizon': horizon,
    'endSpeed': md.velocity.x[-1], 'obstacle': a.stopObstacle, 'shift': None, 'target': plan.aTarget,
    'cruise': a.cruiseCandidate, 'mpc': a.mpcTarget, 'modelCandidate': a.modelCandidate if a.modelActive else None,
  }


def _stop_trace(records, include_rows):
  counts, rows = Counter(), []
  previous = largest = None
  for stamp in sorted(records['longitudinalPlan'].keys() | records['starpilotLongitudinalPlan'].keys()):
    status, row = _stop_sample(records, stamp)
    counts[status] += 1
    if (row and previous and row['frame'] == previous['frame'] + 1 and
        all(row[k] == previous[k] for k in ('drive', 'episode', 'big')) and
        all(0 < row[k] - previous[k] <= MAX_LINK_NS for k in ('plan', 'model', 'sample', 'state', 'control'))):
      # Enhanced Stop propagates distance using current speed and elapsed model time.
      elapsed = (row['model'] - previous['model']) * 1e-9
      row['shift'] = row['obstacle'] - previous['obstacle'] + row['speed'] * elapsed
      counts['comparisons'] += 1
      largest = row['shift'] if largest is None else max(largest, row['shift'])
    if row and include_rows:
      rows.append(row)
    previous = row
  result = {'counts': dict(counts), 'largestShift': largest}
  if include_rows:
    result['rows'] = rows
  return result


def analyze(events, *, include_rows=False, include_pedals=False, include_fusion=False, include_stops=False):
  """Inspect exact source clocks. Count each read once and each application separately."""
  index = _index(events, _services(include_pedals, include_fusion, include_stops))
  records = index[0]
  params = [e for group in records['carParams'].values() for e in group]
  if not params or any(not (e.valid and e.carParams.carFingerprint == 'HYUNDAI_SONATA_HYBRID' and
                            e.carParams.openpilotLongitudinalControl and not e.carParams.pcmCruise) for e in params):
    raise ValueError('Expected Sonata Hybrid openpilot longitudinal carParams')
  alert = [stamp for stamp in records['selfdriveState'] if (e := _unique(records['selfdriveState'], stamp)) and
           e.selfdriveState.alertType.split('/')[0] == 'fcw']
  plans, reads, applications = Counter(), Counter(), Counter()
  rows, fusion = [], []
  first = {}
  for stamp in sorted(records['longitudinalPlan']):
    e = _unique(records['longitudinalPlan'], stamp)
    if not e or stamp <= 0 or not math.isfinite(e.longitudinalPlan.aTarget):
      plans['invalidOrDuplicate'] += 1
      continue
    plan = e.longitudinalPlan
    if not plan.fcw:
      continue
    plans['flagged'] += 1
    plans['positiveTarget'] += int(plan.aTarget > 0)
    if include_fusion:
      fusion.append(dict(plan=stamp, **_fusion(records, stamp, plan)))
    linked = False
    for t in sorted(set(records['reads'].get(stamp, ()))):
      row = {'plan': stamp, 'target': plan.aTarget, 'read': t, 'applications': []}
      if not _unique(records['controlsState'], t) or not stamp <= t <= stamp + MAX_LINK_NS:
        row['status'] = 'invalidRead'
      else:
        linked = True
        first['read'] = min(t, first.get('read', t))
        row['status'] = _control(records, t, row)
      reads[row['status']] += 1
      if row['status'] == 'matched':
        positive = row['active'] and not row['pedal'] and row['command'] > 0
        reads['positiveActive'] += int(positive)
        stamps = records['applications'].get(row['control'], ())
        reads['noApplication'] += int(not stamps)
        for tick in sorted(set(stamps)):
          packet = {'send': tick, 'control': row['control'], 'controlState': row['controlState']}
          status = _application(index, tick, packet)
          packet['status'] = status
          applications[status] += 1
          if status == 'returned' and positive and not packet['applyPedal'] and packet['mode'] == 1 and packet['value'] > 0:
            applications['positiveReturned'] += 1
            if 'positiveSend' not in first or tick < first['positiveSend']['send']:
              first['positiveSend'] = dict(plan=stamp, read=t, **packet)
          row['applications'].append(packet)
      if include_rows:
        rows.append(row)
    plans['noValidRead'] += int(not linked)
  if alert:
    first['alertPublication'] = min(alert)
  result = {'plans': dict(plans), 'reads': dict(reads), 'applications': dict(applications), 'first': first,
            'alertPublications': len(alert), 'planMessages': sum(map(len, records['longitudinalPlan'].values()))}
  if include_fusion:
    result['fusion'] = fusion
  if include_stops:
    result['stops'] = _stop_trace(records, include_rows)
  if include_pedals:
    result['pedals'] = _pedal_trace(index, include_rows)
  # A qlog has the same event schema. Never infer a clear drive from a
  # sparse recording, a short clip, or a period without a planner.
  clocks = sorted(records['longitudinalPlan'])
  if not clocks:
    result['coverage'] = 'noPlanMessages'
  elif len(clocks) < 10 or any(b - a > 150_000_000 for a, b in zip(clocks, clocks[1:], strict=False)):
    result['coverage'] = 'shortOrGappedPlans'
  else:
    result['coverage'] = 'continuousPlanClockOnly'
  if include_rows:
    result['rows'] = rows
  return result


def _complete_prefix(data):
  """Return the contiguous framed prefix. Never resynchronize after bad data."""
  from openpilot.starpilot.flm.log_decode import EVENT_TRAVERSAL_WORDS, MAX_MESSAGES

  offset, count = 0, 0
  while offset + 8 <= len(data):
    segments = struct.unpack_from('<I', data, offset)[0] + 1
    if segments > 512 or count >= MAX_MESSAGES:
      raise ValueError('Invalid or excessive segment table')
    body = offset + ((segments + 2) // 2) * 8
    if body > len(data):
      break
    words = sum(struct.unpack_from(f'<{segments}I', data, offset + 4))
    if not 0 < words <= EVENT_TRAVERSAL_WORDS:
      raise ValueError('Invalid or excessive message')
    end = body + words * 8
    if end > len(data):
      break
    offset = end
    count += 1
  if not count:
    raise ValueError('No complete messages')
  return offset, count


def _recover_tail(data, services):
  """Offline only, after strict decode identified a truncated single zstd frame."""
  import io
  import zstandard as zstd
  from openpilot.starpilot.flm.log_decode import MAX_FULL_RLOG_BYTES, decode_full_rlog_segment

  decoder = zstd.ZstdDecompressor(max_window_size=MAX_FULL_RLOG_BYTES)
  with decoder.stream_reader(io.BytesIO(data)) as reader:
    raw = reader.read(MAX_FULL_RLOG_BYTES + 1)
    if len(raw) > MAX_FULL_RLOG_BYTES or reader.read(1):
      raise ValueError('Expanded log too large')
  end, count = _complete_prefix(raw)
  # In memory only. Retain the same strict record, union and traversal checks
  # as a normal diagnostic. This cannot restore the missing frame checksum.
  frame = zstd.ZstdCompressor(level=1).compress(memoryview(raw)[:end])
  events = decode_full_rlog_segment(frame, 'zst', cancelled=lambda: False, retain=services)
  return events, {'completeEvents': count, 'discardedExpandedBytes': len(raw) - end, 'frameVerified': False}


def analyze_file(path, *, include_rows=False, include_pedals=False, include_fusion=False, include_stops=False, allow_truncated=False):
  from openpilot.starpilot.flm.log_decode import MAX_COMPRESSED_BYTES, TruncatedLogFrame, decode_full_rlog_segment
  path = Path(path).resolve(strict=True)
  if not path.is_file() or path.suffix not in ('.zst', '.bz2'):
    raise ValueError('Expected a local .zst or .bz2 segment')
  with path.open('rb') as f:
    data = f.read(MAX_COMPRESSED_BYTES + 1)
  services = _services(include_pedals, include_fusion, include_stops)
  partial = None
  try:
    events = decode_full_rlog_segment(data, path.suffix[1:], cancelled=lambda: False, retain=services)
  except TruncatedLogFrame:
    if not allow_truncated or path.suffix != '.zst':
      raise
    events, partial = _recover_tail(data, services)
  report = analyze(events, include_rows=include_rows, include_pedals=include_pedals, include_fusion=include_fusion, include_stops=include_stops)
  if partial is not None:
    report.update(coverage='truncatedZstdPrefix', partial=partial)
  report['sha256'] = hashlib.sha256(data).hexdigest()
  return report


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlog', type=Path)
  parser.add_argument('--rows', action='store_true', help='Include per-read evidence. Keep the report private.')
  parser.add_argument('--fusion', action='store_true', help='Compare the primary radar and camera estimates for each FCW plan.')
  parser.add_argument('--stops', action='store_true', help='Check virtual obstacle movement during committed stops.')
  parser.add_argument('--pedals', action='store_true', help='Check pedal input and gas handoffs independently of FCW.')
  parser.add_argument('--allow-truncated', action='store_true', help='Inspect complete records from an unverified, truncated zstd tail.')
  args = parser.parse_args()
  try:
    report = analyze_file(args.rlog, include_rows=args.rows, include_pedals=args.pedals,
                          include_fusion=args.fusion, include_stops=args.stops, allow_truncated=args.allow_truncated)
  except (OSError, ValueError) as exc:
    parser.error(str(exc))
  print(json.dumps(report, sort_keys=True, allow_nan=False))


if __name__ == '__main__':
  main()
