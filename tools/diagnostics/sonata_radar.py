"""Offline Sonata Hybrid audit of the raw radar publications behind a local plan trace.

The planner and radard read different subscriptions. Match named clocks and the
primary point exactly. Never fill a missing source from nearby messages. A raw
publication is a software event, not proof of a new hardware measurement.
"""

import argparse
import hashlib
from collections import Counter, defaultdict
from itertools import pairwise
import json
import math
from pathlib import Path


def _point(p):
  return p.dRel, p.yRel, p.vRel


def _one(index, key):
  entries = index.get(key, ())
  return entries[0] if len(entries) == 1 else None


def _index(events):
  records = defaultdict(lambda: defaultdict(list))
  for event in events:
    service, stamp = event.which(), event.logMonoTime
    if service == 'longitudinalPlan':
      plan = event.longitudinalPlan
      records['plans'][stamp].append((event.valid, plan.modelMonoTime, plan.deprecated.radarStateMonoTime))
    elif service == 'starpilotLongitudinalPlan':
      holder = event.starpilotLongitudinalPlan
      obs = holder.sonataApproach
      records['samples'][stamp].append((
        holder.sourcePlanMonoTime, event.valid, holder.version, holder.driveStartMonoTime, holder.modelMonoTime, obs.version,
        obs.sampleMonoTime, obs.radarStateMonoTime, obs.radarTracksMonoTime))
    elif service == 'radarState':
      radar = event.radarState
      lead = radar.leadOne
      primary = (lead.radarTrackId, _point(lead)) if lead.present and lead.radar else None
      records['fusion'][stamp].append((event.valid, radar.mdMonoTime, primary))
      records['model_fusion'][radar.mdMonoTime].append(stamp)
    elif service == 'starpilotRadarState':
      info = event.starpilotRadarState.qualifiedAdjacent
      source = info.producerSessionId, info.sequence
      records['serial'][source].append(stamp)
      records['adjacent'][stamp].append(info.modelMonoTime)
      records['sources'][info.modelMonoTime].append((
        stamp, event.valid, str(info.status), info.version, source, info.radarTracksMonoTime,
        info.carStateMonoTime, info.cameraEofBootTime))
    elif service == 'radarTracks':
      records['raw'][stamp].append((event.valid, [(p.trackId, _point(p)) for p in event.radarTracks.points]))
    elif service == 'modelV2':
      records['camera'][stamp].append((event.valid, event.modelV2.timestampEof))
    elif service == 'carState':
      records['car'][stamp].append(event.valid and event.carState.canValid)
  # Both events are sent sequentially by the same publisher. A matching key after
  # the next fusion could belong to a different producer or a partial recording.
  records['next_fusion'] = dict(pairwise(sorted(records['fusion'])))
  return records


def _join(r, row):
  stamp = row['plan']
  plan = _one(r['plans'], stamp)
  sample = _one(r['samples'], stamp)
  if plan is None or sample is None:
    return 'missingOrDuplicatePlan', None
  valid, model, plan_radar = plan
  publication, logged, version, drive, frame, obs_version, now, radar, latest = sample
  row.update(plannerRaw=latest, radarState=radar, sample=now)
  if not valid or not logged or version != 1 or obs_version != 1 or stamp != publication:
    return 'invalidOrUnavailableDiagnostics', None
  if model != frame or plan_radar not in (0, radar) or not 0 < drive < frame <= now <= stamp or not drive < radar <= now:
    return 'planClockConflict', None
  if latest and not drive < latest <= now:
    return 'plannerRawClockConflict', None
  fusion = _one(r['fusion'], radar)
  if fusion is None or not fusion[0]:
    return 'missingDuplicateOrInvalidFusion', None
  _, fusion_model, primary = fusion
  row['fusionModel'] = fusion_model
  source = _one(r['sources'], fusion_model)
  if source is None or _one(r['model_fusion'], fusion_model) != radar:
    return 'missingOrAmbiguousProducer', None
  sent, adjacent_valid, status, v, serial, raw, car, eof = source
  row.update(producerRaw=raw, producerCar=car, cameraEofBoot=eof, adjacentValid=adjacent_valid, adjacentStatus=status)
  session, sequence = serial
  if v != 1 or not session or not sequence or _one(r['serial'], serial) != sent or _one(r['adjacent'], sent) != fusion_model:
    return 'unknownProducerSession', None
  # Unknown adjacent evidence can still carry the exact clocks. Never promote its validity.
  if status not in ('unknown', 'clear', 'ambiguous') or adjacent_valid != (status != 'unknown'):
    return 'adjacentStatusConflict', None
  next_fusion = r['next_fusion'].get(radar)
  if next_fusion is not None and sent >= next_fusion:
    return 'outOfOrderCompanion', None
  if not (drive < min(raw, car, fusion_model) and max(raw, car, fusion_model) <= radar < sent and eof > 0):
    return 'producerClockConflict', None
  camera = _one(r['camera'], frame)
  if not camera or not camera[0] or _one(r['camera'], fusion_model) != (True, eof) or _one(r['car'], car) is not True:
    return 'missingOrConflictingCameraOrCar', None
  packet = _one(r['raw'], raw)
  if packet is None or not packet[0]:
    return 'missingDuplicateOrInvalidRaw', None
  if primary is not None:
    track, point = primary
    row.update(primaryId=track)
    matches = [values for k, values in packet[1] if k == track]
    if track < 0 or not all(math.isfinite(x) for x in point) or matches != [point]:
      return 'primaryPointConflict', None
    row.update(dRel=point[0], yRel=point[1], vRel=point[2])
  return 'matched', (drive, session, sequence, radar, raw, primary)


def analyze(events, *, include_rows=False):
  """Analyze a single segment. Results do not assert control eligibility or sensor freshness."""
  records = _index(events)
  states, relations = Counter(), Counter()
  rows = []
  previous = None
  for stamp in sorted(set(records['plans']) | set(records['samples'])):
    row = {'plan': stamp, 'publication': 'unknown', 'samePrimaryPoint': None, 'plannerRaw': None, 'producerRaw': None}
    state, current = _join(records, row)
    row['status'] = state
    if previous and current and previous[:2] == current[:2]:
      _, _, seq, radar, raw, primary = current
      _, _, old_seq, old_radar, old_raw, old_primary = previous
      if radar == old_radar:
        row['publication'] = 'sameFusionRead'
      elif seq > old_seq and radar > old_radar and raw >= old_raw:
        row['publication'] = 'reusedRaw' if raw == old_raw else 'newRaw'
      if row['publication'] != 'unknown' and primary and old_primary and primary[0] == old_primary[0]:
        row['samePrimaryPoint'] = primary == old_primary
    states[state] += 1
    relations[row['publication']] += 1
    if include_rows:
      rows.append(row)
    previous = current
  report = {'plans': sum(states.values()), 'status': dict(states), 'publication': dict(relations)}
  if include_rows:
    report['rows'] = rows
  return report


def analyze_file(path, *, include_rows=False):
  """Only admit complete, bounded local segments. Use the bytes we hashed."""
  from openpilot.starpilot.flm.log_decode import MAX_COMPRESSED_BYTES, decode_full_rlog_segment
  path = Path(path).resolve(strict=True)
  if not path.is_file() or path.suffix not in ('.zst', '.bz2'):
    raise ValueError('Expected a local .zst or .bz2 segment')
  with path.open('rb') as f:
    data = f.read(MAX_COMPRESSED_BYTES + 1)
  retain = frozenset(('longitudinalPlan', 'starpilotLongitudinalPlan', 'radarState', 'starpilotRadarState',
                      'radarTracks', 'modelV2', 'carState'))
  events = decode_full_rlog_segment(data, path.suffix[1:], cancelled=lambda: False, retain=retain)
  report = analyze(events, include_rows=include_rows)
  report['sha256'] = hashlib.sha256(data).hexdigest()
  return report


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlog', type=Path, help='Existing local rlog segment (.zst or .bz2)')
  parser.add_argument('--rows', action='store_true', help='Include per-plan clocks in ns. Keep this report private.')
  args = parser.parse_args()
  try:
    report = analyze_file(args.rlog, include_rows=args.rows)
  except (OSError, ValueError) as exc:
    parser.error(str(exc))
  print(json.dumps(report, sort_keys=True, allow_nan=False))


if __name__ == '__main__':
  main()
