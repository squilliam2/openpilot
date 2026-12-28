import bz2
from copy import deepcopy
import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest

import zstandard as zstd

from openpilot.cereal import log
from tools.diagnostics.sonata_radar import analyze, analyze_file


def event(name, t, valid=True, **data):
  return NS(logMonoTime=t, valid=valid, which=lambda: name, **{name: NS(**data)})


def frame(n, source=None, point=24., **kwargs):
  origin = 1000 + n * 50
  primary_id = 15
  raw = origin + 4 if source is None else source
  values = {'dRel': point, 'yRel': .2, 'vRel': -1.}
  aux = {'version': 1, 'status': 'clear', 'producerSessionId': 'abc', 'sequence': n+1, 'modelMonoTime': origin+10,
         'carStateMonoTime': origin+5, 'cameraEofBootTime': origin+1000, 'radarTracksMonoTime': raw}
  aux.update(kwargs)
  sample = NS(version=1, sampleMonoTime=origin+24, radarStateMonoTime=origin+14, radarTracksMonoTime=origin+18)
  return [
    event('radarTracks', raw, points=[NS(trackId=primary_id, **values)]),
    event('carState', origin+5, canValid=True),
    event('modelV2', origin+10, timestampEof=origin+1000),
    event('radarState', origin+14, mdMonoTime=origin+10, leadOne=NS(present=True, radar=True, radarTrackId=primary_id, **values)),
    event('starpilotRadarState', origin+15, valid=aux['status']!='unknown', qualifiedAdjacent=NS(**aux)),
    event('longitudinalPlan', origin+26, modelMonoTime=origin+10, deprecated=NS(radarStateMonoTime=origin+14)),
    event('starpilotLongitudinalPlan', origin+26, version=1, modelMonoTime=origin+10, sourcePlanMonoTime=origin+26,
          driveStartMonoTime=900, sonataApproach=sample),
  ]


def statuses(events):
  return analyze(events, include_rows=True)['rows']


class TestSonataRadar(unittest.TestCase):
  def test_unknown_observation_preserves_distinct_clocks(self):
    events = frame(0, status='unknown')
    row, = statuses(reversed(events))
    self.assertEqual(row['status'], 'matched')
    self.assertEqual(row['producerRaw'], 1004)
    self.assertEqual(row['plannerRaw'], 1018)
    self.assertEqual(row['cameraEofBoot'], 2000)  # boot clock need not precede the monotonic value
    self.assertEqual((row['dRel'], row['yRel'], row['vRel']), (24., .2, -1.))
    self.assertFalse(row['adjacentValid'])
    self.assertEqual(row['adjacentStatus'], 'unknown')
    self.assertEqual(row['publication'], 'unknown')

  def test_equal_values_distinct_publications_and_actual_reuse(self):
    data = frame(0) + frame(1, source=1004)[1:] + frame(2) + frame(3, point=22.)
    rows = statuses(data)
    self.assertEqual([r['publication'] for r in rows], ['unknown', 'reusedRaw', 'newRaw', 'newRaw'])
    self.assertEqual([r['samePrimaryPoint'] for r in rows], [None, True, True, False])
    self.assertNotIn('rows', analyze(data))

  def test_duplicate_reads_are_not_new_radar_evidence(self):
    data = frame(0)
    next_read = deepcopy(data[-2:])
    for record in next_read:
      record.logMonoTime += 40
    hold = next_read[1].starpilotLongitudinalPlan
    hold.sourcePlanMonoTime += 40
    hold.sonataApproach.sampleMonoTime += 40
    self.assertEqual(statuses(data + next_read)[-1]['publication'], 'sameFusionRead')

  def test_no_latest_timestamp_substitution(self):
    data = frame(0)
    data[0].logMonoTime = 1018
    self.assertEqual(statuses(data)[0]['status'], 'missingDuplicateOrInvalidRaw')

  def test_missing_and_duplicated_sources(self):
    for i in range(7):
      for duplicate in (False, True):
        with self.subTest(i=i, duplicate=duplicate):
          data = frame(0)
          if duplicate:
            data.append(deepcopy(data[i]))
          else:
            data.pop(i)
          self.assertNotEqual(statuses(data)[0]['status'], 'matched')

  def test_rejects_incompatible_clock_or_status(self):
    for k, v in {'version': 2, 'producerSessionId': '', 'sequence': 0, 'modelMonoTime': 999, 'carStateMonoTime': 500,
                     'cameraEofBootTime': 1999, 'radarTracksMonoTime': 1019}.items():
      with self.subTest(k=k):
        self.assertNotEqual(statuses(frame(0, **{k: v}))[0]['status'], 'matched')
    data = frame(0)
    data[4].valid = False
    self.assertEqual(statuses(data)[0]['status'], 'adjacentStatusConflict')
    data = frame(0)
    data[5].longitudinalPlan.deprecated.radarStateMonoTime = 1015
    self.assertEqual(statuses(data)[0]['status'], 'planClockConflict')

  def test_intervening_publisher_barrier_and_missing_source(self):
    data = frame(0) + frame(1)
    data[4].logMonoTime = data[10].logMonoTime + 2
    a, b = statuses(data)
    self.assertEqual(a['status'], 'outOfOrderCompanion')
    self.assertEqual(b['publication'], 'unknown')
    data = frame(0)
    data[6].starpilotLongitudinalPlan.sourcePlanMonoTime = 0
    row, = statuses(data)
    self.assertEqual(row['status'], 'invalidOrUnavailableDiagnostics')

  def test_companion_delay_alone_does_not_substitute_a_later_raw(self):
    data = frame(0) + frame(1)
    data[4].logMonoTime = data[3].logMonoTime + 20
    self.assertEqual(statuses(data)[0]['status'], 'matched')
    self.assertEqual(statuses(data)[0]['producerRaw'], 1004)

  def test_never_guess_an_ambiguous_return(self):
    for change in ('other', 'duplicate', 'missing', 'nan'):
      data = frame(0)
      points = data[0].radarTracks.points
      if change == 'other':
        points[0].trackId += 1
      elif change == 'duplicate':
        points.append(points[0])
      elif change == 'missing':
        points.clear()
      else:
        points[0].dRel = float('nan')
      self.assertEqual(statuses(data)[0]['status'], 'primaryPointConflict')

  def test_vision_only_does_not_assign_a_radar_point(self):
    data = frame(0)
    data[3].radarState.leadOne.radar = False
    data[0].radarTracks.points.clear()
    row, = statuses(data)
    self.assertNotIn('primaryId', row)
    self.assertIsNone(row['samePrimaryPoint'])

  def test_history_barriers_and_interruption(self):
    for kwargs in ({'producerSessionId': 'other'}, {'sequence': 1}):
      self.assertEqual(statuses(frame(0) + frame(1, **kwargs))[-1]['publication'], 'unknown')
    data = frame(0) + frame(1)[1:] + frame(2)
    self.assertEqual([r['publication'] for r in statuses(data)], ['unknown'] * 3)
    data = frame(0) + frame(1)
    data[-1].starpilotLongitudinalPlan.driveStartMonoTime = 1020
    self.assertEqual(statuses(data)[-1]['publication'], 'unknown')


class TestSegment(unittest.TestCase):
  def test_complete_legacy_segment(self):
    event = log.Event.new_message()
    event.init('longitudinalPlan')
    raw = event.to_bytes()
    with TemporaryDirectory() as root:
      for ext, data in [('zst', zstd.ZstdCompressor().compress(raw)), ('bz2', bz2.compress(raw))]:
        with self.subTest(ext=ext):
          path = Path(root) / f'rlog.{ext}'
          path.write_bytes(data)
          report = analyze_file(path, include_rows=True)
          self.assertEqual(report['sha256'], hashlib.sha256(data).hexdigest())
          self.assertEqual(report['plans'], 1)
          self.assertEqual(report['status'], {'missingOrDuplicatePlan': 1})
          self.assertEqual(report['rows'][0]['publication'], 'unknown')
          for invalid in (data[:-1], data + data, b''):
            path.write_bytes(invalid)
            with self.assertRaises(ValueError):
              analyze_file(path)

  def test_requires_a_compressed_local_file(self):
    with TemporaryDirectory() as root:
      path = Path(root) / 'rlog.rlog'
      with self.assertRaises(FileNotFoundError):
        analyze_file(path)
      path.touch()
      for p in (root, path):
        with self.assertRaisesRegex(ValueError, 'local'):
          analyze_file(p)


if __name__ == '__main__':
  unittest.main()
