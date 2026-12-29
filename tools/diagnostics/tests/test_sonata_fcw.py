import bz2
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest

from openpilot.cereal import log
from tools.diagnostics.sonata_fcw import ECHO_NS, analyze, analyze_file


def event(name, t, **kwargs):
  return NS(logMonoTime=t, valid=True, which=lambda: name, **{name: NS(**kwargs)})


def message(name, t, src, value=32, raw=32, mode=1):
  bits = (mode << 13) | ((1023 + raw) << 24) | ((1023 + value) << 37)
  bits |= (-sum((b & 15) + (b >> 4) for b in bits.to_bytes(8, 'little')) % 16) << 60
  packet = NS(address=0x421, src=src, dat=bits.to_bytes(8, 'little'))
  return NS(logMonoTime=t, valid=True, which=lambda: name, **{name: [packet]})


def sample():
  trace = NS(version=1, steeringDetailVersion=1, carControlMonoTime=210, carStateMonoTime=120,
             controlsStateMonoTime=200, longitudinalPlanMonoTime=100)
  evidence = NS(version=1, valid=True, controlMonoTime=210, sourceStateMonoTime=220, appliedMonoTime=230,
                carrierFrame=12, carrierObservedMonoTime=235)
  pub = NS(version=2, outputKnown=True, outputValid=True, outputControlMonoTime=210,
           sourceCarStateMonoTime=220, outputApplyMonoTime=230, publicationMonoTime=250,
           outputCarrierSequence=12, carrierObservedMonoTime=235)
  car = {'canValid': True, 'canTimeout': False, 'gasPressed': False, 'brakePressed': False}
  return [
    event('carParams', 1, carFingerprint='HYUNDAI_SONATA_HYBRID', openpilotLongitudinalControl=True, pcmCruise=False),
    event('longitudinalPlan', 100, aTarget=.9, fcw=True),
    event('carState', 120, **car),
    event('controlsState', 200, longitudinalPlanMonoTime=100, longControlState='pid'),
    event('carControl', 210, enabled=True, longActive=True, cruiseControl=NS(override=False), actuators=NS(accel=.75)),
    event('starpilotLateralState', 211, sonataSteering=trace),
    event('carState', 220, **car),
    message('sendcan', 230, 0),
    message('can', 242, 128),
    event('carOutput', 250, actuatorsOutput=NS(accel=.324)),
    event('starpilotCarState', 251, sourceCarStateMonoTime=251, appliedEvidence=evidence, feedbackPublication=pub),
    event('selfdriveState', 176, alertType='fcw/permanent'),
  ]


def positive(data):
  return analyze(data)['applications'].get('positiveReturned', 0)


class TestSonataFcw(unittest.TestCase):
  def test_order_independent_exact_sources(self):
    data = sample()
    data.append(event('longitudinalPlan', 155, aTarget=-1., fcw=False))
    report = analyze(reversed(data), include_rows=True)
    self.assertEqual(report['plans']['positiveTarget'], 1)
    self.assertEqual(report['reads']['positiveActive'], 1)
    self.assertEqual(report['applications']['positiveReturned'], 1)
    linked = report['first']['positiveSend']
    self.assertEqual([linked[k] for k in ('plan', 'read', 'control', 'send', 'echo', 'output')], [100, 200, 210, 230, 242, 250])
    self.assertEqual([linked[k] for k in ('value', 'raw', 'outputAccel')], [.32, .32, .324])
    self.assertEqual(report['first']['alertPublication'], 176)
    self.assertEqual(report['rows'][0]['command'], .75)
    self.assertNotIn('rows', analyze(data))

  def test_rejection_and_missing_echo_are_distinct(self):
    for bus, status in ((192, 'rejected'), (0, 'missingEcho'), (129, 'missingEcho')):
      data = sample()
      data[8] = message('can', 242, bus)
      self.assertEqual(analyze(data)['applications'][status], 1)
      self.assertEqual(positive(data), 0)

  def test_no_projection_from_alert_or_plan_alone(self):
    data = sample()
    data[1].longitudinalPlan.fcw = False
    self.assertEqual(positive(data), 0)
    self.assertEqual(analyze(data)['alertPublications'], 1)
    data = sample()[:-1]
    self.assertEqual(positive(data), 1)
    self.assertEqual(analyze(data)['alertPublications'], 0)
    self.assertEqual(analyze(data[:3])['plans']['noValidRead'], 1)

  def test_missing_duplicate_or_invalid_source_never_counts(self):
    for index in range(1, 11):
      for kind in ('delete', 'copy', 'invalid'):
        with self.subTest(index=index, kind=kind):
          data = sample()
          if kind == 'delete':
            data.pop(index)
          elif kind == 'copy':
            data.append(deepcopy(data[index]))
          else:
            data[index].valid = False
          self.assertEqual(positive(data), 0)

  def test_stale_or_contradictory_evidence(self):
    for index, obj, field, value in (
      (5, 'sonataSteering', 'longitudinalPlanMonoTime', 101),
      (5, 'sonataSteering', 'steeringDetailVersion', 0),
      (10, 'appliedEvidence', 'version', 0),
      (10, 'appliedEvidence', 'valid', False),
      (10, 'feedbackPublication', 'outputApplyMonoTime', 237),
      (10, 'feedbackPublication', 'outputKnown', False),
      (10, 'feedbackPublication', 'sourceCarStateMonoTime', 219),
    ):
      with self.subTest(field=field):
        data = sample()
        e = data[index]
        setattr(getattr(getattr(e, e.which()), obj), field, value)
        self.assertEqual(positive(data), 0)
    data = sample()
    data[3].logMonoTime += 200_000_000
    self.assertEqual(analyze(data)['reads']['invalidRead'], 1)

  def test_ambiguous_or_late_echo(self):
    for additional in (message('sendcan', 231, 0), message('can', 243, 192)):
      self.assertEqual(analyze(sample() + [additional])['applications']['ambiguousEcho'], 1)
    for stamp in (229, 230, 231 + ECHO_NS):
      data = sample()
      data[8].logMonoTime = stamp
      self.assertEqual(positive(data), 0)

  def test_pedals_and_override_excluded_at_both_states(self):
    for idx in (2, 6):
      for pedal in ('brakePressed', 'gasPressed'):
        data = sample()
        setattr(data[idx].carState, pedal, True)
        self.assertEqual(positive(data), 0)
    data = sample()
    data[4].carControl.cruiseControl.override = True
    self.assertEqual(positive(data), 0)
    data = sample()
    data[4].carControl.longActive = False
    self.assertEqual(positive(data), 0)

  def test_mode_bits_both_request_fields_and_output(self):
    for kwargs in ({'mode': 2}, {'mode': 0}, {'raw': 30}, {'value': -50, 'raw': -50}, {'value': 100, 'raw': 100}):
      data = sample()
      data[7:9] = [message('sendcan', 230, 0, **kwargs), message('can', 242, 128, **kwargs)]
      self.assertEqual(positive(data), 0)
    data = sample()
    data[7].sendcan[0].dat = b'bad'
    self.assertEqual(analyze(data)['applications']['badScc12'], 1)

  def test_no_send_on_intermediate_control_update(self):
    data = sample()
    data[7].sendcan.clear()
    self.assertEqual(analyze(data)['applications']['noScc12'], 1)
    self.assertEqual(positive(data), 0)

  def test_same_command_can_be_consumed_twice(self):
    data = sample()
    state, _, _, out, carrier = deepcopy(data[6:11])
    state.logMonoTime = 260
    out.logMonoTime = 290
    carrier.logMonoTime = carrier.starpilotCarState.sourceCarStateMonoTime = 291
    app, pub = carrier.starpilotCarState.appliedEvidence, carrier.starpilotCarState.feedbackPublication
    app.appliedMonoTime = pub.outputApplyMonoTime = 270
    app.sourceStateMonoTime = pub.sourceCarStateMonoTime = 260
    pub.publicationMonoTime = 290
    dispatch = message('sendcan', 270, 0)
    dispatch.sendcan.clear()
    result = analyze(data + [state, out, carrier, dispatch])
    self.assertEqual(result['reads']['matched'], 1)
    self.assertEqual(result['applications'], {'returned': 1, 'positiveReturned': 1, 'noScc12': 1})

  def test_negative_request_does_not_count(self):
    data = sample()
    data[1].longitudinalPlan.aTarget = -1.
    data[4].carControl.actuators.accel = -.33
    data[7:9] = [message('sendcan', 230, 0, -32, -32), message('can', 242, 128, -32, -32)]
    data[9].carOutput.actuatorsOutput.accel = -.32
    report = analyze(data)
    self.assertEqual(report['applications']['returned'], 1)
    self.assertEqual(report['plans']['positiveTarget'], 0)
    self.assertEqual(positive(data), 0)

  def test_no_gas_only_vehicle(self):
    data = sample()
    data[0].carParams.carFingerprint = 'HYUNDAI_SONATA'
    with self.assertRaises(ValueError):
      analyze(data)

  def test_application_from_an_older_source_cannot_confirm_a_positive_return(self):
    data = sample()
    data[6].logMonoTime = 110
    applied = data[10].starpilotCarState
    applied.appliedEvidence.sourceStateMonoTime = applied.feedbackPublication.sourceCarStateMonoTime = 110
    result = analyze(data)
    self.assertEqual(result['applications']['invalidApplication'], 1)
    self.assertNotIn('positiveReturned', result['applications'])

  def test_sparse_plans_cannot_claim_contiguous_coverage(self):
    def check(step):
      data = [sample()[0]] + [event('longitudinalPlan', i * step, aTarget=0., fcw=False) for i in range(1, 21)]
      return analyze(data)['coverage']

    self.assertEqual(check(500_000_000), 'shortOrGappedPlans')
    self.assertEqual(check(50_000_000), 'continuousPlanClockOnly')
    self.assertEqual(analyze(sample())['coverage'], 'shortOrGappedPlans')

  def test_bounded_local_reader(self):
    e = log.Event.new_message()
    e.init('carParams')
    e.valid = True
    e.carParams.carFingerprint = 'HYUNDAI_SONATA_HYBRID'
    e.carParams.openpilotLongitudinalControl = True
    e.carParams.pcmCruise = False
    with TemporaryDirectory() as root:
      p = Path(root) / 'segment.bz2'
      data = bz2.compress(e.to_bytes())
      p.write_bytes(data)
      self.assertEqual(analyze_file(p)['planMessages'], 0)
      self.assertEqual(analyze_file(p)['coverage'], 'noPlanMessages')
      p.write_bytes(data[:-4])
      with self.assertRaises(ValueError):
        analyze_file(p)

  def test_pedal_check_does_not_require_a_warning_or_assume_a_rejected_request_reached_the_car(self):
    data = sample()
    data[1].longitudinalPlan.fcw = False
    data[6].carState.brakePressed = True
    data[8] = message('can', 242, 192)
    self.assertNotIn('pedals', analyze(data))
    report = analyze(reversed(data), include_pedals=True, include_rows=True)
    self.assertFalse(report['plans'].get('flagged', 0))
    trace = report['pedals']
    self.assertEqual(trace['counts']['positiveRejected'], 1)
    self.assertNotIn('positiveReturned', trace['counts'])
    self.assertEqual(trace['rows'][0]['applyState'], 220)
    self.assertTrue(trace['rows'][0]['brake'])
    self.assertFalse(trace['rows'][0]['gas'])

  def test_pedal_counts_use_exact_application_state_and_feedback(self):
    for value, kind in ((-32, 'negative'), (0, 'zero'), (32, 'positive')):
      data = sample()
      data[7:9] = [message('sendcan', 230, 0, value, value), message('can', 242, 128, value, value)]
      data[9].carOutput.actuatorsOutput.accel = value / 100
      data[2].carState.gasPressed = True  # the state at decision time is older
      counts = analyze(data, include_pedals=True)['pedals']['counts']
      self.assertEqual(counts['pedalClear'], 1)
      data[6].carState.gasPressed = True
      report = analyze(data, include_pedals=True)['pedals']
      self.assertEqual(report['counts'][kind + 'Returned'], 1)
      self.assertNotIn('rows', report)
      self.assertEqual(report['counts']['sendTimes'], 1)

  def test_pedal_check_never_promotes_missing_ambiguous_or_invalid_evidence(self):
    for index in (4, 6, 7, 8, 9, 10):
      for action in ('invalid', 'missing', 'duplicate'):
        data = sample()
        data[6].carState.gasPressed = True
        if action == 'invalid':
          data[index].valid = False
        elif action == 'missing':
          data.pop(index)
        else:
          data.append(deepcopy(data[index]))
        report = analyze(data, include_pedals=True)['pedals']
        self.assertNotIn('positiveReturned', report['counts'])
        self.assertNotIn('positiveRejected', report['counts'])
        self.assertNotIn('pedalClear', report['counts'])

  def test_pedal_check_works_without_lateral_trace_and_counts_each_send_time_once(self):
    data = sample()
    data[6].carState.brakePressed = data[6].carState.gasPressed = True
    data.pop(5)
    result = analyze(data, include_pedals=True, include_rows=True)['pedals']
    self.assertEqual(result['counts'], {'sendTimes': 1, 'positiveReturned': 1})
    self.assertEqual(len(result['rows']), 1)
    data[6].sendcan *= 2
    report = analyze(data, include_pedals=True)['pedals']
    self.assertEqual(report['counts'], {'sendTimes': 1, 'duplicateScc12': 1})

  def test_legacy_pedal_trace_requires_both_inner_clocks_and_respects_a_present_outer_clock(self):
    data = sample()
    item = data[10].starpilotCarState
    data[6].carState.brakePressed = True
    item.feedbackPublication.version = 1
    for stamp in (0, 251):
      item.sourceCarStateMonoTime = stamp
      info = analyze(data, include_pedals=True, include_rows=True)
      self.assertEqual(info['pedals']['counts']['positiveReturned'], 1)
      self.assertEqual(info['pedals']['rows'][0]['feedbackVersion'], 1)
      self.assertEqual(info['applications']['invalidApplication'], 1)

    def invalid():
      self.assertEqual(analyze(data, include_pedals=True)['pedals']['counts']['invalidApplication'], 1)

    item.sourceCarStateMonoTime = 250
    invalid()
    item.sourceCarStateMonoTime = 0
    item.feedbackPublication.sourceCarStateMonoTime = 120
    invalid()
    item.feedbackPublication.sourceCarStateMonoTime = 220
    for version in (0, 2, 3):
      item.feedbackPublication.version = version
      invalid()

  def test_pedal_audit_counts_missing_sends_and_rejects_states_before_the_owner(self):
    data = sample()
    self.assertEqual(analyze(data[:1], include_pedals=True)['pedals']['counts'], {'sendTimes': 0})
    data[2].carState.brakePressed = True
    item = data[10].starpilotCarState
    item.feedbackPublication.sourceCarStateMonoTime = item.appliedEvidence.sourceStateMonoTime = 120
    for version in (1, 2):
      item.feedbackPublication.version = version
      info = analyze(data, include_pedals=True)['pedals']
      self.assertEqual(info['counts'], {'sendTimes': 1, 'invalidApplication': 1})

  def test_pedal_packet_sign_does_not_describe_control_authority(self):
    data = sample()
    data[6].carState.gasPressed = True
    data[4].carControl.cruiseControl.override = True
    data[4].carControl.longActive = False
    data[7:9] = [message('sendcan', 230, 0, mode=2), message('can', 242, 128, mode=2)]
    row = analyze(data, include_pedals=True, include_rows=True)['pedals']['rows'][0]
    self.assertEqual((row['enabled'], row['longActive'], row['override'], row['mode']), (True, False, True, 2))

  def test_pedal_trace_requires_the_same_carrier_on_both_records(self):
    for frame, observed, repeated in ((0, 235, 235), (11, 235, 235), (12, 229, 229), (12, 235, 237), (12, 251, 251)):
      data = sample()
      data[6].carState.gasPressed = True
      item = data[10].starpilotCarState
      item.appliedEvidence.carrierFrame = frame
      item.appliedEvidence.carrierObservedMonoTime = observed
      item.feedbackPublication.carrierObservedMonoTime = repeated
      for version in (1, 2):
        item.feedbackPublication.version = version
        self.assertEqual(analyze(data, include_pedals=True)['pedals']['counts'], {'sendTimes': 1, 'inconsistentCarrier': 1})

  def test_truncated_zstd_is_explicit_offline_only_and_keeps_the_source_hash(self):
    import hashlib
    import zstandard as zstd

    e = log.Event.new_message()
    e.init('carParams')
    e.valid = True
    e.carParams.carFingerprint = 'HYUNDAI_SONATA_HYBRID'
    e.carParams.openpilotLongitudinalControl = True
    e.carParams.pcmCruise = False
    body = e.to_bytes()
    pack = zstd.ZstdCompressor(write_checksum=True).compress
    with TemporaryDirectory() as root:
      path = Path(root) / 'tail.zst'
      good = pack(body)
      path.write_bytes(good)
      self.assertNotIn('partial', analyze_file(path, allow_truncated=True))
      for tail in (b'', body[:5], body[:24]):
        bad = pack(body + tail)[:-2]
        path.write_bytes(bad)
        with self.assertRaises(ValueError):
          analyze_file(path)
        report = analyze_file(path, allow_truncated=True)
        self.assertEqual(report['coverage'], 'truncatedZstdPrefix')
        self.assertEqual(report['partial'], {'completeEvents': 1, 'discardedExpandedBytes': len(tail), 'frameVerified': False})
        self.assertEqual(report['sha256'], hashlib.sha256(bad).hexdigest())
        self.assertEqual(path.read_bytes(), bad)
      for sample in (good + good, good + good[:-3], good[:-1] + bytes([good[-1] ^ 1]),
                     pack(body + b'\xff' * 24)[:-2], pack(body + b'\0' * 8)[:-2], pack(body[:12])[:-2], pack(body + body[:12])):
        path.write_bytes(sample)
        with self.assertRaises(ValueError):
          analyze_file(path, allow_truncated=True)

  def test_prefix_counts_words_across_segment_tables_and_stops_at_the_first_short_record(self):
    import struct
    from tools.diagnostics.sonata_fcw import _complete_prefix
    first = struct.pack('<IIQ', 0, 1, 0)
    second = struct.pack('<IIIIQQ', 1, 1, 1, 0, 1, 2)
    third = struct.pack('<IIIIQQQ', 2, 1, 1, 1, 1, 2, 3)
    self.assertEqual(_complete_prefix(first + second + third), (88, 3))
    for i in range(len(second)):
      self.assertEqual(_complete_prefix(first + second[:i]), (len(first), 1))
    for bad in (b'', struct.pack('<II', 0, 0), struct.pack('<II', 0, 2**30), struct.pack('<II', 512, 1)):
      with self.assertRaises(ValueError):
        _complete_prefix(bad)


def handoff_data():
  data = sample()
  plan = data[1].longitudinalPlan
  plan.fcw, plan.shouldStop, plan.modelMonoTime = False, False, 60
  source = NS(version=1, sampleMonoTime=90, carStateMonoTime=70, controlsStateMonoTime=79, carControlMonoTime=80)
  data.extend([
    event('carState', 70, canValid=True, canTimeout=False, gasPressed=True, brakePressed=False),
    event('controlsState', 79, longitudinalPlanMonoTime=50, longControlState='off'),
    event('carControl', 80, enabled=True, longActive=False, cruiseControl=NS(override=True)),
    event('starpilotLongitudinalPlan', 100, version=1, driveStartMonoTime=5, sourcePlanMonoTime=100, modelMonoTime=60,
          sonataApproach=source),
  ])
  return data


class TestGasHandoff(unittest.TestCase):
  def test_packet_sign_and_status_use_the_exact_plan_read_even_after_a_new_plan(self):
    for value, src, kind in ((32, 128, 'positiveReturned'), (0, 128, 'zeroReturned'), (-32, 192, 'negativeRejected')):
      data = handoff_data()
      data.append(event('longitudinalPlan', 150, aTarget=-.2, fcw=False))
      data[7:9] = [message('sendcan', 230, 0, value, value), message('can', 242, src, value, value)]
      data[9].carOutput.actuatorsOutput.accel = value / 100
      report = analyze(reversed(data), include_pedals=True, include_rows=True)['pedals']
      self.assertEqual(report['counts'], {'sendTimes': 1, 'pedalClear': 1})
      self.assertEqual(report['rows'], [])
      handoff = report['gasHandoff']
      self.assertEqual(handoff['counts'], {'candidates': 1, kind: 1})
      row, = handoff['rows']
      self.assertEqual([row[k] for k in ('planState', 'planSample', 'plan', 'controlState', 'read', 'control', 'applyState', 'send')],
                       [70, 90, 100, 120, 200, 210, 220, 230])
      self.assertEqual((row['target'], row['command'], row['value'], row['planOverride']), (.9, .75, value / 100, True))
      self.assertNotIn('rows', analyze(data, include_pedals=True)['pedals']['gasHandoff'])

  def test_disabled_prior_command_and_legacy_application_require_their_own_clocks(self):
    data = handoff_data()
    data[14].carControl.enabled = data[14].carControl.cruiseControl.override = False
    item = data[10].starpilotCarState
    item.feedbackPublication.version = 1
    item.sourceCarStateMonoTime = 0
    row, = analyze(data, include_pedals=True, include_rows=True)['pedals']['gasHandoff']['rows']
    self.assertEqual((row['feedbackVersion'], row['planEnabled'], row['planOverride']), (1, False, False))
    item.feedbackPublication.sourceCarStateMonoTime = 120
    self.assertEqual(analyze(data, include_pedals=True)['pedals']['gasHandoff']['counts'], {'candidates': 0})

  def test_reused_plan_counts_each_send_once_and_rejects_stale_input(self):
    for dt, valid in ((70_000_000, True), (149_999_831, False)):
      data = handoff_data()
      extra = deepcopy(data[6:11])
      for e in extra:
        e.logMonoTime += dt
      item = extra[4].starpilotCarState
      item.sourceCarStateMonoTime += dt
      pub, app = item.feedbackPublication, item.appliedEvidence
      app.carrierFrame = pub.outputCarrierSequence = 13
      app.appliedMonoTime = pub.outputApplyMonoTime = 230 + dt
      app.sourceStateMonoTime = pub.sourceCarStateMonoTime = 220 + dt
      app.carrierObservedMonoTime = pub.carrierObservedMonoTime = 235 + dt
      pub.publicationMonoTime += dt
      result = analyze(data + extra, include_pedals=True)['pedals']['gasHandoff']['counts']
      self.assertEqual(result['candidates'], 2)
      self.assertEqual(result['positiveReturned'], 2 if valid else 1)
      self.assertEqual(result.get('unverifiedSource', 0), 0 if valid else 1)

  def test_missing_invalid_or_duplicate_inputs_do_not_establish_a_handoff(self):
    for i in (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 14, 15):
      for fault in ('missing', 'invalid', 'duplicate'):
        with self.subTest(i=i, fault=fault):
          data = handoff_data()
          if fault == 'missing':
            data.pop(i)
          elif fault == 'invalid':
            data[i].valid = False
          else:
            data.append(deepcopy(data[i]))
          self.assertEqual(analyze(data, include_pedals=True, include_rows=True)['pedals']['gasHandoff']['rows'], [])

  def test_handoff_requires_exact_fresh_sources_and_pedal_clear_active_pid(self):
    for mutate in (
      lambda d: setattr(d[1].longitudinalPlan, 'aTarget', float('nan')),
      lambda d: setattr(d[1].longitudinalPlan, 'modelMonoTime', 61),
      lambda d: setattr(d[2].carState, 'brakePressed', True),
      lambda d: setattr(d[3].controlsState, 'longControlState', 'stopping'),
      lambda d: setattr(d[3].controlsState, 'longitudinalPlanMonoTime', 99),
      lambda d: setattr(d[4].carControl.cruiseControl, 'override', True),
      lambda d: setattr(d[5].starpilotLateralState.sonataSteering, 'steeringDetailVersion', 0),
      lambda d: setattr(d[6].carState, 'gasPressed', True),
      lambda d: setattr(d[12].carState, 'canTimeout', True),
      lambda d: setattr(d[12].carState, 'gasPressed', False),
      lambda d: setattr(d[12].carState, 'brakePressed', True),
      lambda d: setattr(d[13].controlsState, 'longControlState', 'pid'),
      lambda d: setattr(d[14].carControl, 'longActive', True),
      lambda d: setattr(d[15].starpilotLongitudinalPlan, 'sourcePlanMonoTime', 99),
      lambda d: setattr(d[15].starpilotLongitudinalPlan, 'driveStartMonoTime', 70),
      lambda d: setattr(d[15].starpilotLongitudinalPlan.sonataApproach, 'version', 0),
      lambda d: setattr(d[15].starpilotLongitudinalPlan.sonataApproach, 'sampleMonoTime', 72),
      lambda d: setattr(d[15].starpilotLongitudinalPlan.sonataApproach, 'sampleMonoTime', 101),
    ):
      data = handoff_data()
      mutate(data)
      self.assertEqual(analyze(data, include_pedals=True, include_rows=True)['pedals']['gasHandoff']['rows'], [])


def fusion_data():
  data = sample()
  plan = data[1].longitudinalPlan
  plan.hasLead, plan.modelMonoTime, plan.deprecated = True, 90, NS(radarStateMonoTime=80)
  a = NS(version=1, sampleMonoTime=95, radarStateMonoTime=80)
  lead = NS(present=True, radar=True, radarTrackId=6, modelProb=.91, dRel=4., yRel=-2.)
  data.extend([
    event('starpilotLongitudinalPlan', 100, version=1, sourcePlanMonoTime=100, modelMonoTime=90, driveStartMonoTime=5, sonataApproach=a),
    event('radarState', 80, mdMonoTime=70, leadOne=lead, radarErrors=NS(to_dict=dict)),
    event('modelV2', 70, leadsV3=[NS(x=[8.52], y=[1.], prob=.91), NS(x=[10.], y=[2.], prob=.12)], position=NS(x=list(range(33)), y=[i / 4 for i in range(33)])),
    event('modelV2', 90, leadsV3=[]),
  ])
  return data


class TestFusion(unittest.TestCase):
  def test_uses_radar_model_clock_and_camera_origin(self):
    data = fusion_data()
    report = analyze(reversed(data), include_fusion=True)
    row, = report.pop('fusion')
    self.assertEqual(report, analyze(data))
    self.assertEqual(row['status'], 'paired')
    self.assertEqual((row['plan'], row['radar'], row['fusionModel'], row['planModel']), (100, 80, 70, 90))
    self.assertEqual(row['fusionModelAgeMs'], .00003)
    self.assertAlmostEqual(row['rangeDelta'], 3.)
    self.assertAlmostEqual(row['cameraYRel'], -1.)
    self.assertAlmostEqual(row['pathOffset'], -2. + (4. + 1.52) / 4)

  def assert_unresolved(self, data):
    report = analyze(data, include_fusion=True)
    row, = report['fusion']
    self.assertNotEqual(row['status'], 'paired')
    self.assertEqual(set(row), {'plan', 'status'})
    self.assertEqual(report['applications']['positiveReturned'], 1)

  def test_incomplete_lead_slots(self):
    for count in (0, 1):
      with self.subTest(count=count):
        data = fusion_data()
        del data[-2].modelV2.leadsV3[count:]
        self.assert_unresolved(data)
        self.assertEqual(analyze(data, include_fusion=True)['fusion'][0]['status'], 'noCameraPrimary')

  def test_exact_source_only(self):
    for i in range(-4, 0):
      for kind in ('absent', 'duplicate', 'invalid', 'shifted'):
        with self.subTest(i=i, kind=kind):
          data = fusion_data()
          if kind == 'absent':
            data.pop(i)
          elif kind == 'duplicate':
            data.append(deepcopy(data[i]))
          elif kind == 'invalid':
            data[i].valid = False
          else:
            data[i].logMonoTime += 1
          self.assert_unresolved(data)
    data = fusion_data()
    duplicate = deepcopy(data[-4])
    duplicate.logMonoTime += 1
    self.assert_unresolved(data + [duplicate])

  def test_invalid_clock_and_geometry(self):
    for change in (
      lambda p, s, r, m: setattr(p.deprecated, 'radarStateMonoTime', 79),
      lambda p, s, r, m: setattr(s, 'sourcePlanMonoTime', 99),
      lambda p, s, r, m: setattr(s, 'modelMonoTime', 89),
      lambda p, s, r, m: setattr(s, 'driveStartMonoTime', 70),
      lambda p, s, r, m: setattr(s.sonataApproach, 'version', 0),
      lambda p, s, r, m: setattr(s.sonataApproach, 'sampleMonoTime', 101),
      lambda p, s, r, m: setattr(s.sonataApproach, 'sampleMonoTime', 89),
      lambda p, s, r, m: setattr(r, 'mdMonoTime', 90),
      lambda p, s, r, m: setattr(r.radarErrors, 'to_dict', lambda: {'radarFault': True}),
      lambda p, s, r, m: setattr(r.leadOne, 'radar', False),
      lambda p, s, r, m: setattr(r.leadOne, 'dRel', float('nan')),
      lambda p, s, r, m: setattr(m.leadsV3[0], 'x', []),
      lambda p, s, r, m: setattr(m.leadsV3[0], 'prob', float('inf')),
      lambda p, s, r, m: m.position.x.__setitem__(10, 4.),
    ):
      data = fusion_data()
      change(data[1].longitudinalPlan, data[-4].starpilotLongitudinalPlan, data[-3].radarState, data[-2].modelV2)
      self.assert_unresolved(data)

  def test_age_includes_publication_delay(self):
    for age, status in ((150_000_000, 'paired'), (150_000_001, 'unverifiedFusionModel')):
      data = fusion_data()
      plan = data[1].logMonoTime = data[-4].logMonoTime = 70 + age
      data[-4].starpilotLongitudinalPlan.sourcePlanMonoTime = plan
      self.assertEqual(analyze(data, include_fusion=True)['fusion'][0]['status'], status)


def stop_sample(i, obstacle, episode=90_000_000):
  stamp = 100_000_000 + 50_000_000 * i
  model = stamp - 10_000_000
  a = NS(version=1, decisionVersion=1, solverStatus=0, carStateMonoTime=model + 5, carControlMonoTime=model + 6,
         sampleMonoTime=model + 7, stopObstacle=obstacle, cruiseCandidate=-.5, mpcTarget=-.4, modelActive=False)
  return [
    event('longitudinalPlan', stamp, aTarget=-.5, fcw=False, modelMonoTime=model),
    event('starpilotLongitudinalPlan', stamp, sourcePlanMonoTime=stamp, version=1, driveStartMonoTime=1,
          forceStopEpisodeMonoTime=episode, modelMonoTime=model, sonataApproach=a),
    event('modelV2', model, frameId=i, big=False, position=NS(x=list(range(33)), y=[0.] * 33), velocity=NS(x=[8.] * 33)),
    event('carState', model + 5, canValid=True, canTimeout=False, vEgo=10., brakePressed=False, gasPressed=False),
    event('carControl', model + 6, enabled=True, longActive=True, cruiseControl=NS(override=False)),
  ]


class TestStopTrace(unittest.TestCase):
  def test_shift_is_relative_to_ego_travel(self):
    data = [sample()[0]] + stop_sample(0, 60.) + stop_sample(1, 59.5) + stop_sample(2, 62.)
    self.assertNotIn('stops', analyze(data))
    report = analyze(data, include_stops=True)['stops']
    self.assertNotIn('rows', report)
    self.assertEqual(report['counts'], {'paired': 3, 'comparisons': 2})
    self.assertEqual(report['largestShift'], 3.)
    rows = analyze(data, include_stops=True, include_rows=True)['stops']['rows']
    self.assertEqual([r['shift'] for r in rows], [None, 0., 3.])
    self.assertIsNone(rows[0]['modelCandidate'])
    self.assertEqual((rows[0]['horizon'], rows[0]['endSpeed']), (32., 8.))

  def test_no_shift_across_missing_or_inconsistent_evidence(self):
    for change in (
      lambda x: x.pop(1),
      lambda x: x.append(x[2]),
      lambda x: setattr(x[3], 'valid', False),
      lambda x: setattr(x[3].carState, 'gasPressed', True),
      lambda x: setattr(x[3].carState, 'canTimeout', True),
      lambda x: setattr(x[3].carState, 'vEgo', float('nan')),
      lambda x: setattr(x[1].starpilotLongitudinalPlan.sonataApproach, 'sampleMonoTime', 130_000_000),
      lambda x: setattr(x[1].starpilotLongitudinalPlan.sonataApproach, 'solverStatus', 1),
      lambda x: setattr(x[4].carControl.cruiseControl, 'override', True),
      lambda x: setattr(x[1].starpilotLongitudinalPlan.sonataApproach, 'decisionVersion', 0),
      lambda x: setattr(x[1].starpilotLongitudinalPlan.sonataApproach, 'stopObstacle', -1.),
      lambda x: setattr(x[1].starpilotLongitudinalPlan, 'forceStopEpisodeMonoTime', 0),
      lambda x: setattr(x[1].starpilotLongitudinalPlan, 'forceStopEpisodeMonoTime', 140_000_000),
      lambda x: setattr(x[0].longitudinalPlan, 'modelMonoTime', 1),
      lambda x: setattr(x[2].modelV2, 'big', True),
      lambda x: x[2].modelV2.position.x.__setitem__(22, 1.),
      lambda x: x[2].modelV2.velocity.x.__setitem__(32, float('nan')),
    ):
      middle = stop_sample(1, 63.)
      change(middle)
      data = [sample()[0]] + stop_sample(0, 60.) + middle + stop_sample(2, 64.)
      self.assertIsNone(analyze(data, include_stops=True)['stops']['largestShift'])

  def test_skipped_frame_and_stale_plan(self):
    first = stop_sample(0, 60.)
    later = stop_sample(2, 64.)
    result = analyze([sample()[0]] + first + later, include_stops=True)['stops']
    self.assertEqual(result, {'counts': {'paired': 2}, 'largestShift': None})
    later[0].logMonoTime = later[1].logMonoTime = later[1].starpilotLongitudinalPlan.sourcePlanMonoTime = 340_000_001
    self.assertEqual(analyze([sample()[0]] + later, include_stops=True)['stops']['counts'], {'unverifiedSource': 1})

  def test_wire_decoding_preserves_model_and_candidate_sources(self):
    records = [sample()[0]] + stop_sample(0, 60.) + stop_sample(1, 65.)
    source = records[2].starpilotLongitudinalPlan.sonataApproach
    source.modelActive, source.modelCandidate = True, -.25
    payload = bytearray()
    for record in records:
      name = record.which()
      event_data = log.Event.new_message(valid=True, logMonoTime=record.logMonoTime)
      fields = {k: vars(v) if isinstance(v, NS) else v for k, v in vars(getattr(record, name)).items()}
      event_data.init(name).from_dict(fields)
      payload.extend(event_data.to_bytes())
    with TemporaryDirectory() as root:
      path = Path(root) / 'segment.bz2'
      path.write_bytes(bz2.compress(payload))
      result = analyze_file(path, include_stops=True, include_rows=True)['stops']
    self.assertEqual(result['rows'][0]['modelCandidate'], -.25)
    self.assertEqual(result['largestShift'], 5.5)
