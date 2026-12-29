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
  evidence = NS(version=1, valid=True, controlMonoTime=210, sourceStateMonoTime=220, appliedMonoTime=230)
  pub = NS(version=2, outputKnown=True, outputValid=True, outputControlMonoTime=210,
           sourceCarStateMonoTime=220, outputApplyMonoTime=230, publicationMonoTime=250)
  car = {'canValid': True, 'canTimeout': False, 'gasPressed': False, 'brakePressed': False}
  return [
    event('carParams', 1, carFingerprint='HYUNDAI_SONATA_HYBRID', openpilotLongitudinalControl=True, pcmCruise=False),
    event('longitudinalPlan', 100, aTarget=.9, fcw=True),
    event('carState', 120, **car),
    event('controlsState', 200, longitudinalPlanMonoTime=100),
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
