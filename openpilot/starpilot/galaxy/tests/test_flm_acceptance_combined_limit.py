"""A finding refused by StarPilot's combined 25% check says what to do and changes nothing (besttest)."""
from dataclasses import replace
import unittest

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR

from openpilot.starpilot.flm.combined_limit import within_combined_limit
from openpilot.starpilot.flm.manual_coordinates import selected_manual
from openpilot.starpilot.flm.offroad_store import KEY
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.tests.test_combined_limit import SONATA_TUNE, SONATA_FINDINGS
from openpilot.starpilot.galaxy.tests import test_flm_acceptance as acceptance  # module import: its tests run once, in their own file


class TestCombinedLimitAcceptance(unittest.TestCase):
  def setUp(self):
    self.base = acceptance.TestFindingAcceptance('test_every_supported_coordinate_can_be_accepted_without_locking_it')
    self.base.setUp()
    self.addCleanup(self.base.doCleanups)
    # No automatic tune: accepted findings build on each other in the saved steering settings, as on the car.
    self.base.params.remove(KEY)

  def values(self):
    selected = selected_manual(self.base.cp, self.base.params)
    return dict.fromkeys(ROUTE_NAMES, 0.0) | ({} if selected is None else dict(selected.values))

  def accept(self, name, target):
    self.base.report['current']['details']['Recorded coordinate recommendations'] = [
      [name, self.values()[name], target, 3, 'partial_drive_provisional_only']]
    return self.base.accept(name, target)

  def build_left_side(self):
    self.accept('ff_gain_left', .17)
    self.accept('turn_in_boost_left', .063)
    self.assertEqual({name: self.values()[name] for name in ('ff_gain_left', 'turn_in_boost_left')},
                     {'ff_gain_left': .17, 'turn_in_boost_left': .063})

  def test_left_turn_in_boost_past_the_limit_is_refused_in_plain_words(self):
    self.build_left_side()
    before = self.base.raw()
    with self.assertRaises(ValueError) as refused:
      self.accept('turn_in_boost_left', .087)  # the owner's Dec 8 finding
    message = str(refused.exception)
    self.assertIn('combined left-side steering adjustments past StarPilot’s 25% limit', message)
    self.assertIn('nothing was changed', message)
    self.assertNotIn('envelope', message)
    self.assertEqual(self.base.raw(), before)

  def test_the_held_value_the_review_offers_is_accepted(self):
    self.build_left_side()
    offered = within_combined_limit(self.values(), 'turn_in_boost_left', .087)
    self.assertTrue(.063 < offered < .087)
    self.assertEqual(self.accept('turn_in_boost_left', offered)['status'], 'saved')
    self.assertEqual(self.values()['turn_in_boost_left'], offered)


  def select_sonata(self):
    cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
    fixture = self.base.fixture
    fixture.fixture.context.value = replace(fixture.fixture.context.value, cp=cp, cp_raw=cp.to_bytes())
    self.base.cp = cp
    digest = car_params_digest(cp)
    fixture.scope = replace(fixture.scope, cp_sha256=digest, controller_mode='sonata')
    self.base.report['vehicle'] = str(cp.carFingerprint)
    self.base.assessment = self.base.cache.put({'kind': 'completed_assessment', 'assessment': {
      'route': {'cp_sha256': digest, 'source_sha256': self.base.source}}})
    self.base.report['current']['details']['Offroad assessment hash'] = self.base.assessment
    self.assertEqual(fixture.owner._mode(cp), 'sonata')

  def test_sonata_saves_the_full_turn_in_and_unwind_findings(self):
    self.select_sonata()
    for name, value in SONATA_TUNE.items():
      if value:
        self.accept(name, value)
    for name, target in SONATA_FINDINGS.items():
      with self.subTest(name=name):
        self.assertEqual(self.accept(name, target)['status'], 'saved')
    self.assertEqual(self.values(), SONATA_TUNE | SONATA_FINDINGS)
    self.assertEqual(selected_manual(self.base.cp, self.base.params).locked, ())

  def test_sonata_refuses_excess_during_turn_entry_and_preserves_its_saved_value(self):
    self.select_sonata()
    self.build_left_side()
    before = self.base.raw()
    with self.assertRaisesRegex(ValueError, 'Sonata’s 25% feedforward limit during turn entry or unwind'):
      self.accept('turn_in_boost_left', .087)
    self.assertEqual(self.base.raw(), before)


  def test_smaller_step_requires_explicit_confirmation_against_the_current_tune(self):
    from openpilot.starpilot.galaxy.flm_acceptance import accept_finding, finding_checks

    self.select_sonata()
    self.build_left_side()
    name = 'sonata_entry_left_35_mph'
    self.base.report['current']['details']['Recorded coordinate recommendations'] = [
      [name, 0., .04, 4, 'recorded_provisional_suggestion']]
    before = self.base.raw()
    result = finding_checks(self.base.settings, self.base.reports, authorized=lambda: True)
    [[parameter, original, assessment, step]] = result['alternatives']
    self.assertEqual((parameter, original, assessment), (name, .04, self.base.assessment))
    self.assertAlmostEqual(step, .017)
    self.assertEqual(before, self.base.raw())

    def confirm(value):
      payload = {'parameter': name, 'originalTarget': original, 'target': value, 'assessment': assessment}
      return accept_finding(self.base.settings, self.base.reports, payload, authorized=lambda: True)

    with self.assertRaises(ValueError):
      self.base.accept(name, original)
    with self.assertRaises(ValueError):
      confirm(.012)
    self.assertEqual(before, self.base.raw())
    self.assertEqual(confirm(step)['value'], step)
    self.assertEqual(self.values()[name], step)
    self.assertEqual(self.values()['turn_in_boost_left'], .063)
    self.assertEqual(self.values()['ff_gain_left'], .17)

  def test_sonata_can_edit_the_speed_curve_through_the_galaxy_settings_gateway(self):
    self.select_sonata()
    self.accept('ff_gain_left', .02)
    self.accept('friction_threshold_low', -.024)
    fixture = self.base.fixture.fixture
    for name, entered in (('friction_threshold_low', -2.0), ('friction_threshold_90_mph', 1.5), ('center_response_1_mph', 1.0),
                          ('sonata_steady_left_35_mph', 2.), ('sonata_steady_right_65_mph', -1.), ('sonata_delay_10_mph', 5.)):
      page = fixture.page('tuning')
      index, row = next((i, row) for i, row in enumerate(page['rows']) if row.get('coordinate') == name)
      self.assertTrue(row['available'])
      intent = self.base.settings.preview(page['view'], index, 0, fixture.session, fixture.generation, value=entered)
      self.assertTrue(self.base.settings.confirm(intent['intent'], fixture.session, fixture.generation))
      delay = name == 'sonata_delay_10_mph'
      self.assertEqual(row['unit'], 'ms' if delay else '%')
      self.assertAlmostEqual(self.values()[name], entered / (200 if delay else 100))
    selected = selected_manual(self.base.cp, self.base.params)
    self.assertEqual(dict(selected.values)['ff_gain_left'], .02)
    self.assertEqual(selected.locked, ())
    self.assertEqual(self.accept('center_response_85_mph', -.02)['status'], 'saved')
    self.assertEqual(self.values()['center_response_85_mph'], -.02)
    self.assertEqual(self.accept('sonata_delay_10_mph', .015)['status'], 'saved')
    self.assertEqual(self.accept('sonata_steady_left_35_mph', .03)['status'], 'saved')
    self.assertEqual(self.values()['sonata_delay_10_mph'], .015)
    self.assertEqual(self.values()['sonata_steady_left_35_mph'], .03)
    self.assertEqual(self.values()['sonata_steady_right_65_mph'], -.01)

  def test_center_finding_from_a_superseded_trial_still_requires_its_confirmed_baseline(self):
    from openpilot.starpilot.flm.learned_lifecycle import encode
    from openpilot.starpilot.flm.offroad_store import NAMESPACE
    from openpilot.starpilot.flm.review_settings import review_settings

    self.select_sonata()
    scope = self.base.fixture.scope
    name = 'center_response_45_mph'
    row = dict(self.base.fixture.row, scope=scope.document(), state='ready_for_next_drive',
               previous=self.values() | {name: -.004}, values=self.values() | {name: -.01})
    pending = encode({'version': 3, 'profiles': {}, 'fullSurfaces': {}, NAMESPACE: {scope.key(): row}})
    self.base.params.put(KEY, pending, block=True)
    assessment = self.base.cache.get(self.base.assessment)
    assessment['assessment'].update(current_scope=scope.document(), review_settings_sha256=review_settings(self.base.cp, self.base.params))
    self.base.assessment = self.base.cache.put(assessment)
    details = self.base.report['current']['details']
    details['Offroad assessment hash'] = self.base.assessment
    details['Recorded coordinate recommendations'].append([name, -.01, -.014, 6, 'recorded_provisional_suggestion'])
    self.base.accept()
    self.assertEqual(self.values()[name], -.004)
    self.base.accept(name, -.014)
    self.assertEqual(self.values()[name], -.014)
    self.assertEqual(self.values()['ff_gain_left'], .005)
    self.assertEqual(self.base.fixture.stored(), pending)
    details['Recorded coordinate recommendations'][-1][2] = -.016
    with self.assertRaisesRegex(ValueError, 'setting changed'):
      self.base.accept(name, -.016)
    self.assertEqual(self.values()[name], -.014)
