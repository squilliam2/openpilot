"""A finding refused by StarPilot's combined 25% check says what to do and changes nothing (besttest)."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR

from openpilot.starpilot.flm.combined_limit import within_combined_limit
from openpilot.starpilot.flm.manual_coordinates import selected_manual
from openpilot.starpilot.flm.offroad_store import KEY
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
from openpilot.starpilot.flm.tests.test_combined_limit import SONATA_TUNE, SONATA_FINDINGS
from openpilot.starpilot.galaxy.tests import test_flm_acceptance_history as acceptance  # module import: its tests run once, in their own file


class TestCombinedLimitAcceptance(unittest.TestCase):
  def setUp(self):
    self.base = acceptance.TestSavedTuneFindingAcceptance('test_acceptance_preserves_other_values_learning_history_and_repeated_readback')
    self.base.setUp()
    self.addCleanup(self.base.doCleanups)
    # No automatic tune: accepted findings build on each other in the saved steering settings, as on the car.
    self.base.params.remove(KEY)
    self.wall = 1_800_000_000_000_000_000

  def values(self):
    selected = selected_manual(self.base.cp, self.base.params)
    return dict.fromkeys(ROUTE_NAMES, 0.0) | ({} if selected is None else dict(selected.values))

  def next_review(self, *, completed=None):
    # A second change to the same setting requires another original drive.
    b = self.base
    self.wall += 10_000_000_000
    completed = self.wall if completed is None else completed
    b.source = f'{completed:064x}'
    route = {'cp_sha256': car_params_digest(b.cp), 'source_sha256': b.source,
             'original_start_ns': 1, 'original_end_ns': 3_000_000_001, 'completed_wall_ns': completed}
    b.assessment = b.cache.put({'kind': 'completed_assessment', 'assessment': {'route': route, 'recommendation_policy': 'recorded_baseline_v2'}})
    b.report['current']['details'].update({'Offroad assessment hash': b.assessment, 'Original completed route hash': b.source})

  def accept(self, name, target):
    self.base.report['current']['details']['Recorded coordinate recommendations'] = [
      [name, self.values()[name], target, 3, 'partial_drive_provisional_only']]
    with patch('openpilot.starpilot.galaxy.flm_acceptance.time.time_ns', return_value=self.wall):
      return self.base.accept(name, target)

  def build_left_side(self):
    self.next_review()
    self.accept('ff_gain_left', .17)
    self.accept('turn_in_boost_left', .063)
    self.assertEqual({name: self.values()[name] for name in ('ff_gain_left', 'turn_in_boost_left')},
                     {'ff_gain_left': .17, 'turn_in_boost_left': .063})

  def test_reused_review_cannot_change_an_accepted_setting_even_within_the_limit(self):
    self.build_left_side()
    before = self.base.raw()
    with self.assertRaisesRegex(ValueError, 'Drive again'):
      self.accept('turn_in_boost_left', .065)
    self.assertEqual(self.base.raw(), before)

  def test_left_turn_in_boost_past_the_limit_is_refused_in_plain_words(self):
    self.build_left_side()
    self.next_review()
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
    self.next_review()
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
    self.next_review()
    for name, value in SONATA_TUNE.items():
      if value:
        self.accept(name, value)
    self.next_review()
    for name, target in SONATA_FINDINGS.items():
      with self.subTest(name=name):
        self.assertEqual(self.accept(name, target)['status'], 'saved')
    self.assertEqual(self.values(), SONATA_TUNE | SONATA_FINDINGS)
    self.assertEqual(selected_manual(self.base.cp, self.base.params).locked, ())

  def test_bound_saved_report_replaces_pending_trial_and_stacks_while_parked(self):
    from openpilot.starpilot.flm.offroad_store import remember
    from openpilot.starpilot.flm.review_settings import review_settings
    self.select_sonata()
    b = self.base
    scope = b.fixture.scope
    row = dict(b.fixture.row, scope=scope.document(), state='ready_for_next_drive')
    pending = remember(None, row)
    b.params.put(KEY, pending, block=True)
    self.assertTrue(b.cache.claim_trial(row['analysis_sha256'], 'a' * 32))
    b.assessment = b.cache.put({'kind': 'completed_assessment', 'assessment': {
      'route': {'cp_sha256': scope.cp_sha256, 'source_sha256': b.source}, 'current_scope': scope.document(),
      'vehicle': str(b.cp.carFingerprint), 'review_settings_sha256': review_settings(b.cp, b.params)}})
    b.report['current']['fresh'] = False
    b.report['current']['details'].update({'Offroad assessment hash': b.assessment, 'Recorded coordinate recommendations': [
      ['ff_gain_left', 0., .005, 6, 'recorded_provisional_suggestion'],
      ['friction_threshold_mid', .0036, .006, 4, 'center_wander_unverified_tune']]})
    b.accept()
    self.assertEqual(self.values()['friction_threshold_fast'], 0.)
    b.accept('friction_threshold_mid', .006)
    before = b.raw()
    b.accept('friction_threshold_mid', .006)
    self.assertEqual(b.raw(), before)
    self.assertEqual(self.values()['ff_gain_left'], .005)
    self.assertEqual(self.values()['friction_threshold_mid'], .006)
    self.assertEqual(b.fixture.stored(), pending)

  def test_sonata_has_no_composed_feedforward_cap(self):
    # 17% gain + 8.7% turn-in boost is 1.257x stock at peak turn entry: refused on other controllers (above), saved on the Sonata.
    self.select_sonata()
    self.build_left_side()
    self.next_review()
    self.assertEqual(self.accept('turn_in_boost_left', .087)['status'], 'saved')
    self.assertEqual(self.values()['turn_in_boost_left'], .087)
    from openpilot.starpilot.flm.manual_coordinates import load
    self.assertEqual(load(self.base.cp, 'sonata', self.base.params)[1], 'configured')
