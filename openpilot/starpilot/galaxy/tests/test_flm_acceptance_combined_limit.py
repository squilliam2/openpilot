"""A finding refused by StarPilot's combined 25% check says what to do and changes nothing (besttest)."""
import unittest

from openpilot.starpilot.flm.combined_limit import within_combined_limit
from openpilot.starpilot.flm.manual_coordinates import selected_manual
from openpilot.starpilot.flm.offroad_store import KEY
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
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
