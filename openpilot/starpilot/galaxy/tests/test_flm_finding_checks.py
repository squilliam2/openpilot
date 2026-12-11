"""Galaxy offers Accept only for findings the device would save (owner, Dec 11: "45 mph center response" said
"This setting changed since the finding" on every press, with nothing ever reviewed again)."""
from dataclasses import replace
from pathlib import Path
import http.client
import json
import threading
import unittest

from openpilot.starpilot.flm.manual_coordinates import selected_manual
from openpilot.starpilot.galaxy.flm_acceptance import ORPHANED_TUNE, accept_finding, finding_checks
from openpilot.starpilot.galaxy.tests.test_flm_acceptance import TestFindingAcceptance
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY

RECOMMENDATIONS = 'Recorded coordinate recommendations'


class TestFindingChecks(unittest.TestCase):
  setUp = TestFindingAcceptance.setUp
  accept = TestFindingAcceptance.accept
  raw = TestFindingAcceptance.raw

  def checks(self, authorized=lambda: True):
    return finding_checks(self.settings, self.reports, authorized=authorized)['checks']

  def test_a_finding_that_saves_is_offered_and_checking_writes_nothing(self):
    before = self.raw()
    self.assertEqual(self.checks(), [['ff_gain_left', .005, None]])
    self.assertEqual(self.raw(), before)
    self.accept()
    self.assertEqual(dict(selected_manual(self.cp, self.params).values)['ff_gain_left'], .005)

  def test_a_changed_setting_says_both_values_before_the_user_presses_accept(self):
    self.report['current']['details'][RECOMMENDATIONS] = [['ff_gain_left', .002, .005, 6, 'recorded_provisional_suggestion']]
    before = self.raw()
    [[name, target, refusal]] = self.checks()
    self.assertEqual((name, target), ('ff_gain_left', .005))
    self.assertIn('it is now 0.00%', refusal)
    self.assertIn('measured at 0.20%', refusal)
    with self.assertRaisesRegex(ValueError, 'it is now 0.00%'):
      self.accept()
    self.assertEqual(self.raw(), before)

  def test_values_are_shown_in_the_units_galaxy_shows(self):
    from openpilot.starpilot.galaxy.flm_acceptance import _shown
    self.assertEqual(_shown('center_response_45_mph', .03), '3.00%')
    self.assertEqual(_shown('sonata_highway_midpoint', .05), '1.6 mph')
    self.assertEqual(_shown('sonata_predictor_delay', -.1), '-20.0 ms')
    self.assertEqual(_shown('sonata_lane_bias', .25), '10.0 cm')

  def test_a_learned_tune_left_behind_by_new_car_parameters_is_named(self):
    from openpilot.starpilot.flm.offroad_store import KEY, remember
    # The learned row was saved under other CarParams (a software update changed them), so the device does not
    # apply it and the finding's baseline (.0036) no longer matches the value in use (0).
    orphan = replace(self.fixture.scope, cp_sha256='f' * 64)
    self.params.put(KEY, remember(None, dict(self.fixture.row, scope=orphan.document())), block=True)
    self.report['current']['details'][RECOMMENDATIONS] = [['friction_threshold_mid', .0036, .004, 6, 'recorded_provisional_suggestion']]
    before = self.raw()
    self.assertEqual(self.checks(), [['friction_threshold_mid', .004, ORPHANED_TUNE]])
    with self.assertRaisesRegex(ValueError, 'different car parameters'):
      self.accept('friction_threshold_mid', .004)
    self.assertEqual(self.raw(), before)
    # Only a nonzero baseline the old row holds points to it; the row in use is never called orphaned.
    from openpilot.starpilot.galaxy.flm_acceptance import _orphaned_learned_value
    from openpilot.starpilot.flm.offroad_store import KEY
    from openpilot.starpilot.saved_source import read_saved
    stored = read_saved(self.params, KEY, 1 << 20)[0]
    self.assertTrue(_orphaned_learned_value(stored, self.fixture.scope, 'friction_threshold_mid', .0036))
    self.assertFalse(_orphaned_learned_value(stored, self.fixture.scope, 'ff_gain_left', 0.))
    self.assertFalse(_orphaned_learned_value(stored, self.fixture.scope, 'friction_threshold_mid', .004))
    self.assertFalse(_orphaned_learned_value(stored, orphan, 'friction_threshold_mid', .0036), 'the row in use is not orphaned')

  def test_unofferable_rows_are_not_checked_and_a_driving_car_refuses_every_finding(self):
    details = self.report['current']['details']
    details[RECOMMENDATIONS] = [['ff_gain_left', 0., .005, 6, 'recorded_provisional_suggestion'],
                                ['ff_gain_right', 0., .005, 6, 'conflicting_recorded_candidates'],
                                ['not_a_setting', 0., .005, 6, 'recorded_provisional_suggestion']]
    self.assertEqual(self.checks(), [['ff_gain_left', .005, None]])
    context = self.fixture.fixture.context.value
    self.fixture.fixture.context.value = replace(context, parked=False)
    try:
      [[_, _, refusal]] = self.checks()
      self.assertRegex(refusal, 'Park')
    finally:
      self.fixture.fixture.context.value = context

  def test_dry_run_matches_accept_for_every_refusal(self):
    for change in ('stale', 'wrong_vehicle', 'disabled', 'onroad'):
      with self.subTest(change=change):
        context = self.fixture.fixture.context.value
        preference = self.params.get('SteeringLearningPreferences')
        original = json.loads(json.dumps(self.report))
        if change == 'stale':
          self.report['current']['fresh'] = False
        elif change == 'wrong_vehicle':
          self.report['vehicle'] = 'other'
        elif change == 'disabled':
          from openpilot.starpilot.lateral.learning_preferences import replace_preference
          self.params.put('SteeringLearningPreferences', replace_preference(None, self.cp, False), block=True)
        else:
          self.fixture.fixture.context.value = replace(context, parked=False)
        try:
          [[_, _, refusal]] = self.checks()
          with self.assertRaises(ValueError) as raised:
            self.accept()
          self.assertEqual(refusal, str(raised.exception))
        finally:
          self.report = original
          self.fixture.fixture.context.value = context
          if preference is None:
            self.params.remove('SteeringLearningPreferences')
          else:
            self.params.put('SteeringLearningPreferences', preference, block=True)

  def test_http_check_needs_a_session_and_saves_nothing(self):
    from openpilot.starpilot.galaxy.access import GalaxyAccessOwner
    from openpilot.starpilot.galaxy.server import make_server
    access = GalaxyAccessOwner(Path(self.params.get_param_path(DOCUMENT_KEY)).parent.parent / 'check-access')
    self.assertTrue(access.configure('password123', lambda: True))
    server = make_server(port=0, owner=access, settings=self.settings, training_results=self.reports)
    worker = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': .01}, daemon=True)
    worker.start()
    def close():
      server.shutdown()
      worker.join(timeout=2)
      server.server_close()
    self.addCleanup(close)
    def post(path, body, cookie='', origin=None):
      connection = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
      try:
        connection.request('POST', path, body=json.dumps(body), headers={'Cookie': cookie, 'Content-Type': 'application/json',
                           'Origin': origin or f'http://127.0.0.1:{server.server_port}'})
        response = connection.getresponse()
        return response.status, dict(response.headers), json.loads(response.read())
      finally:
        connection.close()
    endpoint = '/api/settings/flm-finding/check'
    before = self.raw()
    self.assertEqual(post(endpoint, {})[0], 401)
    _, headers, _ = post('/api/auth/login', {'password': 'password123'})
    cookie = headers['Set-Cookie'].split(';')[0]
    self.assertEqual(post(endpoint, {}, cookie, 'https://wrong.invalid')[0], 403)
    status, _, result = post(endpoint, {}, cookie)
    self.assertEqual((status, result), (200, {'checks': [['ff_gain_left', .005, None]]}))
    self.assertEqual(self.raw(), before)


if __name__ == '__main__':
  unittest.main()
