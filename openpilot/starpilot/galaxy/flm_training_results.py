"""Read-only optional-learner progress, separate from parked FLM operations."""
import hashlib
import secrets
import time

from openpilot.starpilot.flm.training_report import read_report, report_path


class FlmTrainingResults:
  def __init__(self, path=None, *, clock=time.monotonic_ns, params=None):
    self.clock = clock
    self.params = params
    self._archive = None
    self._retained = None
    self._display_key = secrets.token_bytes(16)
    try:
      self.path = report_path() if path is None else path
    except (OSError, ValueError):
      self.path = None

  def snapshot(self):
    scope = self._review_scope() if self.params is not None else None
    preference = self.preference() if self.params is not None else None
    vehicle = preference.get('vehicle') if preference and preference.get('valid') else None
    result = read_report(self.path, now_ns=self.clock(), expected_vehicle=vehicle) if self.path is not None else {
      "version": 1, "current": None, "history": []}
    if preference is not None:
      result['preference'] = preference
      from openpilot.starpilot.galaxy.flm_saved_settings import snapshot

      result['savedHistory'] = snapshot(self.params, result['preference'])
      if (scope and preference.get('valid') and preference.get('enabled') and preference.get('parked')
          and preference.get('controller') == 'torque' and result['savedHistory']['status'] == 'readable'
          and scope == self._review_scope()):
        result['reviewScope'] = scope
    return result

  def for_display(self):
    """Only the authenticated training page asks for history. Approval always reads snapshot() directly."""
    result = self.snapshot()
    scope = result.get('reviewScope')
    if scope and result['preference'].get('sonataController') and result.get('vehicle') in (None, result['preference']['vehicle']):
      from openpilot.starpilot.galaxy.flm_review_archive import ReviewArchive
      from openpilot.starpilot.galaxy.flm_review_checkpoint import RetainedReview

      if self._retained is None:
        self._retained = RetainedReview()
      if self._archive is None:
        self._archive = ReviewArchive()
      history = self._archive.read(self.params, result['preference'], scope)
      retained = self._retained.read(self.params, result)
      if (history or retained) and scope == self._review_scope():
        if history:
          result['historicalReview'] = {key: history[key] for key in ('version', 'groups')}
          result['steeringDrives'] = history['timeline']
        if retained:
          result['retainedReview'] = retained
    return result

  def _review_scope(self):
    """An opaque display boundary for this Galaxy process and parked setup. Never authorizes writes."""
    from capnp.lib.capnp import KjException
    from opendbc.car.structs import car
    from openpilot.starpilot.flm.offroad_store import KEY, MAX_BYTES
    from openpilot.starpilot.flm.review_settings import review_settings
    from openpilot.starpilot.lateral.controller_selection import DOCUMENT_KEY as MODE, MAX_DOCUMENT_BYTES as MODE_BYTES, selection_from_bytes
    from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES
    from openpilot.starpilot.saved_source import read_saved
    from openpilot.starpilot.schema_cache import inspect_cache

    try:
      if read_saved(self.params, 'IsOffroad', 1) != (b'1', True):
        return None
      key = 'CarParamsPersistent'
      raw, ok = read_saved(self.params, key, 1024 * 1024)
      payload = inspect_cache(key, raw).payload if ok and raw is not None else None
      if payload is None:
        return None
      with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
        settings = review_settings(cp, self.params)
        mode, ok = read_saved(self.params, MODE, MODE_BYTES)
        if not settings or not ok or selection_from_bytes(cp, mode).source == 'invalid':
          return None
      token = hashlib.blake2s(payload, key=self._display_key, digest_size=16)
      token.update(settings.encode())
      # The review settings deliberately exclude manual coordinates. A change to either saved
      # settings document (including an acceptance) also retires the previous display.
      for name, limit in ((DOCUMENT_KEY, MAX_DOCUMENT_BYTES), (KEY, MAX_BYTES)):
        raw, ok = read_saved(self.params, name, limit)
        if not ok:
          return None
        token.update(b'-' if raw is None else b'+' + len(raw).to_bytes(4, 'big') + raw)
      return token.hexdigest()
    except (OSError, RuntimeError, AttributeError, KeyError, TypeError, ValueError, OverflowError, KjException):
      return None

  def preference(self):
    from capnp.lib.capnp import KjException
    from opendbc.car.structs import car
    from openpilot.starpilot.lateral.learning_preferences import KEY, MAX_BYTES, LEGACY_KEY, read_preference
    from openpilot.starpilot.saved_source import read_saved
    from openpilot.starpilot.schema_cache import inspect_cache
    from openpilot.starpilot.ui.controller_feature import steering_controller

    unknown = {'version': 1, 'valid': False, 'enabled': None, 'parked': None, 'vehicle': None}
    try:
      offroad = read_saved(self.params, 'IsOffroad', 1)
      if not offroad[1] or offroad[0] not in (b'0', b'1'):
        return unknown
      parked = offroad[0] == b'1'
      key = 'CarParamsPersistent' if parked else 'CarParams'
      snapshots = {name: read_saved(self.params, name, limit) for name, limit in (
        (key, 1024 * 1024), (KEY, MAX_BYTES), (LEGACY_KEY, 1))}
      raw, readable = snapshots[key]
      if raw is None or not readable:
        return {**unknown, 'parked': parked}
      payload = inspect_cache(key, raw).payload if parked else raw
      if payload is None:
        return {**unknown, 'parked': parked}
      with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
        choice = read_preference(self.params, cp, preference_snapshot=snapshots[KEY], legacy_snapshot=snapshots[LEGACY_KEY])
        vehicle, not_car = str(cp.carFingerprint), bool(cp.notCar)
        controller = steering_controller(cp)
        # Direction labels describe the selected policy. Controller family alone
        # cannot distinguish the Sonata controller from this car's other modes.
        direction = {}
        if controller == 'torque' and vehicle == 'HYUNDAI_SONATA_HYBRID':
          from openpilot.starpilot.lateral.controller_selection import (
            ControllerMode, DOCUMENT_KEY, MAX_DOCUMENT_BYTES, selection_from_bytes,
          )
          raw_mode, ok = read_saved(self.params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
          selected = selection_from_bytes(cp, raw_mode)
          if (ok and selected.source != 'invalid' and selected.mode == ControllerMode.SONATA and
              (raw_mode, ok) == read_saved(self.params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)):
            direction['sonataController'] = True
      # A mode, vehicle or preference change invalidates this read as a whole.
      if (not_car or not choice.valid or offroad != read_saved(self.params, 'IsOffroad', 1) or
          any(snapshot != read_saved(self.params, name, 1024 * 1024 if name == key else MAX_BYTES if name == KEY else 1)
              for name, snapshot in snapshots.items())):
        return {**unknown, 'parked': parked}
      return {'version': 1, 'valid': True, 'enabled': choice.enabled, 'parked': parked, 'vehicle': vehicle, 'controller': controller, **direction}
    except (OSError, RuntimeError, AttributeError, TypeError, ValueError, OverflowError, KjException):
      return unknown

  def download(self):
    from openpilot.starpilot.galaxy.flm_diagnostics import download

    return download(self.snapshot(), self.params)
