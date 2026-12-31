"""Explicit parked manual coordinates, separate from learned history and authority."""

from dataclasses import dataclass
import hashlib
import json
import math
import time

from openpilot.starpilot.flm.canonical_surface_adapter import NAMES, MANIFEST_SHA256, coordinate_bounds


def context(cp, controller, *, recovered=False):
  from openpilot.starpilot.flm.runtime_adapter_registry import car_params_digest
  from openpilot.starpilot.lateral.controller_selection import ControllerMode
  if (str(cp.steerControlType) != 'torque' or cp.lateralTuning.which() != 'torque'
      or cp.passive or cp.notCar or cp.dashcamOnly):
    raise ValueError('Manual coordinates require an active torque controller')
  from openpilot.starpilot.flm.offroad_surface import ROUTE_MANIFEST_SHA256
  return car_params_digest(cp), str(ControllerMode(controller)), ROUTE_MANIFEST_SHA256 if recovered else MANIFEST_SHA256


def baseline_settings(cp, params):
  """Selected scalar/gain/geometry policy, excluding the recovered coordinates."""
  from dataclasses import replace
  from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES, parse_document, serialize_document, PlatformProfile, FieldChoice
  from openpilot.starpilot.saved_source import read_saved
  raw, readable = read_saved(params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
  if not readable:
    raise ValueError('Readable selected baseline settings required')
  if cp.lateralTuning.which() != 'torque':
    raise ValueError('Selected steering tune does not contain torque settings')
  tune = cp.lateralTuning.torque
  basis = (float(tune.latAccelFactor), float(tune.latAccelOffset), float(tune.friction))
  fingerprint = str(cp.carFingerprint)
  profiles = {} if raw is None else parse_document(raw)
  profile = profiles.get(fingerprint, PlatformProfile(basis, FieldChoice(), FieldChoice()))
  return hashlib.sha256(serialize_document({fingerprint: replace(profile, manual_coordinates=None)})).hexdigest()


@dataclass(frozen=True)
class ManualCoordinates:
  context: tuple[str, str, str]
  values: tuple[tuple[str, float], ...]
  compatibility: str = ''
  automatic: tuple[str, ...] | None = None
  acceptance_epoch: str = ''
  accepted_at_ns: tuple[tuple[str, int], ...] = ()

  @property
  def route_format(self):
    return bool(self.compatibility) or self.automatic is not None

  @property
  def seeds_auto_tune(self):
    # Sonata controller: auto tune has priority. A manual value is where Auto Learn starts for that
    # coordinate, never a lock; Auto Learn may move it further either way. Editing a manual value changes
    # the saved settings identity, so the next review starts a new chain from the edited values.
    return self.context[1] == 'sonata'

  @property
  def locked(self):
    if self.seeds_auto_tune:
      return ()
    # Zero has always meant Default in the editor, including older documents.
    return tuple(name for name, value in self.values if value != 0 and name not in (self.automatic or ()))

  @property
  def starting_values(self):
    return {name: value for name, value in self.values if value != 0}

  def matches_context(self, current):
    # Local profiles are already keyed by vehicle fingerprint. Explicitly
    # recovered backups retain their full compatibility binding.
    return self.context == current if self.compatibility else self.context[1:] == current[1:]

  def validate(self):
    from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds, RouteSurfaceEffects
    recovered = self.route_format
    if type(self.acceptance_epoch) is not str or self.acceptance_epoch and (
        self.automatic is None or len(self.acceptance_epoch) != 32 or self.acceptance_epoch.strip('0123456789abcdef')):
      raise ValueError('Invalid acceptance epoch')
    names = ROUTE_NAMES if recovered else NAMES
    if type(self.compatibility) is not str or self.compatibility and (len(self.compatibility) != 64 or self.compatibility.strip('0123456789abcdef')):
      raise ValueError('Recovered manual tune needs its selected steering identity')
    if self.automatic is not None and (type(self.automatic) is not tuple or
        self.automatic != tuple(name for name in ROUTE_NAMES if name in self.automatic)):
      raise ValueError('Accepted findings need unique ordered route coordinates')
    if (type(self.accepted_at_ns) is not tuple
        or any(type(row) is not tuple or len(row) != 2 or row[0] not in (self.automatic or ())
               or type(row[1]) is not int or not 0 < row[1] < 2**63 for row in self.accepted_at_ns)):
      raise ValueError('Invalid accepted finding recording cutoff')
    timestamps = dict(self.accepted_at_ns)
    if self.accepted_at_ns != tuple((name, timestamps[name]) for name in ROUTE_NAMES if name in timestamps):
      raise ValueError('Accepted finding cutoffs must be unique and ordered')
    if (type(self.context) is not tuple or len(self.context) != 3
        or any(type(v) is not str for v in self.context)
        or any(len(self.context[i]) != 64 or self.context[i].strip('0123456789abcdef') for i in (0, 2))
        or not self.context[1] or len(self.context[1]) > 32 or not self.context[1].isascii()
        or type(self.values) is not tuple or len(self.values) != len(names)):
      raise ValueError('Invalid manual coordinate context')
    from openpilot.starpilot.lateral.controller_selection import ControllerMode
    ControllerMode(self.context[1])
    for name, row in zip(names, self.values, strict=True):
      if type(row) is not tuple or len(row) != 2 or row[0] != name:
        raise ValueError('Exactly thirty ordered manual coordinates required')
      low, high = route_bounds(name) if recovered else coordinate_bounds(name)
      if type(row[1]) not in (int, float) or not math.isfinite(row[1]) or not low <= row[1] <= high:
        raise ValueError('Manual coordinate outside the selected envelope')
    # Validate the complete composed surface as well as each individual value.
    from openpilot.starpilot.flm.canonical_surface_adapter import CanonicalSurfaceEffects
    effects = RouteSurfaceEffects if recovered else CanonicalSurfaceEffects
    kwargs = {'controller_mode': self.context[1]} if recovered else {}
    if self.automatic is not None:
      from openpilot.starpilot.flm.offroad_surface import revision_for_manual
      kwargs['revision'] = revision_for_manual(self)
    effects(dict(self.values[:1]), self.digest(), accumulated=dict(self.values), **kwargs)
    return self

  def digest(self):
    payload = (self.context, self.values, self.compatibility) if self.compatibility else (self.context, self.values)
    if self.automatic is not None:
      payload = (payload, self.automatic)
    if self.acceptance_epoch:
      payload = (payload, self.acceptance_epoch)
    return hashlib.sha256(json.dumps(payload, separators=(',', ':'), allow_nan=False).encode()).hexdigest()

  def document(self):
    self.validate()
    return dict(context=list(self.context), values=dict(self.values), **({'compatibility': self.compatibility} if self.compatibility else {}),
                **({'automatic': list(self.automatic)} if self.automatic is not None else {}),
                **({'acceptanceEpoch': self.acceptance_epoch} if self.acceptance_epoch else {}),
                **({'accepted_at_ns': dict(self.accepted_at_ns)} if self.accepted_at_ns else {}))

  @classmethod
  def from_document(cls, value):
    if (type(value) is not dict or not {'context', 'values'} <= set(value) <= {'context', 'values', 'compatibility', 'automatic', 'acceptanceEpoch', 'accepted_at_ns'}
        or type(value['context']) is not list
        or type(value['values']) is not dict):
      raise ValueError('Invalid manual coordinate document')
    from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
    if 'automatic' in value and type(value['automatic']) is not list:
      raise ValueError('Accepted finding coordinates must be a list')
    names = ROUTE_NAMES if value.get('compatibility') or 'automatic' in value else NAMES
    if set(value['values']) != set(names):
      raise ValueError('Complete manual coordinates required')
    automatic = tuple(value['automatic']) if 'automatic' in value else None
    timestamps = value.get('accepted_at_ns', {})
    if type(timestamps) is not dict or not set(timestamps) <= set(automatic or ()):
      raise ValueError('Invalid accepted finding recording cutoff')
    cutoffs = tuple((name, timestamps[name]) for name in ROUTE_NAMES if name in timestamps)
    return cls(tuple(value['context']), tuple((n, value['values'][n]) for n in names),
               value.get('compatibility', ''), automatic, value.get('acceptanceEpoch', ''), cutoffs).validate()


class ManualEffects:
  """Human-selected bounded math; never a live trial or a native permission."""

  def __init__(self, profile):
    from openpilot.starpilot.flm.canonical_surface_adapter import CanonicalSurfaceEffects
    if type(profile) is not ManualCoordinates:
      raise ValueError('Typed manual coordinates required')
    profile.validate()
    self.profile = profile
    from openpilot.starpilot.flm.offroad_surface import RouteSurfaceEffects
    effects = RouteSurfaceEffects if profile.route_format else CanonicalSurfaceEffects
    kwargs = {'controller_mode': profile.context[1]} if profile.route_format else {}
    if profile.automatic is not None:
      from openpilot.starpilot.flm.offroad_surface import revision_for_manual
      kwargs['revision'] = revision_for_manual(profile)
    self.source = effects(dict(profile.values[:1]), profile.digest(), accumulated=dict(profile.values), **kwargs)
    if effects is CanonicalSurfaceEffects and profile.context[1] == 'sonata':
      # A Sonata manual tune in the older canonical format: no composed FF cap either (see offroad_surface.py).
      self.source.unbounded_sonata_ff = True
      self.source.stays_when_limited = True
    self.original_effect_anchor = self.source.original_effect_anchor

  def compatible(self, cp, ci, controller, params=None):
    if not self.profile.compatibility:
      return True
    from openpilot.starpilot.flm.runtime_adapter_registry import digest
    try:
      if params is None:
        return False
      value = saved_compatibility(cp, ci, controller, params, self.profile.compatibility)
      return self.profile.compatibility == digest(value)
    except (OSError, ValueError, TypeError, AttributeError, KeyError):
      return False

  def begin_frame(self):
    self.source.begin_frame(time.monotonic_ns())

  def selected_stage(self, *args, **kwargs):
    return self.source.selected_stage(*args, **kwargs)

  def selected_friction(self, *args, **kwargs):
    return self.source.selected_friction(*args, **kwargs)

  def selected_deadzone(self, *args, **kwargs):
    return self.source.selected_deadzone(*args, **kwargs)

  def selected_output(self, *args, **kwargs):
    return self.source.selected_output(*args, **kwargs)


def load(cp, controller, params=None):
  """Load once at controller startup. Unreadable is distinct from absent."""
  from openpilot.common.params import Params
  from openpilot.starpilot.saved_source import read_saved
  from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES, parse_document
  params = Params() if params is None else params
  raw, readable = read_saved(params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
  if not readable:
    return None, 'unreadable'
  if raw is None:
    return None, 'not_configured'
  try:
    profile = parse_document(raw).get(str(cp.carFingerprint))
    manual = None if profile is None else profile.manual_coordinates
    if profile is None or manual is None or not any(v for _, v in manual.values):
      return None, 'not_configured'
    tune = cp.lateralTuning.torque
    if (profile.basis != (float(tune.latAccelFactor), float(tune.latAccelOffset), float(tune.friction))
        or profile.active_legacy_flm or not manual.matches_context(context(cp, controller, recovered=manual.route_format))):
      return None, 'context_changed'
    return ManualEffects(manual), 'configured'
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError, UnicodeError):
    return None, 'invalid'


def selected_manual(cp, params):
  from openpilot.starpilot.lateral.controller_selection import read_selection
  from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES, parse_document
  from openpilot.starpilot.saved_source import read_saved

  raw, readable = read_saved(params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
  if not readable:
    raise ValueError('Unreadable manual coordinate settings')
  if raw is None:
    return None
  profile = parse_document(raw).get(str(cp.carFingerprint))
  if profile is None or profile.manual_coordinates is None:
    return None
  owner, status = load(cp, read_selection(params, cp).mode, params)
  if status == 'context_changed':
    raise ValueError('Saved changes belong to a different steering setup. Open Your tune to switch back or reset your changes.')
  if status not in ('configured', 'not_configured'):
    raise ValueError('Manual coordinate settings require review: ' + status)
  return None if owner is None else owner.profile


def saved_compatibility(cp, ci, controller, params, expected):
  from openpilot.starpilot.flm.runtime_adapter_registry import compatibility_for, digest
  settings = baseline_settings(cp, params)
  value = dict(compatibility_for(cp, ci, controller), settings_sha256=settings)
  if expected and cp.brand == 'gm' and digest(value) != expected:
    alternate = dict(compatibility_for(cp, ci, controller, optimized_gm=True), settings_sha256=settings)
    if digest(alternate) == expected:
      return alternate
  return value
