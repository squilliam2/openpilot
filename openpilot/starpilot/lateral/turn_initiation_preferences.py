"""Independent opt-in; legacy LaneChangePreferences bytes are never changed."""
import os

from openpilot.starpilot.saved_source import read_saved

KEY = "AutomaticTurnInitiation"
REFRESH_NS = 1_000_000_000
# One-time marker (outside the native key table, so prebuilt releases need no new key).
SONATA_DEFAULT_MARKER = "SonataTurnInitiationDefault"


def saved(params):
  raw, readable = read_saved(params, KEY, 8)
  return raw, readable and raw in (None, b"0", b"1")


class TurnInitiationPreference:
  def __init__(self, params):
    self.params = params
    self.last_read_ns = None
    self.requested = self.applied = False

  def sample(self, now_ns, *, signaling=False, maneuver_active=False):
    if type(now_ns) is not int or now_ns <= 0 or (self.last_read_ns is not None and now_ns < self.last_read_ns):
      self.last_read_ns = None
      self.requested = self.applied = False
      return False
    if self.last_read_ns is None or now_ns - self.last_read_ns >= REFRESH_NS:
      raw, valid = saved(self.params)
      self.requested = bool(valid and raw == b"1")
      self.last_read_ns = now_ns
    if not self.requested:
      self.applied = False
    elif not signaling and not maneuver_active:
      self.applied = True
    return self.applied


def apply_sonata_default(params, CP) -> bool:
  """Sonata Hybrid: start with Automatic Turn Initiation on, once.

  With it off, a signaled turn never reaches the driving model as a turn, so the car waits for the driver to
  start every turn. The switch is flipped on a single time (the marker records it); turning it off again in
  Galaxy (Lane Change > Automatic Turn Initiation) sticks. Other vehicles are never touched.
  """
  from openpilot.starpilot.lateral.controller_selection import policy_for

  try:
    if policy_for(CP) != 'sonata_hybrid':
      return False
    marker = params.get_param_path(SONATA_DEFAULT_MARKER)
    if os.path.lexists(marker):
      return False
    raw, valid = saved(params)
    if not valid:
      return False
    if raw in (None, b"0"):
      params.put_bool(KEY, True, block=True)
    temporary = marker + ".tmp"
    with open(temporary, "wb") as sink:
      sink.write(b"1")
      sink.flush()
      os.fsync(sink.fileno())
    os.replace(temporary, marker)
    return True
  except (OSError, AttributeError, TypeError, ValueError):
    return False
