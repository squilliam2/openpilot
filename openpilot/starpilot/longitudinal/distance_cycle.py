"""Sonata Hybrid with openpilot longitudinal: four following settings on the distance button, as with the car's cruise.

The car's own cruise steps through four gaps. openpilot's distance button steps through three personalities
(Relaxed, Standard, Aggressive). StarPilot's shortest setting, Traffic (0.75 s), is Traffic Mode, which was reachable
only from the onroad Favorites. Here one press steps:

  Relaxed -> Standard -> Aggressive -> Traffic -> Relaxed

Traffic keeps Aggressive saved underneath, so leaving it lands on Relaxed as the next step in the cycle. Traffic Mode
can change only while openpilot is engaged with longitudinal control (`ui_action.current_authority`); when it cannot,
the press steps the three personalities as before, so the button never does nothing.
"""
from collections.abc import Callable

from opendbc.car.hyundai.values import CAR

AGGRESSIVE, STANDARD, RELAXED = 0, 1, 2
CONFIRM_NS = 1_000_000_000  # a Traffic Mode change counts as made this long, until the planner's state reports it


def eligible(cp) -> bool:
  try:
    return bool(cp is not None and cp.carFingerprint == CAR.HYUNDAI_SONATA_HYBRID and cp.openpilotLongitudinalControl)
  except AttributeError:
    return False


def next_step(personality: int, traffic: bool) -> tuple[int | None, bool]:
  """(personality to save or None to keep it, whether to toggle Traffic Mode) for one press."""
  if traffic:
    return RELAXED, True
  if personality == AGGRESSIVE:
    return None, True
  return (personality - 1) % 3, False


class DistanceCycle:
  def __init__(self):
    self.expected: tuple[bool, int] | None = None  # (Traffic Mode on, until) after a change this press made

  def traffic(self, observed: bool, now_ns: int) -> bool:
    """Traffic Mode as reported, or as just requested until the report catches up (a quick second press)."""
    if self.expected is not None:
      value, until = self.expected
      if observed == value or not 0 <= until - now_ns <= CONFIRM_NS:
        self.expected = None
      else:
        return value
    return observed

  def press(self, personality: int, observed_traffic: bool, now_ns: int, *,
            set_personality: Callable[[int], bool], toggle_traffic: Callable[[], bool]) -> bool:
    traffic = self.traffic(observed_traffic, now_ns)
    target, toggle = next_step(personality, traffic)
    if toggle and toggle_traffic():
      self.expected = (not traffic, now_ns + CONFIRM_NS)
      return True if target is None else bool(set_personality(target))
    # Traffic Mode cannot change now: step the three personalities.
    return bool(set_personality((personality - 1) % 3))
