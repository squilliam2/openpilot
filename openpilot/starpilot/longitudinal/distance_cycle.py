"""Sonata Hybrid with openpilot longitudinal: four following settings on the distance button, as with the car's cruise.

The car's own cruise steps through four gaps. openpilot's distance button steps through three personalities
(Relaxed, Standard, Aggressive). StarPilot's shortest setting, Traffic (0.75 s), is Traffic Mode, which was reachable
only from the onroad Favorites. Here one press steps:

  Relaxed -> Standard -> Aggressive -> Traffic -> Relaxed

Traffic keeps Aggressive saved underneath, so leaving it lands on Relaxed as the next step in the cycle. Traffic Mode
can change only while openpilot is engaged with longitudinal control (`ui_action.current_authority`); when it cannot,
the press steps the three personalities if Traffic is off. Wait for a fresh planner acknowledgement before saving
Relaxed on exit. A second press while an action is outstanding cannot issue a competing toggle.
"""
from collections.abc import Callable
from dataclasses import dataclass

from opendbc.car.hyundai.values import CAR

AGGRESSIVE, STANDARD, RELAXED = 0, 1, 2
CONFIRM_NS = 1_000_000_000  # maximum wait for a planner acknowledgement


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


@dataclass(frozen=True)
class PendingTraffic:
  enabled: bool
  sent_ns: int
  personality: int


class DistanceCycle:
  def __init__(self):
    self.pending: PendingTraffic | None = None

  def _expire(self, now_ns: int) -> None:
    if self.pending is not None and not 0 <= now_ns - self.pending.sent_ns <= CONFIRM_NS:
      self.pending = None

  def observe(self, traffic: bool, observed_ns: int, now_ns: int, *, personality: int | None,
              set_personality: Callable[[int], bool]) -> None:
    """Only the planner's validated post-press state can complete a transition."""
    self._expire(now_ns)
    pending = self.pending
    if pending is None or not pending.sent_ns < observed_ns <= now_ns or traffic != pending.enabled:
      return
    self.pending = None
    if not traffic and personality == pending.personality:
      set_personality(RELAXED)

  def press(self, personality: int, observed_traffic: bool, now_ns: int, *,
            set_personality: Callable[[int], bool], toggle_traffic: Callable[[], bool]) -> bool:
    self._expire(now_ns)
    if self.pending is not None:
      return False
    target, toggle = next_step(personality, observed_traffic)
    if not toggle:
      return bool(set_personality(target))
    if toggle_traffic():
      self.pending = PendingTraffic(not observed_traffic, now_ns, personality)
      return True
    # No longitudinal authority to enter Traffic. Never step the saved personality under active Traffic.
    return not observed_traffic and bool(set_personality(RELAXED))
