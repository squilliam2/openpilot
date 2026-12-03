"""Sonata controller (owner's car): lane keeping that does not depend on the Lane Centering or Highway Smoothing
switches.

Owner (Dec 2): "I want this one lane line feature specifically built into the sonata controller. I dont want to rely on
the lane centering toggle and highway smoothing toggle to stay centered and have good steering."

With the Sonata controller selected, controlsd always uses:
- StarPilot's lane-centering correction with the settings below, whatever the Lane Centering switch says. When two lane
  lines become one (the lane widens or splits), it keeps the distance to the remaining line that the car had while both
  were visible (lane_tracking.SingleLineTracker: it remembers the lane width for 5 s / 75 m, otherwise holds 1.7 m from
  the line) instead of following the driving model into the wider space and coming back sharply when the second line
  returns. With two clear lines it adds a small, bounded pull toward the centre (no pull within 8 cm), which the
  driving model's own path can override when it is confident (E2E authority 0.5). Paused while a turn signal is on.
- Highway Smoothing (above about 40 mph) at full strength, whatever its setting says.
Other controllers keep following the switches.
"""
from openpilot.starpilot.lateral.lane_centering import STRENGTH_BASELINE, LaneCenteringSettings

LANE_SETTINGS = LaneCenteringSettings(enabled=True, offset_m=0.0, e2e_authority=0.5, pause_on_signal=True,
                                      strength=STRENGTH_BASELINE)
HIGHWAY_GAIN = 1.0  # Highway Smoothing level 10 of 10


def built_in(selection) -> bool:
  """True when the steering controller chosen for this drive is the Sonata Controller (controller_selection)."""
  try:
    from openpilot.starpilot.lateral.controller_selection import ControllerMode
    return selection is not None and selection.mode == ControllerMode.SONATA
  except Exception:
    return False
