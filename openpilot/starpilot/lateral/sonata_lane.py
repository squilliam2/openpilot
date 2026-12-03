"""Sonata keeps a reference from one reliable line and uses its own steering tune at highway speed."""
from openpilot.starpilot.lateral.lane_centering import STRENGTH_BASELINE, LaneCenteringSettings

LANE_SETTINGS = LaneCenteringSettings(enabled=True, strength=STRENGTH_BASELINE, single_line_only=True)
HIGHWAY_GAIN = 1.0  # Unity passes the model curvature through (0% smoothing).


def built_in(selection) -> bool:
  """True when the steering controller chosen for this drive is the Sonata Controller (controller_selection)."""
  try:
    from openpilot.starpilot.lateral.controller_selection import ControllerMode
    return selection is not None and selection.mode == ControllerMode.SONATA
  except Exception:
    return False
