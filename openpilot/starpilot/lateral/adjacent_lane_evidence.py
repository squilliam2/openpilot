"""Same-frame adjacent lane geometry for lane change admission."""

import bisect
import math
from statistics import median

from openpilot.selfdrive.modeld.constants import ModelConstants


def _points(line):
  xs, ys = list(line.x), list(line.y)
  if (len(xs) != ModelConstants.IDX_N or len(ys) != ModelConstants.IDX_N or
      not all(math.isfinite(value) for value in xs + ys) or
      any(b <= a for a, b in zip(xs, xs[1:], strict=False))):
    return None
  return xs, ys


def _at(points, x):
  xs, ys = points
  if x <= xs[0]:
    return ys[0]
  if x >= xs[-1]:
    return ys[-1]
  index = bisect.bisect_left(xs, x)
  ratio = (x - xs[index - 1]) / (xs[index] - xs[index - 1])
  return ys[index - 1] + ratio * (ys[index] - ys[index - 1])


def adjacent_lane_available(model, direction: int, minimum_width_m: float) -> bool:
  """Compare median adjacent width with the saved minimum."""
  try:
    if not math.isfinite(minimum_width_m) or not 0 <= minimum_width_m <= 4.572 or direction not in (-1, 1):
      return False
    inner, outer, edge = ((1, 0, 0) if direction == -1 else (2, 3, 1))
    if (len(model.laneLines) != 4 or len(model.roadEdges) != 2 or len(model.laneLineProbs) != 4 or
        len(model.laneLineStds) != 4 or len(model.roadEdgeStds) != 2):
      return False
    if (not all(math.isfinite(value) and 0 <= value <= 1 for value in model.laneLineProbs) or
        not all(math.isfinite(value) and value >= 0 for value in list(model.laneLineStds) + list(model.roadEdgeStds))):
      return False
    inner_points = _points(model.laneLines[inner])
    outer_points = _points(model.laneLines[outer])
    edge_points = _points(model.roadEdges[edge])
    if inner_points is None or outer_points is None or edge_points is None:
      return False
    xs, ys = inner_points
    lane_distances = [abs(y - _at(outer_points, x)) for x, y in zip(xs, ys, strict=True)]
    edge_distances = [abs(y - _at(edge_points, x)) for x, y in zip(xs, ys, strict=True)]
    if not all(math.isfinite(value) for value in lane_distances + edge_distances):
      return False
    width = median(lane_distances)
    if median(edge_distances) < width:
      width = 0.0
    return width >= minimum_width_m
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return False


def nearby_adjacent_lane_available(model, direction: int, minimum_width_m: float, speed_mps: float) -> bool:
  """Require a visible, ordered corridor immediately beside the car."""
  try:
    if not (direction in (-1, 1) and 0 <= minimum_width_m <= 4.572 and math.isfinite(speed_mps) and speed_mps >= 0):
      return False
    inner, outer, edge = (1, 0, 0) if direction == -1 else (2, 3, 1)
    for index, confidence in ((inner, .6), (outer, .5)):
      if not (confidence <= model.laneLineProbs[index] <= 1 and 0 <= model.laneLineStds[index] <= .35):
        return False
    inside, outside = _points(model.laneLines[inner]), _points(model.laneLines[outer])
    if inside is None or outside is None:
      return False
    horizon = min(max(speed_mps * .65, 8.), 16.)
    probes = (3., (3. + horizon) / 2, horizon)
    if any(points[0][0] > probes[0] or points[0][-1] < horizon for points in (inside, outside)):
      return False

    position = [_at(inside, x) for x in probes]
    width = [direction * (_at(outside, x) - y) for x, y in zip(probes, position, strict=True)]
    if not (.15 <= direction * position[0] <= 3.0 and
            all(max(2.3, minimum_width_m) <= w <= 4.8 for w in width) and max(width) - min(width) <= .75):
      return False
    edge_std = model.roadEdgeStds[edge]
    if not math.isfinite(edge_std) or edge_std < 0.:
      return False
    if edge_std <= .35:
      boundary = _points(model.roadEdges[edge])
      if boundary is None or boundary[0][0] > probes[0] or boundary[0][-1] < horizon:
        return False
      if any(direction * (_at(boundary, x) - _at(outside, x)) < -.2 for x in probes):
        return False
    return True
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return False
