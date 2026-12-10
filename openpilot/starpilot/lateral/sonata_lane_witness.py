import math


def lane_center(model):
  """Signed near-lane center in meters. Require two parallel, plausible near-field markings."""
  try:
    if not all(model.laneLineProbs[i] >= .85 and 0 <= model.laneLineStds[i] <= .25 for i in (1, 2)):
      return None
    left, right = model.laneLines[1], model.laneLines[2]
    widths, centers = [], []
    for i in (0, 4, 8):
      xy = (left.x[i], right.x[i], left.y[i], right.y[i])
      if not all(math.isfinite(v) for v in xy) or abs(xy[0] - xy[1]) > .5:
        return None
      widths.append(xy[3] - xy[2])
      centers.append((xy[2] + xy[3]) / 2)
    if not all(2.8 <= w <= 4.2 for w in widths) or max(widths) - min(widths) > .20:
      return None
    if abs(left.x[0]) > .8 or abs(centers[0]) > .60 or max(centers) - min(centers) > .30:
      return None
    return centers[0]
  except (AttributeError, IndexError, TypeError, ValueError):
    return None
