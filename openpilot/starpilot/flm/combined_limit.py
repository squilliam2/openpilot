"""Keep drive findings inside StarPilot's combined 25% route envelope (besttest).

Each finding changes one setting, but a saved tune is checked as a whole: RouteSurfaceEffects refuses a tune whose
left or right FF adjustments could add up past 25%, or whose friction-threshold curve could leave its 25% band.
A finding that would break that check can never be accepted, so the overall review offers the largest step toward
it, in 0.1% steps, that still passes, or holds it back when there is no room. The check itself is StarPilot's,
unchanged; this only asks it before a finding is shown.
"""
import math

from openpilot.starpilot.flm.offroad_surface import NAMES, ROUTE_NAMES, RouteSurfaceEffects

STEP = 0.001  # Galaxy shows these values to 0.1%
_REVISION = '0' * 64  # the envelope checks do not depend on the source baseline revision


def limit_issue(values):
  """StarPilot's refusal for this complete route profile, or None if it would be accepted."""
  try:
    RouteSurfaceEffects({NAMES[0]: values[NAMES[0]]}, _REVISION, accumulated={name: values[name] for name in ROUTE_NAMES})
  except ValueError as error:
    return str(error)
  return None


def within_combined_limit(current, name, target):
  """The target, or the largest 0.1% step from current toward it that the combined check accepts, or None.

  Moving one setting toward its target only ever raises the combined total or only ever lowers it, so the
  accepted steps are the ones up to some size; a bisection finds the largest. A current profile that is already
  refused is left alone: the target is returned and the accept check reports the refusal.
  """
  if limit_issue(current) is not None or limit_issue(current | {name: target}) is None:
    return target
  base = current[name]
  direction = 1.0 if target > base else -1.0
  steps = math.floor(abs(target - base) / STEP + 1e-9)
  fits = lambda count: limit_issue(current | {name: round(base + direction * count * STEP, 12)}) is None
  low, high = 0, steps  # fits(low) holds: the current profile is accepted
  while low < high:
    middle = (low + high + 1) // 2
    if fits(middle):
      low = middle
    else:
      high = middle - 1
  return round(base + direction * low * STEP, 12) if low else None


SIDE_SETTINGS = {
  side: ('ff_gain_' + side, 'turn_in_boost_' + side, 'unwind_taper_' + side, 'center_taper_max', 'highway_center_taper_max',
         'curvy_turn_in_trim_' + side, 'curvy_unwind_floor_relief_' + side, 'curvy_unwind_extra_reduction_' + side,
         'crawl_turn_in_ff_boost_' + side)
  for side in ('left', 'right')
}


def refusal_message(issue, parameter):
  """Plain words for a refused accept, naming what to change."""
  if issue == 'Composed route FF envelope exceeds 25%':
    sides = [side for side, names in SIDE_SETTINGS.items() if parameter in names]
    side = sides[0] if len(sides) == 1 else 'left or right'
    return (f'Accepting this would take your combined {side}-side steering adjustments past StarPilot’s 25% limit, so nothing was '
            f'changed. Lower another {side}-side steering setting first to make room, or keep the current value.')
  if issue == 'Composed route threshold profile exceeds original 25% envelope':
    return ('Accepting this would take the steering threshold curve and its turn-in and unwind adjustments past StarPilot’s 25% '
            'limit, so nothing was changed. Lower another threshold setting first to make room, or keep the current value.')
  return None
