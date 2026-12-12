"""Keep drive findings within the selected controller’s route envelope.

A saved tune is checked as a whole. Use the selected controller's profile
validation before offering a bounded step in the review.
"""
import math

from openpilot.starpilot.flm.offroad_surface import (
  HIGHWAY_MIDPOINT, HIGHWAY_WIDTH, NAMES, RouteSurfaceEffects, SONATA_CENTER_NAMES, SONATA_STEADY_SIDES, SONATA_TURN_PHASES,
)

STEP = 0.001  # Galaxy shows these values to 0.1%
_REVISION = '0' * 64  # the envelope checks do not depend on the source baseline revision


def limit_issue(values, *, controller_mode=''):
  """The validation error for this complete route profile, or None if it would be accepted."""
  try:
    RouteSurfaceEffects({NAMES[0]: values[NAMES[0]]}, _REVISION, accumulated=values,
                        controller_mode=controller_mode)
  except ValueError as error:
    return str(error)
  return None


def within_combined_limit(current, name, target, *, controller_mode=''):
  """The target, or the largest 0.1% step from current toward it that the combined check accepts, or None.

  The original check has one valid interval per setting, so bisection finds the furthest step.
  Sonata admits profiles using either check, so try the bounded steps from furthest to nearest.
  A target that repairs an invalid profile is also allowed.
  """
  if limit_issue(current | {name: target}, controller_mode=controller_mode) is None:
    return target
  if limit_issue(current, controller_mode=controller_mode) is not None:
    return None
  base = current[name]
  direction = 1.0 if target > base else -1.0
  steps = math.floor(abs(target - base) / STEP + 1e-9)

  def fits(count):
    values = current | {name: round(base + direction * count * STEP, 12)}
    return limit_issue(values, controller_mode=controller_mode) is None

  if controller_mode == 'sonata':
    return next((round(base + direction * count * STEP, 12) for count in range(steps, 0, -1) if fits(count)), None)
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
  sides = [side for side, names in SIDE_SETTINGS.items() if parameter in names]
  side = sides[0] if len(sides) == 1 else 'left or right'
  if issue == 'Sonata route FF phase envelope exceeds 25%' and parameter in SONATA_STEADY_SIDES:
    return f'This adjustment for steady {SONATA_STEADY_SIDES[parameter]} curves would exceed the Sonata’s 25% feedforward limit. Try a smaller change.'
  if issue == 'Sonata route FF phase envelope exceeds 25%' and parameter in SONATA_TURN_PHASES:
    phase, side = SONATA_TURN_PHASES[parameter]
    return f'This {side}-side curve {phase} setting would exceed the Sonata’s 25% feedforward limit. Try a smaller change.'
  if issue == 'Sonata route FF phase envelope exceeds 25%' and parameter in SONATA_CENTER_NAMES:
    return 'This center response would exceed the Sonata’s 25% feedforward limit. Try a smaller change.'
  if issue == 'Sonata route FF phase envelope exceeds 25%' and parameter in (HIGHWAY_MIDPOINT, HIGHWAY_WIDTH):
    return 'This highway centering change would exceed the Sonata’s 25% feedforward limit. Try a smaller change.'
  if issue == 'Sonata route FF phase envelope exceeds 25%':
    return (f'Accepting this would exceed the Sonata’s 25% feedforward limit during turn entry or unwind on the {side} side, so ' +
            f'nothing was changed. Lower another {side}-side steering setting first to make room, or keep the current value.')
  if issue == 'Composed route FF envelope exceeds 25%':
    return (f'Accepting this would take your combined {side}-side steering adjustments past StarPilot’s 25% limit, so nothing was ' +
            f'changed. Lower another {side}-side steering setting first to make room, or keep the current value.')
  if issue == 'Composed route threshold profile exceeds original 25% envelope':
    return ('Accepting this would take the steering threshold curve and its turn-in and unwind adjustments past StarPilot’s 25% ' +
            'limit, so nothing was changed. Lower another threshold setting first to make room, or keep the current value.')
  return None
