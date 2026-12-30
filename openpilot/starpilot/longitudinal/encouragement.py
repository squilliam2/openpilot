"""Gentle clear-road Experimental acceleration, below all existing plan ceilings."""

import math
from typing import NamedTuple

from opendbc.car.gm.values import NO_ACC_BOLT_CAR, is_bolt_pedal_profile
from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.curve_speed.preferences import GENTLE_KEY
from openpilot.starpilot.saved_source import read_saved

KEY = "ConvergeToSetSpeed"
BOOST_KEYS = {name: name.title() + "PersonalityBoost" for name in ("relaxed", "standard", "aggressive", "traffic")}
MAX_BOOST_PERCENT = 200.0
BOOST_DEFAULT_PERCENT = {"relaxed": 0.0, "standard": 50.0, "aggressive": 100.0}
BOOST_STRENGTH_KEYS = {name: BOOST_KEYS[name] + "Strength" for name in BOOST_DEFAULT_PERCENT}

SOURCES = ('carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState', 'modelV2')
MAX_SOURCE_AGE_NS = 250_000_000
MAX_BOOST = .6
BOOST_RATE = .25
SETTLE_SECONDS = 1.5
MIN_HESITATION_GAP = 1.
HESITATION_ACCEL = .3
RECOVERY_ACCEL = .6
HESITATION_FILTER_SECONDS = .5
MIN_BRIEF_COAST_ACCEL = -.02
MAX_BRIEF_COAST_SECONDS = .5
MIN_STEADY_MODEL_ACCEL = -.15
MIN_CLEAR_ROAD_COAST_ACCEL = -.25
STEADY_FORECAST_SAMPLES = 21
MAX_STEADY_SPEED_DROP = .4
MAX_DRIFT_SPEED_DROP = .25
MAX_GRADE_SPEED_DROP = .8
RECOVERY_GRADE_RAD = .025
MAX_STEADY_LATERAL_ACCEL = .8
MAX_STEADY_STEERING_ACCEL = 1.0
GENTLE_BEND_LATERAL_ACCEL = 1.15
MIN_STEADY_HESITATION_GAP = .75
STEADY_TAPER_RANGE = 1.35
LARGE_STEADY_SPEED_GAP = 1.8
# A change of target smaller than this from one frame to the next is noise, not a set-speed tap or a lead that let go:
# on route 38 the lead's recovery speed moved by up to 0.034 m/s a frame (90th percentile) with nothing changing.
TARGET_DEADBAND = .1
LARGE_STEADY_SETTLE_SECONDS = .75
FAST_RECOVERY_MIN_GAP = 2.25
FAST_RECOVERY_FULL_GAP = 4.0
FAST_RECOVERY_EXTRA_ACCEL = .4
FAST_RECOVERY_EXTRA_RATE = .35
FAST_RECOVERY_MAX_LATERAL_ACCEL = .8
CONVERGENCE_MAX_LATERAL_ACCEL = 2.0
DISTANT_LEAD_MIN_GAP = 60.0
DISTANT_LEAD_LOOKAHEAD = 10.0


class ConvergeTune(NamedTuple):
  """When Converge To Set Speed starts helping on a steady road, and how quickly. A steady road is a straight or a
  gentle curve with no slowing forecast (steady_road_forecast). Everywhere else (tight curves, turns, a forecast
  slowdown) a tuned car gets exactly the stock answer (Encouragement.update), as it does for all lead, curve, stop,
  pedal and plan-ceiling checks and the gap at which a deeper model coast (below MIN_STEADY_MODEL_ACCEL) may be
  overridden."""
  steady_gap: float = MIN_STEADY_HESITATION_GAP
  settle: float = SETTLE_SECONDS
  steady_taper: float = STEADY_TAPER_RANGE
  rate: float = BOOST_RATE
  # The car's ceiling on help: largest boost, and the extra (and its build rate) when far under the set speed.
  # These also bound the stock answer off steady roads (stock_tune), so the car never gets more than this.
  max_boost: float = MAX_BOOST
  recovery_extra: float = FAST_RECOVERY_EXTRA_ACCEL
  recovery_rate: float = FAST_RECOVERY_EXTRA_RATE


DEFAULT_TUNE = ConvergeTune()
# 2022 Sonata Hybrid, routes 00000021-00000029 on a clear road in Experimental Mode: 1.7-4 mph under the set
# speed the plan added only 0.06-0.17 m/s^2 and was helping 30-75 % of the time, because help began 1.7 mph
# under, waited 1.5 s, built at 0.25 m/s^3 and started over after every brief coast. The car sat 1-3 mph under
# for a third of the clear-road time. On a steady road help now begins about 0.9 mph under, sooner and more
# firmly, which also means a slight model coast (down to MIN_STEADY_MODEL_ACCEL) there is overridden from that
# smaller gap.
# The ceilings (MAX_BOOST, and the fast-recovery extra far under the set speed) are every car's, as on route 38.
# Dec 18 (routes 00000032 and 00000038, owner: "it would request a lot of speed and then instantly request braking")
# lowered them to 0.40 + 0.20 and held the help at 0.10 (later 0.20) beside any slower car in the next lane. Dec 20
# (routes 00000039-0000003b, owner: "i'd rather be driving like route 38", "ignore the cars in the next lane ... it
# doesnt make sense to input that rule for all cars that are in the next lane") took both back out. Replayed in a
# closed loop (0.1 s dead time and a 0.3 s lag; routes 38, 32 and 3a), this code and the route-38 code had the car 2+
# mph under the set speed on 8.9 % of route 38's clear road (13.1 % with both), 5.6 % on route 32 (7.5 %), climbed
# from 40.5 to 50 mph at route 3a 27:34 in 5.8 s (5.9 s; 15.9 s) and braked for route 38's 42 replayed cut-ins alike
# (worst -2.15 m/s^2 at 58:03; -1.58 with the hold). The gradual release below stays.
# Routes 3D and 42: keep the clear-road onset and ceiling, but build positive help
# more slowly. Leave the stock curve/recovery path and all braking ceilings alone.
SONATA_HYBRID_TUNE = ConvergeTune(steady_gap=.4, settle=1.0, steady_taper=.9, rate=.32)
SONATA_STEADY_RECOVERY_RATE = .28
# Every other car needs each lead to be FAST_RECOVERY_MIN_GAP to FAST_RECOVERY_FULL_GAP faster than itself for the fast recovery.
# Route 3d 68:33: 5 mph under the set speed behind a lead 64 m ahead and 4.6 mph faster, help then came 3 s later. This car gets
# it behind any lead that pulls away, in full from this speed on (m/s), and not behind one that does not.
SONATA_FULL_OPENING_SPEED = 1.
# On the Sonata, optional boost can still be building when a lead stops
# pulling away. Keep the initial response, then reserve the higher requests
# for a lead with enough speed advantage to sustain four seconds of recovery.
SONATA_RECOVERY_SECONDS = 4.
SONATA_RECOVERY_FLOOR = .5
SONATA_MAX_TRIM = .2
SONATA_RECOVERY_FADE_METERS = 2.
SONATA_RECOVERY_MIN_PROB = .8
SONATA_RECOVERY_FULL_PROB = .95
# Sonata Hybrid (Encouragement._release): help that goes for a reason that is not urgent (the end of a steady road,
# the fast-recovery extra, a far lead pulling away or closing in slowly) falls at most this fast (m/s^3) instead of in
# one frame. In the same replays the route-38 code had 18 throttle cuts of more than 0.25 m/s^2 within 0.25 s (up to
# 0.74 m/s^2); with this 4 are left (up to 0.47 m/s^2), each for an urgent reason below or the set speed being reached.
# With the Dec 18 ceilings 0.75 m/s^3 left 3 cuts where 0.5 left 1 (a release on top of a drop in the model's own
# request). Every urgent reason (a near, braking or fast-closing lead, the model asking to slow down, gas or brake, a
# stop, stale inputs, a sharp turn...) still drops the help at once, as on every other car, so a car that moves over in
# front ends the help in its first frame.
HELP_RELEASE_RATE = .5
RELEASE_LEAD_SECONDS = 2.0    # s: a far lead is at least this far ahead...
RELEASE_LEAD_MIN_ACCEL = -.5  # m/s^2: ...not braking harder than this...
RELEASE_LEAD_TTC = 10.        # s: ...and pulling away, or this long or more from reaching it (route 38: leads 71-100 m
                              # ahead closing at about 1 m/s ended the help in one frame 3 times)
# Sonata Hybrid: on route 00000042 (Dec 21, 13:43-14:03) the model held 66 mph, 11 under the set speed, for 20 s on a long
# gentle bend behind a car 65-88 m ahead while the plan allowed +0.5 m/s^2. Help behind a lead waits for a straight
# (MAX_STEADY_LATERAL_ACCEL, also over the model's forecast), so it never came, and the driver pressed the gas. Once the
# model has held the car like that for HOLD_SECONDS (well under the set speed, the plan allowing more, every lead far
# beyond the following gap and not braking or closing fast) help may come on bends up to HOLD_LATERAL_ACCEL too, until
# the set speed or a lead's speed is reached or any of that stops being true.
HOLD_SECONDS = 5.
HOLD_LATERAL_ACCEL = GENTLE_BEND_LATERAL_ACCEL
HOLD_MIN_SPEED = 15.          # m/s (34 mph)
HOLD_MIN_GAP = FAST_RECOVERY_MIN_GAP  # m/s (5 mph) under the target to start...
HOLD_KEEP_GAP = .45           # ...and to keep it going once it has (1 mph)
HOLD_MIN_HEADROOM = .2        # m/s^2: the plan and cruise allow at least this much more than the model asks
HOLD_MIN_ROOM = 15.           # m beyond the following gap (follow_seconds * speed + 6 m)
HOLD_MIN_TTC = 15.            # s: a lead closing in may not be reached sooner than this
HOLD_MIN_LEAD_ACCEL = -.25    # m/s^2: nor be braking

# Sonata Hybrid: keep the set speed on a climb (Encouragement._keep_speed). Route 00000045, 51:07-51:28, Experimental Mode, set
# 49 mph, the car ahead 74 m away and pulling away: the road turned from about -2 to +4 %, the car lost 1.4 mph (the dash read
# 47) and stayed more than 1 mph under for 4 s. The model asked for -0.02 to -0.12 m/s^2 all the way up while its own 10 s
# forecast kept the speed, and the help above only starts 0.9 mph under, 1 s later, and starts over after every flicker of its
# inputs. While the model forecasts no slowdown, nothing it shows is a reason to drive slower than set, so the request is then
# at least the usual speed law, KEEP_GAIN times the gap to the set speed: from the first bit of speed lost, gone at the set speed.
# It only ever takes the model's request toward what Experimental Mode off would ask: never above the MPC or cruise plan, nor
# above KEEP_MAX_ACCEL in all, which is half of MAX_BOOST. The boost settings and their ceilings are as they were.
KEEP_GAIN = .6                # 1/s (the cruise law itself uses 1.0)
KEEP_MAX_ACCEL = .3           # m/s^2, the model's own request included
KEEP_RISE_RATE = .32          # m/s^3, as fast as the help above builds; let go at HELP_RELEASE_RATE
KEEP_FULL_MODEL_ACCEL = -.1   # in full down to this request of the model, fading to nothing at MIN_CLEAR_ROAD_COAST_ACCEL
KEEP_MAX_SPEED_DROP = .4      # m/s: the model's whole forecast (10 s) may not fall further than this below its first speed


def converge_tune(cp, converge):
  if converge and getattr(cp, 'carFingerprint', None) == HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID:
    return SONATA_HYBRID_TUNE
  return DEFAULT_TUNE


def stock_tune(tune):
  """The stock onset (DEFAULT_TUNE) with the car's own ceilings, for roads that are not steady."""
  return DEFAULT_TUNE._replace(max_boost=tune.max_boost, recovery_extra=tune.recovery_extra, recovery_rate=tune.recovery_rate)


def sonata_recovery_ceiling(sm, request, model, target, effective_target):
  """Trim only positive convergence assistance behind an identified primary."""
  if not (math.isfinite(request) and request > max(SONATA_RECOVERY_FLOOR, model) and effective_target < target):
    return request
  try:
    car, lead = sm['carState'], sm['radarState'].leadOne
    if not (lead.present and lead.radar and lead.radarTrackId > 0 and
            SONATA_RECOVERY_MIN_PROB < lead.modelProb <= 1. and 0. < lead.dRel < DISTANT_LEAD_MIN_GAP and
            14. <= car.vEgo <= 42. and not (car.steeringPressed or car.leftBlinker or car.rightBlinker) and
            sm['modelV2'].meta.laneChangeState == log.LaneChangeState.off and
            all(math.isfinite(x) for x in (lead.vLead, lead.vLeadK, lead.aLeadK, model, target, effective_target))):
      return request
    opening = min(lead.vLead, lead.vLeadK) - car.vEgo
    # Ease out the trim near set speed, and restore normal recovery when
    # the lead itself is accelerating. Do not reduce the model's request.
    weight = min(1., (target - effective_target) / SONATA_HYBRID_TUNE.steady_gap)
    weight *= min(1., max(0., 1. - lead.aLeadK / SONATA_RECOVERY_FLOOR))
    # Do not change the distant-lead recovery. In feedback replays an
    # earlier trim there could cause a second burst after the lead slowed.
    weight *= min(1., (DISTANT_LEAD_MIN_GAP - lead.dRel) / SONATA_RECOVERY_FADE_METERS)
    weight *= min(1., (lead.modelProb - SONATA_RECOVERY_MIN_PROB) / (SONATA_RECOVERY_FULL_PROB - SONATA_RECOVERY_MIN_PROB))
    floor = max(model, SONATA_RECOVERY_FLOOR, opening / SONATA_RECOVERY_SECONDS)
    return request - weight * min(SONATA_MAX_TRIM, max(0., request - floor))
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return request


def opening_lead(lead, target_speed, follow_seconds):
  if not lead.present:
    return True
  if follow_seconds is None or not math.isfinite(follow_seconds) or follow_seconds <= 0.0:
    return False
  return (all(math.isfinite(x) for x in (lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK)) and
          lead.dRel > max(20., 11. + target_speed * follow_seconds) and lead.vRel > .5 and
          min(lead.vLead, lead.vLeadK) >= target_speed - .25 and lead.aLeadK > -.25)


def distant_lead(lead, target_speed, follow_seconds):
  if follow_seconds is None or not math.isfinite(follow_seconds) or follow_seconds <= 0.0:
    return False
  if not all(math.isfinite(x) for x in (lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK)):
    return False
  lead_speed = min(lead.vLead, lead.vLeadK)
  closing_speed = max(0., target_speed - lead_speed)
  # Project from set speed, even while ego is still below it.
  room_needed = 11. + target_speed * follow_seconds + closing_speed * DISTANT_LEAD_LOOKAHEAD
  return lead_speed >= 4.5 and lead.aLeadK > -.25 and lead.dRel > max(DISTANT_LEAD_MIN_GAP, room_needed)


def receding_lead(lead, speed):
  """A far lead, RELEASE_LEAD_SECONDS or more ahead, not braking and pulling away or closing in only slowly (RELEASE_LEAD_TTC
  or more to reach it): when it is what ends the help, the help may be let go gradually (Encouragement._release)."""
  return (all(math.isfinite(x) for x in (lead.dRel, lead.vRel, lead.aLeadK)) and
          (lead.vRel >= 0. or lead.dRel >= RELEASE_LEAD_TTC * -lead.vRel) and
          lead.aLeadK > RELEASE_LEAD_MIN_ACCEL and lead.dRel >= RELEASE_LEAD_SECONDS * max(speed, 0.))


def lead_recovery_speed(lead, speed, target_speed, follow_seconds, *, allow_near_opening=False):
  if distant_lead(lead, target_speed, follow_seconds):
    return target_speed
  opening_speed = min(target_speed, lead.vLead, lead.vLeadK)
  opening_recovery = opening_speed if opening_lead(lead, opening_speed, follow_seconds) else speed
  if (follow_seconds is None or not math.isfinite(follow_seconds) or follow_seconds <= 0.0 or
      not all(math.isfinite(x) for x in (lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK))):
    return opening_recovery
  lead_speed = min(lead.vLead, lead.vLeadK)
  # On uncapped roads, a nearer lead must still be pulling away with room above the configured gap.
  near_opening = (allow_near_opening and math.isfinite(lead.vRel) and lead.vRel > 0. and lead_speed > speed and
                  lead.dRel > max(20., 12. + speed * follow_seconds))
  if ((not near_opening and lead.dRel <= DISTANT_LEAD_MIN_GAP) or
      lead.aLeadK <= -.25 or lead_speed < max(4.5, speed - .9)):
    return opening_recovery
  # Leave a meter of extra room and preserve the configured gap for the full lookahead.
  room = lead.dRel - 12.
  projected_speed = min(target_speed, room / follow_seconds,
                        (room + lead_speed * DISTANT_LEAD_LOOKAHEAD) / (follow_seconds + DISTANT_LEAD_LOOKAHEAD))
  return max(opening_recovery, projected_speed)


def held_behind(lead, speed, follow_seconds):
  """A lead far beyond the following gap that is not braking and not closing in fast (for HOLD_SECONDS)."""
  if not all(math.isfinite(x) for x in (lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK)):
    return False
  closing = speed - min(lead.vLead, lead.vLeadK)
  return (lead.aLeadK > HOLD_MIN_LEAD_ACCEL and lead.dRel - (6. + follow_seconds * speed) >= HOLD_MIN_ROOM and
          (closing <= 0. or lead.dRel >= HOLD_MIN_TTC * closing))


def steady_road_forecast(model, speed, lateral_limit=MAX_STEADY_LATERAL_ACCEL, *, speed_drop=MAX_STEADY_SPEED_DROP):
  velocities, yaw_rates = model.velocity.x, model.orientationRate.z
  if len(velocities) < STEADY_FORECAST_SAMPLES or len(yaw_rates) < STEADY_FORECAST_SAMPLES:
    return False
  earliest_speed = velocities[0]
  return (math.isfinite(earliest_speed) and
          all(math.isfinite(velocities[i]) and velocities[i] >= earliest_speed - speed_drop and
              abs(yaw_rates[i]) * speed < lateral_limit for i in range(STEADY_FORECAST_SAMPLES)))


def forecast_keeps_speed(model, speed):
  """The model's whole 10 s forecast neither slows down nor bends: no stop, curve, turn or slower car it is slowing for."""
  velocities, yaw_rates = model.velocity.x, model.orientationRate.z
  if len(velocities) < ModelConstants.IDX_N or len(yaw_rates) < ModelConstants.IDX_N:
    return False
  floor = velocities[0] - KEEP_MAX_SPEED_DROP
  return (math.isfinite(floor) and all(math.isfinite(v) and v >= floor for v in velocities) and
          all(abs(yaw) * speed < MAX_STEADY_LATERAL_ACCEL for yaw in yaw_rates))


class Encouragement:
  def __init__(self):
    self.clear_seconds = 0.
    self.boost = 0.
    self.drive_id = None
    self.last_model_ns = 0
    self.converging = False
    self.hesitation_accel: float | None = None
    self.coast_seconds = 0.
    self.stock: Encouragement | None = None
    self._steady_extra: tuple[int, float, float, float, float, bool] | None = None
    # how fast the help may grow this frame (m/s^3), Boost Strength included: the boost's own build rate
    self.build_rate = 0.
    # Sonata Hybrid: whether help may be let go gradually this frame (_release), and the last request sent with help in it
    self.gentle = False
    self._released: tuple[int, float, float] | None = None
    # Sonata Hybrid: how long the model has held the car well under the set speed behind a far lead (HOLD_SECONDS)
    self.held_seconds = 0.
    self.holding = False
    # Sonata Hybrid (_keep_speed): whether nothing asks to slow down, whether the road ahead is also open, what is added and sent
    self.unhindered = False
    self.open_road = False
    self.keep_extra = 0.
    self.kept = -math.inf

  def update(self, sm, cp, *, converge=False, **inputs):
    tune = converge_tune(cp, converge)
    release = tune is SONATA_HYBRID_TUNE and HELP_RELEASE_RATE > 0.
    hold = tune is SONATA_HYBRID_TUNE and self._track_hold(sm, converge=converge, **inputs)
    accel, steady_road, effective_target = self._update(sm, cp, tune, converge=converge, release=release, hold=hold, **inputs)
    if tune is DEFAULT_TUNE:
      self.held_seconds, self.holding = 0., False
      self.stock = None
      self._steady_extra = None
      self._released = None
      self.keep_extra = 0.
      return accel
    # A car with its own tune: the tune is for steady roads only. Everywhere else the answer is the stock
    # calculation, kept running on the same inputs, so help that built up sooner on a straight is not carried
    # into a curve, a turn or a forecast slowdown.
    if self.stock is None:
      self.stock = Encouragement()
    stock_accel, _, _ = self.stock._update(sm, cp, stock_tune(tune), converge=converge, **inputs)
    ceiling = min(inputs['mpc_accel'], inputs['cruise_accel'])
    kept = self._keep_speed(sm, inputs['model_accel'], inputs['target_speed'], ceiling, inputs['dt'], inputs.get('scale', 1.))
    if not steady_road or not (inputs.get('uncapped', False) or inputs.get('slc_limited', False)):
      sent = self._release(accel if steady_road else stock_accel, inputs['model_accel'], inputs['now_ns'], ceiling, release)
      # What was sent, against what the steady road would have asked: a steady frame after a curve, a turn or a
      # capped frame then climbs from what the car was given instead of taking the whole stored help at once.
      # A ceiling that clipped what was sent counts as binding too, so it may clear on the first steady frame.
      self._steady_extra = ((inputs['now_ns'], inputs['target_speed'], effective_target, accel, sent,
                             sent >= ceiling)
                            if math.isfinite(accel) and math.isfinite(sent) else None)
      return max(sent, kept)
    recovery = (sonata_recovery_ceiling(sm, accel, inputs['model_accel'], inputs['target_speed'], effective_target)
                if tune is SONATA_HYBRID_TUNE else accel)
    limited = self._limit_steady_extra(accel, inputs['model_accel'], inputs['target_speed'], effective_target,
                                       inputs['now_ns'], self.build_rate * inputs['dt'], ceiling, recovery)
    sent = self._release(limited, inputs['model_accel'], inputs['now_ns'], ceiling, release)
    if sent != limited and self._steady_extra is not None:
      # the next steady frame climbs from what was actually sent
      self._steady_extra = self._steady_extra[:4] + (sent, self._steady_extra[5])
    return max(sent, kept)

  def _keep_speed(self, sm, model: float, target: float, ceiling: float, dt: float, scale: float) -> float:
    """Sonata Hybrid: the model's request, raised to KEEP_GAIN times the gap to the set speed on an open road (KEEP_GAIN).
    Beside the help above, not on top of it: the larger of the two is sent. When anything asks to slow down it is gone in that
    frame, like the help; when only the road ahead stops being open it goes at HELP_RELEASE_RATE."""
    if not self.unhindered or not math.isfinite(ceiling):
      self.keep_extra, self.kept = 0., -math.inf
      return model
    room = max(0., min(ceiling, KEEP_MAX_ACCEL * min(1., scale)) - model)  # a Boost Strength under every car's 50 % scales it too
    wanted = 0.
    if not self.open_road:
      room = min(room, max(0., self.kept - model))  # letting go never raises the request, not even with the model's own
    else:
      wanted = min(room, max(0., KEEP_GAIN * (target - sm['carState'].vEgo) - model))
      wanted *= min(1., (model - MIN_CLEAR_ROAD_COAST_ACCEL) / (KEEP_FULL_MODEL_ACCEL - MIN_CLEAR_ROAD_COAST_ACCEL))
    # A plan or cruise ceiling that clips it takes it back for good: it climbs again from what was sent.
    fall = HELP_RELEASE_RATE * dt if HELP_RELEASE_RATE > 0. else math.inf
    self.keep_extra = min(room, max(self.keep_extra - fall, min(self.keep_extra + KEEP_RISE_RATE * dt, wanted)))
    self.kept = model + self.keep_extra
    return self.kept

  def _track_hold(self, sm, *, converge, now_ns, drive_id, dt, target_speed, model_accel, mpc_accel, cruise_accel,
                  lateral_accel, blocked, follow_seconds=None, uncapped=False, slc_limited=False, **_) -> bool:
    """Sonata Hybrid: True once the model has held the car well under the set speed behind only far, steady leads for
    HOLD_SECONDS (see HOLD_SECONDS), and for as long as that lasts."""
    held = False
    try:
      car = sm['carState']
      leads = [lead for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo) if lead.present]
      speed = car.vEgo
      gap = HOLD_KEEP_GAP if self.holding else HOLD_MIN_GAP
      held = bool(converge and not blocked and (uncapped or slc_limited) and leads and drive_id == self.drive_id and
                  sm['selfdriveState'].experimentalMode and sm['carControl'].longActive and
                  not (car.gasPressed or car.brakePressed or car.standstill) and
                  follow_seconds is not None and math.isfinite(follow_seconds) and follow_seconds > 0. and
                  all(math.isfinite(x) for x in (dt, speed, target_speed, model_accel, mpc_accel, cruise_accel, lateral_accel)) and
                  0. < dt <= .1 and speed >= HOLD_MIN_SPEED and target_speed - speed >= gap and
                  MIN_STEADY_MODEL_ACCEL <= model_accel <= HESITATION_ACCEL and
                  min(mpc_accel, cruise_accel) >= model_accel + HOLD_MIN_HEADROOM and
                  abs(lateral_accel) < HOLD_LATERAL_ACCEL and
                  all(held_behind(lead, speed, follow_seconds) for lead in leads))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      held = False
    self.held_seconds = self.held_seconds + dt if held else 0.
    self.holding = self.held_seconds >= HOLD_SECONDS - 1e-9
    return self.holding

  def _release(self, request: float, model: float, now_ns: int, ceiling: float, release: bool) -> float:
    """Sonata Hybrid: help that goes for a reason that is not urgent (`gentle`: the end of a steady road, the
    fast-recovery extra, a far lead pulling away or closing in slowly) is let go at HELP_RELEASE_RATE instead
    of in one frame. For every urgent reason (and on every other car) it goes at once, as before. Only the help is held:
    a drop in the model's own request passes straight through, and nothing here raises the request above the last one
    sent or above the MPC and cruise ceilings."""
    previous, self._released = self._released, None
    if not release or not (math.isfinite(request) and math.isfinite(model) and math.isfinite(ceiling)):
      return request
    if self.gentle and previous is not None and 0 < now_ns - previous[0] <= MAX_SOURCE_AGE_NS:
      last_sent, last_model = previous[1], previous[2]
      held = model + max(0., last_sent - last_model - HELP_RELEASE_RATE * (now_ns - previous[0]) * 1e-9)
      request = max(request, min(held, last_sent, ceiling))
    if self.gentle and request > model:
      self._released = (now_ns, request, model)
    return request

  def _limit_steady_extra(self, request: float, model: float, target: float, effective_target: float,
                          now_ns: int, step: float, ceiling: float, recovery: float = math.inf) -> float:
    """Only trim positive, optional Sonata assistance. Never carry a request through a reduction.

    step is the most the help may grow this frame: as fast as the boost itself builds, so help that is still building
    is not held back and only a stored reserve let go at once (a set-speed tap, a lead that let go) is spread out."""
    previous, self._steady_extra = self._steady_extra, None
    base = max(0., model)
    if self.boost <= 0. or not math.isfinite(request):
      return request

    # The accumulated boost can be much larger than the tapered amount being
    # used. A lead can stop limiting recovery even with cruise unchanged.
    # Watch the target used by the taper as well as manual set-speed taps.
    limited = request
    if request > 0. and previous is not None:
      stamp, old_target, old_effective, old_raw, old_limited, was_bound = previous
      rising = target > old_target + TARGET_DEADBAND or effective_target > old_effective + TARGET_DEADBAND
      # A binding MPC or cruise ceiling clips the request before this limiter sees it.
      # Even at a fixed target, its release can expose the entire stored boost in one frame.
      released = was_bound and request > old_limited + step
      if 0 < now_ns - stamp <= MAX_SOURCE_AGE_NS and (old_limited < old_raw or rising or released):
        # A falling, binding MPC or cruise ceiling takes priority. Ordinary
        # taper as speed catches up must not freeze the ramp indefinitely.
        withdrawing = (target < old_target - TARGET_DEADBAND or effective_target < old_effective - TARGET_DEADBAND or
                       (request >= ceiling and request < old_raw))
        limited = min(request, max(base, old_limited + (0. if withdrawing else step)))

    # Store the original request too, so the existing release limiter
    # spreads a returning boost even when the lead or its confidence changes.
    limited = min(limited, recovery)
    self._steady_extra = (now_ns, target, effective_target, request, limited, request >= ceiling)
    return limited

  def _update(self, sm, cp, tune, *, now_ns, drive_id, dt, target_speed, model_accel, mpc_accel, cruise_accel,
              lateral_accel, blocked, scale=1.0, converge=False, follow_seconds=None, uncapped=False, slc_limited=False,
              release=False, hold=False):
    requested_speed = target_speed
    eligible = gentle = False
    model_ns = 0
    steady_road = False
    recovery_road = False
    grade_scale = 1.
    self.unhindered = self.open_road = False
    try:
      car = sm['carState']
      model = sm['modelV2']
      model_ns = sm.logMonoTime['modelV2']
      fresh = all(sm.valid[name] and sm.alive[name] and
                  getattr(sm, 'freq_ok', {}).get(name, True) and
                  0 < sm.logMonoTime[name] <= now_ns and now_ns - sm.logMonoTime[name] <= MAX_SOURCE_AGE_NS
                  for name in SOURCES)
      radar = sm['radarState']
      leads = tuple(lead for lead in (radar.leadOne, radar.leadTwo) if lead.present)
      recovery_allowed = uncapped or slc_limited
      orientation = sm['carControl'].orientationNED
      grade_recovery = (converge and len(orientation) == 3 and math.isfinite(orientation[1]) and
                        abs(orientation[1]) >= RECOVERY_GRADE_RAD and target_speed - car.vEgo >= FAST_RECOVERY_MIN_GAP)
      forecast_speed_drop = MAX_GRADE_SPEED_DROP if grade_recovery else MAX_STEADY_SPEED_DROP
      # a long model hold behind far leads (HOLD_SECONDS) also allows gentle bends
      lead_lateral_limit = HOLD_LATERAL_ACCEL if hold and leads else MAX_STEADY_LATERAL_ACCEL
      allow_lead_recovery = (converge and recovery_allowed and bool(leads) and abs(lateral_accel) < lead_lateral_limit and
                             steady_road_forecast(model, car.vEgo, lead_lateral_limit, speed_drop=forecast_speed_drop))
      recovery_speed = target_speed
      if allow_lead_recovery:
        recovery_speed = min(lead_recovery_speed(lead, car.vEgo, target_speed, follow_seconds, allow_near_opening=uncapped)
                             for lead in leads)
      unimpeded = not leads or (allow_lead_recovery and recovery_speed > car.vEgo + .2)
      if unimpeded:
        target_speed = recovery_speed
      valid = (not blocked and fresh and cp.openpilotLongitudinalControl and
               not cp.passive and not cp.dashcamOnly and not cp.notCar and
               sm['selfdriveState'].experimentalMode and sm['selfdriveState'].enabled and
               sm['carControl'].longActive and car.canValid and not car.canTimeout and
               not car.gasPressed and not car.brakePressed and not car.standstill and
               not sm['controlsState'].forceDecel and not model.action.shouldStop and
               not any(radar.radarErrors.to_dict().values()) and
               all(math.isfinite(x) for x in (dt, target_speed, model_accel, mpc_accel, cruise_accel, lateral_accel, car.vEgo, car.aEgo)) and
               0 < dt <= .1 and car.vEgo >= 4.5 and
               abs(lateral_accel) < (CONVERGENCE_MAX_LATERAL_ACCEL if converge else .5))
      ready = valid and target_speed - car.vEgo > .2
      if (valid and tune is SONATA_HYBRID_TUNE and recovery_allowed and drive_id == self.drive_id and
          model_ns > self.last_model_ns):
        # _keep_speed: every car ahead is far off or pulling away, measured at the set speed (not at the car's)
        free = not leads or (abs(lateral_accel) < MAX_STEADY_LATERAL_ACCEL and
                             all(distant_lead(lead, requested_speed, follow_seconds) or
                                 opening_lead(lead, requested_speed, follow_seconds) for lead in leads))
        self.unhindered = (model_accel > MIN_CLEAR_ROAD_COAST_ACCEL and
                           (free or all(receding_lead(lead, car.vEgo) for lead in leads)))
        self.open_road = (self.unhindered and free and abs(lateral_accel) < MAX_STEADY_LATERAL_ACCEL and
                          forecast_keeps_speed(model, car.vEgo))
      clear_ahead = ready and (unimpeded or (converge and all((allow_lead_recovery and distant_lead(lead, target_speed, follow_seconds)) or
                                                              opening_lead(lead, target_speed, follow_seconds) for lead in leads)))
      eligible = clear_ahead and min(mpc_accel, cruise_accel) > max(0., model_accel)
      # Not urgent: nothing but the help's own limits, a plan ceiling (it still clips the request) or a far lead that is
      # pulling away or closing in slowly (receding_lead) has changed, and the model is not asking to slow down.
      gentle = release and ready and model_accel >= MIN_STEADY_MODEL_ACCEL and (clear_ahead or all(receding_lead(lead, car.vEgo)
                                                                                                   for lead in leads))
      speed_gap = target_speed - car.vEgo
      deeper_coast = (recovery_allowed and not leads and MIN_CLEAR_ROAD_COAST_ACCEL < model_accel < MIN_STEADY_MODEL_ACCEL and
                      (speed_gap >= LARGE_STEADY_SPEED_GAP or
                       ((speed_gap >= MIN_STEADY_HESITATION_GAP or self.boost > 0.) and
                        abs(lateral_accel) < MAX_STEADY_LATERAL_ACCEL and
                        steady_road_forecast(model, car.vEgo, speed_drop=MAX_DRIFT_SPEED_DROP))))
      active_grade = grade_recovery and uncapped and not leads and self.boost > 0.
      gentle_bend = not leads and (slc_limited or deeper_coast or
                                  uncapped and cp.carFingerprint in NO_ACC_BOLT_CAR and is_bolt_pedal_profile(cp))
      steering_limit = GENTLE_BEND_LATERAL_ACCEL if gentle_bend else max(MAX_STEADY_STEERING_ACCEL, lead_lateral_limit)
      # Once active on a clear road, let the existing taper carry boost toward set speed.
      if (eligible and converge and recovery_allowed and (model_accel >= MIN_STEADY_MODEL_ACCEL or deeper_coast) and
          (speed_gap >= tune.steady_gap or (self.boost > 0. and not leads)) and
          abs(lateral_accel) < steering_limit and unimpeded):
        try:
          lateral_limit = GENTLE_BEND_LATERAL_ACCEL if gentle_bend or active_grade else lead_lateral_limit
          if deeper_coast and not (active_grade and orientation[1] > 0.):
            forecast_speed_drop = MAX_STEADY_SPEED_DROP
          steady_road = steady_road_forecast(model, car.vEgo, lateral_limit, speed_drop=forecast_speed_drop)
          if active_grade and steady_road:
            yaw = model.orientationRate.z
            bend = max(abs(lateral_accel), max(abs(yaw[i]) for i in range(STEADY_FORECAST_SAMPLES)) * car.vEgo)
            grade_scale = min(1., (GENTLE_BEND_LATERAL_ACCEL - bend) / (GENTLE_BEND_LATERAL_ACCEL - .5),
                              (model_accel - MIN_CLEAR_ROAD_COAST_ACCEL) / (-MIN_CLEAR_ROAD_COAST_ACCEL))
          # Spare following distance permits gradual recovery. Reserve the faster ramp for leads pulling away.
          fast_gap = speed_gap
          for lead in leads:
            opening = min(lead.vLead, lead.vLeadK) - car.vEgo
            if cp.carFingerprint == HYUNDAI_CAR.HYUNDAI_SONATA_HYBRID:
              opening = FAST_RECOVERY_MIN_GAP + (FAST_RECOVERY_FULL_GAP - FAST_RECOVERY_MIN_GAP) * opening / SONATA_FULL_OPENING_SPEED
            fast_gap = min(fast_gap, opening)
          recovery_road = (fast_gap > FAST_RECOVERY_MIN_GAP and
                           (steady_road or (model_accel >= 0. and abs(lateral_accel) < FAST_RECOVERY_MAX_LATERAL_ACCEL and
                                            steady_road_forecast(model, car.vEgo, FAST_RECOVERY_MAX_LATERAL_ACCEL))))
        except (AttributeError, TypeError, ValueError, OverflowError):
          pass
      if eligible and model_accel < 0.:
        brief_clear_road_coast = (recovery_allowed and not leads and abs(lateral_accel) < .5 and model_accel >= MIN_STEADY_MODEL_ACCEL)
        eligible = converge and (model_accel >= MIN_BRIEF_COAST_ACCEL or steady_road or brief_clear_road_coast)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      eligible = gentle = False  # inputs that cannot be read end the help at once, as stale inputs do
    if type(model_ns) is not int or model_ns <= 0:
      model_ns = 0
      eligible = False
    if drive_id != self.drive_id or model_ns <= self.last_model_ns or converge != self.converging:
      eligible = gentle = False
    self.gentle = gentle
    self.converging = converge
    self.drive_id = drive_id
    self.last_model_ns = model_ns
    if not eligible:
      self.clear_seconds = self.boost = 0.
      self.hesitation_accel = None
      self.coast_seconds = 0.
      return model_accel, steady_road, target_speed
    if model_accel < 0. and not steady_road:
      # Keep the clear-road timer briefly, while yielding the full model deceleration.
      self.boost = 0.
      self.coast_seconds += dt
      if self.coast_seconds > MAX_BRIEF_COAST_SECONDS + 1e-9:
        self.clear_seconds = 0.
        self.hesitation_accel = None
      return model_accel, steady_road, target_speed
    self.coast_seconds = 0.
    if self.hesitation_accel is None:
      self.hesitation_accel = car.aEgo
    else:
      self.hesitation_accel += dt / (HESITATION_FILTER_SECONDS + dt) * (car.aEgo - self.hesitation_accel)
    hesitation_gap = tune.steady_gap if steady_road else MIN_HESITATION_GAP
    recovery_scale = (min(1., max(0., (fast_gap - FAST_RECOVERY_MIN_GAP) /
                                  (FAST_RECOVERY_FULL_GAP - FAST_RECOVERY_MIN_GAP))) if recovery_road else 0.)
    extra_accel = tune.recovery_extra * recovery_scale
    boost_limit = tune.max_boost + extra_accel
    hesitation_limit = RECOVERY_ACCEL + extra_accel if recovery_road else HESITATION_ACCEL
    if self.boost == 0. and (speed_gap < hesitation_gap or
                            car.aEgo >= RECOVERY_ACCEL + extra_accel or self.hesitation_accel > hesitation_limit):
      self.clear_seconds = 0.
      return model_accel, steady_road, target_speed
    self.clear_seconds += dt
    large_gap = (steady_road or recovery_road) and speed_gap >= LARGE_STEADY_SPEED_GAP
    settle = LARGE_STEADY_SETTLE_SECONDS if large_gap else (tune.settle if steady_road else SETTLE_SECONDS)
    sonata_steady = steady_road and tune is SONATA_HYBRID_TUNE
    recovery_rate = SONATA_STEADY_RECOVERY_RATE if sonata_steady else tune.recovery_rate
    build_rate = (tune.rate if steady_road else BOOST_RATE) + recovery_rate * recovery_scale
    self.build_rate = scale * build_rate
    if (self.clear_seconds > settle and car.aEgo < RECOVERY_ACCEL + extra_accel and
        (not steady_road or speed_gap >= tune.steady_gap)):
      self.boost += build_rate * dt
    self.boost = min(self.boost, boost_limit * grade_scale)
    taper_range = tune.steady_taper if steady_road else 1.8
    # When the lead sets our recovery speed, fade the extra help earlier as
    # the two speeds converge. Neither the unassisted request nor the gap changes.
    if sonata_steady and leads and target_speed < requested_speed:
      taper_range = max(taper_range, 1.8)
    gap_scale = min(1., max(0., (speed_gap - .2) / taper_range))
    turn_scale = min(1., (CONVERGENCE_MAX_LATERAL_ACCEL - abs(lateral_accel)) / .25) if converge else 1.
    bonus = max(0.0, self.boost * gap_scale * turn_scale - max(0., model_accel))
    return min(model_accel + scale * bonus, mpc_accel, cruise_accel), steady_road, target_speed


class NudgePreferences:
  def __init__(self, params):
    self.params = params
    self.enabled = False
    self.gentle_curve_slowdown = True
    self.boost_scales = dict.fromkeys(BOOST_KEYS, 1.0)
    self.boost_strengths: dict[str, float | None] = {}
    self.next_ns = 0
    self.last_ns = 0

  def sample(self, now_ns):
    if now_ns < self.last_ns:
      self.next_ns = 0
    self.last_ns = now_ns
    if now_ns >= self.next_ns:
      self.next_ns = now_ns + 1_000_000_000
      try:
        raw, readable = read_saved(self.params, KEY, 16)
        self.enabled = readable and raw == b'1'
      except (OSError, RuntimeError, TypeError, ValueError):
        self.enabled = False
      try:
        raw, readable = read_saved(self.params, GENTLE_KEY, 8)
        self.gentle_curve_slowdown = readable and raw in (None, b'1')
      except (OSError, RuntimeError, TypeError, ValueError):
        self.gentle_curve_slowdown = False
      for name, key in BOOST_KEYS.items():
        try:
          raw, readable = read_saved(self.params, key, 16)
          percent = float(self.params.get_default_value(key) if raw is None else raw)
          self.boost_scales[name] = percent / 100.0 if readable and 0.0 <= percent <= MAX_BOOST_PERCENT else 0.0
        except (OSError, RuntimeError, TypeError, ValueError):
          self.boost_scales[name] = 0.0
      for name, key in BOOST_STRENGTH_KEYS.items():
        try:
          raw, readable = read_saved(self.params, key, 16)
          if readable and raw is None:
            self.boost_strengths[name] = None
            continue
          percent = float(raw) if readable and raw is not None else -1.0
          if not 0.0 <= percent <= MAX_BOOST_PERCENT:
            raise ValueError("Invalid saved Boost Strength")
          self.boost_strengths[name] = percent / 100.0
          baseline = BOOST_DEFAULT_PERCENT[name]
          extra_scale = 1.0 + (percent - baseline) / 100.0
          self.boost_scales[name] = min(MAX_BOOST_PERCENT / 100.0, extra_scale)
        except (OSError, RuntimeError, TypeError, ValueError):
          self.boost_strengths[name] = self.boost_scales[name] = 0.0
    return self.enabled


class SonataBoostRelease:
  """Retire optional boost toward a slowing model. Never ask for more slowing than the unboosted model."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.drive = self.stamp = self.trigger = 0
    self.recovering = False
    self.withheld = 0.
    self.big = None

  def limit(self, sm, *, drive_id, now_ns, previous, model, request, blocked, allow_throttle):
    from openpilot.starpilot.conditional_mode.ui_action import fresh_service

    try:
      if (blocked or not 0 < drive_id < now_ns or not all(math.isfinite(x) for x in (previous, model, request)) or
          (model >= MIN_BRIEF_COAST_ACCEL and not self.withheld) or
          not all(fresh_service(sm, key, drive_id, now_ns, 150_000_000) for key in ('modelV2', 'carState', 'radarState'))):
        self.reset()
        return request
      md = sm['modelV2']
      stamp = sm.logMonoTime['modelV2']
      v = sm['carState'].vEgo
      predicted = md.meta.disengagePredictions.brakePressProbs
      speeds = md.velocity.x
      if not (len(predicted) > 1 and 0. <= predicted[1] <= 1. and len(speeds) == ModelConstants.IDX_N and
              math.isfinite(v) and v > 8. and abs(speeds[0] - v) < 2. and math.isfinite(speeds[20]) and speeds[20] >= 0. and
              md.meta.laneChangeState == log.LaneChangeState.off):
        self.reset()
        return request
      elapsed = stamp - self.stamp
      continuous = drive_id == self.drive and md.big == self.big and 0 < elapsed <= 150_000_000
      self.stamp, self.drive, self.big = stamp, drive_id, md.big
      if not continuous:
        self.trigger = 0
        self.recovering = False
        self.withheld = 0.
        if elapsed <= 0:
          return request
      dt = min(.05, elapsed * 1e-9) if continuous else .05
      if model >= MIN_BRIEF_COAST_ACCEL:
        self.trigger = 0
        self.recovering = False
        # When the model asks for acceleration, restore that demand immediately,
        # but limit the return of any optional assistance withheld in the last frame.
        self.withheld = max(0., min(request - model, self.withheld - HELP_RELEASE_RATE * dt))
        return min(request, max(model, request - self.withheld))
      # A transient recovery in the gas forecast must not immediately restore the bias.
      if (previous > 0. or not allow_throttle) and predicted[1] >= .4 and speeds[20] < speeds[0] - MAX_STEADY_SPEED_DROP:
        self.trigger = stamp
      pending = self.trigger > 0 and 0 <= stamp - self.trigger <= 500_000_000
      if pending or self.recovering:
        cap = max(model, request + model, previous + (-1. if pending else BOOST_RATE) * dt)
        self.recovering = request > cap
        # Carry at most 0.2 s of gradual boost recovery into a genuine pull-away.
        self.withheld = max(0., min(.2 * HELP_RELEASE_RATE, request - cap))
        return min(request, cap)
      self.withheld = 0.
    except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
      self.reset()
    return request
