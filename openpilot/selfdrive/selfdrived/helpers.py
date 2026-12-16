import math
import time
from enum import StrEnum, auto

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.helpers import Pose
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.starpilot.models.jetlink_adapter import AOL_GRACE_S, aol_in_control

MIN_EXCESSIVE_ACTUATION_COUNT = int(0.25 / DT_CTRL)
MIN_LATERAL_ENGAGE_BUFFER = int(1 / DT_CTRL)


class ExcessiveActuationType(StrEnum):
  LONGITUDINAL = auto()
  LATERAL = auto()


class ExcessiveActuationCheck:
  def __init__(self):
    self._excessive_counter = 0
    self._engaged_counter = 0

  def update(self, sm: messaging.SubMaster, CS: car.CarState, calibrated_pose: Pose) -> ExcessiveActuationType | None:
    # CS.aEgo can be noisy to bumps in the road, transitioning from standstill, losing traction, etc.
    # longitudinal
    accel_calibrated = calibrated_pose.acceleration.x
    excessive_long_actuation = sm['carControl'].longActive and (accel_calibrated > ACCEL_MAX * 2 or accel_calibrated < ACCEL_MIN * 2)

    # lateral
    yaw_rate = calibrated_pose.angular_velocity.yaw
    roll = sm['vehicleParameters'].roll
    roll_compensated_lateral_accel = (CS.vEgo * yaw_rate) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)

    # Prevent false positives after overriding
    excessive_lat_actuation = False
    self._engaged_counter = self._engaged_counter + 1 if sm['carControl'].latActive and not CS.steeringPressed else 0
    if self._engaged_counter > MIN_LATERAL_ENGAGE_BUFFER:
      if abs(roll_compensated_lateral_accel) > ISO_LATERAL_ACCEL * 2:
        excessive_lat_actuation = True

    # deviceMotion acceleration can be noisy due to bad mounting or aliased deviceMotion measurements
    device_motion_valid = abs(CS.aEgo - accel_calibrated) < 2
    self._excessive_counter = self._excessive_counter + 1 if device_motion_valid and (excessive_long_actuation or excessive_lat_actuation) else 0

    excessive_type = None
    if self._excessive_counter > MIN_EXCESSIVE_ACTUATION_COUNT:
      if excessive_long_actuation:
        excessive_type = ExcessiveActuationType.LONGITUDINAL
      else:
        excessive_type = ExcessiveActuationType.LATERAL

    return excessive_type


def update_big_model_status(owner) -> bool:
  big_active = owner.chestnut_active
  fresh = owner.sm.seen['modelV2'] and owner.sm.alive['modelV2'] and owner.sm.valid['modelV2']
  published_big = fresh and owner.sm['modelV2'].big
  if published_big and (big_active is True or owner.sm['deviceState'].chestnutPresent):
    owner.big_model_chestnut = True
  model_unavailable = owner.big_model_active and owner.sm.seen['modelV2'] and not fresh
  # Only a positively observed Jetlink execution may hand back without the
  # native big-model failure. Absence of a Chestnut marker is not provenance.
  jetlink = (big_active is None and not owner.big_model_chestnut and
             getattr(owner, '_jetlink_model_provenance', False) and
             getattr(owner, '_jetlink_runtime_valid', False))
  demoted = owner.big_model_active and fresh and not published_big and not jetlink
  chestnut_lost = owner.big_model_active and owner.big_model_chestnut and not owner.sm['deviceState'].chestnutPresent
  load_mismatch = big_active is True and fresh and not published_big
  big_failed = (big_active is False and not published_big) or load_mismatch or model_unavailable or demoted or chestnut_lost
  if big_failed and not owner.big_model_failed:
    owner.events.add(log.OnroadEvent.EventName.bigModelFailed)
    owner.big_model_ready_t = time.monotonic()
  owner.big_model_failed = big_failed
  # A successful load is not yet an executed frame; warmup output can be invalid.
  if published_big:
    owner.big_model_active = True
  control_current = owner.sm.seen['carControl'] and owner.sm.alive['carControl'] and owner.sm.valid['carControl']
  axis_active = control_current and (owner.sm['carControl'].latActive or owner.sm['carControl'].longActive)
  if not owner.enabled and not axis_active and not model_unavailable:
    owner.big_model_active = False
    owner.big_model_chestnut = False
    owner._jetlink_model_provenance = False
  if big_active is not None or owner.big_model_chestnut:
    owner._jetlink_model_provenance = False
  return big_failed


def jetlink_in_control(owner) -> bool:
  """The rule the swap itself waits on, over selfdrived's own state: openpilot enabled or active, or the adapter's
  AOL rule over the intent as heard on aolIntentWire and the axis decision selfdrived publishes as aolAxisState."""
  if owner.enabled or owner.active:
    return True
  sm, axes = owner.sm, owner.aol_axis_decision
  heard = owner.aol_replay and sm.seen['aolIntentWire']
  return aol_in_control(sm['aolIntentWire'] if heard else None, heard and sm.alive['aolIntentWire'],
                        (axes.desired_lateral, axes.desired_longitudinal, axes.lateral_active, axes.longitudinal_active)
                        if owner.axis_transport_required else (),
                        waiting=sm.frame * DT_CTRL < AOL_GRACE_S)


def update_jetlink_swaps(owner, in_control, state=None):
  """One tick of Jetlink's swap events (a big model that joins mid-drive and can hand back), onto selfdrived's
  events. `state` is the joining model's; without it jetlink reads modeld's runtime record, and a gap in it holds
  the last state rather than reading as a switch."""
  model_ok = owner.sm.seen['modelV2'] and owner.sm.alive['modelV2'] and owner.sm.valid['modelV2']
  if model_ok:
    owner._jetlink_last_model_big = bool(owner.sm['modelV2'].big)
  big = getattr(owner, '_jetlink_last_model_big', False)
  if state is None:
    # Own one bounded public-runtime poll instead of duplicating the vendor
    # tracker's poll or reaching into its private cache. A missing record is
    # unavailable evidence, never a positive hand-back exemption.
    ticks = getattr(owner, '_jetlink_runtime_ticks', 0)
    if ticks == 0:
      try:
        runtime = owner.jetlink_hooks.runtime()
      except Exception:
        runtime = None
      owner._jetlink_runtime = runtime
      owner._jetlink_runtime_valid = bool(runtime is not None and
        getattr(runtime, 'state', None) in ('joining', 'retrying', 'ready', 'running', 'unavailable') and
        type(getattr(runtime, 'active', None)) is bool)
      if not owner._jetlink_runtime_valid:
        owner._jetlink_model_provenance = False
    owner._jetlink_runtime_ticks = (ticks + 1) % max(round(.2 / DT_CTRL), 1)
    runtime = getattr(owner, '_jetlink_runtime', None)
    runtime_valid = getattr(owner, '_jetlink_runtime_valid', False)
    state = runtime.state if runtime_valid and runtime is not None else 'none'
    if model_ok and big and runtime_valid and runtime is not None and state == 'running' and runtime.active:
      owner._jetlink_model_provenance = True
    model_ok = model_ok and runtime_valid
  swap = owner.jetlink_swaps.update(model_ok, big, in_control, state=state)
  if swap.no_entry:
    owner.events.add(log.OnroadEvent.EventName.bigModelLoading)  # no engaging for the second after a swap
  # Jetlink settling is bookkeeping only. It cannot restart the native
  # five-second global communication/localization grace period.
  owner.jetlink_settling, owner.jetlink_link_lost = swap.settling, swap.link_lost
  return swap


# Jetlink on, in control this long, and the big model has not driven yet: say so once.
JETLINK_ABSENT_AFTER_S = 45.
JETLINK_ABSENT_SHOW_S = 6.
JETLINK_ABSENT_ALERT = 'jetlinkAbsent/warning'


def update_jetlink_absent(owner, in_control) -> bool:
  """Jetlink is on but the small model is the one driving. Nothing on the road screen said so: on routes
  00000022 and 00000026-00000029 the phone never joined and the whole drive ran on the small model unannounced.
  Counts time in control while modeld's runtime record says the big model is not running, then offers the notice
  until it has really been on screen for JETLINK_ABSENT_SHOW_S: time hidden behind any other alert, or while
  openpilot is not showing warnings, does not count. Once per drive.
  Call after update_jetlink_swaps(), whose runtime poll this reads."""
  runtime = getattr(owner, '_jetlink_runtime', None)
  big = getattr(owner, '_jetlink_last_model_big', False)
  on = bool(getattr(owner, '_jetlink_runtime_valid', False) and runtime is not None)
  if big or (on and (runtime.active or runtime.state == 'running')):
    owner._jetlink_joined = True
  waiting = (on and in_control and not big and not runtime.active and
             runtime.state in ('joining', 'retrying', 'unavailable') and not getattr(owner, '_jetlink_joined', False))
  seconds = getattr(owner, '_jetlink_absent_s', 0.) + (DT_CTRL if waiting else 0.)
  owner._jetlink_absent_s = seconds
  shown = getattr(owner, '_jetlink_absent_shown_s', 0.)
  current = getattr(getattr(owner, 'AM', None), 'current_alert', None)
  if getattr(owner, 'jetlink_absent', False) and getattr(current, 'alert_type', None) == JETLINK_ABSENT_ALERT:
    shown += DT_CTRL
  owner._jetlink_absent_shown_s = shown
  owner.jetlink_absent = bool(waiting and seconds >= JETLINK_ABSENT_AFTER_S and shown < JETLINK_ABSENT_SHOW_S)
  return owner.jetlink_absent


def jetlink_absent_alert():
  """Jetlink is on and the big model never joined: the small model is driving. Information, not a takeover request.
  Silent and below every driving alert (those are Priority.LOW or higher), so it can never replace "Take Control",
  a driver-monitoring prompt or a lane-change prompt, and it does not make the lead-departure chime stand down."""
  from openpilot.selfdrive.selfdrived.events import ET, Alert, Priority
  alert = Alert("Big Model Not Connected", "Using small model", log.SelfdriveState.AlertStatus.normal,
                log.SelfdriveState.AlertSize.mid, Priority.LOWEST, car.CarControl.HUDControl.VisualAlert.none,
                log.SelfdriveState.AudibleAlert.none, .2)
  alert.alert_type, alert.event_type = JETLINK_ABSENT_ALERT, ET.WARNING
  return alert


def jetlink_lost_alert():
  """The Jetlink big model left while in control: the small model drives on and nothing disengages."""
  from openpilot.selfdrive.selfdrived.events import ET, Alert, Priority
  alert = Alert("Big Model Lost", "Using small model", log.SelfdriveState.AlertStatus.userPrompt,
                log.SelfdriveState.AlertSize.mid, Priority.MID, car.CarControl.HUDControl.VisualAlert.steerRequired,
                log.SelfdriveState.AudibleAlert.warningSoft, .2)
  alert.alert_type, alert.event_type = 'jetlinkLinkLost/warning', ET.WARNING
  return alert
