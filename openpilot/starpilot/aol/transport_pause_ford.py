"""Ford pedal feedback checks for the initial grant and subsequent gas release."""

from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS
from openpilot.starpilot.aol.transport_pause_session import cp_identity


class FordTransportPause:
  def _same_validated_ford_first_source(self, axis, now_ns):
    """Join the first native grant to an already validated, still-leased axis.

    This retains intent only. It does not admit a new source, renew a lease,
    or change any source/axis/native check used to transmit controls.
    """
    p = self.signature
    if not p or self.ever_lateral_active or self.lateral_native_ns:
      return False
    signature = (str(axis.sessionId), int(axis.sequence), int(axis.observedMonoTime), int(axis.observedMonoTime),
      int(axis.validUntilMonoTime), str(axis.faultReason), int(axis.faultEventMonoTime), str(axis.faultSessionId),
      int(axis.sourceCarStateMonoTime), bool(axis.lateralActive), bool(axis.longitudinalActive),
      bool(axis.desiredLateral), bool(axis.desiredLongitudinal), bool(axis.nativeAcknowledged),
      str(axis.intentProducerSessionId), int(axis.intentIntegrityEpoch))
    return bool(p == signature and
      0 < axis.sourceCarStateMonoTime <= axis.observedMonoTime <= self.healthy_feedback_ns < now_ns <= axis.validUntilMonoTime and
      self.healthy_feedback_ns - axis.sourceCarStateMonoTime <= AXIS_MAX_AGE_NS and
      axis.validUntilMonoTime == axis.observedMonoTime + AXIS_MAX_AGE_NS and
      now_ns - self.healthy_feedback_ns <= AXIS_MAX_AGE_NS)

  def _first_ford_gas_lateral_grant(self, sm, cp, cs, axis, now_ns, *, latched, producer):
    from opendbc.car import structs
    from openpilot.starpilot.car.ford.aol import qualified as ford_qualified
    first_long = ford_qualified(cp, marked_only=True) and cp.openpilotLongitudinalControl
    pending_ack = str(axis.mode) == 'off' and not axis.lateralActive
    if (not first_long or not latched or self.failed or self.paused or
      self.pending_event or self.retention_started_ns or self.source_retention_started_ns or
      not self.session or str(axis.sessionId) != self.session or
      not producer or str(axis.intentProducerSessionId) != producer or int(axis.intentIntegrityEpoch) < 0 or
      self.signature is None or self.signature[14:16] != (producer, int(axis.intentIntegrityEpoch)) or
      str(axis.faultReason) != 'none' or not (pending_ack or str(axis.mode) == 'lateralOnly' and axis.lateralActive) or
      not axis.nativeAcknowledged or not axis.desiredLateral or not axis.desiredLongitudinal or axis.longitudinalActive or
      not 0 < axis.sourceCarStateMonoTime <= axis.observedMonoTime <= now_ns <= axis.validUntilMonoTime or
      (now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS and
        (cs.buttonEvents or not self._same_validated_ford_first_source(axis, now_ns))) or
      not cs.gasPressed or cs.brakePressed or cs.regenBraking or not cs.cruiseState.available or
      not cs.cruiseState.enabled or not cs.canValid or cs.canTimeout or cs.steerFaultTemporary or
      cs.steerFaultPermanent or cs.accFaulted or cs.vehicleSensorsInvalid or cs.steeringDisengage or
      cs.doorOpen or cs.seatbeltUnlatched or cs.gearShifter not in
        (structs.CarState.GearShifter.drive, structs.CarState.GearShifter.sport, structs.CarState.GearShifter.low) or
      not sm.seen['onroadEvents'] or not sm.valid['onroadEvents'] or not sm.alive['onroadEvents'] or
      not 0 < int(sm.logMonoTime['onroadEvents']) <= now_ns or
      now_ns - int(sm.logMonoTime['onroadEvents']) > 1_500_000_000 or
      any(event.immediateDisable or event.softDisable or event.userDisable for event in sm['onroadEvents'])):
      return None
    from openpilot.starpilot.aol.transport_pause import independent_lateral_health
    native = independent_lateral_health(sm, cp, cs, self.session, now_ns)
    if (native is None or native.observedMonoTime < max(self.healthy_native_ns, self.lateral_native_ns) or
        (now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS and native.observedMonoTime <= self.healthy_native_ns) or
        not native.pandaInventory or not native.requestedLongitudinal or native.longitudinalAllowed or
        self.healthy_inventory != (native.pandaSerial, tuple(slot.hardwareSerial for slot in native.pandaInventory))):
      return None
    return native

  def _ford_gas_release_eps_join_current(self, sm, cp, cs, axis, stamp, now_ns, *, producer, latched):
    from openpilot.starpilot.car.ford.aol import temporary_eps_restriction
    gas_was_pressed = self.temporary_eps_gas_override
    previous = self.signature
    if (cp.brand != 'ford' or cp.openpilotLongitudinalControl or
      not cp.safetyConfigs[-1].safetyParam & 128 or
      not latched or not gas_was_pressed or cs.gasPressed or
      not temporary_eps_restriction(cp, cs) or not self.lateral_only_baseline or
      self.failed or self.paused or self.pending_event or self.retention_started_ns or
      not self.ever_lateral_active or cp_identity(cp) != self.cp or previous is None or
      not self.temporary_eps_event_ns or not self.lateral_inventory or not self.lateral_baseline_ns or
      previous[0] != self.session or previous[7] != self.session or previous[1] != self.sequence or
      previous[5] != 'none' or any(previous[9:13]) or not previous[13] or
      previous[6] != self.temporary_eps_event_ns or
      previous[14] != producer or previous[15] != self.availability_epoch or
      not 0 < previous[8] <= previous[2] <= now_ns <= previous[4] or
      now_ns - previous[8] > AXIS_MAX_AGE_NS):
      return False
    if (not axis.qualified or str(axis.sessionId) != self.session or str(axis.faultSessionId) != self.session or
      str(axis.intentProducerSessionId) != producer or int(axis.intentIntegrityEpoch) != self.availability_epoch or
      int(axis.sequence) < self.sequence or str(axis.faultReason) != 'none' or str(axis.mode) != 'off' or
      not axis.nativeAcknowledged or any((axis.desiredLateral,axis.lateralActive,axis.desiredLongitudinal,axis.longitudinalActive)) or
      not sm.seen['aolAxisState'] or not sm.valid['aolAxisState'] or not sm.alive['aolAxisState'] or
      not previous[8] <= axis.sourceCarStateMonoTime <= stamp == axis.observedMonoTime <= now_ns <= axis.validUntilMonoTime or
      now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS or
      axis.validUntilMonoTime - stamp > AXIS_MAX_AGE_NS):
      return False
    event_ns = int(sm.logMonoTime['onroadEvents'])
    events = sm['onroadEvents']
    temporary_names = ('steerTempUnavailable','steerTempUnavailableSilent')
    if (axis.faultEventMonoTime == event_ns or
      min(axis.faultEventMonoTime,event_ns) != self.temporary_eps_event_ns or
      not 0 < max(axis.faultEventMonoTime,event_ns) <= now_ns or
      now_ns-max(axis.faultEventMonoTime,event_ns) > AXIS_MAX_AGE_NS or
      not sm.seen['onroadEvents'] or not sm.valid['onroadEvents'] or not sm.alive['onroadEvents'] or
      now_ns-event_ns > 1_500_000_000 or
      not any(str(e.name)in temporary_names for e in events) or
      any(e.immediateDisable or e.softDisable and str(e.name)!='steerTempUnavailable' or e.userDisable and str(e.name)!='pcmDisable' or
          str(e.name)not in (*temporary_names,'pcmDisable','gasPressedOverride','steerOverride') for e in events)):
      return False
    from openpilot.starpilot.aol.transport_pause import _configured_transport_native
    native = _configured_transport_native(sm,cp,self.session,now_ns,allow_restricted_lateral=True)
    return bool(native is not None and native.pandaInventory and
      not any((native.requestedLateral,native.lateralAllowed,native.requestedLongitudinal,native.longitudinalAllowed)) and
      native.observedMonoTime>=self.lateral_native_ns and
      self.lateral_inventory==(native.pandaSerial,tuple(p.hardwareSerial for p in native.pandaInventory)))
