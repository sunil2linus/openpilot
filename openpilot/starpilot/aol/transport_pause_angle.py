from openpilot.cereal import log
from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS, SAFETY_MAX_AGE_NS
from openpilot.starpilot.aol.transport_pause_conditions import subaru_stop_drive_gear


def _angle_stop_intent_current(self, sm, cp, cs, axis, stamp, now_ns, *, latched, producer):
  from openpilot.starpilot.aol.transport_pause import _configured_transport_native
  from opendbc.car.hyundai.canfd_angle_aol import qualified, temporary_restriction
  from opendbc.car.mazda import ti_aol as mazda_ti_aol
  from opendbc.car.mazda.stock_aol import aol_qualified as mazda_qualified, temporary_restriction as mazda_restriction
  from opendbc.car.subaru.stock_aol import temporary_restriction as subaru_restriction
  from openpilot.starpilot.car.mazda.stock_intent import STOP_NATIVE_GRACE_NS

  from opendbc.car.hyundai.values import CAR

  # Card may see motion before the next Panda report. Only the identical
  # report already validated at rest can bridge that interval.
  pe_long = (cp.carFingerprint == CAR.HYUNDAI_IONIQ_5_PE and cp.openpilotLongitudinalControl and
             qualified(cp, marked_only=True))
  leaving_stop = (pe_long and self.pe_stopped_native is not None and not cs.standstill and .3 < cs.vEgoRaw < float("inf") and
                  not axis.lateralActive and not axis.desiredLongitudinal and not axis.longitudinalActive and
                  cs.canValid and not cs.canTimeout and not cs.accFaulted and not cs.steeringDisengage)
  ccnc_stop = bool((cs.standstill or 0 <= cs.vEgoRaw <= .3) and cp.openpilotLongitudinalControl and
    cp.carFingerprint in (CAR.KIA_EV9, CAR.HYUNDAI_IONIQ_5_PE) and not cs.accFaulted and not cs.steeringDisengage)
  combined_stop = bool(ccnc_stop and axis.desiredLongitudinal and axis.longitudinalActive)
  pending_stop = bool(ccnc_stop and axis.desiredLongitudinal and not axis.longitudinalActive and not axis.lateralActive)
  subaru_stop = cs.standstill and subaru_restriction(cp, cs)
  mazda_ti = bool(cp.brand == 'mazda' and mazda_ti_aol.qualified(cp, marked_only=True))
  # TI profile: the panda withdraws lateral at a standstill (vehicle_moving) and reports it on the 10 Hz
  # aolSafetyWire. On the first moving frames after cs.standstill flips False (drive 00000002: 330.037 / 579.358 s),
  # the latest native packet is still from the stop; retain intent through that bounded window until the next
  # native sample arrives. Cold-start standstill before the first lateral baseline uses healthy_inventory/native.
  mazda_ti_stop_exit = bool(mazda_ti and not cs.standstill and cs.canValid and not cs.canTimeout and
    0 < self.mazda_ti_stop_ns <= now_ns <= self.mazda_ti_stop_ns + SAFETY_MAX_AGE_NS)
  mazda_ti_cold_stop = bool(mazda_ti and (cs.standstill or mazda_ti_stop_exit) and
    not self.lateral_baseline_ns and not axis.lateralActive and
    self.healthy_inventory is not None and self.signature is not None and
    producer and self.signature[14] == producer and self.signature[15] == int(axis.intentIntegrityEpoch))
  if (not (qualified(cp, marked_only=True) or mazda_qualified(cp, marked_only=True) or subaru_stop or ccnc_stop) or
    not subaru_stop_drive_gear(cp, cs.gearShifter, subaru_stop) or
    not (temporary_restriction(cp, cs) or mazda_restriction(cp, cs) or mazda_ti_stop_exit or subaru_stop or leaving_stop) or
    cs.steerFaultTemporary or cs.steerFaultPermanent or
    not latched or self.failed or self.paused or self.pending_event or self.retention_started_ns or
    not (self.lateral_only_baseline or ccnc_stop or leaving_stop or mazda_ti_cold_stop) or
    not mazda_ti_cold_stop and (not self.lateral_inventory or not self.lateral_baseline_ns) or
    not self.session or axis.sessionId != self.session or str(axis.faultReason) != 'none' or
    not producer or not mazda_ti_cold_stop and (producer != self.availability_producer or
      axis.intentIntegrityEpoch != self.availability_epoch) or
    axis.intentProducerSessionId != producer or
    not (axis.desiredLateral or subaru_stop and not axis.lateralActive) or not axis.nativeAcknowledged or
    (axis.desiredLongitudinal or axis.longitudinalActive) and not (combined_stop or pending_stop) or
    not 0 < axis.sourceCarStateMonoTime <= stamp <= now_ns or
    now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS):
    return False
  event_ns = int(sm.logMonoTime['onroadEvents'])
  if (not sm.seen['onroadEvents'] or not sm.valid['onroadEvents'] or not sm.alive['onroadEvents'] or
      not 0 < event_ns <= now_ns or now_ns - event_ns > 1_500_000_000 or
      any(event.immediateDisable or event.softDisable or event.userDisable and
          event.name not in (log.OnroadEvent.EventName.pcmDisable, log.OnroadEvent.EventName.pedalPressed) for event in sm['onroadEvents'])):
    return False
  # A stopped brake can reach Panda before or after the host drops cruise.
  # Keep only the existing lateral intent for one native freshness window.
  stopped_brake = (ccnc_stop and pe_long and cs.standstill and
                   cs.brakePressed and not cs.gasPressed and not axis.lateralActive)
  if not stopped_brake:
    self.pe_stopped_brake_ns = 0
  elif (not self.pe_stopped_brake_ns and self.signature and self.signature[10:14] == (True, True, True, True) and
        0 < self.signature[8] <= self.signature[2] <= now_ns <= self.signature[4]):
    self.pe_stopped_brake_ns = now_ns
  brake_handoff = stopped_brake and 0 < self.pe_stopped_brake_ns <= now_ns <= self.pe_stopped_brake_ns + SAFETY_MAX_AGE_NS
  native = _configured_transport_native(sm, cp, self.session, now_ns,
    require_longitudinal=not (pending_stop or brake_handoff), allow_restricted_lateral=True)
  if native is None and combined_stop:
    newer = _configured_transport_native(sm, cp, self.session, now_ns,
      require_longitudinal=False, allow_restricted_lateral=True)
    if (newer is not None and newer.pandaInventory and 0 < int(sm.logMonoTime['pandaStates']) < newer.sourcePandaStatesMonoTime and
        all(slot.controlsAllowed for slot, config in zip(newer.pandaInventory, cp.safetyConfigs, strict=True)
            if str(config.safetyModel) not in ('silent', 'noOutput'))):
      native = newer
  if mazda_ti_stop_exit and (native is None or native.observedMonoTime > self.mazda_ti_stop_ns + STOP_NATIVE_GRACE_NS):
    return False
  expired_request_off = bool(qualified(cp, marked_only=True) and self.source_retention_started_ns and not axis.lateralActive and
    not axis.desiredLongitudinal and not axis.longitudinalActive and
    0 < self.lateral_source_ns <= now_ns <= self.lateral_source_ns + SAFETY_MAX_AGE_NS and
    0 < self.source_retention_started_ns <= now_ns <= self.source_retention_started_ns + SAFETY_MAX_AGE_NS)
  expected_native_ns = self.healthy_native_ns if mazda_ti_cold_stop else self.lateral_native_ns
  expected_inventory = self.healthy_inventory if mazda_ti_cold_stop else self.lateral_inventory
  retained = bool((not leaving_stop or native == self.pe_stopped_native) and native is not None and native.pandaInventory and
    (native.requestedLateral or expired_request_off and not native.longitudinalAllowed) and
    (not native.lateralAllowed or subaru_stop and not axis.desiredLateral and not axis.lateralActive) and
    (pending_stop or not native.requestedLongitudinal and not combined_stop or
     native.requestedLongitudinal and (brake_handoff or combined_stop and native.longitudinalAllowed)) and
    native.observedMonoTime >= expected_native_ns and
    (native.pandaSerial, tuple(p.hardwareSerial for p in native.pandaInventory)) == expected_inventory)

  if pe_long and retained and (leaving_stop or cs.standstill) and not axis.desiredLongitudinal and not native.requestedLongitudinal:
    self.pe_stopped_native = native
    self.pe_stop_pending = True
  return retained
