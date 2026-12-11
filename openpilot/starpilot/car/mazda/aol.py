from opendbc.car import structs
from opendbc.car.mazda import ti_aol
from opendbc.car.mazda.stock_aol import aol_qualified, qualified, temporary_restriction
from openpilot.starpilot.aol.policy import AolVehiclePolicy
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent


# Two profiles, the same intent and runtime: stock (2022 CX-5 / 2021 CX-9, safety param 0) and the Torque Interceptor
# one (opendbc/car/mazda/ti_aol.py: the TI_AOL safety param bit is added at car start, like alternative experience 32).
def policy_for(cp):
  admitted = aol_qualified(cp)
  ti = ti_aol.qualified(cp)
  return AolVehiclePolicy(intent_supported=admitted, settings_supported=admitted, runtime_supported=admitted,
                          normal_runtime_supported=admitted, ordinary_axis_ack_required=aol_qualified(cp, marked_only=True),
                          explicit_latch=admitted, alternative_experience_addition=32 if admitted else 0,
                          safety_param_addition=ti_aol.ADDITION if ti else 0)


def native_profile_supported(model, param):
  return model == int(structs.CarParams.SafetyModel.mazda) and (param == 0 or ti_aol.native_param(param))


def native_accepts_cp(cp, model, param):
  # Each profile accepts only its own native params (stock 0, TI the TI AOL params).
  if qualified(cp, marked_only=True):
    return model == int(structs.CarParams.SafetyModel.mazda) and param == 0
  return bool(ti_aol.qualified(cp, marked_only=True) and model == int(structs.CarParams.SafetyModel.mazda) and
              ti_aol.native_param(param))


def native_latch_rejected(cp, native):
  return aol_qualified(cp, marked_only=True) and native.requestedLateral and not native.lateralAllowed


def ordinary_axis_request_allowed(cp, state):
  return aol_qualified(cp, marked_only=True) and state.canValid and not state.canTimeout and not state.steerFaultPermanent


def retain_on_native_denial(cp, native, state):
  return temporary_restriction(cp, state)


def create_intent(cp, settings):
  return MazdaStockCardIntent(cp, settings)


def _ti_brake_sample_ok(cp, settings, state):
  """One healthy Drive-gear brake press (no gas) of the Torque Interceptor profile, above any brake pause speed."""
  import math
  return bool(state.brakePressed and not state.gasPressed and state.canValid and not state.canTimeout and
    state.cruiseState.available and not state.steerFaultTemporary and not state.steerFaultPermanent and
    not state.accFaulted and not state.doorOpen and not state.seatbeltUnlatched and
    not state.vehicleSensorsInvalid and not state.steeringDisengage and not state.regenBraking and
    state.gearShifter == structs.CarState.GearShifter.drive and
    (settings.pause_brake_mps <= 0 or state.standstill or
     (math.isfinite(state.vEgo) and state.vEgo >= settings.pause_brake_mps)))


def ti_brake_withdrawal(cp, cs, *, settings, source_ns, now_ns, cancel_samples=()):
  """Torque Interceptor profile only: the driver's brake takes the cruise off but keeps a granted LAT axis. True when
  the current state or a recent drained car state (same checks) is such a brake press."""
  from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS
  try:
    if settings is None or not ti_aol.qualified(cp, marked_only=True):
      return False
    if _ti_brake_sample_ok(cp, settings, cs):
      return True
    return any(sample.valid and 0 < sample.logMonoTime <= source_ns and now_ns - sample.logMonoTime <= AXIS_MAX_AGE_NS and
               _ti_brake_sample_ok(cp, settings, sample.carState) for sample in cancel_samples)
  except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
    return False


def physical_cancel_lateral_allowed(cp, cs, intent, native, *, settings, previous,
                                    source_ns, now_ns, axis_session_id, allow_brake=False, cancel_samples=()) -> bool:
  """Let the mapped intent owner apply Cancel (or, only with the Torque Interceptor profile and allow_brake, the driver's
  brake) while retaining a granted LAT axis."""
  from openpilot.starpilot.aol.intent import ButtonType
  from openpilot.starpilot.aol.runtime import (AXIS_MAX_AGE_NS, INTENT_MAX_AGE_NS, SAFETY_MAX_AGE_NS,
                                               native_inventory_matches_cp)
  try:
    brake = bool(allow_brake and ti_brake_withdrawal(cp, cs, settings=settings, source_ns=source_ns, now_ns=now_ns,
                                                     cancel_samples=cancel_samples))
    return bool(aol_qualified(cp, marked_only=True) and settings is not None and settings.enabled and
      previous is not None and previous.lateral_active and previous.native_acknowledged and
      intent is not None and intent.settingsQualified and intent.allowedLatch and intent.lateralArmed and
      not intent.pauseLateral and intent.producerSessionId and intent.carStateLogMonoTime == source_ns and
      0 < source_ns <= intent.observedMonoTime <= now_ns <= intent.validUntilMonoTime and
      now_ns - source_ns <= AXIS_MAX_AGE_NS and now_ns - intent.observedMonoTime <= INTENT_MAX_AGE_NS and
      intent.validUntilMonoTime - intent.observedMonoTime <= SAFETY_MAX_AGE_NS and
      cs.canValid and not cs.canTimeout and cs.cruiseState.available and not cs.steerFaultTemporary and
      not cs.steerFaultPermanent and not cs.accFaulted and not cs.doorOpen and
      (any(event.type == ButtonType.cancel for event in cs.buttonEvents) or brake) and
      native is not None and native.compatible and int(native.protocolVersion) == 1 and
      axis_session_id and native.axisSessionId == axis_session_id and native.requestedLateral and native.lateralAllowed and
      native_accepts_cp(cp, native.safetyModel, native.safetyParam) and native.pandaInventory and
      native_inventory_matches_cp(native, cp) and
      0 < native.observedMonoTime <= now_ns <= native.validUntilMonoTime and
      now_ns - native.observedMonoTime <= SAFETY_MAX_AGE_NS and
      native.validUntilMonoTime - native.observedMonoTime <= SAFETY_MAX_AGE_NS)
  except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
    return False


def ti_expected_stopped_lateral_denial(cp, cs, native, *, sm, axis_session_id, now_ns):
  """A stop with the Torque Interceptor profile: the panda withdraws lateral at a standstill (vehicle_moving); that
  is an expected pause, not lost permission. Same rule as Hyundai's angle stop (vEgoRaw <= 0.3 m/s, where openpilot
  does not steer anyway). Intent only: the panda still decides every command."""
  import math
  from openpilot.starpilot.aol.transport_pause import _configured_transport_native
  try:
    return bool(cp.brand == 'mazda' and ti_aol.qualified(cp, marked_only=True) and
      cs.canValid and not cs.canTimeout and not cs.steerFaultTemporary and not cs.steerFaultPermanent and
      not cs.accFaulted and cs.gearShifter == structs.CarState.GearShifter.drive and
      math.isfinite(cs.vEgoRaw) and 0.0 <= cs.vEgoRaw <= 0.3 and
      native is not None and native.requestedLateral and not native.lateralAllowed and native.pandaInventory and
      _configured_transport_native(sm, cp, axis_session_id, now_ns, native, allow_restricted_lateral=True) == native)
  except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
    return False


def expected_stopped_lateral_denial(cp, state, native, *, sm, axis_session_id, now_ns):
  from openpilot.starpilot.aol.transport_pause import _configured_transport_native

  return bool(qualified(cp, marked_only=True) and state.canValid and not state.canTimeout and
    state.standstill and state.gearShifter == structs.CarState.GearShifter.drive and
    state.cruiseState.available and not state.steerFaultPermanent and not state.accFaulted and
    native is not None and native.pandaInventory and native.requestedLateral and not native.lateralAllowed and
    not native.requestedLongitudinal and not native.longitudinalAllowed and
    _configured_transport_native(sm, cp, axis_session_id, now_ns, native, allow_restricted_lateral=True) == native)


def retain_pending_restriction(feedback, sm, cp, state, axis, stamp, now_ns, *, latched, producer):
  """Retain intent across a physical restriction and its pending LAT grant."""
  from openpilot.cereal import log
  from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS, SAFETY_MAX_AGE_NS
  from openpilot.starpilot.aol.transport_pause import _configured_transport_native

  prior = feedback.signature
  physical = state.steerFaultTemporary or (qualified(cp, marked_only=True) and state.standstill)
  eps_on_previous_grant = bool(state.steerFaultTemporary and axis.lateralActive and
    axis.desiredLateral and axis.nativeAcknowledged and str(axis.mode) == 'lateralOnly' and
    prior is not None and prior[9] and prior[11] and prior[13] and not prior[10] and not prior[12] and
    0 < prior[8] <= prior[2] <= now_ns <= prior[4])
  restricted_ns = getattr(feedback, 'mazda_restriction_ns', 0)
  if (not latched or feedback.failed or feedback.paused or feedback.pending_event or feedback.retention_started_ns or
      not aol_qualified(cp, marked_only=True) or not state.canValid or state.canTimeout or state.steerFaultPermanent or
      state.gearShifter != structs.CarState.GearShifter.drive or not state.cruiseState.available or
      state.accFaulted or state.doorOpen or state.seatbeltUnlatched or state.vehicleSensorsInvalid or
      state.steeringDisengage or state.buttonEvents or state.regenBraking or
      not (physical or 0 < restricted_ns <= now_ns <= restricted_ns + SAFETY_MAX_AGE_NS) or
      prior is None or not producer or prior[14:16] != (producer, int(axis.intentIntegrityEpoch)) or axis.intentProducerSessionId != producer or
      prior[5] != 'none' or str(axis.faultReason) != 'none' or
      not feedback.session or axis.sessionId != feedback.session or not feedback.healthy_inventory or
      axis.lateralActive and not eps_on_previous_grant or axis.desiredLongitudinal or axis.longitudinalActive or
      not 0 < prior[8] <= axis.sourceCarStateMonoTime <= stamp <= now_ns or
      now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS):
    return False
  event_ns = int(sm.logMonoTime['onroadEvents'])
  names = log.OnroadEvent.EventName
  if (not sm.seen['onroadEvents'] or not sm.valid['onroadEvents'] or not sm.alive['onroadEvents'] or
      not 0 < event_ns <= now_ns or now_ns - event_ns > 1_500_000_000 or
      any(e.immediateDisable or e.softDisable and e.name != names.steerTempUnavailable or
          e.userDisable and not (e.name == names.pcmDisable and not state.cruiseState.enabled or
                                e.name == names.pedalPressed and state.brakePressed and not state.gasPressed)
          for e in sm['onroadEvents'])):
    return False
  native = _configured_transport_native(sm, cp, feedback.session, now_ns, allow_restricted_lateral=True)
  if (native is None or not native.pandaInventory or native.requestedLongitudinal or native.longitudinalAllowed or
      eps_on_previous_grant and not native.requestedLateral or
      native.observedMonoTime < feedback.healthy_native_ns or
      (native.pandaSerial, tuple(p.hardwareSerial for p in native.pandaInventory)) != feedback.healthy_inventory):
    return False
  feedback.mazda_restriction_native_ns = int(native.observedMonoTime)
  if physical:
    feedback.mazda_restriction_ns = now_ns
  return True
