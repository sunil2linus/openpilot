from dataclasses import replace

import pytest
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.runtime import AxisDecision
from openpilot.starpilot.aol.wire import IntentState, PandaSlot, SafetyState
from openpilot.starpilot.car.mazda.aol import physical_cancel_lateral_allowed


def proof(identity):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], False, False, False)
  cp.alternativeExperience = 32
  cs = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive)
  cs.cruiseState.available = True
  cs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.cancel, pressed=True)]
  settings = AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0))
  intent = IntentState('card-session', 1, 1_000_000_000, 1_000_000_000, 1_200_000_000,
                       True, False, False, True, True)
  native = SafetyState(1, True, 1_000_000_000, 1_200_000_000, 13, 0, True, False, True, False,
                       'mazda-panda', 'axis-session', 1_000_000_000,
                       (PandaSlot(0, 'mazda-panda', 13, 0, 32),))
  context = {'settings': settings, 'previous': AxisDecision(True, False, True, False, True),
             'source_ns': 1_000_000_000, 'now_ns': 1_010_000_000, 'axis_session_id': 'axis-session'}
  return cp, cs, intent, native, context


@pytest.mark.parametrize('identity', (CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021))
def test_cancel_keeps_existing_native_lateral_and_handles_release(identity):
  cp, cs, intent, native, context = proof(identity)
  assert physical_cancel_lateral_allowed(cp, cs, intent, native, **context)
  cs.buttonEvents[0].pressed = False
  assert physical_cancel_lateral_allowed(cp, cs, intent, native, **context)


@pytest.mark.parametrize('failure', (
  'disabled', 'unarmed', 'paused',
  'intent_stale', 'source_mismatch', 'main_off', 'invalid_can', 'timeout', 'temporary_eps', 'permanent_eps',
  'acc_fault', 'no_cancel', 'native_missing', 'native_denied', 'native_unrequested', 'native_stale',
  'native_session', 'native_model', 'native_param', 'native_rx_fault', 'native_fault', 'no_inventory',
  'no_previous', 'previous_inactive', 'profile_unmarked', 'dashcam',
))
def test_cancel_exception_never_invents_intent_or_permission(failure):
  cp, cs, intent, native, context = proof(CAR.MAZDA_CX5_2022)
  if failure == 'disabled':
    context['settings'] = replace(context['settings'], enabled=False)
  elif failure == 'unarmed':
    intent = replace(intent, allowedLatch=False, lateralArmed=False)
  elif failure == 'paused':
    intent = replace(intent, pauseLateral=True)
  elif failure == 'intent_stale':
    intent = replace(intent, observedMonoTime=700_000_000, carStateLogMonoTime=700_000_000)
  elif failure == 'source_mismatch':
    context['source_ns'] -= 1
  elif failure == 'main_off':
    cs.cruiseState.available = False
  elif failure == 'invalid_can':
    cs.canValid = False
  elif failure == 'timeout':
    cs.canTimeout = True
  elif failure == 'temporary_eps':
    cs.steerFaultTemporary = True
  elif failure == 'permanent_eps':
    cs.steerFaultPermanent = True
  elif failure == 'acc_fault':
    cs.accFaulted = True
  elif failure == 'no_cancel':
    cs.buttonEvents = []
  elif failure == 'native_missing':
    native = None
  elif failure == 'native_denied':
    native = replace(native, lateralAllowed=False)
  elif failure == 'native_unrequested':
    native = replace(native, requestedLateral=False)
  elif failure == 'native_stale':
    native = replace(native, observedMonoTime=700_000_000, validUntilMonoTime=900_000_000)
  elif failure == 'native_session':
    native = replace(native, axisSessionId='other-axis')
  elif failure == 'native_model':
    native = replace(native, safetyModel=0)
  elif failure == 'native_param':
    native = replace(native, safetyParam=2)
  elif failure == 'native_rx_fault':
    native = replace(native, pandaInventory=(replace(native.pandaInventory[0], safetyRxChecksInvalid=True),))
  elif failure == 'native_fault':
    native = replace(native, pandaInventory=(replace(native.pandaInventory[0], faults=1),))
  elif failure == 'no_inventory':
    native = replace(native, pandaInventory=())
  elif failure == 'no_previous':
    context['previous'] = None
  elif failure == 'previous_inactive':
    context['previous'] = AxisDecision()
  elif failure == 'profile_unmarked':
    cp.alternativeExperience = 0
  elif failure == 'dashcam':
    cp.dashcamOnly = True
  assert not physical_cancel_lateral_allowed(cp, cs, intent, native, **context)


@pytest.mark.parametrize('action', (3, 4, 9))
@pytest.mark.parametrize('slot', range(3))
def test_mapped_cancel_uses_current_owner_intent(action, slot):
  cp, cs, intent, native, context = proof(CAR.MAZDA_CX5_2022)
  actions = [0, 0, 0]
  actions[slot] = action
  context['settings'] = replace(context['settings'], cancel_actions=tuple(actions))
  assert physical_cancel_lateral_allowed(cp, cs, intent, native, **context)
  assert not physical_cancel_lateral_allowed(cp, cs, replace(intent, pauseLateral=True), native, **context)
  assert not physical_cancel_lateral_allowed(cp, cs, replace(intent, allowedLatch=False, lateralArmed=False), native, **context)


# ---- Torque Interceptor profile: the driver's brake keeps a granted LAT axis (drive 00000023--e2da648f70 seg 8, 504.568 s) ----
from opendbc.car.mazda.torque_interceptor import prepare
from openpilot.starpilot.car.mazda.aol import policy_for, ti_brake_withdrawal

ENVELOPE = type('Envelope', (), {})


def envelope(cs, ns):
  e = ENVELOPE()
  e.valid, e.logMonoTime, e.carState = True, ns, cs
  return e


def ti_proof(brake=True, identity=CAR.MAZDA_CX5):
  cp = prepare(CarInterface.get_params(identity, gen_empty_fingerprint(), [], False, False, False), True)
  cp.fingerprintSource = structs.CarParams.FingerprintSource.fixed
  policy = policy_for(cp)
  cp.safetyConfigs[0].safetyParam |= policy.safety_param_addition
  cp.alternativeExperience |= policy.alternative_experience_addition
  cs = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive, brakePressed=brake)
  cs.cruiseState.available = True
  cs.cruiseState.enabled = True
  settings = AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0))
  param = int(cp.safetyConfigs[0].safetyParam)
  intent = IntentState('card-session', 1, 1_000_000_000, 1_000_000_000, 1_200_000_000,
                       True, False, False, True, True)
  native = SafetyState(1, True, 1_000_000_000, 1_200_000_000, 13, param, True, False, True, False,
                       'mazda-panda', 'axis-session', 1_000_000_000,
                       (PandaSlot(0, 'mazda-panda', 13, param, 32),))
  context = {'settings': settings, 'previous': AxisDecision(True, False, True, False, True),
             'source_ns': 1_000_000_000, 'now_ns': 1_010_000_000, 'axis_session_id': 'axis-session'}
  return cp, cs, intent, native, context


def test_ti_brake_keeps_lat_only_when_the_caller_allows_it():
  cp, cs, intent, native, context = ti_proof()
  assert not physical_cancel_lateral_allowed(cp, cs, intent, native, **context)          # default: Cancel only
  assert physical_cancel_lateral_allowed(cp, cs, intent, native, allow_brake=True, **context)
  assert ti_brake_withdrawal(cp, cs, settings=context['settings'], source_ns=1_000_000_000, now_ns=1_010_000_000)


def test_ti_brake_seen_only_in_a_drained_sample_still_counts():
  cp, cs, intent, native, context = ti_proof(brake=False)
  _, brake_cs, _, _, _ = ti_proof(brake=True)
  samples = (envelope(brake_cs, 995_000_000),)
  assert not physical_cancel_lateral_allowed(cp, cs, intent, native, allow_brake=True, **context)
  assert physical_cancel_lateral_allowed(cp, cs, intent, native, allow_brake=True, cancel_samples=samples, **context)
  old = (envelope(brake_cs, 900_000_000),)           # older than AXIS_MAX_AGE_NS
  assert not physical_cancel_lateral_allowed(cp, cs, intent, native, allow_brake=True, cancel_samples=old, **context)


@pytest.mark.parametrize('failure', ('gas', 'reverse', 'seatbelt', 'regen', 'below_pause_speed', 'acc_fault', 'temporary_eps',
                                     'main_off', 'invalid_can', 'native_denied'))
def test_ti_brake_exception_never_invents_permission(failure):
  cp, cs, intent, native, context = ti_proof()
  if failure == 'gas':
    cs.gasPressed = True
  elif failure == 'reverse':
    cs.gearShifter = structs.CarState.GearShifter.reverse
  elif failure == 'seatbelt':
    cs.seatbeltUnlatched = True
  elif failure == 'regen':
    cs.regenBraking = True
  elif failure == 'below_pause_speed':
    context['settings'] = replace(context['settings'], pause_brake_mps=25.)
  elif failure == 'acc_fault':
    cs.accFaulted = True
  elif failure == 'temporary_eps':
    cs.steerFaultTemporary = True
  elif failure == 'main_off':
    cs.cruiseState.available = False
  elif failure == 'invalid_can':
    cs.canValid = False
  elif failure == 'native_denied':
    native = replace(native, lateralAllowed=False)
  assert not physical_cancel_lateral_allowed(cp, cs, intent, native, allow_brake=True, **context)


def test_standstill_brake_is_allowed_below_the_pause_speed():
  cp, cs, intent, native, context = ti_proof()
  context['settings'] = replace(context['settings'], pause_brake_mps=25.)
  cs.standstill = True
  assert physical_cancel_lateral_allowed(cp, cs, intent, native, allow_brake=True, **context)


@pytest.mark.parametrize('identity', (CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021))
def test_stock_profile_brake_is_never_exempted(identity):
  cp, cs, intent, native, context = proof(identity)
  cs.buttonEvents = []
  cs.brakePressed = True
  assert not physical_cancel_lateral_allowed(cp, cs, intent, native, allow_brake=True, **context)
  assert not ti_brake_withdrawal(cp, cs, settings=context['settings'], source_ns=context['source_ns'], now_ns=context['now_ns'])
