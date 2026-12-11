"""Mazda Torque Interceptor AOL in the real SelfdriveD / Controls runtime (the AOL authority harness), and the card intent.

From the owner's first drive with the TI profile (drive 00000002):
* a stop with the cruise engaged raised Controls Mismatch (369.4 s): the panda withdraws lateral at a standstill;
* the host latch was lost on the first moving carState after a stop (128.2 / 446.7 / 567.4 / 671.2 s): the native
  status still showed the stop;
* a host source expiry during a brake cancel raised Controls Mismatch (961.6 s): the brake's pedalPressed was not
  accepted as the stock cruise's own user event.
"""
import os
from contextlib import ExitStack
from types import SimpleNamespace
from unittest import mock

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.torque_interceptor import prepare
from opendbc.car.mazda.values import CAR
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.aol.intent import AolSettings, read_settings
from openpilot.starpilot.aol.tests.stock_lateral_test_helpers import authority_case
from openpilot.starpilot.aol.tests.test_ioniq_availability import car_state
from openpilot.starpilot.aol.transport_pause import AVAILABILITY_EVENTS, TransportPauseFeedback
from openpilot.starpilot.aol.vehicle import create_intent, intent_disarming_fault, policy_for
from openpilot.starpilot.car.mazda import aol as mazda_aol
from openpilot.starpilot.car.mazda.stock_intent import STOP_NATIVE_GRACE_NS

GearShifter = structs.CarState.GearShifter


def ti_cp():
  cp = prepare(CarInterface.get_params(CAR.MAZDA_CX5, gen_empty_fingerprint(), [], False, False, False), True)
  cp.fingerprintSource = structs.CarParams.FingerprintSource.fixed
  return cp


def stock_cp():
  return CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], False, False, False)


def marked(cp):
  policy = policy_for(cp)
  cp.safetyConfigs[0].safetyParam |= policy.safety_param_addition
  cp.alternativeExperience |= policy.alternative_experience_addition
  return cp


def runtime(cleanup, cp, engaged):
  cleanup.enter_context(OpenpilotPrefix())
  cleanup.enter_context(mock.patch.dict(os.environ, {'SIMULATION': '0', 'AOL_REPLAY_RUNTIME': '1'}))
  Params().put_bool('AlwaysOnLateral', True, block=True)
  case = authority_case()
  cleanup.callback(case.doCleanups)
  sd, controls, drive = case._authority_callers(engaged, cp=cp, genuine_events=True)
  sd.aol_settings = read_settings(Params())
  return sd, drive


def state(*, stopped=False, engaged=False, brake=False, speed=8.0):
  cs = car_state(brake=brake)
  cs.cruiseState.available = True
  cs.cruiseState.enabled = engaged
  cs.vEgo = cs.vEgoRaw = 0.0 if stopped else speed
  cs.standstill = stopped
  return cs


def names(sd):
  return [str(e.name) for e in sd.events.to_msg()]


@pytest.mark.parametrize('engaged', [True, False])
def test_stop_pauses_and_resumes_without_mismatch(engaged):
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, ti_cp(), engaged)
    for tick in (0, 1, 2):
      axis, st, _ = drive(tick, native_request_long=False, observed_state=state(engaged=engaged))
    assert axis.lateralActive
    for tick in (3, 4, 5):   # stopped: the panda withdraws lateral (vehicle_moving)
      axis, st, _ = drive(tick, native_request_long=False, allowed=False, observed_state=state(stopped=True, engaged=engaged))
      assert not axis.lateralActive and axis.desiredLateral and str(axis.faultReason) == 'none'
      assert 'controlsMismatch' not in names(sd) and not sd.aol_authority_lost
      assert st.enabled == engaged
    for tick in (6, 7):      # rolling again
      axis, st, _ = drive(tick, native_request_long=False, observed_state=state(engaged=engaged))
      assert axis.lateralActive and str(axis.faultReason) == 'none' and st.enabled == engaged


def test_denial_while_moving_is_still_lost_permission():
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, ti_cp(), True)
    for tick in (0, 1, 2):
      axis, _, _ = drive(tick, native_request_long=False, observed_state=state(engaged=True))
    axis, st, _ = drive(3, native_request_long=False, allowed=False, observed_state=state(engaged=True, speed=0.31))
    assert str(axis.faultReason) == 'critical' and 'controlsMismatch' in names(sd) and not st.enabled


def test_stock_profile_stop_unchanged():
  # 7.0.3 pauses cleanly on stock 2022 CX-5 at standstill (expected_stopped_lateral_denial), while a rolling
  # low-speed denial (stopped=False, speed=0.2) is still critical for stock (TI's rule covers 0 <= vEgoRaw <= 0.3).
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, stock_cp(), True)
    for tick in (0, 1, 2):
      drive(tick, native_request_long=False, long_allowed=False, observed_state=state(engaged=True))
    axis, st, _ = drive(3, native_request_long=False, long_allowed=False, allowed=False,
                        observed_state=state(stopped=True, engaged=True))
    assert not axis.lateralActive and axis.desiredLateral and str(axis.faultReason) == 'none'
    assert 'controlsMismatch' not in names(sd) and not sd.aol_authority_lost and st.enabled
    axis, _, _ = drive(4, native_request_long=False, long_allowed=False, observed_state=state(engaged=True, speed=0.2))
    assert axis.lateralActive
    axis, st, _ = drive(5, native_request_long=False, long_allowed=False, allowed=False,
                        observed_state=state(engaged=True, speed=0.2))
    assert str(axis.faultReason) == 'critical' and 'controlsMismatch' in names(sd) and not st.enabled


@pytest.mark.parametrize('pedals', ['none', 'brake', 'brake_steering', 'gas'])
def test_source_expiry_during_aol_with_or_without_the_brake_is_a_pause(pedals):
  # 961.6 s: AOL steering, the brake (and the driver's hands) on, one host step 32 ms after its carState
  brake, steering, gas = pedals.startswith('brake'), pedals == 'brake_steering', pedals == 'gas'
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, ti_cp(), False)
    for tick in (0, 1, 2):
      last = tick == 2
      axis, _, _ = drive(tick, native_request_long=False, brake=brake and last, steering=steering and last, gas=gas and last)
    assert axis.lateralActive or steering
    axis, _, _ = drive(6, timeout=True, brake=brake, steering=steering, gas=gas, native_request_long=False)   # 40 ms old
    assert not axis.lateralActive and str(axis.faultReason) == 'availabilityPause'
    assert not sd.aol_authority_lost and 'controlsMismatch' not in names(sd)


def card_state(brake, gas):
  cs = state(brake=brake)
  cs.gasPressed = gas
  return cs


def card_feedback(sd):
  # card's side of the same pause: the real TransportPauseFeedback on the messages SelfdriveD just published
  feedback = TransportPauseFeedback(sd.CP)
  feedback_sm = messaging.SubMaster(['aolAxisState', 'onroadEvents', 'aolSafetyWire', 'pandaStates'])

  def observe(tick, observed):
    now = 10_000_000_000 + tick * 10_000_000
    samples = [sd.pm.messages[name] for name in ('aolAxisState', 'onroadEvents')]
    for name in ('aolSafetyWire', 'pandaStates'):
      sample = messaging.new_message(name, len(sd.sm[name]), valid=sd.sm.valid[name], logMonoTime=sd.sm.logMonoTime[name])
      setattr(sample, name, sd.sm[name])
      samples.append(sample.as_reader())
    feedback_sm.update_msgs(now / 1e9, samples)
    refused = feedback.observe(feedback_sm, sd.CP, observed, now, latched=True, intent_producer_session='authority-card')
    # card.aol_disarming_fault: a refused pause, or a soft-disable availability event without retention, clears the latch
    events = list(feedback_sm['onroadEvents'])
    if feedback.retention_qualified or feedback.retention_pending:
      events = [e for e in events if not (e.name in AVAILABILITY_EVENTS and e.softDisable and not e.immediateDisable)]
    return bool(refused or intent_disarming_fault(sd.CP, events, observed))
  return observe


@pytest.mark.parametrize('pedals', ['none', 'brake', 'gas'])
@pytest.mark.parametrize('ti', [True, False])
def test_card_keeps_the_latch_through_a_source_expiry_pause(pedals, ti):
  # the reviewer's finding: SelfdriveD published the pause, but card's feedback refused it and dropped the latch
  brake, gas = pedals == 'brake', pedals == 'gas'
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, ti_cp() if ti else stock_cp(), False)
    observe = card_feedback(sd)
    for tick in (0, 1, 2):
      last = tick == 2
      drive(tick, native_request_long=False, brake=brake and last, gas=gas and last)
      assert not observe(tick, card_state(brake and last, gas and last))
    axis, _, _ = drive(6, timeout=True, brake=brake, gas=gas, native_request_long=False)
    disarmed = observe(6, card_state(brake, gas))
    if ti:
      assert str(axis.faultReason) == 'availabilityPause' and not disarmed
    elif pedals != 'none':
      assert disarmed               # stock profile: unchanged


def test_stock_profile_source_expiry_with_the_brake_unchanged():
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, stock_cp(), False)
    for tick in (0, 1, 2):
      drive(tick, native_request_long=False, brake=tick == 2)
    axis, _, _ = drive(6, timeout=True, brake=True, native_request_long=False)
    assert str(axis.faultReason) == 'critical'


@pytest.mark.parametrize('engaged_after', [True, False])
def test_brake_disengage_during_slow_host_tick_keeps_ti_lateral(engaged_after):
  # drive 00000023--e2da648f70 seg 8 (504.568 s): brake pressed at 45 mph while cruise is engaged,
  # host tick > 30 ms late with fresh carState (engaged_after=True: pedalPressed; False: pedalPressed + pcmDisable)
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, ti_cp(), True)
    for tick in (0, 1, 2):
      drive(tick, native_request_long=False, observed_state=state(engaged=True, speed=20.0))
    axis, _, _ = drive(6, native_request_long=False, observed_state=state(engaged=engaged_after, brake=True, speed=20.0))
    assert axis.lateralActive and str(axis.faultReason) == 'none'
    assert not sd.aol_authority_lost and 'controlsMismatch' not in names(sd)


def test_already_off_pcm_disable_during_slow_host_tick_keeps_ti_lateral():
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, ti_cp(), False)
    for tick in (0, 1, 2):
      drive(tick, native_request_long=False, observed_state=state(engaged=False, speed=20.0))
    axis, _, _ = drive(6, native_request_long=False, observed_state=state(engaged=False, speed=20.0))
    assert axis.lateralActive and str(axis.faultReason) == 'none'
    assert not sd.aol_authority_lost and 'controlsMismatch' not in names(sd)


def test_stock_profile_brake_disengage_during_slow_host_tick_unchanged():
  with ExitStack() as cleanup:
    sd, drive = runtime(cleanup, stock_cp(), True)
    for tick in (0, 1, 2):
      drive(tick, native_request_long=False, observed_state=state(engaged=True, speed=20.0))
    axis, _, _ = drive(6, native_request_long=False, observed_state=state(engaged=True, brake=True, speed=20.0))
    assert str(axis.faultReason) == 'critical' and 'controlsMismatch' in names(sd)


# ---- card intent: a native denial that belongs to a stop is no rejection (TI profile only) ----

def cs(**fields):
  s = structs.CarState(canValid=True, gearShifter=GearShifter.drive, **fields)
  s.cruiseState.available = True
  return s.as_reader()


def armed_intent(cp):
  # card's real order (card.py): the intent is created first, the AOL bits are added to the same CarParams after
  policy = policy_for(cp)
  intent = create_intent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)), policy)
  marked(cp)
  intent.startup_main_pending = False
  intent.allowed_latch = True
  intent._last_latch_edge_ns = 1
  return intent


@pytest.mark.parametrize('ti', [True, False])
def test_rejection_from_a_stop_time_native_status(ti):
  intent = armed_intent(ti_cp() if ti else stock_cp())
  now = 1_000_000_000
  for _ in range(5):   # stopped
    now += 10_000_000
    intent.update(cs(standstill=True), fault_active=False, now_ns=now)
  stopped_native = now - 60_000_000           # the native status read while the car was stopped
  now += 10_000_000                           # the first moving carState: the status still shows the stop
  intent.update(cs(vEgo=0.15), fault_active=False, now_ns=now, native_rejection_ns=stopped_native)
  assert intent.allowed_latch == ti           # stock profile: unchanged (cleared)


def test_a_later_denial_still_rejects():
  intent = armed_intent(ti_cp())
  now = 1_000_000_000
  for _ in range(5):
    now += 10_000_000
    intent.update(cs(standstill=True), fault_active=False, now_ns=now)
  stop_end = now
  for _ in range(20):
    now += 10_000_000
    intent.update(cs(vEgo=1.0), fault_active=False, now_ns=now)
  intent.update(cs(vEgo=1.0), fault_active=False, now_ns=now + 10_000_000, native_rejection_ns=stop_end + STOP_NATIVE_GRACE_NS + 1)
  assert not intent.allowed_latch


def test_full_engagement_ignores_a_stop_time_rejection():
  intent = armed_intent(ti_cp())
  intent.allowed_latch = False
  now = 1_000_000_000
  for _ in range(3):
    now += 10_000_000
    intent.update(cs(standstill=True), fault_active=False, now_ns=now)
  kwargs = dict(enabled=False, active=False, source_ns=now, now_ns=now, fault_active=False, observation_valid=True)
  intent.observe_full_engagement(cs(standstill=True), **kwargs)
  now += 10_000_000
  engaged = structs.CarState(canValid=True, gearShifter=GearShifter.drive, standstill=True)
  engaged.cruiseState.available = engaged.cruiseState.enabled = True
  intent.observe_full_engagement(engaged.as_reader(), enabled=True, active=True, source_ns=now, now_ns=now, fault_active=False,
                                 observation_valid=True, native_rejection_ns=now - 50_000_000)
  assert intent.allowed_latch


# ---- the stop rule used by SelfdriveD ----

def native(requested=True, allowed=False):
  return SimpleNamespace(requestedLateral=requested, lateralAllowed=allowed, pandaInventory=[object()])


@pytest.mark.parametrize('change, expected', [
  ({}, True), ({'vEgoRaw': 0.31}, False), ({'gearShifter': GearShifter.reverse}, False),
  ({'steerFaultTemporary': True}, False), ({'steerFaultPermanent': True}, False), ({'accFaulted': True}, False),
  ({'canValid': False}, False), ({'native_allowed': True}, False), ({'native_requested': False}, False), ({'stock': True}, False),
])
def test_stop_rule(change, expected):
  change = dict(change)
  cp = marked(stock_cp() if change.pop('stock', False) else ti_cp())
  n = native(requested=change.pop('native_requested', True), allowed=change.pop('native_allowed', False))
  fields = dict(canValid=True, gearShifter=GearShifter.drive, vEgoRaw=0.0, standstill=True)
  fields.update(change)
  state = structs.CarState(**fields).as_reader()
  with mock.patch('openpilot.starpilot.aol.transport_pause._configured_transport_native', return_value=n):
    assert mazda_aol.ti_expected_stopped_lateral_denial(cp, state, n, sm=None, axis_session_id='s', now_ns=1) == expected
  with mock.patch('openpilot.starpilot.aol.transport_pause._configured_transport_native', return_value=None):
    assert not mazda_aol.ti_expected_stopped_lateral_denial(cp, state, n, sm=None, axis_session_id='s', now_ns=1)


# ---- drive 00000002 regressions: stop->moving TransportPauseFeedback race, cold-start standstill, and leaving-home startup ----

def _set_events(sm, now, specs):
  msg = messaging.new_message('onroadEvents', len(specs), valid=True, logMonoTime=now)
  for idx, (name, immediate, soft, user) in enumerate(specs):
    e = msg.onroadEvents[idx]
    e.name = name
    e.immediateDisable = immediate
    e.softDisable = soft
    e.userDisable = user
  sm.messages['onroadEvents'] = msg.as_reader()
  sm.logMonoTime['onroadEvents'] = now


def test_card_keeps_latch_across_stop_to_moving_transition():
  # drive 00000002 (330.037 / 579.358 s): after a stop, cs.standstill flips False while the 10 Hz aolSafetyWire
  # still carries the stop-time requestedLateral=True, lateralAllowed=False sample (45-63 ms before allw=1 arrives).
  from openpilot.starpilot.tests.test_ford_reverse_intent import NOW, PRODUCER, change, sample

  cp = marked(ti_cp())
  feedback = TransportPauseFeedback(cp)
  seq = 1
  for tick in range(3):   # moving, active lateral baseline
    now = NOW + tick * 10_000_000
    sm, _ = sample(cp, now, now, seq, active=True, requested=True, allowed=True, event_stamp=now)
    seq += 1
    assert not feedback.observe(sm, cp, cs(vEgo=8.0, vEgoRaw=8.0), now, latched=True, intent_producer_session=PRODUCER)

  # Stopped: panda withdraws lateral (allw=0) while host keeps desiredLateral=True, lateralActive=False
  stop_native_obs = NOW + 50_000_000
  for tick in range(3, 6):
    now = NOW + tick * 10_000_000
    sm, _ = sample(cp, now, stop_native_obs if tick == 5 else now, seq,
                   active=False, requested=True, allowed=False, event_stamp=now)
    change(sm, 'aolAxisState', lambda a: setattr(a, 'desiredLateral', True))
    seq += 1
    assert not feedback.observe(sm, cp, cs(standstill=True, vEgo=0.0, vEgoRaw=0.0), now,
                                latched=True, intent_producer_session=PRODUCER)

  # Pull-away: standstill flips False (v ramps past 0.3 m/s raw) while native packet is still from the stop
  for idx, (v, raw) in enumerate(((0.11, 0.19), (0.17, 0.27), (0.23, 0.32), (0.29, 0.36)), start=6):
    now = NOW + idx * 10_000_000
    sm, _ = sample(cp, now, stop_native_obs, seq, active=False, requested=True, allowed=False, event_stamp=now)
    change(sm, 'aolAxisState', lambda a: setattr(a, 'desiredLateral', True))
    seq += 1
    assert not feedback.observe(sm, cp, cs(standstill=False, vEgo=v, vEgoRaw=raw), now,
                                latched=True, intent_producer_session=PRODUCER)

  # Next 10 Hz aolSafetyWire arrives with lateralAllowed=True -> normal healthy path resumes
  now = NOW + 100_000_000
  sm, _ = sample(cp, now, now, seq, active=True, requested=True, allowed=True, event_stamp=now)
  assert not feedback.observe(sm, cp, cs(standstill=False, vEgo=0.33, vEgoRaw=0.37), now,
                              latched=True, intent_producer_session=PRODUCER)


def test_card_rejects_moving_denial_after_stop_grace_expires():
  from openpilot.starpilot.tests.test_ford_reverse_intent import NOW, PRODUCER, change, sample

  cp = marked(ti_cp())
  feedback = TransportPauseFeedback(cp)
  seq = 1
  for tick in range(3):
    now = NOW + tick * 10_000_000
    sm, _ = sample(cp, now, now, seq, active=True, requested=True, allowed=True, event_stamp=now)
    seq += 1
    assert not feedback.observe(sm, cp, cs(vEgo=8.0, vEgoRaw=8.0), now, latched=True, intent_producer_session=PRODUCER)

  stop_ns = NOW + 30_000_000
  sm, _ = sample(cp, stop_ns, stop_ns, seq, active=False, requested=True, allowed=False, event_stamp=stop_ns)
  change(sm, 'aolAxisState', lambda a: setattr(a, 'desiredLateral', True))
  seq += 1
  assert not feedback.observe(sm, cp, cs(standstill=True, vEgo=0.0, vEgoRaw=0.0), stop_ns,
                              latched=True, intent_producer_session=PRODUCER)

  # A genuinely new denial stamped past stop_ns + STOP_NATIVE_GRACE_NS still fails closed
  late_obs = stop_ns + STOP_NATIVE_GRACE_NS + 1
  now = late_obs + 10_000_000
  sm, _ = sample(cp, now, late_obs, seq, active=False, requested=True, allowed=False, event_stamp=now)
  change(sm, 'aolAxisState', lambda a: setattr(a, 'desiredLateral', True))
  assert feedback.observe(sm, cp, cs(standstill=False, vEgo=0.5, vEgoRaw=0.5), now,
                          latched=True, intent_producer_session=PRODUCER)


def test_card_keeps_latch_through_cold_start_standstill():
  # Armed in Drive while stopped (before ever_lateral_active / lateral_baseline_ns): retains intent through stop
  # and the stop-exit frame until panda grants lateralAllowed=True.
  from openpilot.starpilot.tests.test_ford_reverse_intent import NOW, PRODUCER, change, sample

  cp = marked(ti_cp())
  feedback = TransportPauseFeedback(cp)
  seq = 1
  # Frame 0: latched just turned True while stopped, native still idle (req=0, allw=0) -> sets session & healthy_inventory
  now = NOW
  sm, _ = sample(cp, now, now, seq, active=False, requested=False, allowed=False, event_stamp=now)
  change(sm, 'aolAxisState', lambda a: setattr(a, 'desiredLateral', True))
  seq += 1
  assert not feedback.observe(sm, cp, cs(standstill=True, vEgo=0.0, vEgoRaw=0.0), now,
                              latched=True, intent_producer_session=PRODUCER)

  # Frame 1..2: still stopped, native now echoes req=1, allw=0 (panda waiting for vehicle_moving)
  stop_obs = NOW + 20_000_000
  for tick in (1, 2):
    now = NOW + tick * 10_000_000
    sm, _ = sample(cp, now, stop_obs if tick == 2 else now, seq,
                   active=False, requested=True, allowed=False, event_stamp=now)
    change(sm, 'aolAxisState', lambda a: setattr(a, 'desiredLateral', True))
    seq += 1
    assert not feedback.observe(sm, cp, cs(standstill=True, vEgo=0.0, vEgoRaw=0.0), now,
                                latched=True, intent_producer_session=PRODUCER)

  # Frame 3: car begins rolling (standstill=False), native still from stop_obs -> retained
  now = NOW + 30_000_000
  sm, _ = sample(cp, now, stop_obs, seq, active=False, requested=True, allowed=False, event_stamp=now)
  change(sm, 'aolAxisState', lambda a: setattr(a, 'desiredLateral', True))
  seq += 1
  assert not feedback.observe(sm, cp, cs(standstill=False, vEgo=0.15, vEgoRaw=0.2), now,
                              latched=True, intent_producer_session=PRODUCER)

  # Frame 4: panda grants lateralAllowed=True -> normal healthy lateral baseline established
  now = NOW + 40_000_000
  sm, _ = sample(cp, now, now, seq, active=True, requested=True, allowed=True, event_stamp=now)
  assert not feedback.observe(sm, cp, cs(standstill=False, vEgo=0.4, vEgoRaw=0.4), now,
                              latched=True, intent_producer_session=PRODUCER)


@pytest.mark.parametrize('ti', [True, False])
def test_ti_startup_main_survives_park_shift_transit_seatbelt_and_brake(ti):
  # drive 00000002 (4.4..222.2 s): Cruise MAIN is already ON at car start while parked with commIssue /
  # seatbeltNotLatched / wrongGear, shifter passes through GearShifter.unknown between P->R->N->D, and brake is
  # held in Drive before rolling out. TI profile waits cleanly and arms when Drive + brake-released is ready;
  # stock profile keeps its existing behavior.
  from openpilot.cereal import log
  from openpilot.starpilot.tests.test_ford_reverse_intent import NOW, PRODUCER, change, sample

  cp = ti_cp() if ti else stock_cp()
  policy = policy_for(cp)
  intent = create_intent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)), policy)
  marked(cp)
  E = log.OnroadEvent.EventName

  def step(tick, *, gear, brake=False, events=()):
    now = NOW + tick * 10_000_000
    sm, nat = sample(cp, now, now, tick + 1, active=False, requested=False, allowed=False, event_stamp=now)
    _set_events(sm, now, events)
    state = structs.CarState(canValid=True, gearShifter=gear, brakePressed=brake, standstill=True)
    state.cruiseState.available = True
    state = state.as_reader()
    intent.observe_startup_readiness(sm, state, native=nat, panda_ready=True, now_ns=now, producer=PRODUCER)
    intent.update(state, fault_active=False, now_ns=now)

  # 1. Parked with boot commIssue + seatbeltNotLatched + wrongGear
  step(0, gear=GearShifter.park, brake=True, events=[
    (E.commIssue, False, True, False),
    (E.seatbeltNotLatched, False, True, False),
    (E.wrongGear, False, True, False),
  ])
  assert not intent.allowed_latch

  # 2. Shift Park -> unknown (with wrongGear): the exact frame that killed startup_main_pending at 205.4 s
  step(1, gear=GearShifter.unknown, brake=True, events=[(E.wrongGear, False, True, False)])
  assert not intent.allowed_latch
  assert intent.startup_main_pending == ti

  # 3. Reverse with seatbelt buckled (ack=True, fault=none, wrongGear + reverseGear): must NOT arm in Reverse
  step(2, gear=GearShifter.reverse, brake=False, events=[
    (E.wrongGear, False, True, False), (E.reverseGear, False, False, True),
  ])
  step(3, gear=GearShifter.reverse, brake=False, events=[
    (E.wrongGear, False, True, False), (E.reverseGear, False, False, True),
  ])
  assert not intent.allowed_latch

  # 4. Shift Reverse -> unknown -> Neutral -> unknown -> Drive (with brake held): must wait cleanly on brake
  step(4, gear=GearShifter.unknown, brake=True, events=[(E.wrongGear, False, True, False)])
  step(5, gear=GearShifter.drive, brake=True, events=[(E.pcmDisable, False, False, True)])
  step(6, gear=GearShifter.drive, brake=True, events=[(E.pcmDisable, False, False, True)])
  assert not intent.allowed_latch

  # 5. Release brake in Drive: arms on the second fresh sample (TI only; stock already cancelled on step 1)
  step(7, gear=GearShifter.drive, brake=False, events=[(E.pcmDisable, False, False, True)])
  step(8, gear=GearShifter.drive, brake=False, events=[(E.pcmDisable, False, False, True)])
  assert intent.allowed_latch == ti


def test_ti_startup_main_cancels_on_immediate_disable_fault():
  from openpilot.cereal import log
  from openpilot.starpilot.tests.test_ford_reverse_intent import NOW, PRODUCER, sample

  cp = ti_cp()
  policy = policy_for(cp)
  intent = create_intent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)), policy)
  marked(cp)
  E = log.OnroadEvent.EventName

  now = NOW
  sm, nat = sample(cp, now, now, 1, active=False, requested=False, allowed=False, event_stamp=now)
  _set_events(sm, now, [(E.canError, True, False, False)])
  state = structs.CarState(canValid=True, gearShifter=GearShifter.park, brakePressed=True, standstill=True)
  state.cruiseState.available = True
  intent.observe_startup_readiness(sm, state.as_reader(), native=nat, panda_ready=True, now_ns=now, producer=PRODUCER)
  intent.update(state.as_reader(), fault_active=False, now_ns=now)
  assert not intent.startup_main_pending and not intent.allowed_latch


def test_ti_startup_main_waits_for_fresh_native_wire():
  # drive 00000009 (10.893 s): rolling out during boot after pandad skipped one 10 Hz wire tick left a 141 ms-old
  # aolSafetyWire with only 59 ms before expiry. TI startup waits for the next fresh (<= 100 ms) wire instead of
  # consuming startup_main_pending right before expiry.
  from openpilot.cereal import log
  from openpilot.starpilot.tests.test_ford_reverse_intent import NOW, PRODUCER, sample

  cp = ti_cp()
  policy = policy_for(cp)
  intent = create_intent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)), policy)
  marked(cp)
  E = log.OnroadEvent.EventName

  def step(now, wire_obs, seq):
    sm, nat = sample(cp, now, wire_obs, seq, active=False, requested=False, allowed=False, event_stamp=now)
    _set_events(sm, now, [(E.pcmDisable, False, False, True)])
    state = structs.CarState(canValid=True, gearShifter=GearShifter.drive, brakePressed=False, standstill=False, vEgo=1.6)
    state.cruiseState.available = True
    state = state.as_reader()
    intent.observe_startup_readiness(sm, state, native=nat, panda_ready=True, now_ns=now, producer=PRODUCER)
    intent.update(state, fault_active=False, now_ns=now)

  # Aging wire (133 ms and 141 ms old): does not consume startup_main_pending
  stale_obs = NOW - 133_000_000
  step(NOW, stale_obs, 1)
  step(NOW + 8_000_000, stale_obs, 2)
  assert intent.startup_main_pending and not intent.allowed_latch

  # Fresh wire arrives 60 ms later: arms cleanly on the second fresh sample
  fresh_obs = NOW + 60_000_000
  step(fresh_obs + 5_000_000, fresh_obs, 3)
  assert intent.startup_main_pending and not intent.allowed_latch
  step(fresh_obs + 15_000_000, fresh_obs, 4)
  assert not intent.startup_main_pending and intent.allowed_latch
