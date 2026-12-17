"""The MRCC button actuator against a small model of the car's set speed (mrcc_sim.py)."""
from openpilot.starpilot.car.mazda.speed import actuator as A
from openpilot.starpilot.car.mazda.speed import car_profile as CPF
from openpilot.starpilot.car.mazda.speed.tests.mrcc_sim import Mrcc, run, events

MPH = A.MPH


def sends(car, button=None):
  return [s[:3] for s in car.sent if button is None or s[1] == button]


def test_taps_down_exactly_to_the_command_with_the_counter_pattern_and_gap():
  act, car = A.Actuator(), Mrcc(45)
  run(act, car, 400, command=42)
  assert round(car.set_units) == 42
  taps = sends(car)
  assert len(taps) == 3 and all(b == A.SET_MINUS for _, b, _ in taps)
  frames = [f for f, _, _ in taps]
  assert all(b - a >= A.BUTTON_GAP for a, b in zip(frames, frames[1:], strict=False))
  run(act, car, 300, command=42)
  assert len(sends(car)) == 3                       # nothing more once there
  assert act.latency is not None


def test_tap_counters_follow_the_pattern_and_skip():
  act, car = A.Actuator(), Mrcc(50, latency=5)
  outs = run(act, car, 3000, command=lambda f: 47 if f < 1500 else 50)
  assert round(car.set_units) == 50
  offsets = [(c - wheel) % 16 for _, _, c, wheel in car.sent]
  assert offsets and set(offsets) <= {0, 1}          # create_button_cmd sends counter + 1: wheel + 2 or wheel + 1
  slots = len(events(outs, "tap"))
  assert slots == 6 and offsets[:3] == [1, 1, 0]      # the 4th slot of the pattern is skipped


def test_ignored_taps_still_reach_the_command_never_past_it():
  act, car = A.Actuator(), Mrcc(50, ignore=4)
  lowest = [99]
  run(act, car, 2000, command=43, every=lambda f, d: lowest.__setitem__(0, min(lowest[0], car.set_units)))
  assert round(car.set_units) == 43 and round(lowest[0]) >= 43


def test_hold_for_a_big_drop_lands_on_the_command_and_never_below():
  act, car = A.Actuator(), Mrcc(60, latency=10)
  lowest = [99]
  outs = run(act, car, 1500, command=40, every=lambda f, d: lowest.__setitem__(0, min(lowest[0], car.set_units)))
  assert events(outs, "hold_start")
  assert round(car.set_units) == 40 and round(lowest[0]) >= 40
  assert len(events(outs, "tap")) <= 2              # a hold, then at most a tap or two


def test_hold_up_then_taps_never_above_the_command():
  act, car = A.Actuator(), Mrcc(30, latency=10, v_mph=28)
  highest = [0]
  outs = run(act, car, 2500, command=52, every=lambda f, d: highest.__setitem__(0, max(highest[0], car.set_units)))
  assert events(outs, "hold_start")
  assert round(car.set_units) == 52 and round(highest[0]) <= 52


def test_measured_overrun_is_learned_and_kept_as_margin():
  act, car = A.Actuator(), Mrcc(70, latency=10, overrun=1)
  lowest = [99]
  run(act, car, 3000, command=40, every=lambda f, d: lowest.__setitem__(0, min(lowest[0], car.set_units)))
  assert act.holds_learned and act.holds_learned[0][0] == 1
  assert act.overrun[A.SET_MINUS] == 1
  assert round(car.set_units) == 40
  # the next drive starts with the margin the profile kept
  act2 = A.Actuator(overrun_down=1)
  car2 = Mrcc(70, latency=10, overrun=1)
  low2 = [99]
  run(act2, car2, 3000, command=40, every=lambda f, d: low2.__setitem__(0, min(low2[0], car2.set_units)))
  assert round(low2[0]) >= 40 and round(car2.set_units) == 40


def test_holds_that_do_nothing_are_switched_off_and_taps_do_the_job():
  act, car = A.Actuator(), Mrcc(60, latency=10, holds_work=False)
  outs = run(act, car, 4000, command=45)
  assert len(events(outs, "hold_miss")) <= A.HOLD_MISS_LIMIT
  assert round(car.set_units) == 45


def test_driver_buttons_win():
  act, car = A.Actuator(), Mrcc(50)

  def driver(f, d):
    if 150 <= f < 160:
      d["set_minus"] = True
      if f == 151:
        car._move(-1)                               # his own tap lands
  outs = run(act, car, 600, command=45, every=driver)
  drv = events(outs, "driver")
  assert drv and drv[0]["direction"] == A.SET_MINUS
  # nothing of ours while he is on the button or within DRIVER_QUIET after
  assert not [s for s in car.sent if 150 <= s[0] < 160 + A.frames(A.DRIVER_QUIET)]


def test_unexplained_change_is_his():
  act, car = A.Actuator(), Mrcc(50)
  run(act, car, 50)
  car._move(+3)
  outs = run(act, car, 5)
  e = events(outs, "driver")
  assert e and e[0]["why"] == "unexplained" and e[0]["direction"] == A.SET_PLUS


def test_no_press_on_gas_brake_cruise_off_standstill_openpilot_button():
  for kw in ({"gas": True}, {"brake": True}, {"cruise": False}, {"standstill": True}, {"other_button": True}):
    act, car = A.Actuator(), Mrcc(50)
    run(act, car, 500, command=40, **kw)
    assert not car.sent, kw


def test_gas_settle_after_release():
  act, car = A.Actuator(), Mrcc(50)
  run(act, car, 100, command=40, gas=True)
  run(act, car, A.frames(A.GAS_SETTLE) - 2, command=40)
  assert not car.sent
  run(act, car, 50, command=40)
  assert car.sent


def test_dry_run_never_presses_but_says_what_it_would_do():
  act, car = A.Actuator(), Mrcc(50)
  outs = run(act, car, 300, command=40, dry_run=True)
  assert not car.sent and any(o.would_press == A.SET_MINUS for o in outs)


def test_fraction_landing_of_ours_disables_for_the_drive():
  act, car = A.Actuator(), Mrcc(50)
  run(act, car, 20, command=50)
  orig = car._move
  car._move = lambda steps: setattr(car, "set", car.set + steps * A.KPH)   # the car steps in km/h
  run(act, car, 400, command=45)
  assert act.disabled
  n = len(car.sent)
  car._move = orig
  run(act, car, 400, command=40)
  assert len(car.sent) == n


def test_car_that_ignores_everything_backs_off_then_gives_up():
  act, car = A.Actuator(), Mrcc(50, ignore=1, holds_work=False)
  outs = run(act, car, int(3 * (A.NO_EFFECT_BACKOFF + 20) / A.DT), command=40)
  assert len(events(outs, "backoff")) == A.NO_EFFECT_TRIPS and act.disabled
  assert len(events(outs, "tap")) <= A.NO_EFFECT_TRIPS * (A.NO_EFFECT_LIMIT + 1)


def test_never_below_the_cars_minimum():
  act, car = A.Actuator(), Mrcc(25)
  run(act, car, 1500, command=10)
  assert car.set >= A.CAR_MIN_SET - 1e-6 and round(car.set_units) == 19


def test_set_max_is_90_and_learned_lower_only_after_spaced_misses():
  act, car = A.Actuator(), Mrcc(88, max_mph=88, v_mph=86)
  outs = run(act, car, 2000, command=95)
  assert act.set_max is not None and abs(act.set_max - 88 * MPH) < 0.01
  assert events(outs, "set_max") and not act.disabled
  n = len(car.sent)
  run(act, car, 1000, command=95)
  assert len(car.sent) == n                        # no more SET+ at the learned top
  act, car = A.Actuator(), Mrcc(89, v_mph=87)
  run(act, car, 1500, command=99)
  assert round(car.set_units) == 90 and act.set_max is None


def test_no_set_plus_while_the_car_is_faster_than_the_set():
  act, car = A.Actuator(), Mrcc(40, v_mph=46)
  run(act, car, 500, command=45)
  assert not sends(car, A.SET_PLUS)


def test_no_set_minus_while_the_car_is_faster_than_the_set():
  # r3 rt 435: the car at ~32 mph coasting above a set of 28 after his gas; our SET- made the stock cruise take the
  # current speed (28 -> 31). Now no SET- (tap or hold) while the car is JUMP_STEPS or more above the set.
  act, car = A.Actuator(), Mrcc(28, v_mph=31.7, jump=True)
  run(act, car, 100, gas=True)                      # his gas: the car above the set
  outs = run(act, car, 300, command=15)
  assert not sends(car, A.SET_MINUS) and round(car.set_units) == 28 and not events(outs, "hold_start")
  # once the car is back near the set, SET- goes (and steps down, no jump)
  car.track = True                                  # the cruise brings the car back to the set
  outs = run(act, car, 3000, command=24)
  assert sends(car, A.SET_MINUS) and round(car.set_units) == 24 and not events(outs, "driver")


def test_set_minus_still_steps_down_when_we_lowered_the_set_below_the_car():
  # our own slowdown: the set runs ahead of the car (car 50, set 44): SET- goes on as always
  act, car = A.Actuator(), Mrcc(50, v_mph=50)
  run(act, car, 50)
  car.set = 44 * MPH
  act.last_set = car.set
  outs = run(act, car, 400, command=40)
  assert sends(car, A.SET_MINUS) and round(car.set_units) == 40 and not events(outs, "driver")


def test_a_jump_after_our_press_is_ours_never_his():
  # the press went while the car was near the set and lands with the car well above it (the sim's jump: as after his
  # gas): the stock cruise jumps the set UP to the car's speed. That change is our press's: ours, not his.
  act, car = A.Actuator(), Mrcc(28, v_mph=29, jump=True)
  run(act, car, 100)

  def faster(frame, fields):
    if car.sent and car.v < 32 * MPH:
      car.v = 32 * MPH                              # right after our press, before it lands
      fields["v_ego"] = car.v
  outs = run(act, car, 200, command=20, every=faster)
  assert sends(car, A.SET_MINUS)
  ours = [e for e in events(outs, "ours") if e.get("jump")]
  assert ours and ours[0]["direction"] == A.SET_PLUS and ours[0]["pressed"] == A.SET_MINUS
  assert not events(outs, "driver")
  # his own SET+ edge right before it: still his
  act, car = A.Actuator(), Mrcc(50)
  run(act, car, 50)
  outs = run(act, car, 3, set_plus=True)
  car._move(+1)
  outs += run(act, car, 5)
  assert events(outs, "driver") and not [e for e in events(outs, "ours") if e.get("jump")]


def test_cruise_off_forgets_presses_and_resume_at_the_same_set_is_not_a_change():
  act, car = A.Actuator(), Mrcc(50)
  run(act, car, 100, command=50)
  outs = run(act, car, 200, cruise=False)
  outs += run(act, car, 50, command=50)
  assert events(outs, "resumed") and not events(outs, "driver")
  car._move(+5)                                     # cruise off, then on at another speed (his SET)
  outs = run(act, car, 10, cruise=False) + run(act, car, 10, command=None)
  assert any(e["changed"] for e in events(outs, "engaged"))


def test_profile_latencies_start_the_window():
  p = CPF.CarProfile(path="/nonexistent/x.json", fingerprint="MAZDA_CX5", ti=True)
  p.set_latencies([10, 11, 12])
  act = A.Actuator(latencies=p.latencies)
  assert act.latency == 11 and act.window() == max(A.frames(A.MIN_IN_FLIGHT), 44)


def test_taps_phase_lock_to_wheel_frames_even_across_skip_and_drift():
  # Every tap fires strictly on a fresh wheel CRZ_BTNS counter advance (even after the skipped 4th COUNTER_OFFSETS
  # slot and when the 10 Hz wheel clock drifts slightly relative to 100 Hz card frames) so 0x09D never collides.
  act, car = A.Actuator(), Mrcc(36, latency=5, v_mph=34)
  wheel_ticks = set()
  ctr = 0
  # Drifting ~10.3-frame wheel period (alternating 10 and 11 frames) starting off-phase at frame 3
  next_tick = 3
  drift = 0
  for _ in range(1500):
    car.tick()
    if car.frame == next_tick:
      ctr = (ctr + 1) % 16
      wheel_ticks.add(car.frame)
      next_tick += 10 + (drift % 2)
      drift += 1
    out = act.update(A.ActInputs(cruise_enabled=True, set_speed=car.set, v_ego=car.v,
                                 wheel_counter=ctr, command=43 * MPH))
    if out.button is not None:
      car.receive(out.button, out.counter)
  assert round(car.set_units) == 43
  taps = sends(car, A.SET_PLUS)
  assert len(taps) == 7
  assert all(f in wheel_ticks for f, _, _ in taps)
  frames = [f for f, _, _ in taps]
  assert all(b - a >= A.BUTTON_GAP for a, b in zip(frames, frames[1:], strict=False))


def test_taps_fall_back_when_wheel_counter_stalls_or_is_unknown():
  # Wheel counter advances once then stalls: holds off for HOLD_FALLBACK_FRAMES, then sends anyway (no deadlock)
  act, car = A.Actuator(), Mrcc(45, latency=5)
  for _ in range(A.frames(A.CRUISE_SETTLE) + 5):
    car.tick()
    act.update(A.ActInputs(cruise_enabled=True, set_speed=car.set, v_ego=car.v, wheel_counter=6, command=45 * MPH))
  car.tick()
  act.update(A.ActInputs(cruise_enabled=True, set_speed=car.set, v_ego=car.v, wheel_counter=7, command=45 * MPH))
  sent_frames = []
  for k in range(1, 200):
    car.tick()
    out = act.update(A.ActInputs(cruise_enabled=True, set_speed=car.set, v_ego=car.v, wheel_counter=7, command=43 * MPH))
    if out.button is not None:
      sent_frames.append(k)
      car.receive(out.button, out.counter)
  assert round(car.set_units) == 43 and len(sent_frames) == 2
  assert sent_frames[0] == A.HOLD_FALLBACK_FRAMES
  # Unknown wheel counter (-1): sends without waiting for a wheel frame
  act2, car2 = A.Actuator(), Mrcc(45, latency=5)
  run(act2, car2, 300, command=43, wheel_counter=-1)
  assert round(car2.set_units) == 43 and len(sends(car2, A.SET_MINUS)) == 2


def test_jump_eligible_set_plus_unblocks_low_set_after_stop_without_hold_or_driver_event():
  # Route 00000016 case 1: set left at CAR_MIN_SET (~19 mph), car at 40 mph, planner wants 48 mph.
  # Must send ONE jump-flagged SET+ tap (never a 5 mph hold), book the 19->40 jump as ours (never driver),
  # and then reach 48 cleanly without overshooting.
  act, car = A.Actuator(), Mrcc(19, latency=10, v_mph=40, jump=True)
  car.set = A.CAR_MIN_SET
  highest = [0]
  outs = run(act, car, 2500, command=48, every=lambda f, d: highest.__setitem__(0, max(highest[0], car.set_units)))
  assert round(car.set_units) == 48 and round(highest[0]) <= 48
  assert not events(outs, "driver")
  jump_taps = [e for e in events(outs, "tap") if e.get("jump")]
  jump_ours = [e for e in events(outs, "ours") if e.get("jump")]
  assert len(jump_taps) == 1 and len(jump_ours) == 1 and jump_ours[0]["direction"] == A.SET_PLUS
  # The jump itself must not have started a hold (first press was the single jump tap, not a hold_start)
  first_tap_f = jump_taps[0]["frame"]
  assert not [e for e in events(outs, "hold_start") if e["frame"] <= first_tap_f + 20]


def test_jump_eligible_set_plus_respects_margin_and_restore_one_step_ceiling():
  # Car at 43 mph with command 43 (within JUMP_MARGIN=1 of command): refused so rounding/lag cannot overshoot 43
  act, car = A.Actuator(), Mrcc(19, latency=10, v_mph=43, jump=True)
  run(act, car, 300, command=43)
  assert not sends(car, A.SET_PLUS)
  # Car slows 1 mph to 42 mph (42 + JUMP_MARGIN <= 43): single jump tap 19->42, then 1 tap to 43, never >43
  car.v = 42 * MPH
  highest = [0]
  outs = run(act, car, 1000, command=43, every=lambda f, d: highest.__setitem__(0, max(highest[0], car.set_units)))
  assert round(car.set_units) == 43 and round(highest[0]) <= 43
  assert not events(outs, "driver") and not events(outs, "hold_start")
  # stops.py _restore() 1-step ceiling (command = cur + 1 = 20) while car is at 24 mph: never jumps past ceiling
  act2, car2 = A.Actuator(), Mrcc(19, latency=10, v_mph=24, jump=True)
  run(act2, car2, 300, command=20)
  assert not sends(car2, A.SET_PLUS)


def test_late_jump_landing_is_still_booked_as_ours():
  # A jump-flagged SET+ tap that expires right before the jump lands is still claimed as ours (not driver/unexplained)
  act, car = A.Actuator(), Mrcc(19, latency=500, v_mph=35, jump=True)
  run(act, car, A.frames(A.CRUISE_SETTLE) + 5, command=None)
  outs = run(act, car, 40, command=45)
  assert any(e.get("jump") for e in events(outs, "tap"))
  # Simulate expiry before the landing arrives by moving the inflight press to expired
  assert act.inflight and act.inflight[0].may_jump
  p = act.inflight.pop(0)
  act.expired.append(p)
  car.pending.clear()
  car.set = 35 * MPH
  outs2 = run(act, car, 5, command=45)
  assert not events(outs2, "driver")
  late_ours = [e for e in events(outs2, "ours") if e.get("late") and e.get("jump")]
  assert len(late_ours) == 1 and late_ours[0]["direction"] == A.SET_PLUS


# ---------------- 7.1.2 fix: holds below a 30 mph gap ----------------
def test_fix_b_the_caps_match_the_car_profile():
  assert (A.HOLD_CAP_UP, A.HOLD_CAP_DOWN) == (CPF.HOLD_CAP_UP, CPF.HOLD_CAP_DOWN) == (2, 1)
  assert (A.SET_PLUS, A.SET_MINUS) == (CPF.HOLD_UP, CPF.HOLD_DOWN)
  act = A.Actuator(overrun_up=5, overrun_down=5)                 # never more margin than the caps
  assert act.overrun == {A.SET_PLUS: A.HOLD_CAP_UP, A.SET_MINUS: A.HOLD_CAP_DOWN}


def test_fix_b_a_26_mph_set_minus_gap_starts_a_hold_with_the_profile_overrun_0():
  act, car = A.Actuator(overrun_down=0), Mrcc(45, latency=10)
  lowest = [99]
  outs = run(act, car, 2000, command=19, every=lambda f, d: lowest.__setitem__(0, min(lowest[0], car.set_units)))
  starts = events(outs, "hold_start")
  assert starts and starts[0]["direction"] == A.SET_MINUS and starts[0]["cur"] - starts[0]["cmd"] == 26
  assert round(car.set_units) == 19 and round(lowest[0]) >= 19
  # before the fix: an overrun of 5 (the legacy profile) kept a 30 mph margin, no hold for this gap
  assert A.Actuator(overrun_down=0)._hold_bound_ok(45, 19, A.SET_MINUS)
  old = A.Actuator()
  old.overrun[A.SET_MINUS] = 5
  assert not old._hold_bound_ok(45, 19, A.SET_MINUS)


def test_fix_b_the_legacy_profile_starts_the_actuator_with_holds_below_30_mph(tmp_path):
  import json
  path = tmp_path / "p.json"
  with open(path, "w") as f:
    json.dump({"version": CPF.PROFILE_VERSION, "fingerprint": "MAZDA_CX5", "ti": True,
               "hold": {"worst_after_release": 5, "holds": 102, "driver_holds": 0}}, f)
  prof = CPF.CarProfile(path=str(path), fingerprint="MAZDA_CX5", ti=True)
  up, down = prof.hold_start(A.HOLD_OVERRUN_UP, A.SET_PLUS)[0], prof.hold_start(A.HOLD_OVERRUN_DOWN, A.SET_MINUS)[0]
  assert (up, down) == (1, 0)
  act, car = A.Actuator(overrun_up=up, overrun_down=down), Mrcc(45, latency=10)
  outs = run(act, car, 2000, command=19)
  assert events(outs, "hold_start") and round(car.set_units) == 19


def settled_hold(act, direction, quanta_after):
  """A released hold of ours whose HOLD_SETTLE window just ended with `quanta_after` quanta landed after the release
  (the sim's overrun lands one quantum per 0.6 s, too slow for 5 in the window: set the hold up directly)."""
  act.frame = 1000
  h = A.Press(direction, frame=500, remaining=10**6, landed=4, hold=True, release_frame=800, frames_sent=10,
              after_release=quanta_after * act.quantum)
  act.settling = h
  act.inflight = [h]
  out = A.ActOutput()
  act._expire(A.ActInputs(cruise_enabled=True, set_speed=40 * MPH), out)
  assert act.settling is None and not act.inflight
  return out.events


def test_fix_b_a_live_outlier_is_logged_and_the_overrun_stays_at_the_cap():
  act = A.Actuator()
  ev = settled_hold(act, A.SET_MINUS, 5)
  assert act.holds_learned == [(5, False, A.SET_MINUS)]                       # measured as it landed (the profile keeps it)
  out = [e for e in ev if e["kind"] == "hold_outlier"]
  assert out and out[0]["direction"] == A.SET_MINUS and out[0]["quanta"] == 5 and out[0]["cap"] == A.HOLD_CAP_DOWN
  assert act.overrun[A.SET_MINUS] == A.HOLD_CAP_DOWN                           # ... but the margin is the cap
  assert [e["quanta"] for e in ev if e["kind"] == "hold_overrun"] == [A.HOLD_CAP_DOWN]
  ev = settled_hold(act, A.SET_MINUS, 5)                                       # again: logged, nothing more to raise
  assert [e["kind"] for e in ev if e["kind"].startswith("hold_")] == ["hold_outlier"]
  assert act.overrun[A.SET_MINUS] == A.HOLD_CAP_DOWN
  act2 = A.Actuator()
  ev = settled_hold(act2, A.SET_PLUS, 5)
  assert act2.overrun == {A.SET_PLUS: A.HOLD_CAP_UP, A.SET_MINUS: A.HOLD_OVERRUN_DOWN}   # per direction
  assert [e["kind"] for e in ev if e["kind"].startswith("hold_")] == ["hold_outlier", "hold_overrun"]
  act3 = A.Actuator()
  ev = settled_hold(act3, A.SET_PLUS, 2)                                       # within the cap: no outlier
  assert act3.overrun[A.SET_PLUS] == 2 and not [e for e in ev if e["kind"] == "hold_outlier"]
