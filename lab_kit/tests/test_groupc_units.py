#!/usr/bin/env python3
"""
test_groupc_units.py - unit checks of the Group C add-ons (all OFF by default), no network, no threads.

Heading-hold integral (option --yaw-ki, 2026-12-21; R2 lane drift, results log 2026-12-21 "T6 run 3"):
  H1  apply_yaw_hold is unchanged when the option is off (frozen P4 formula, incl. i_trim = 0.0)
  H2  YawIntegral defaults: ki = 0 (off), i_max = 8 PWM; with ki = 0 the I trim stays 0
  H3  lane model, P only: a rover that needs PWM L - R = d to go straight holds a steady yaw error (the M1 problem)
  H4  lane model, P + I: the steady yaw error goes to ~0 and the sideways drift shrinks, for plant gains c = 0.5-2
  H5  saturation: d larger than the I limit allows -> I clamps at i_max, still better than P only, no blow-up
  H6  anti-windup: no integration while not moving forward; no integration further into saturation
  H7  reverse (auto-return) uses the P trim only; reset() clears the integral
The lane model is a test model only (10 Hz, yaw rate = -c * ((L - R) - d) deg/s, + = left / CCW, L > R turns
right): it checks the control law, not the rover. The real plant gain c and the gain ki are tuned on the rover.

Lift-fault monitor (scenario 9A, option --lift-monitor; rover_lab/fault_monitor.py): wheels turn (odometry) but the
body does not move (body position = what is ahead - LiDAR gap) -> latch. 10 Hz, LiDAR noise 1 cm unless stated.
  L1  defaults: window 0.6 s, wheels >= 0.10 m/s, body <= 25 % of the wheel travel, held 0.2 s, step guard 0.06 m
      (step guard first 0.15 m; replaying every real platoon run showed LiDAR target bounces of 0.12-0.13 m giving the
      closest ratios, 0.285-0.445, so it is 0.06 m = 2 x the largest normal per-cycle motion, see L8)
  L2  normal following 30 s (cruise, speed dip, hard brake to stop): never latches
  L3  body held still at 8 s while the wheels keep turning (0.22 m/s, and accelerating): latches 0.5-0.9 s later
  L4  no latch on a LiDAR target switch (+4 m jump) or a V2V position offset (+0.5 m for 6 s, T8)
  L5  no latch without a body estimate (LiDAR invalid / V2V stale: body_x None), even with spinning wheels
  L6  no latch when the wheels creep (< 0.10 m/s) with the body still (end-of-run stick-slip)
  L7  noise: 300 runs at LiDAR noise 1 cm: 0 false latches in normal driving; lift latched <= 1.0 s in all
      (2026-12-21: first written at 2 cm, a guess made before measuring; the rovers' in-motion gap noise is median
      3.1 / p90 4.2 mm over 98 Group B rover-runs. Measured with this rule, 300 runs each: 4 mm 0 false, latency
      0.6-0.7 s; 10 mm 0 false, <= 0.9 s; 15 mm 0 false, 293/300 <= 1.0 s (max 1.5 s); 20 mm 1 false latch,
      246/300 <= 1.0 s (max 2.7 s). 1 cm = 2.4 x the real p90 is the requirement; 2 cm is the recorded limit.)
  L8  a single LiDAR target bounce of +0.12 m voids every window that contains it (no ratio is computed)
  Real-log replay (tests/replay_lift_monitor.py, not run here): followers only, every platoon run in lab_logs.

Rear join / rejoin handshake (scenarios 7 and 2, option --join; rover_lab/join.py; simulation study CHRONO-12A
criteria scaled to the rovers: request inside 1.6 m and |dv| <= 0.06 m/s; leader admits if the gap is >= 0.70 m,
h 0.5 s if the candidate's info age <= 0.12 s, h 0.8 s if <= 0.25 s, else defers; 0.15 s assessment):
  J1  good link (age 0.05 s): REQUEST -> RESPONSE ok h 0.5 -> CONFIRM -> ACK; handshake 0.4-0.8 s (4 message hops
      at 10 Hz, one cycle each here, + the 0.15 s assessment = 0.6 s; the study's 0.30 s had no transport hops)
  J2  degraded link (age 0.18 s): admitted at the wider h 0.8
  J3  poor link (age 0.30 s): deferred, retried every ~1 s, never admitted; admitted once the link recovers
  J4  no request while too fast (|dv| > 0.06) or too far (> 1.6 m); gap < 0.70 m at assessment -> deferred
  J5  30 % random loss of every message both ways: still admitted (every message repeats each cycle), <= 3 s
  J6  the request carries the MEDIAN info age of the last 10 cycles (1 s), not the last sample: 7 x 0.05 s + 3 late
      packets at 0.30 s (the last one included) -> reported 0.05 s (real rovers: instantaneous age is heavy-tailed,
      P9NL degraded link median 0.21 s but p90 0.30 s)

Road events for the leader (option --road-events rule|scripted; rover_lab/road_events.py; simulation study M10,
chrono_autonomy_scenario.py, scaled: stop line at 1.5 m with a 2.0 s dwell, speed zone 2.0-3.0 m at 0.12 m/s, box ahead;
leader model = the rover chain: P speed law kp 1.0 or a direct acceleration demand -> AccelToPWM v_ref -> 0.1 s dead
time + 0.25 s motor lag, 10 Hz, LiDAR noise 4 mm):
  E1  rule-aware: stops at the line (position 1.45-1.55 m, min speed < 0.02 m/s), dwells >= 2.0 s, then goes on
  E2  rule-aware: speed in the zone <= 0.12 + 0.015 m/s (study: limit + 1 m/s at 15 m/s), from position over 0.5 s
      (the logged odometry speed is tick-quantised at low speed: SIL sawtooth 0.100-0.136 m/s at a true 0.116 m/s);
      entry speed 0.08-0.135 m/s (not braking far below the limit: the first SIL run entered at ~0.03-0.07 m/s)
  E3  rule-aware: stops before the box at a clear gap of 0.70-0.85 m (outside the 0.65 m safety caution) and finishes
  E4  scripted (the current leader): no speed cap at all (it ignores line, zone and box; the safety floor stops it)
  E5  off (default): no cap

    python tests/test_groupc_units.py
"""
from __future__ import annotations

import math
import os
import random
import sys

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

from rover_lab import heading as H  # noqa: E402

RES = []


def check(name, fn):
    try:
        ok, detail = fn()
    except Exception as e:                       # a missing feature or a crash is a FAIL, not an abort
        ok, detail = False, f"EXCEPTION {e!r}"
    RES.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


def p4_ref(base_pwm, yaw_deg, kp=2.5, max_steer=12, max_pwm=90, headroom=False):
    """Frozen copy of apply_yaw_hold as deployed (P4 report 5.2 + reverse), the reference for H1."""
    if base_pwm == 0:
        return 0, 0
    trim = max(-max_steer, min(max_steer, int(round(kp * yaw_deg))))
    if base_pwm > 0:
        adj = min(base_pwm, max_pwm - abs(trim)) if headroom else base_pwm
        return max(0, min(max_pwm, adj + trim)), max(0, min(max_pwm, adj - trim))
    adj = max(base_pwm, -max_pwm + abs(trim)) if headroom else base_pwm
    return max(-max_pwm, min(0, adj + trim)), max(-max_pwm, min(0, adj - trim))


KP, MAX_STEER, MAX_PWM = 3.5, 14, 90            # rover_lab/config.py DriveConfig (validated in 5 m P5 runs)


def lane(ki, d, c=1.0, base=60, v=0.22, T=20.0, dt=0.1, i_max=8.0):
    """Closed loop on the lane test model. Returns (yaw trace deg, sideways offset m, final I trim PWM)."""
    yi = H.YawIntegral(ki=ki, i_max=i_max) if ki > 0 else None
    yaw, y, tr = 0.0, 0.0, []
    for _ in range(int(round(T / dt))):
        i_trim = yi.update(yaw, dt, True, KP * yaw, MAX_STEER) if yi is not None else 0.0
        l, r = (H.apply_yaw_hold(base, yaw, KP, MAX_STEER, MAX_PWM, headroom=True, i_trim=i_trim) if yi is not None
                else H.apply_yaw_hold(base, yaw, KP, MAX_STEER, MAX_PWM, headroom=True))
        rate = -c * ((l - r) - d)
        yaw += rate * dt
        y += v * math.sin(math.radians(yaw)) * dt
        tr.append(yaw)
        if not math.isfinite(yaw) or abs(yaw) > 90:
            break
    return tr, y, (yi.value if yi is not None else 0.0)


def tail_mean_abs(tr, n=50):
    t = tr[-n:]
    return sum(abs(x) for x in t) / len(t)


def h1():
    bad = 0
    n = 0
    for base in (-90, -60, -20, -1, 0, 1, 20, 35, 60, 89, 90):
        for k in range(-40, 41):
            yaw = k * 0.37
            for hr in (False, True):
                ref = p4_ref(base, yaw, KP, MAX_STEER, MAX_PWM, hr)
                n += 2
                bad += H.apply_yaw_hold(base, yaw, KP, MAX_STEER, MAX_PWM, headroom=hr) != ref
                bad += H.apply_yaw_hold(base, yaw, KP, MAX_STEER, MAX_PWM, headroom=hr, i_trim=0.0) != ref
    return bad == 0, f"({n - bad}/{n} outputs identical to the frozen P4 formula)"


def h2():
    yi = H.YawIntegral()
    ok = yi.ki == 0.0 and yi.i_max == 8.0 and yi.value == 0.0
    rng = random.Random(7)
    for _ in range(500):
        yi.update(rng.uniform(-10, 10), 0.1, True, rng.uniform(-20, 20), MAX_STEER)
    ok &= yi.value == 0.0
    return ok, f"(ki {yi.ki}, i_max {yi.i_max}, value after 500 updates {yi.value})"


def h3():
    tr, y, _ = lane(0.0, d=8.0)
    m = sum(tr[-50:]) / 50
    ok = 0.9 <= m <= 1.4 and y > 0.03
    return ok, f"(d = 8 PWM: steady yaw {m:+.2f} deg ~ d / (2 kp) = {8 / (2 * KP):.2f}; drift {100 * y:+.1f} cm in 20 s)"


def h4():
    rows, ok = [], True
    for c in (0.5, 1.0, 2.0):
        for d in (4.0, 8.0, 12.0):
            trp, yp, _ = lane(0.0, d, c)
            tri, yi, iv = lane(2.0, d, c)
            mp, mi = tail_mean_abs(trp), tail_mean_abs(tri)
            good = mi < 0.3 and abs(yi) < 0.4 * abs(yp) and abs(iv - d / 2) <= 1.0
            ok &= good
            rows.append(f"c{c:g} d{d:g}: yaw {mp:.2f}->{mi:.2f} deg, drift {100 * yp:.1f}->{100 * yi:.1f} cm, I {iv:.1f}")
    return ok, "(" + "; ".join(rows) + ")"


def h5():
    trp, yp, _ = lane(0.0, 20.0)
    tri, yi, iv = lane(2.0, 20.0)
    mp, mi = sum(trp[-50:]) / 50, sum(tri[-50:]) / 50
    ok = abs(iv - 8.0) < 1e-9 and 0.0 < mi < mp and all(math.isfinite(x) for x in tri) and abs(yi) < abs(yp)
    return ok, f"(d = 20 PWM: I {iv:.1f} = i_max; yaw P {mp:.2f} deg -> PI {mi:.2f} deg; drift {100 * yp:.1f} -> {100 * yi:.1f} cm)"


def h6():
    yi = H.YawIntegral(ki=2.0, i_max=8.0)
    v0 = yi.update(5.0, 0.1, False, KP * 5.0, MAX_STEER)               # not moving forward: frozen
    v1 = yi.update(1.0, 0.1, True, KP * 1.0, MAX_STEER)                # moving: + ki * yaw * dt = 0.2
    yi.value = 6.0
    v2 = yi.update(2.0, 0.1, True, KP * 2.0, MAX_STEER)                # 7 + 6 = 13 < 14: integrates to 6.4
    v3 = yi.update(3.0, 0.1, True, KP * 3.0, MAX_STEER)                # 10.5 + 6.4 >= 14, same sign: held
    v4 = yi.update(-1.0, 0.1, True, KP * -1.0, MAX_STEER)              # unwinding is always allowed: 6.2
    yi.value = 7.9
    v5 = yi.update(1.0, 0.1, True, 0.0, MAX_STEER)                     # clamp at i_max
    v6 = yi.update(1.0, 0.0, True, 0.0, MAX_STEER)                     # dt 0: no change
    ok = (v0 == 0.0 and abs(v1 - 0.2) < 1e-9 and abs(v2 - 6.4) < 1e-9 and abs(v3 - 6.4) < 1e-9
          and abs(v4 - 6.2) < 1e-9 and abs(v5 - 8.0) < 1e-9 and abs(v6 - 8.0) < 1e-9)
    return ok, f"(stopped {v0}, moving {v1:.2f}, {v2:.2f}, saturated {v3:.2f}, unwind {v4:.2f}, clamp {v5:.2f}, dt0 {v6:.2f})"


def h7():
    same = all(H.apply_yaw_hold(-40, k * 0.5, KP, MAX_STEER, MAX_PWM, headroom=True, i_trim=5.0)
               == H.apply_yaw_hold(-40, k * 0.5, KP, MAX_STEER, MAX_PWM, headroom=True) for k in range(-10, 11))
    fwd = H.apply_yaw_hold(40, 0.0, KP, MAX_STEER, MAX_PWM, headroom=True, i_trim=5.0)
    yi = H.YawIntegral(ki=2.0)
    yi.update(3.0, 0.1, True, 0.0, MAX_STEER)
    yi.reset()
    ok = same and fwd == (45, 35) and yi.value == 0.0
    return ok, f"(reverse P only {same}; forward yaw 0 with I 5 -> {fwd}; after reset {yi.value})"


def lift_run(v_fn, T=30.0, dt=0.1, lift_at=None, wheel_after=None, noise=0.01, seed=1, jump=None, pos_off=None,
             none_window=None):
    """Follower at 10 Hz behind a predecessor driving v_fn(t); the follower's wheels follow 0.3 s later. If lifted,
    the body stops and the wheels run at wheel_after(t). jump = (t0, t1, m) LiDAR target switch; pos_off = (t0, t1, m)
    V2V position offset (T8); none_window = (t0, t1) no body estimate. Returns the first latch time or None."""
    from rover_lab import fault_monitor as FM
    rng = random.Random(seed)
    mon = FM.LiftMonitor()
    xp, xb, xo = 1.1, 0.0, 0.0
    for k in range(int(round(T / dt))):
        t = k * dt
        lifted = lift_at is not None and t >= lift_at
        vw = (wheel_after(t) if (lifted and wheel_after) else v_fn(max(0.0, t - 0.3)))
        xp += v_fn(t) * dt
        xo += vw * dt
        if not lifted:
            xb += vw * dt
        gap = xp - xb + rng.gauss(0.0, noise)
        x_ahead = xp + (pos_off[2] if pos_off and pos_off[0] <= t < pos_off[1] else 0.0)
        if jump and jump[0] <= t < jump[1]:
            gap += jump[2]
        body_x = None if (none_window and none_window[0] <= t < none_window[1]) else x_ahead - gap
        if mon.update(t, xo, body_x):
            return t
    return None


def cruise(t):
    return 0.22 if t > 1.0 else 0.22 * t


def dip_brake(t):
    if t < 1.0:
        return 0.22 * t
    if 10.0 <= t < 14.0:
        return 0.10                                  # speed dip to the wheel-speed threshold
    if t >= 20.0:
        return max(0.0, 0.22 - 0.6 * (t - 20.0))     # hard brake to a stop
    return 0.22


def l1():
    from rover_lab import fault_monitor as FM
    c = FM.LiftConfig()
    ok = (c.window, c.v_wheel_min, c.body_frac, c.hold, c.max_step) == (0.6, 0.10, 0.25, 0.2, 0.06)
    return ok, f"({c})"


def l8():
    from rover_lab import fault_monitor as FM
    mon = FM.LiftMonitor()
    xp, xb, voided = 1.1, 0.0, []
    for k in range(60):
        t = k * 0.1
        xp += 0.022
        xb += 0.022
        gap = xp - xb + (0.12 if k == 30 else 0.0)
        mon.update(t, xb, xp - gap)
        if 30 <= k <= 36:
            voided.append(mon.ratio is None)
    return all(voided), f"(windows containing the bounce voided: {voided})"


def l2():
    r = [lift_run(cruise), lift_run(dip_brake), lift_run(dip_brake, seed=2)]
    return all(x is None for x in r), f"(latch times {r})"


def l3():
    t1 = lift_run(cruise, lift_at=8.0, wheel_after=lambda t: 0.22)
    t2 = lift_run(cruise, lift_at=8.0, wheel_after=lambda t: min(0.30, 0.22 + 0.3 * (t - 8.0)))
    ok = t1 is not None and t2 is not None and 0.5 <= t1 - 8.0 <= 0.9 and 0.5 <= t2 - 8.0 <= 0.9
    return ok, f"(latency {None if t1 is None else round(t1 - 8.0, 2)} s at constant wheels, " \
               f"{None if t2 is None else round(t2 - 8.0, 2)} s accelerating)"


def l4():
    a = lift_run(cruise, jump=(10.0, 10.5, 4.0))
    b = lift_run(cruise, jump=(10.0, 30.0, 4.0))
    c = lift_run(cruise, pos_off=(8.0, 14.0, 0.5))
    return a is None and b is None and c is None, f"(target switch 0.5 s {a}, for good {b}, T8 offset {c})"


def l5():
    a = lift_run(cruise, lift_at=8.0, wheel_after=lambda t: 0.22, none_window=(7.5, 30.0))
    b = lift_run(cruise, lift_at=8.0, wheel_after=lambda t: 0.22, none_window=(8.4, 8.6))
    return a is None and b is not None and b - 8.0 > 0.6, \
        f"(no estimate from 7.5 s: {a}; 0.2 s gap in the estimate delays the latch to {b})"


def l6():
    a = lift_run(cruise, lift_at=8.0, wheel_after=lambda t: 0.08)
    return a is None, f"(wheels creeping at 0.08 m/s with the body still: {a})"


def l7():
    fp = sum(lift_run(dip_brake, noise=0.01, seed=100 + s) is not None for s in range(300))
    lat = [lift_run(cruise, lift_at=8.0, wheel_after=lambda t: 0.22, noise=0.01, seed=500 + s) for s in range(300)]
    miss = sum(x is None or x - 8.0 > 1.0 for x in lat)
    got = [x - 8.0 for x in lat if x is not None]
    return fp == 0 and miss == 0, (f"(false latches {fp}/300; lift latched <= 1.0 s in {300 - miss}/300, latency "
                                   f"{min(got):.1f}-{max(got):.1f} s)" if got else f"(false {fp}, no latch)")


def join_run(age=0.05, gap=lambda t: 1.4, dv=lambda t: 0.0, T=8.0, loss=0.0, seed=3, age_fn=None):
    """Candidate (id 2) and leader (id 0) exchange their extras every 0.1 s cycle (each sees the other's extras of the
    previous cycle; a message can be lost). Returns (events list [(t, who, name, info)], candidate)."""
    from rover_lab import join as JN
    rng = random.Random(seed)
    cand, adm = JN.JoinCandidate(me=2), JN.JoinAdmitter(me=0, platoon_size=3)
    c_out, a_out, evs = {}, {}, []
    for k in range(int(round(T / 0.1))):
        t = k * 0.1
        a_in = {} if rng.random() < loss else dict(a_out)            # leader's extras as the candidate sees them
        c_in = {} if rng.random() < loss else dict(c_out)
        ag = age_fn(t) if age_fn else age
        c_out, ev = cand.update(t, gap=gap(t), lidar_ok=True, v=0.22 + dv(t), v_pred=0.22, pred_age=ag,
                                leader_extra=a_in)
        if ev:
            evs.append((round(t, 2), "cand", ev[0], ev[1]))
        a_out, aev = adm.update(t, {2: c_in})
        for e in aev:
            evs.append((round(t, 2), "lead", e[0], e[1]))
    return evs, cand


def _names(evs, who=None):
    return [e[2] for e in evs if who is None or e[1] == who]


def j1():
    evs, c = join_run()
    t_req = next((e[0] for e in evs if e[2] == "JOIN_REQUEST"), None)
    t_adm = next((e[0] for e in evs if e[2] == "JOIN_ADMITTED"), None)
    ok = (_names(evs, "cand") == ["JOIN_REQUEST", "JOIN_ACCEPTED", "JOIN_ADMITTED"] and c.state == "MEMBER"
          and c.h == 0.5 and t_req is not None and t_adm is not None and 0.4 <= t_adm - t_req <= 0.8)
    return ok, f"(candidate {_names(evs, 'cand')}, leader {_names(evs, 'lead')}, h {c.h}, handshake " \
               f"{None if t_adm is None else round(t_adm - t_req, 2)} s)"


def j2():
    evs, c = join_run(age=0.18)
    return c.state == "MEMBER" and c.h == 0.8, f"(state {c.state}, h {c.h})"


def j3():
    evs, c = join_run(age=0.30, T=6.0)
    deferred = [e[0] for e in evs if e[2] == "JOIN_DEFERRED"]
    evs2, c2 = join_run(age_fn=lambda t: 0.30 if t < 3.0 else 0.05, T=6.0)
    gaps = [round(b - a, 1) for a, b in zip(deferred, deferred[1:])]
    ok = (c.state != "MEMBER" and len(deferred) >= 3 and all(0.9 <= g <= 1.6 for g in gaps)
          and c2.state == "MEMBER" and c2.h == 0.5)
    return ok, f"(poor: state {c.state}, deferred at {deferred}; recovered at 3 s: state {c2.state}, h {c2.h})"


def j4():
    e1, c1 = join_run(dv=lambda t: 0.10)
    e2, c2 = join_run(gap=lambda t: 1.9)
    e3, c3 = join_run(gap=lambda t: 0.65)
    ok = ("JOIN_REQUEST" not in _names(e1) and "JOIN_REQUEST" not in _names(e2)
          and "JOIN_DEFERRED" in _names(e3, "cand") and c3.state != "MEMBER")
    why = next((e[3].get("why") for e in e3 if e[2] == "JOIN_DEFERRED"), None)
    return ok, f"(dv 0.10: {_names(e1)}; gap 1.9 m: {_names(e2)}; gap 0.65 m: {c3.state}, why {why!r})"


def j5():
    worst = 0.0
    ok = True
    for s in range(50):
        evs, c = join_run(loss=0.3, seed=s)
        t_req = next((e[0] for e in evs if e[2] == "JOIN_REQUEST"), None)
        t_adm = next((e[0] for e in evs if e[2] == "JOIN_ADMITTED"), None)
        if c.state != "MEMBER" or t_adm is None or t_adm - t_req > 3.0:
            ok = False
        else:
            worst = max(worst, t_adm - t_req)
    return ok, f"(50 runs with 30 % loss both ways: all admitted, slowest handshake {worst:.1f} s)"


def j6():
    from rover_lab import join as JN
    c = JN.JoinCandidate(me=2)
    ages = [0.05, 0.30, 0.05, 0.05, 0.30, 0.05, 0.05, 0.05, 0.05, 0.30]
    out = {}
    for k, a in enumerate(ages):
        out, ev = c.update(k * 0.1, gap=1.4, lidar_ok=True, v=0.22, v_pred=0.22, pred_age=a, leader_extra={})
    rep = (out.get("jq") or {}).get("a")
    return rep == 0.05 and c.state == "REQUEST", f"(state {c.state}, reported age {rep}, last sample {ages[-1]})"


def road_run(policy, box=3.5, T=40.0, dt=0.1, cruise=0.22, seed=5, kp=1.0, a_lo=-0.6, a_hi=0.3, tau=0.25, dead=0.1):
    """The leader chain as on the rover (2026-12-21, after the first SIL run showed a 9.6 cm line overshoot that a
    plain 0.3 s lag model hid): road demand ("a": acceleration, or "v": speed cap for the leader's P speed law
    a = kp (v_target - v), kp 1.0) clamped to [-0.6, 0.3] m/s^2 -> v_ref integrates a (AccelToPWM) -> the wheels follow
    v_ref after a 0.1 s dead time with a 0.25 s lag (sim.py plant). Returns trace [(t, x, v, gap)] and the object."""
    from collections import deque
    from rover_lab import road_events as RE
    rng = random.Random(seed)
    ev = RE.RoadEvents(policy)
    x = v = v_ref = 0.0
    q = deque([0.0] * int(round(dead / dt)))
    tr = []
    for k in range(int(round(T / dt))):
        t = k * dt
        gap = box - x + rng.gauss(0.0, 0.004)
        d = ev.demand(t, x, v, gap, True, v_ref=v_ref)
        if d is not None and d[0] == "a":
            a = d[1]
        else:
            v_t = cruise if d is None else min(cruise, d[1])
            a = kp * (v_t - v)
        a = max(a_lo, min(a_hi, a))
        v_ref = max(0.0, v_ref + a * dt)
        q.append(v_ref)
        v += (q.popleft() - v) * min(1.0, dt / tau)
        v = max(0.0, v)
        x += v * dt
        tr.append((t, x, v, gap))
        if ev.finished:
            break
    return tr, ev


def e1():
    tr, ev = road_run("rule")
    near = [(t, x, v) for t, x, v, g in tr if 1.2 <= x <= 1.55]
    vmin = min(v for t, x, v in near) if near else None
    stopped = [(t, x) for t, x, v, g in tr if v < 0.02 and 1.2 <= x <= 1.6]
    dwell = (stopped[-1][0] - stopped[0][0]) if stopped else 0.0
    x_stop = stopped[0][1] if stopped else None
    passed = any(x > 1.7 for t, x, v, g in tr)
    ok = x_stop is not None and 1.45 <= x_stop <= 1.55 and vmin < 0.02 and dwell >= 2.0 - 1e-6 and passed
    return ok, f"(stop at {None if x_stop is None else round(x_stop, 3)} m, min speed {vmin and round(vmin, 3)}, " \
               f"dwell {dwell:.1f} s, went on {passed})"


def win_speed(tr, lo, hi, w=5):
    """Speed from position over w cycles (0.5 s) for windows ending inside [lo, hi] - robust to odometry ticks."""
    return [(tr[i][1] - tr[i - w][1]) / (tr[i][0] - tr[i - w][0]) for i in range(w, len(tr)) if lo <= tr[i][1] <= hi]


def e2():
    tr, ev = road_run("rule")
    vz = win_speed(tr, 2.0, 3.0)
    v_in = next((v for t, x, v, g in tr if x >= 2.0), None)
    ok = bool(vz) and max(vz) <= 0.135 and v_in is not None and 0.08 <= v_in <= 0.135
    return ok, f"(max 0.5-s speed in the zone {max(vz) if vz else None:.3f} m/s, speed at the zone entry {v_in:.3f})"


def e3():
    tr, ev = road_run("rule")
    gmin = min(g for t, x, v, g in tr)
    t_end, x_end, v_end, g_end = tr[-1]
    ok = ev.finished and 0.70 <= g_end <= 0.85 and gmin > 0.65 and v_end < 0.02
    return ok, f"(finished {ev.finished} at {t_end:.1f} s, stop gap {g_end:.3f} m, min gap {gmin:.3f} m)"


def e4():
    tr, ev = road_run("scripted", box=30.0, T=10.0)
    dm = [ev.demand(0.0, x, 0.22, 3.5 - x, True) for x in (0.0, 1.4, 1.5, 2.5, 3.2)]
    return all(d is None for d in dm) and not ev.finished, f"(demands {dm})"


def e5():
    from rover_lab import road_events as RE
    ev = RE.RoadEvents("off")
    dm = [ev.demand(0.0, x, 0.22, 0.8, True) for x in (1.45, 2.5)]
    return all(d is None for d in dm), f"(demands {dm})"


def main() -> int:
    check("H1 heading hold unchanged when the option is off (frozen P4 formula, i_trim 0)", h1)
    check("H2 YawIntegral off by default (ki 0, i_max 8 PWM), I stays 0", h2)
    check("H3 lane model, P only: steady yaw error ~ d / (2 kp)", h3)
    check("H4 lane model, P + I (ki 2): yaw error ~0, drift < 40 % of P only, c 0.5-2, d 4-12", h4)
    check("H5 saturation d 20: I clamps at 8, better than P only, bounded", h5)
    check("H6 anti-windup: frozen when not moving, held at saturation, unwinds, clamps", h6)
    check("H7 reverse uses P only; reset clears I", h7)
    check("L1 lift monitor defaults", l1)
    check("L2 normal following (cruise, dip, hard brake): no latch", l2)
    check("L3 body held still, wheels turning: latch 0.5-0.9 s after the lift", l3)
    check("L4 no latch on a LiDAR target switch or a +0.5 m V2V position offset", l4)
    check("L5 no latch without a body estimate; a gap in the estimate only delays it", l5)
    check("L6 no latch when the wheels only creep (< 0.10 m/s)", l6)
    check("L7 LiDAR noise 1 cm, 300 runs each: 0 false latches, every lift latched <= 1.0 s", l7)
    check("L8 a 0.12 m LiDAR target bounce voids the windows that contain it", l8)
    check("J1 join, good link: REQUEST -> ACCEPTED (h 0.5) -> ADMITTED, handshake 0.4-0.8 s", j1)
    check("J2 join, degraded link (0.18 s): admitted at h 0.8", j2)
    check("J3 join, poor link (0.30 s): deferred and retried ~1 s, admitted after the link recovers", j3)
    check("J4 no request when too fast / too far; deferred when the gap is < 0.70 m", j4)
    check("J5 30 % message loss both ways: always admitted within 3 s", j5)
    check("J6 the request reports the median info age of the last 1 s", j6)
    check("E1 rule-aware leader stops at the line (1.45-1.55 m), dwells >= 2 s, goes on", e1)
    check("E2 rule-aware leader keeps the speed zone (<= 0.135 m/s)", e2)
    check("E3 rule-aware leader stops 0.70-0.85 m before the box (outside the 0.65 m caution), finishes", e3)
    check("E4 scripted leader: no cap (ignores line, zone, box)", e4)
    check("E5 off: no cap", e5)
    print(f"\n{len(RES)} checks, {RES.count(False)} FAIL")
    return 0 if all(RES) else 1


if __name__ == "__main__":
    sys.exit(main())
