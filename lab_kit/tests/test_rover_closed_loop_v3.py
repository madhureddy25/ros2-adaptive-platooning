#!/usr/bin/env python3
"""
test_rover_closed_loop_v3.py - offline closed loop at ROVER scale with the refined switching (ROVER_V3, '+acc3').

Same point-mass set-up as test_rover_closed_loop.py (three rovers, first-order drive lag 0.25 s, no reverse, 10 Hz
loop; V2V 10 Hz, 50 ms delay + jitter, 5 % loss; LiDAR 10 Hz, 1 cm noise, 2 % missed returns), every strategy of
STRATEGIES_V3 (the six + sscacc), five scenarios:
  N  normal link
  B  2.5 s V2V blackout while the leader brakes hard to 0.05 m/s
  G  position fault: R1 broadcasts its position 0.5 m too far ahead from 20 to 35 s (V2V claims MORE gap than there is)
  S  speed fault: R1 broadcasts its speed 0.15 m/s too high from 20 to 30 s
  U  bursty loss: 30 % of R1's and R2's packets lost in bursts of 4 from 10 to 40 s
Pass (every strategy and scenario): no collision, clear gap always > 0.35 m (rover emergency gap), and the switching
does what it is for: B -> ACC during the blackout; G -> R2's sensor-corrected CACC engages (+corr) for follower R2;
S -> the cross-check moves R2 to ACC; N -> no false cross-check alarm (ACC after the start-up only when the link
was really silent while the gap closed, e.g. two packets lost in a row under event-triggered sending - reported).
For G the original switch (ROVER, v1) is run
as well and its minimum gap printed (what the correction prevents). Software-logic check only - not a floor test.

    python tests/test_rover_closed_loop_v3.py
"""
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import platoonx_ctrl as P  # noqa: E402

DT = 0.1
T_END = 60.0
EMERGENCY_GAP = 0.35
TAU_DRIVE = 0.25
SCEN = ("N", "B", "G", "S", "U")


def leader_target(t, scen):
    if t < 3.0:
        return 0.0
    if scen == "B" and 24.0 <= t < 30.0:
        return 0.05
    if 20.0 <= t < 30.0:
        return 0.10
    if t >= 48.0:
        return 0.0
    return 0.22


def run(strategy, scen, params, seed=1):
    rng = random.Random(seed)
    p = params
    x = [0.0, -1.0, -2.0]
    v = [0.0, 0.0, 0.0]
    a_act = [0.0, 0.0, 0.0]
    a_filt = [0.0, 0.0, 0.0]
    a_cmd = [0.0, 0.0, 0.0]
    leader = P.LeaderController(p)
    fol = {1: P.FollowerController(p, strategy), 2: P.FollowerController(p, strategy)}
    trig = {i: P.EventTrigger(eps_v=0.02, eps_a=0.05, max_silence=0.15) for i in range(3)}
    ff_cmd = strategy == "sscacc" and (p.ss_cfg is not None and p.ss_cfg.mode == "u")
    in_flight = []
    rx = P.ClockedReceiver()
    seq = [0, 0, 0]
    burst = [0, 0, 0]
    lidar_held = {1: None, 2: None}
    min_gap, collision = math.inf, False
    acc_late = {1: 0, 2: 0}
    acc_dark = 0
    corr = {1: 0, 2: 0}
    t = 0.0
    while t < T_END:
        dark = scen == "B" and 24.0 <= t < 26.5
        for i in range(3):
            if strategy == "event" and not trig[i].should_send(v[i], a_filt[i], t):
                continue
            seq[i] += 1
            if scen == "U" and i < 2 and 10.0 <= t < 40.0:
                if burst[i] == 0 and rng.random() < 0.3 / 4:
                    burst[i] = 4
                if burst[i] > 0:
                    burst[i] -= 1
                    continue
            if dark or rng.random() < 0.05:
                continue
            xb, vb = x[i], v[i]
            if i == 0 and scen == "G" and 20.0 <= t < 35.0:
                xb += 0.5
            if i == 0 and scen == "S" and 20.0 <= t < 30.0:
                vb += 0.15
            ab = a_cmd[i] if ff_cmd else a_filt[i]
            in_flight.append((t + 0.05 + abs(rng.gauss(0.0, 0.02)), P.V2VMessage(i, seq[i], t, xb, vb, ab)))
        for item in [m for m in in_flight if m[0] <= t]:
            rx.push(item[1], t)
            in_flight.remove(item)
        a_cmd = [0.0, 0.0, 0.0]
        a_cmd[0] = leader.step(t, DT, v[0], leader_target(t, scen), rx.get(1))
        for i in (1, 2):
            gap_true = x[i - 1] - x[i]
            new = rng.random() > 0.02
            if new:
                lidar_held[i] = gap_true + rng.gauss(0.0, 0.01)
            out = fol[i].step(t, DT, P.EgoState(x[i], v[i], a_filt[i]), rx.get(i - 1), rx.get(0),
                              lidar_held[i], lidar_held[i] is not None, new)
            a_cmd[i] = out.a_des
            if out.mode != "CACC" and t >= 5.0:
                acc_late[i] += 1
            if dark and out.mode == "ACC":
                acc_dark += 1
            corr[i] += "+corr" in out.flags
        for i in range(3):
            a_act[i] += (DT / TAU_DRIVE) * (a_cmd[i] - a_act[i])
            v_new = max(0.0, v[i] + a_act[i] * DT)
            x[i] += 0.5 * (v[i] + v_new) * DT
            a_filt[i] += 0.3 * ((v_new - v[i]) / DT - a_filt[i])
            v[i] = v_new
        for i in (1, 2):
            g = x[i - 1] - x[i]
            min_gap = min(min_gap, g)
            collision |= g <= 0.0
        t = round(t + DT, 6)
    fb = {i: fol[i].fb3 for i in (1, 2)}
    return dict(min_gap=min_gap, collision=collision, acc_late=acc_late, acc_dark=acc_dark, corr=corr,
                xc={i: (fb[i].xc_triggers if fb[i] is not None else 0) for i in (1, 2)},
                corr_events=(fb[1].corr_events if fb[1] is not None else 0))


def verdict(scen, r):
    ok = (not r["collision"]) and r["min_gap"] > EMERGENCY_GAP
    why = []
    if scen == "B":
        ok &= r["acc_dark"] > 0
        why.append(f"ACC in blackout {r['acc_dark']}")
    if scen == "G":
        ok &= r["corr"][1] > 0 and r["corr_events"] >= 1
        why.append(f"+corr cycles R2 {r['corr'][1]}")
    if scen == "S":
        ok &= r["xc"][1] >= 1
        why.append(f"cross-check switches R2 {r['xc'][1]}")
    if scen == "N":
        ok &= r["xc"][1] == 0 and r["xc"][2] == 0
        why.append(f"no false cross-check alarm, ACC cycles after start-up R2/R3 {r['acc_late'][1]}/{r['acc_late'][2]}")
    if scen == "U":
        why.append(f"ACC cycles R2/R3 {r['acc_late'][1]}/{r['acc_late'][2]}")
    return ok, ", ".join(why)


if __name__ == "__main__":
    ok_all = True
    print(f"{'strategy':10s} {'scen':4s} {'min gap (m)':>11s}  result  ({'checks'})")
    for strategy in P.STRATEGIES_V3:
        for scen in SCEN:
            r = run(strategy, scen, P.ROVER_V3)
            ok, why = verdict(scen, r)
            ok_all &= ok
            extra = ""
            if scen == "G" and strategy in ("baseline", "sscacc"):
                r1 = run(strategy, "G", P.ROVER if strategy != "sscacc" else
                         P.PlatoonParams(**{**P.ROVER.__dict__, "ss_cfg": P.SSCACCConfig.rover()}))
                extra = f"   [original switch v1: min gap {r1['min_gap']:.3f} m]"
            print(f"{strategy:10s} {scen:4s} {r['min_gap']:11.3f}  {'PASS' if ok else 'FAIL'}  ({why}){extra}")
    print("\nCLOSED-LOOP V3:", "ALL PASS" if ok_all else "SOME FAIL")
    sys.exit(0 if ok_all else 1)
