#!/usr/bin/env python3
"""
test_rover_closed_loop.py - offline closed-loop check at ROVER scale (no hardware, no Chrono).

Three point-mass rovers (first-order drive lag 0.25 s, no reverse), 10 Hz control loop, V2V at 10 Hz
with 50 ms delay + jitter and 5 % loss, LiDAR at 10 Hz with 1 cm noise and 2 % missed returns.
Leader: 0 -> 0.22 m/s, slow-down to 0.10 m/s, speed-up, stop.
  Scenario N : normal link
  Scenario B : 2.5 s V2V BLACKOUT while the leader brakes hard to 0.05 m/s (worst case)

Pass criteria (every strategy, ROVER params): no collision and the clear gap never below the rover
emergency gap (0.35 m). This only checks the software logic end to end; it is NOT a substitute
for the bench / floor validation on the real rovers.

    python tests/test_rover_closed_loop.py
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


def leader_target(t, blackout):
    if t < 3.0:
        return 0.0
    if blackout and 24.0 <= t < 30.0:
        return 0.05                                     # hard slow-down inside the blackout
    if 20.0 <= t < 30.0:
        return 0.10
    if t >= 48.0:
        return 0.0
    return 0.22


def run(strategy, blackout, seed=1, params=P.ROVER):
    rng = random.Random(seed)
    p = params
    x = [0.0, -1.0, -2.0]                               # clear-gap frame, 1.0 m start gaps
    v = [0.0, 0.0, 0.0]
    a_act = [0.0, 0.0, 0.0]
    a_filt = [0.0, 0.0, 0.0]
    leader = P.LeaderController(p)
    fol = {1: P.FollowerController(p, strategy), 2: P.FollowerController(p, strategy)}
    trig = {i: P.EventTrigger(eps_v=0.02, eps_a=0.05, max_silence=0.15) for i in range(3)}
    in_flight = []                                       # (deliver_time, msg)
    rx = P.ClockedReceiver()
    seq = [0, 0, 0]
    lidar_held = {1: None, 2: None}
    min_gap = math.inf
    collision = False
    sq_err, n_err = 0.0, 0
    modes_acc = 0
    n_tx = n_opp = 0
    t = 0.0
    while t < T_END:
        dark = blackout and 24.0 <= t < 26.5
        # ---- broadcast (event-triggered for 'event', otherwise every cycle) ----
        for i in range(3):
            n_opp += 1
            if strategy == "event" and not trig[i].should_send(v[i], a_filt[i], t):
                continue
            n_tx += 1
            seq[i] += 1
            if dark or rng.random() < 0.05:
                continue
            delay = 0.05 + abs(rng.gauss(0.0, 0.02))
            in_flight.append((t + delay, P.V2VMessage(i, seq[i], t, x[i], v[i], a_filt[i])))
        for item in [m for m in in_flight if m[0] <= t]:
            rx.push(item[1], t)
            in_flight.remove(item)
        # ---- control ----
        a_cmd = [0.0, 0.0, 0.0]
        a_cmd[0] = leader.step(t, DT, v[0], leader_target(t, blackout), rx.get(1))
        for i in (1, 2):
            gap_true = x[i - 1] - x[i]
            new = rng.random() > 0.02
            if new:
                lidar_held[i] = gap_true + rng.gauss(0.0, 0.01)
            out = fol[i].step(t, DT, P.EgoState(x[i], v[i], a_filt[i]), rx.get(i - 1), rx.get(0),
                              lidar_held[i], lidar_held[i] is not None, new)
            a_cmd[i] = out.a_des
            modes_acc += out.mode != "CACC"
            if t > 8.0 and not dark and out.mode == "CACC" and 3.0 < t < 47.0:
                target = p.d0 + out.h * v[i]
                sq_err += (gap_true - target) ** 2; n_err += 1
        # ---- plant ----
        for i in range(3):
            a_act[i] += (DT / TAU_DRIVE) * (a_cmd[i] - a_act[i])
            v_new = max(0.0, v[i] + a_act[i] * DT)
            x[i] += 0.5 * (v[i] + v_new) * DT
            a_real = (v_new - v[i]) / DT
            a_filt[i] += 0.3 * (a_real - a_filt[i])
            v[i] = v_new
        for i in (1, 2):
            g = x[i - 1] - x[i]
            min_gap = min(min_gap, g)
            collision |= g <= 0.0
        t = round(t + DT, 6)
    rms = math.sqrt(sq_err / n_err) if n_err else float("nan")
    return dict(min_gap=min_gap, collision=collision, rms=rms, acc_cycles=modes_acc,
                tx_saved=100.0 * (1 - n_tx / n_opp))


if __name__ == "__main__":
    ok_all = True
    print(f"{'strategy':10s} {'scenario':9s} {'min gap (m)':>11s} {'RMS gap err (m)':>15s} {'ACC cycles':>10s} {'tx saved':>8s}  result")
    for strategy in P.STRATEGIES:
        for blackout in (False, True):
            r = run(strategy, blackout)
            ok = (not r["collision"]) and r["min_gap"] > EMERGENCY_GAP
            ok_all &= ok
            print(f"{strategy:10s} {'blackout' if blackout else 'normal':9s} {r['min_gap']:11.3f} "
                  f"{r['rms']:15.3f} {r['acc_cycles']:10d} {r['tx_saved']:7.1f}%  {'PASS' if ok else 'FAIL'}")
    print("\nCLOSED-LOOP:", "ALL PASS" if ok_all else "SOME FAIL")
    sys.exit(0 if ok_all else 1)
