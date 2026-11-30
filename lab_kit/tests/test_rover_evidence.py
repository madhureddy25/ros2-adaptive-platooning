#!/usr/bin/env python3
"""
test_rover_evidence.py - rover_evidence.py recovers KNOWN values from synthetic rover logs (no hardware).

Synthetic plant: first-order actuator lag tau = 0.25 s, dead time 0.1 s (one cycle), gain 0.9, integrated with 2 ms
sub-steps; odometry quantised to whole ticks (104 ticks/m) and EMA-filtered like OdometryState; LiDAR 10 Hz, 1 cm
noise, 2 % missed returns; V2V 10 Hz, 50 ms delay + jitter, 5 % loss, one 2.5 s blackout.
  T1  120 s of open-loop +-0.12 m/s^2 steps on one rover -> tau within 0.02 s, dead time exact, gain within 0.03
  T2  stops from 0.2 m/s with R2 weaker than R1 -> ratio > 1 detected, deficit computed
  T3  outage count / length and loss rate of the platoon run
  T4  LiDAR vs odometry: no bias, p99.9 well inside the cross-check tolerance
  T5  the blackout switch is by age, latency <= 0.6 s, hand-back within the criterion, no cross-check switch
  T6  string ratios computed for the leader dip;  T7 min clear gap > 0.35 m
Written to a temporary folder; nothing is left in the project.

    python tests/test_rover_evidence.py
"""
import math
import os
import random
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import platoonx_ctrl as P  # noqa: E402
import rover_evidence as RE  # noqa: E402

TAU, DEAD, GAIN = 0.25, 1, 0.9
DT, SUB = 0.1, 50
TICKS = 104.0
results = []


def check(name, ok, detail=""):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


class Plant:
    """Continuous lag + dead time, integrated with SUB sub-steps per 0.1 s cycle; odometry like OdometryState."""

    def __init__(self, x0, gain=GAIN):
        self.x, self.v, self.a = x0, 0.0, 0.0
        self.g = gain
        self.queue = [0.0] * DEAD
        self.ticks0 = round(x0 * TICKS)
        self.v_f = self.a_f = 0.0
        self.x_prev = None

    def step(self, u):
        self.queue.append(u)
        uu = self.queue.pop(0)
        h = DT / SUB
        for _ in range(SUB):
            self.a += (h / TAU) * (self.g * uu - self.a)
            self.v = max(0.0, self.v + self.a * h)
            self.x += self.v * h

    def odo(self):
        xq = round(self.x * TICKS) / TICKS
        if self.x_prev is not None:
            v_raw = (xq - self.x_prev) / DT
            a_raw = (v_raw - self.v_f) / DT
            self.v_f += (DT / 0.3) * (v_raw - self.v_f)
            self.a_f += (DT / 0.5) * (a_raw - self.a_f)
        self.x_prev = xq
        return xq, self.v_f, self.a_f


tmp = tempfile.mkdtemp(prefix="rover_evidence_test_")
try:
    # ------------------------------------------------------------ T1: open-loop steps on one rover
    pl = Plant(0.0)
    lg = P.RunLogger(os.path.join(tmp, "t1_R2"), meta={"test": "T1"})
    t = 0.0
    rng = random.Random(4)
    u = 0.0
    while t < 120.0:
        x, v, a = pl.odo()
        if t < 2.0:
            u = 0.10
        elif int(round(t * 10)) % 10 == 0:                # a new random step every second
            u = rng.choice([-0.12, -0.06, 0.06, 0.12])
            if pl.v < 0.12:
                u = 0.12
            if pl.v > 0.30:
                u = -0.12
        lg.row(t=round(t, 3), rover="R2", role="follower", x=x, v=v, a=a, a_des=u)
        pl.step(u)
        t = round(t + DT, 6)
    lg.close()
    r = RE.analyse_lag(RE.read_log(os.path.join(tmp, "t1_R2.csv")))
    check("T1 lag: tau, dead time, gain recovered", abs(r["tau_s"] - TAU) <= 0.02 and abs(r["dead_time_s"] - 0.1) < 1e-6
          and abs(r["gain"] - GAIN) <= 0.03 and r["verdict"] == "PASS",
          f"(true 0.25 / 0.10 / 0.90; fitted {r['tau_s']} / {r['dead_time_s']} / {r['gain']}, R^2 {r['r2_position']})")

    # ------------------------------------------------------------ T2: stops, R2 weaker than R1
    for rv, g in (("R1", 1.0), ("R2", 0.8)):
        pl = Plant(0.0, gain=g)
        lg = P.RunLogger(os.path.join(tmp, f"t2_{rv}"), meta={"test": "T2"})
        t = 0.0
        while t < 30.0:
            x, v, a = pl.odo()
            ph = t % 10.0
            u = (0.25 if pl.v < 0.2 else 0.0) if ph < 6.0 else -0.6
            lg.row(t=round(t, 3), rover=rv, x=x, v=v, a=a, a_des=u)
            pl.step(u)
            t = round(t + DT, 6)
        lg.close()
    logs = [RE.read_log(os.path.join(tmp, f"t2_{rv}.csv")) for rv in ("R1", "R2")]
    r = RE.analyse_brake(logs)
    d = r["max_decel_mps2"]
    pr = r["pairs"][0] if r["pairs"] else {}
    check("T2 brake: weaker follower detected, deficit computed",
          pr.get("leader_over_follower", 0) > 1.1 and d["R1"] > d["R2"] > 0 and r["verdict"] == "PASS",
          f"(decel R1 {d.get('R1')} R2 {d.get('R2')} m/s^2, ratio {pr.get('leader_over_follower')}, "
          f"extra gap {pr.get('extra_gap_needed_m')} m < margin {pr.get('gap_margin_m')} m)")

    # ------------------------------------------------------------ platoon run: blackout + leader dip, ROVER_V3
    def platoon(strategy, tag):
        p = P.ROVER_V3
        plants = [Plant(0.0), Plant(-1.0), Plant(-2.0)]
        leader = P.LeaderController(p)
        fol = {1: P.FollowerController(p, strategy), 2: P.FollowerController(p, strategy)}
        ff_cmd = strategy == "sscacc"                      # mode "u": every rover broadcasts its command
        rx = P.ClockedReceiver()
        rng = random.Random(7)
        logs = {i: P.RunLogger(os.path.join(tmp, f"{tag}_R{i + 1}"), meta={"test": tag}) for i in range(3)}
        in_flight = []
        seq = [0, 0, 0]
        lid = {1: None, 2: None}
        t = 0.0
        a_cmd = [0.0, 0.0, 0.0]
        while t < 60.0:
            st = [pl.odo() for pl in plants]
            dark = 40.0 <= t < 42.5
            for i in range(3):
                seq[i] += 1
                if dark or rng.random() < 0.05:
                    continue
                a_tx = a_cmd[i] if ff_cmd else st[i][2]
                in_flight.append((t + 0.05 + abs(rng.gauss(0, 0.02)),
                                  P.V2VMessage(i, seq[i], t, st[i][0], st[i][1], a_tx)))
            for it in [m for m in in_flight if m[0] <= t]:
                rx.push(it[1], t)
                in_flight.remove(it)
            vt = 0.0 if t < 3.0 else (0.10 if 15.0 <= t < 19.0 else 0.22)
            a_cmd[0] = leader.step(t, DT, st[0][1], vt, rx.get(1))
            logs[0].row(t=round(t, 3), rover="R1", role="leader", x=st[0][0], v=st[0][1], a=st[0][2],
                        a_des=a_cmd[0])
            for i in (1, 2):
                true_gap = plants[i - 1].x - plants[i].x
                new = rng.random() > 0.02
                if new:
                    lid[i] = true_gap + rng.gauss(0, 0.01)
                pm = rx.get(i - 1)
                out = fol[i].step(t, DT, P.EgoState(*st[i]), pm, rx.get(0), lid[i], lid[i] is not None, new)
                a_cmd[i] = out.a_des
                logs[i].row(t=round(t, 3), rover=f"R{i + 1}", role="follower", x=st[i][0], v=st[i][1], a=st[i][2],
                            lidar_gap=lid[i], lidar_valid=lid[i] is not None, lidar_age=0.0 if new else 0.1,
                            pred_seq=pm.sequence_number if pm else "", pred_age=out.pred_age if pm else "",
                            mode=out.mode, h=out.h, band=out.band, v_cap=out.v_cap, a_law=out.a_law,
                            a_des=out.a_des, tracked_gap=out.tracked_gap, fb_flags=out.flags, fb_bias=out.bias,
                            safety_state="MOVE")
            for i in range(3):
                plants[i].step(a_cmd[i])
            t = round(t + DT, 6)
        for lgw in logs.values():
            lgw.close()
        base = os.path.join(tmp, tag)
        return base, {rv: RE.read_log(f"{base}_{rv}.csv") for rv in ("R1", "R2", "R3")}

    base, L = platoon("baseline", "run")
    _, Lss = platoon("sscacc", "runss")

    c = RE.analyse_comm(L["R2"])
    check("T3 comm: one outage of ~2.5 s, loss ~5 % outside it",
          c["outages_over_0.5s"] == 1 and 2.4 <= c["outage_mean_s"] <= 2.9
          and 2.0 <= c["loss_pct_outside_outages"] <= 8.0,
          f"(outages {c['outages_over_0.5s']}, length {c.get('outage_mean_s')} s, loss {c.get('loss_pct')} % / "
          f"{c.get('loss_pct_outside_outages')} % outside outages, "
          f"age p99 {c.get('age_p99_ms')} ms)")
    s = RE.analyse_sensor(L["R2"], L["R1"])
    check("T4 sensor: LiDAR = odometry within noise, inside the cross-check tolerance",
          abs(s["lidar_minus_odo_bias_m"]) < 0.02 and s["verdict"] == "PASS",
          f"(bias {s['lidar_minus_odo_bias_m']} m, p99.9 {s['abs_diff_p999_m']} m, tolerance {s['xc_tolerance_m']} m)")
    w = RE.analyse_switch(L["R2"], nominal=True)
    check("T5 switch: blackout switch by age, latency <= 0.6 s, hand-back in time, no cross-check switch",
          w["switches"] >= 1 and w["by_cross_check"] == 0 and w["verdict"] == "PASS"
          and (w["switch_latency_max_s"] or 0) <= 0.6 + 1e-9,
          f"(switches {w['switches']}, latency {w['switch_latency_max_s']} s, hand-back {w['handback_after_fresh_max_s']}"
          f" s, ACC {w['acc_share_pct']} %)")
    g = RE.analyse_string(list(L.values()))
    gs = RE.analyse_string(list(Lss.values()))
    rb = max(v["peak_ratio"] for v in g["ratios"].values()) if g.get("ratios") else 0
    check("T6 string: amplification of the frozen CACC (h 0.5 s, lag 0.35 s) detected, sscacc mode u passes",
          g.get("verdict") == "FAIL" and rb > 1.1 and gs.get("verdict") == "PASS",
          f"(baseline {g.get('ratios')} -> {g.get('verdict')}; sscacc {gs.get('ratios')} -> {gs.get('verdict')})")
    y = RE.analyse_safety(L["R3"])
    check("T7 safety: min clear gap > 0.35 m", y["verdict"] == "PASS", f"(min gap {y['min_clear_gap_m']} m)")
    rc = RE.main(["all", "--run", base, "--json", os.path.join(tmp, "ev.json")])
    check("CLI 'all --run' writes an evidence record", os.path.exists(os.path.join(tmp, "ev.json")) and rc in (0, 1))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

ok = all(r[1] for r in results)
print("\nROVER EVIDENCE:", "ALL PASS" if ok else "SOME FAIL", f"({sum(r[1] for r in results)}/{len(results)})")
sys.exit(0 if ok else 1)
