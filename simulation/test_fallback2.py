# -*- coding: utf-8 -*-
"""
test_fallback2.py  --  checks the upgraded fallback (fallback2.FallbackV2, the '+acc2' modes) without Chrono.

  1  closed loop: a pure-Python platoon driven by FallbackV2 reproduces the twin's vectorised upgraded fallback
     (ccp_twin.simulate with fb_release="fresh", xcheck, guard, acc_h0=1.0, fb_trigger="confirm") on a blackout +
     hard brake and on a GPS-jump fault -> the rules screened in upgrade_lab.py are the rules Chrono runs
  2  slow link (age 0.2-0.3 s) after a blackout: hands back (the '+acc' rule would not)
  3  short outage, gap steady: stays on CACC; same outage with the gap closing: ACC at 0.5 s
  4  V2V says 6 m more gap than the sensor: ACC after 0.2 s, back only after 1 s of agreement
  5  guard: inactive in normal following, brakes when closing fast on a short gap
    python test_fallback2.py
"""
from __future__ import annotations

import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ccp_twin as T          # noqa: E402
import fallback2 as F2        # noqa: E402

PASS = []


def check(name, ok, detail=""):
    PASS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


class Msg:
    __slots__ = ("x", "velocity", "acceleration", "sim_time")

    def __init__(self, x, v, a, ts):
        self.x, self.velocity, self.acceleration, self.sim_time = x, v, a, ts


def pure_python_platoon(E, b, h_fix):
    """One episode of E with the frozen CACC law (+ CHRONO-6B compensation), a fixed time gap, the twin's plant and
    range-sensor model, and FallbackV2 per follower. Returns the two clear gaps over time and the ACC flags."""
    K = E.K
    x = E.x0[b].copy()
    v = E.v0[b].copy()
    g1 = T.D0 + h_fix * v[1] + T.LV
    g2 = T.D0 + h_fix * v[2] + T.LV
    x = np.array([x[0], x[1] - g1, x[2] - g1 - g2])
    a = np.zeros(3)
    a_meas = np.zeros(3)
    alpha = 1.0 - np.exp(-T.DT / E.tau[b])
    hist = []
    fbs = {1: F2.FallbackV2(T.D0), 2: F2.FallbackV2(T.D0)}
    sg = np.zeros(2)
    sr = np.zeros(2)
    G = np.zeros((2, K))
    ACC = np.zeros((2, K), bool)
    for k in range(K):
        t = k * T.DT
        hist.append((x.copy(), v.copy(), a_meas.copy()))
        u = np.zeros(3)
        u[0] = min(T.A_HI, max(T.A_LO, T.KP_V * (E.vtgt[b, k] - v[0])))
        gl = E.gen[b, 0, k]
        aL = hist[gl][2][0] if gl >= 0 else 0.0
        for f in (1, 2):
            g = E.gen[b, f - 1, k]
            ok = g >= 0
            age = (k - g) * T.DT if ok else 0.0
            if ok:
                xb = 0.0 if E.xbias is None else E.xbias[b, f - 1, k]
                xp, vp, ap = hist[g][0][f - 1] + xb, hist[g][1][f - 1], hist[g][2][f - 1]
                xp_c, vp_c = xp + vp * age + 0.5 * ap * age * age, vp + ap * age
                e = (xp_c - x[f] - T.LV) - (T.D0 + h_fix * v[f])
                a_cacc = T.KP * e + T.KD * (vp_c - v[f]) + T.KFF * (aL if gl >= 0 else ap)
                a_cacc = min(T.A_HI, max(T.A_LO, a_cacc))
                pred = (xp_c - x[f] - T.LV, vp_c - v[f])
            else:
                a_cacc, pred = 0.0, None
            if k % T.SENS_EVERY == 0:
                zs = E.sz[b, k // T.SENS_EVERY, f - 1, :]
                sg[f - 1] = (x[f - 1] - x[f] - T.LV) + T.SENS_NOISE * zs[0]
                sr[f - 1] = (v[f - 1] - v[f]) + 0.05 * zs[1]
            u[f], _ = fbs[f].step(t, T.DT, age, a_cacc, v[f], (sg[f - 1], sr[f - 1], 0.0), h_fix, pred)
            ACC[f - 1, k] = fbs[f].on
        a = a + alpha * (T.plant_target(u, v, E.gbrk[b], E.pspec[b]) - a)
        a_meas = a.copy()
        v = np.maximum(0.0, v + a * T.DT)
        x = x + v * T.DT
        G[0, k] = x[0] - x[1] - T.LV
        G[1, k] = x[1] - x[2] - T.LV
    return G, ACC


def test_equivalence():
    cases = {
        "3 s blackout + 8 m/s brake": T.make_episodes(
            [611], "stress", cond=dict(blackout=(20.0, 3.0), brake_offset=0.5, brake_depth=8.0,
                                       segs=[(0.0, 10.0, 0.10, 0.05, 1.0, 0.0)]), fallback=True),
        "GPS jump +6 m, brake": T.make_episodes(
            [612], "stress", cond=dict(blackout=(30.0, 0.0), brake_offset=0.0, brake_depth=8.0,
                                       segs=[(0.0, 20.0, 0.10, 0.05, 1.0, 0.0)]), fallback=True),
    }
    E = cases["GPS jump +6 m, brake"]
    E.xbias = np.zeros((E.B, 2, E.K))
    E.xbias[:, 0, int(25.0 / T.DT):] = 6.0
    for name, E in cases.items():
        r = T.simulate(E, T.FixedH(0.6), record=True, fb_release="fresh", xcheck=True, guard=True, acc_h0=1.0,
                       fb_trigger="confirm")
        G, ACC = pure_python_platoon(E, 0, 0.6)
        dg = max(np.abs(G[0] - r["rec"]["g1"][0]).max(), np.abs(G[1] - r["rec"]["g2"][0]).max())
        dacc = int(np.sum(ACC[0] != (r["rec"]["fb1"][0] > 0.5)) + np.sum(ACC[1] != (r["rec"]["fb2"][0] > 0.5)))
        check(f"1  FallbackV2 = the screened twin logic [{name}]", dg < 1e-5 and dacc == 0,
              f"(max gap difference {dg:.1e} m, ACC-flag mismatches {dacc}, ACC share F1 {ACC[0].mean():.2f}, "
              f"F2 {ACC[1].mean():.2f})")


def drive(fb, ts, ages, gaps_v2v, gaps_s, rates_s=None, a_cacc=0.0, v=20.0, h=0.6):
    out = []
    for j, t in enumerate(ts):
        rate = 0.0 if rates_s is None else rates_s[j]
        pred = None if gaps_v2v is None else (gaps_v2v[j], rate)
        a, m = fb.step(t, ts[1] - ts[0], ages[j], a_cacc, v, (gaps_s[j], rate, 0.0), h, pred)
        out.append((fb.on, m, a))
    return out


def test_rules():
    dt = 0.01
    ts = np.arange(0, 10, dt)
    # 2: slow steady link after a blackout: age sawtooth 0.2-0.3 s, blackout 2-4 s
    ages = 0.2 + (ts % 0.1)
    ages = np.where((ts >= 2.0) & (ts < 4.0), ts - 2.0 + 0.3, ages)
    o = drive(F2.FallbackV2(4.0), ts, ages, None, np.full(len(ts), 14.0))
    on = np.array([x[0] for x in o])
    t_on = ts[np.argmax(on)] if on.any() else None
    t_off = ts[np.where(on)[0][-1]] if on.any() else None
    check("2  slow link (age 0.2-0.3 s): ACC during the blackout, CACC again after it", on.any() and t_off < 5.5,
          f"(ACC {t_on:.2f}-{t_off:.2f} s; the old rule would stay in ACC to the end)")
    # 3a: short outage (0.8 s silence), V2V and sensor agree, gap steady -> no ACC
    ages = 0.1 + (ts % 0.1)
    ages = np.where((ts >= 3.0) & (ts < 3.8), ts - 3.0 + 0.2, ages)
    o = drive(F2.FallbackV2(4.0), ts, ages, np.full(len(ts), 14.0), np.full(len(ts), 14.0))
    check("3a short outage, steady gap, V2V = sensor: stays on CACC", not any(x[0] for x in o))
    # 3b: same outage but the gap closes at 1 m/s on the sensor -> ACC once the silence exceeds 0.5 s
    rate = np.where(ts >= 3.0, -1.0, 0.0)
    o = drive(F2.FallbackV2(4.0), ts, ages, None, np.full(len(ts), 14.0), rates_s=rate)
    on = np.array([x[0] for x in o])
    t_on = ts[np.argmax(on)]
    check("3b same outage, gap closing at 1 m/s: ACC once the silence passes 0.5 s", on.any() and 3.29 < t_on < 3.33,
          f"(ACC at {t_on:.2f} s; silence 0.5 s at 3.30 s)")
    # 4: V2V believes 6 m more gap than the sensor from t = 2 s to 6 s
    gv = np.where((ts >= 2.0) & (ts < 6.0), 20.0, 14.0)
    o = drive(F2.FallbackV2(4.0), ts, 0.1 + (ts % 0.1), gv, np.full(len(ts), 14.0))
    on = np.array([x[0] for x in o])
    t_on = ts[np.argmax(on)]
    t_off = ts[np.where(on)[0][-1]]
    check("4  V2V gap 6 m off the sensor: ACC after 0.2 s, back after 1 s of agreement + 0.5 s hold",
          2.17 < t_on < 2.23 and 7.45 < t_off < 7.55, f"(ACC {t_on:.2f}-{t_off:.2f} s)")
    # 5: guard
    fb = F2.FallbackV2(4.0)
    a, m = fb.step(0.0, dt, 0.1, 0.5, 20.0, (14.0, 0.0, 0.0), 0.6, (14.0, 0.0))
    quiet = (m == "CACC" and a == 0.5)
    a2, m2 = fb.step(0.01, dt, 0.1, 0.5, 20.0, (6.0, -6.0, 0.0), 0.6, (6.0, -6.0))
    check("5  guard: quiet in normal following, brakes when closing 6 m/s at 6 m", quiet and "+guard" in m2 and a2 < -3.0,
          f"(command {a2:.2f} m/s^2 = -(6^2 / (2 x 5)) - 0.3)")


def main():
    test_equivalence()
    test_rules()
    print(f"\n{sum(PASS)}/{len(PASS)} PASS")
    return 0 if all(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
