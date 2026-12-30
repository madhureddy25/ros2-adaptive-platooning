# -*- coding: utf-8 -*-
"""
test_fallback3.py  --  checks the refined switching (fallback2.FallbackV3, the '+acc3' modes) without Chrono.

  1  closed loop: a pure-Python platoon driven by FallbackV3 (the R2 correction applied to the predecessor position
     before the CACC law, as the harness does) reproduces the twin's vectorised rules
     (ccp_twin.simulate(..., xc_fresh=True, pos_corr=True)) on a blackout + hard brake and on a GPS jump
  2  R1: after a blackout in which the extrapolated message drifted away from the sensor, FallbackV3 hands back
     0.5 s after fresh agreeing data; FallbackV2 waits the extra 1-s agreement clock
  3  R1 does not weaken U2: fresh disagreement (position AND speed wrong) still switches to ACC and blocks the
     hand-back
  4  R2: V2V claims 6 m more gap, speeds agree -> no ACC; CACC on the corrected gap after 0.2 s with bias = 6 m;
     the bias follows a drift; it is dropped 1 s after the V2V position is right again
  5  R2 safe direction: V2V claims 6 m LESS gap -> no ACC, no correction (CACC on the smaller, V2V gap)
  6  R2 + blackout: the age rules still switch to ACC; afterwards the follower returns to the corrected CACC
  7  FallbackV2 with its defaults is unchanged (FallbackV3 options off) - same outputs on a random input stream
    python test_fallback3.py
"""
from __future__ import annotations

import os
import random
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


def pure_python_platoon(E, b, h_fix):
    """One episode of E with the frozen CACC law (+ CHRONO-6B compensation), a fixed time gap, the twin's plant and
    range-sensor model, and FallbackV3 per follower (R2 correction applied before the CACC law)."""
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
    fbs = {1: F2.FallbackV3(T.D0), 2: F2.FallbackV3(T.D0)}
    sg = np.zeros(2)
    sr = np.zeros(2)
    G = np.zeros((2, K))
    ACC = np.zeros((2, K), bool)
    COR = np.zeros((2, K), bool)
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
            fb = fbs[f]
            if ok:
                xb = 0.0 if E.xbias is None else E.xbias[b, f - 1, k]
                xp, vp, ap = hist[g][0][f - 1] + xb, hist[g][1][f - 1], hist[g][2][f - 1]
                xp_c, vp_c = xp + vp * age + 0.5 * ap * age * age, vp + ap * age
                xp_u = xp_c - (fb.bias if fb.corr else 0.0)            # R2: what the harness feeds the CACC law
                e = (xp_u - x[f] - T.LV) - (T.D0 + h_fix * v[f])
                a_cacc = T.KP * e + T.KD * (vp_c - v[f]) + T.KFF * (aL if gl >= 0 else ap)
                a_cacc = min(T.A_HI, max(T.A_LO, a_cacc))
                pred = (xp_c - x[f] - T.LV, vp_c - v[f])               # raw V2V picture for the cross-check
            else:
                a_cacc, pred = 0.0, None
            if k % T.SENS_EVERY == 0:
                zs = E.sz[b, k // T.SENS_EVERY, f - 1, :]
                sg[f - 1] = (x[f - 1] - x[f] - T.LV) + T.SENS_NOISE * zs[0]
                sr[f - 1] = (v[f - 1] - v[f]) + 0.05 * zs[1]
            u[f], _ = fb.step(t, T.DT, age, a_cacc, v[f], (sg[f - 1], sr[f - 1], 0.0), h_fix, pred)
            ACC[f - 1, k] = fb.on
            COR[f - 1, k] = fb.corr
        a = a + alpha * (T.plant_target(u, v, E.gbrk[b], E.pspec[b]) - a)
        a_meas = a.copy()
        v = np.maximum(0.0, v + a * T.DT)
        x = x + v * T.DT
        G[0, k] = x[0] - x[1] - T.LV
        G[1, k] = x[1] - x[2] - T.LV
    return G, ACC, COR, fbs


V3_TWIN = dict(fb_release="fresh", xcheck=True, guard=True, acc_h0=1.0, fb_trigger="confirm",
               xc_fresh=True, pos_corr=True)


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
        r = T.simulate(E, T.FixedH(0.6), record=True, **V3_TWIN)
        G, ACC, COR, fbs = pure_python_platoon(E, 0, 0.6)
        dg = max(np.abs(G[0] - r["rec"]["g1"][0]).max(), np.abs(G[1] - r["rec"]["g2"][0]).max())
        dacc = int(np.sum(ACC[0] != (r["rec"]["fb1"][0] > 0.5)) + np.sum(ACC[1] != (r["rec"]["fb2"][0] > 0.5)))
        ev = sum(f.corr_events for f in fbs.values())
        check(f"1  FallbackV3 = the twin's vectorised R1 + R2 [{name}]",
              dg < 1e-5 and dacc == 0 and ev == int(r["corr_events"][0]),
              f"(max gap difference {dg:.1e} m, ACC-flag mismatches {dacc}, corrections {ev} / twin "
              f"{int(r['corr_events'][0])}; ACC share F1 {ACC[0].mean():.2f}, corrected-CACC share F1 {COR[0].mean():.2f})")


def drive(fb, ts, ages, gaps_v2v, gaps_s, rates_s=None, vrel_v2v=None, a_cacc=0.0, v=20.0, h=0.6):
    out = []
    for j, t in enumerate(ts):
        rate = 0.0 if rates_s is None else rates_s[j]
        vr = rate if vrel_v2v is None else vrel_v2v[j]
        pred = None if gaps_v2v is None else (gaps_v2v[j], vr)
        a, m = fb.step(t, ts[1] - ts[0], ages[j], a_cacc, v, (gaps_s[j], rate, 0.0), h, pred)
        out.append((fb.on, m, fb.corr, fb.bias))
    return out


def handback_time(o, ts, after):
    on = np.array([x[0] for x in o])
    idx = np.where(on & (ts >= after - 3.0))[0]
    return ts[idx[-1]] if len(idx) else None


def test_rules():
    dt = 0.01
    ts = np.arange(0, 12, dt)
    n = len(ts)
    # ---- 2: blackout 2-5 s, the sensor shows closing (ACC by U3), the extrapolated message drifts away
    ages = 0.1 + (ts % 0.1)
    bo = (ts >= 2.0) & (ts < 5.0)
    ages = np.where(bo, ts - 2.0 + 0.2, ages)
    gs = np.full(n, 14.0)
    gv = np.where(bo, 14.0 + 1.5 * (ts - 2.0), 14.0)          # stale extrapolation: up to 4.5 m off
    rate = np.where(bo & (ts < 3.5), -1.0, 0.0)
    t2 = handback_time(drive(F2.FallbackV2(4.0), ts, ages, gv, gs, rates_s=rate), ts, 5.0)
    t3 = handback_time(drive(F2.FallbackV3(4.0), ts, ages, gv, gs, rates_s=rate), ts, 5.0)
    check("2  R1: after a blackout V3 hands back 0.5 s after fresh agreeing data, V2 waits for its 1-s clock",
          t3 is not None and t2 is not None and 5.45 < t3 < 5.55 and t2 > t3 + 0.4,
          f"(last ACC step: V2 {t2:.2f} s, V3 {t3:.2f} s; fresh data from 5.00 s)")
    # ---- 3: fresh disagreement in position AND speed from 2 to 6 s -> ACC, no hand-back until it clears
    ages = 0.1 + (ts % 0.1)
    gv = np.where((ts >= 2.0) & (ts < 6.0), 20.0, 14.0)
    vr = np.where((ts >= 2.0) & (ts < 6.0), 2.0, 0.0)
    o = drive(F2.FallbackV3(4.0), ts, ages, gv, np.full(n, 14.0), vrel_v2v=vr)
    on = np.array([x[0] for x in o])
    t_on = ts[np.argmax(on)]
    t_off = ts[np.where(on)[0][-1]]
    check("3  R1 keeps U2: wrong position + speed on fresh data -> ACC after 0.2 s, back 1.5 s after it clears",
          2.17 < t_on < 2.23 and 7.45 < t_off < 7.55, f"(ACC {t_on:.2f}-{t_off:.2f} s)")
    # ---- 4: position-only fault, dangerous direction: +6 m from 2 s, drifting to +7 m by 6 s, gone at 8 s
    gv = np.where(ts < 2.0, 14.0, np.where(ts < 8.0, 20.0 + np.clip((ts - 2.0) / 4.0, 0, 1) * 1.0, 14.0))
    o = drive(F2.FallbackV3(4.0), ts, ages, gv, np.full(n, 14.0))
    on = np.array([x[0] for x in o])
    cor = np.array([x[2] for x in o])
    bias = np.array([x[3] for x in o])
    t_c = ts[np.argmax(cor)]
    t_c_off = ts[np.where(cor)[0][-1]]
    b_at = lambda tt: bias[np.argmin(np.abs(ts - tt))]
    check("4  R2: position-only fault (+6 m, speeds agree) -> no ACC, corrected CACC after 0.2 s, bias follows drift,"
          " dropped 1 s after the fault clears",
          (not on.any()) and 2.17 < t_c < 2.23 and abs(b_at(2.25) - 6.0) < 0.05 and abs(b_at(7.9) - 7.0) < 0.1
          and 8.95 < t_c_off < 9.05,
          f"(corrected {t_c:.2f}-{t_c_off:.2f} s; bias {b_at(2.25):.2f} m at 2.25 s, {b_at(7.9):.2f} m at 7.9 s)")
    # ---- 5: safe direction: V2V claims 6 m less gap
    gv = np.where((ts >= 2.0) & (ts < 6.0), 8.0, 14.0)
    o = drive(F2.FallbackV3(4.0), ts, ages, gv, np.full(n, 14.0))
    check("5  R2 safe direction: V2V claims 6 m less gap -> no ACC, no correction",
          not any(x[0] for x in o) and not any(x[2] for x in o))
    # ---- 6: corrected CACC, then a 2 s blackout with closing -> ACC, then back to the corrected CACC
    gv = np.where(ts >= 1.0, 20.0, 14.0)
    ages = 0.1 + (ts % 0.1)
    bo = (ts >= 4.0) & (ts < 6.0)
    ages = np.where(bo, ts - 4.0 + 0.2, ages)
    rate = np.where(bo & (ts < 5.0), -1.0, 0.0)
    o = drive(F2.FallbackV3(4.0), ts, ages, gv, np.full(n, 14.0), rates_s=rate)
    on = np.array([x[0] for x in o])
    cor = np.array([x[2] for x in o])
    t_on = ts[np.argmax(on)] if on.any() else None
    t_off = ts[np.where(on)[0][-1]] if on.any() else None
    check("6  R2 + blackout: ACC by the age rule during the blackout, back to the corrected CACC after it",
          on.any() and 4.29 < t_on < 4.33 and 6.45 < t_off < 6.55 and cor[ts > 7.0].all() and "+corr" in o[-1][1],
          f"(ACC {t_on:.2f}-{t_off:.2f} s, corrected CACC before and after; final mode '{o[-1][1]}')")


def test_v2_unchanged():
    rng = random.Random(7)
    a, b = F2.FallbackV2(4.0), F2.FallbackV2(4.0, fresh_clock=False, pos_correct=False)
    import importlib
    same = True
    age, gap, t = 0.1, 15.0, 0.0
    for _ in range(20000):
        t += 0.01
        if rng.random() < 0.01:
            age = rng.choice([0.1, 0.6, 1.2, 2.5])
        age = age + 0.01 if rng.random() < 0.7 else max(0.05, age - 0.1)
        gap += rng.gauss(0, 0.05)
        trk = (gap + rng.gauss(0, 0.2), rng.gauss(0, 0.8), 0.0)
        pred = (gap + rng.choice([0, 0, 0, 3.0, -3.0]) + rng.gauss(0, 0.3), rng.gauss(0, 1.0))
        ra = a.step(t, 0.01, age, 0.3, 20.0, trk, 0.6, pred)
        rb = b.step(t, 0.01, age, 0.3, 20.0, trk, 0.6, pred)
        if ra != rb or "+corr" in ra[1]:
            same = False
    check("7  FallbackV2 defaults: R1/R2 off, outputs as before (no '+corr', explicit-off identical)", same)


def main():
    test_equivalence()
    test_rules()
    test_v2_unchanged()
    print(f"\n{sum(PASS)}/{len(PASS)} PASS")
    return 0 if all(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
