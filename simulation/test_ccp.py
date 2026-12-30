# -*- coding: utf-8 -*-
"""
test_ccp.py  --  checks that the DEPLOYED continuous time-gap policy (strategies_ext.CCPPolicyController, used by
every Chrono scenario through strategy_adapter 'ccp') is the policy that was TRAINED and evaluated in the twin
(ccp_twin.CCP + ccp_twin.features_from_gen). No Chrono needed.

    python test_ccp.py

  1  ccp_policy.json loads in both; h*(features) identical on random feature vectors
  2  online link features (step by step, from held messages) = the twin's vectorised features, on a frozen
     link, a jittery bursty packet link, and a blackout
  3  the online rate-limited gap h(t) = the twin's h(t) on the same message stream
  4  closed loop: a pure-Python platoon driven by CCPPolicyController reproduces the vectorised twin run
  5  override rule: a commanded gap > 1.2 s (manoeuvre) is obeyed, the adaptive law's gap (<= 1.2 s) is not
  6  strategy_adapter.make('ccp') builds the controller (policy found next to the code)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ccp_twin as T                      # noqa: E402
import strategies_ext as sx               # noqa: E402

PASS = []


def check(name, ok, detail=""):
    PASS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


class Msg:
    __slots__ = ("x", "velocity", "acceleration", "sim_time")

    def __init__(self, x, v, a, ts):
        self.x, self.velocity, self.acceleration, self.sim_time = x, v, a, ts


class Ego:
    __slots__ = ("x", "vx", "acceleration")

    def __init__(self, x, v, a):
        self.x, self.vx, self.acceleration = x, v, a


def main():
    path = os.path.join(HERE, "ccp_policy.json")
    doc = json.load(open(path))
    pol_twin = T.CCP(np.array(doc["theta"]))
    pol_d = sx.load_ccp_policy(path)
    check("1a policy file loads for deployment", pol_d is not None)
    ctl = sx.CCPPolicyController(T.D0, T.LV, pol_d)
    rng = np.random.default_rng(1)
    F = np.column_stack([rng.uniform(0, 0.6, 500), rng.uniform(0, 1.5, 500), rng.uniform(0, 0.3, 500),
                         rng.uniform(0, 1.0, 500)])
    d = max(abs(ctl.target(list(f)) - float(pol_twin.h_of(f))) for f in F)
    check("1b h*(features): deployed = trained", d < 1e-12, f"(max diff {d:.1e} s)")
    check("1c rates / span match", abs(ctl.rate_dn - pol_twin.rate_dn) < 1e-12 and abs(ctl.span - pol_twin.span) < 1e-12,
          f"(closing {ctl.rate_dn:.3f} s/s, span {ctl.span:.3f} s)")

    # 2 + 3: features and h(t) on three message streams
    streams = {
        "frozen 10 Hz 0.1 s 5 %": T.make_episodes([7], "chrono", cond=(0.10, 0.05, 10.0), fallback=False),
        "packet 20 Hz, jitter 0.1 s, 20 % bursty loss": T.make_episodes(
            [8], "link", cond=dict(segs=[(0.0, 20.0, 0.10, 0.20, 4.0, 0.10)]), fallback=False),
        "blackout 3 s + brake (packet 10 Hz)": T.make_episodes(
            [9], "stress", cond=dict(blackout=(20.0, 3.0), brake_offset=0.5, brake_depth=8.0,
                                     segs=[(0.0, 10.0, 0.10, 0.05, 1.0, 0.0)]), fallback=True),
    }
    for name, E in streams.items():
        # the deployed filters start cold (a Chrono run launches from standstill): compare with cold twin features
        g = E.gen[0, 1]
        Fv = T.features_from_gen(g[None, :], warm=False)[0].astype(np.float64)
        c = sx.CCPPolicyController(T.D0, T.LV, pol_d)
        on = np.zeros((E.K, 4))
        hh = np.zeros(E.K)
        for k in range(E.K):
            t = k * T.DT
            m = Msg(0.0, 0.0, 0.0, g[k] * T.DT) if g[k] >= 0 else None
            f, _ = c.features(t, m)
            on[k] = f
            hs = c.target(f)
            if k:
                c.h += max(-c.rate_dn * T.DT, min(c.rate_up * T.DT, hs - c.h))
            hh[k] = c.h
        k1 = int(2.0 / T.DT)                                   # after the first 2 s (start-up convention)
        dif = np.abs(on[k1:] - Fv[k1:]).max(axis=0)
        check(f"2  features online = twin [{name}]", dif.max() < 2e-3,
              f"(max diff mean {dif[0]:.1e}, peak {dif[1]:.1e}, std {dif[2]:.1e}, arrival {dif[3]:.1e} s)")
        # twin h for the same features (rate-limited, cold start at H0)
        ht = np.zeros(E.K)
        h = T.H0
        tgt = pol_twin.h_of(Fv)
        for k in range(E.K):
            if k:
                h += np.clip(tgt[k] - h, -pol_twin.rate_dn * T.DT, T.HDOT_MAX * T.DT)
            ht[k] = h
        dh = np.abs(hh - ht)[k1:].max()
        check(f"3  gap h(t) online = twin [{name}]", dh < 2e-3, f"(max diff {dh:.1e} s, h range {hh.min():.3f}-{hh.max():.3f} s)")

    # 4: closed loop, chrono profile (launch, dips, frozen link), no fallback, delay compensation on
    E = T.make_episodes([301], "chrono", cond=(0.10, 0.05, 20.0), fallback=False)
    r = T.simulate(E, pol_twin, record=True)
    K = E.K
    x = E.x0[0].copy()
    v = E.v0[0].copy()
    a = np.zeros(3)
    alpha = 1.0 - np.exp(-T.DT / E.tau[0])
    hist = []                                                  # (x, v, a_meas) per step
    ctls = {1: sx.CCPPolicyController(T.D0, T.LV, pol_d), 2: sx.CCPPolicyController(T.D0, T.LV, pol_d)}
    g12 = np.zeros(K)
    g23 = np.zeros(K)
    a_meas = np.zeros(3)
    for k in range(K):
        t = k * T.DT
        hist.append((x.copy(), v.copy(), a_meas.copy()))
        u = np.zeros(3)
        u[0] = min(T.A_HI, max(T.A_LO, T.KP_V * (E.vtgt[0, k] - v[0])))
        gl = E.gen[0, 0, k]
        lmsg = Msg(hist[gl][0][0], hist[gl][1][0], hist[gl][2][0], gl * T.DT) if gl >= 0 else None
        for f in (1, 2):
            gp = E.gen[0, f - 1, k]
            pmsg = Msg(hist[gp][0][f - 1], hist[gp][1][f - 1], hist[gp][2][f - 1], gp * T.DT) if gp >= 0 else None
            u[f] = ctls[f].compute(Ego(x[f], v[f], a[f]), pmsg, lmsg, t, None)
        a = a + alpha * (T.plant_target(u, v, E.gbrk[0], E.pspec[0]) - a)
        a_meas = a.copy()
        v = np.maximum(0.0, v + a * T.DT)
        x = x + v * T.DT
        g12[k] = x[0] - x[1] - T.LV
        g23[k] = x[1] - x[2] - T.LV
    dg = max(np.abs(g12 - r["rec"]["g1"][0]).max(), np.abs(g23 - r["rec"]["g2"][0]).max())
    check("4  closed loop: deployed controller reproduces the twin run", dg < 0.05,
          f"(max gap difference {dg:.2e} m over 64 s; min gap {min(g12.min(), g23.min()):.2f} m)")

    # 5: override rule
    c = sx.CCPPolicyController(T.D0, T.LV, pol_d)
    m = Msg(30.0, 20.0, 0.0, 0.0)
    c.compute(Ego(0.0, 20.0, 0.0), m, m, 0.05, 1.2)
    used_law = abs(c.last_h - 1.2) < 1e-9
    c.compute(Ego(0.0, 20.0, 0.0), m, m, 0.10, 1.6)
    used_man = abs(c.last_h - 1.6) < 1e-9
    c.compute(Ego(0.0, 20.0, 0.0), m, m, 0.15, 0.5)
    closes_slowly = 1.6 - c.last_h <= c.rate_dn * 0.05 + 1e-9
    check("5  override: law gap 1.2 s ignored, manoeuvre gap 1.6 s obeyed, then closes at the policy rate",
          (not used_law) and used_man and closes_slowly, f"(after release h = {c.last_h:.4f} s)")

    # 6: adapter
    try:
        import strategy_adapter as sa
        w = sa.make("ccp", T.D0, T.LV, 0.5, 0.002, outdir=None)
        acc = w.accel(0.0, 20.0, 0.0, m, m, 0.2, 0.5)
        check("6  strategy_adapter.make('ccp') builds and runs", math.isfinite(acc) and "ccp" in sa.STRATEGIES,
              f"(a = {acc:+.2f} m/s^2; 'all' still = {sa.ORIGINAL_STRATEGIES})")
    except Exception as e:                                    # pragma: no cover
        check("6  strategy_adapter.make('ccp') builds and runs", False, f"({type(e).__name__}: {e})")

    n = len(PASS)
    print(f"\n{sum(PASS)}/{n} PASS")
    return 0 if all(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
