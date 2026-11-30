#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
string_stability.py  --  string stability for the WHOLE PLATOON-X project (ADDITIVE).

Run:  python string_stability.py              exact analysis + LTV evidence -> string_stability_results.json + figs (~1 min)
      python string_stability.py --sim --jobs 4  also the kinematic evidence -> string_stability_sim.json (minutes)
The report that explains every number: PLATOON-X_String_Stability.md.

Two parts:
  1. ANALYSIS: exact linear analysis of every follower law the project uses (+ figures, + json):
        * frozen CACC (src/cacc_controller.py: u = kp*e + kd*dv + kff*a_ff, kp .4, kd .7, kff 1)
          - leader feed-forward (Phase-1 scenarios A, B, C, 9A, 9B, 9D, 11, 12A, 12B, EMV, 4B, 6/7)
          - predecessor feed-forward (Phase-2 road platoon)
          - with / without CHRONO-6B delay compensation
        * ACC fallback on the range sensor (acc_fallback: K_P .45, K_D .9)
        * the string-stable CACC variant added to the project (ss_cacc.py, --strategy sscacc)
        * the adaptive information-age time gap (CHRONO-6 law, KGAIN 7) on top of each
     Results are stated exactly for the frozen-parameter (LTI) linear model; the time-varying adaptive
     loop gets numerical evidence (not a proof) - see the report.
  2. RUNTIME MONITOR (StringMonitor): every scenario feeds it vehicle positions/speeds; at the end it
     prints how much speed disturbances grew or shrank from each car to the one behind it (empirical,
     print-only, never touches control).

Model (per follower i, linearised, deviations from steady cruise):
    a_i = u_i / (tau_i s + 1)            actuator lag (identified for the Chrono HMMWV: 0.31-0.41 s)
    predecessor x, v, a arrive by V2V, all delayed by the same theta (mean information age)
    own x, v, a are measured locally (no delay)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

KP, KD, KFF = 0.4, 0.7, 1.0                       # frozen CACC defaults
ACC_KP, ACC_KD = 0.45, 0.9                        # acc_fallback.SensorACC
H0, HMAX, S0, KGAIN, PEAK_THRESH = 0.5, 1.2, 0.10, 7.0, 0.25   # CHRONO-6 adaptive law
TB = 0.10                                          # V2V broadcast period (10 Hz)
TAU_ID = {"V2": 0.31, "V3": 0.41}                  # chrono_4b_timeseries.csv, 2-s window fits: V2 0.19-0.34, V3 0.31-0.43 s
W = np.logspace(-3, 2, 40000)                      # rad/s


# ===================================================================================== transfer functions
def _s(w):
    return 1j * np.asarray(w, float)


def gamma_frozen_pff(w, tau, h, theta=0.0, comp=False, kp=KP, kd=KD, kff=KFF):
    """Frozen CACC with PREDECESSOR feed-forward: X_i / X_{i-1}."""
    s = _s(w)
    if comp:      # CHRONO-6B: message extrapolated by its age theta (x + v*th + a*th^2/2, v + a*th)
        num = kp * (1 + theta * s + 0.5 * theta ** 2 * s ** 2) + kd * s * (1 + theta * s) + kff * s ** 2
    else:
        num = kp + kd * s + kff * s ** 2
    return np.exp(-theta * s) * num / (tau * s ** 3 + s ** 2 + (kp * h + kd) * s + kp)


def gamma_frozen_lff(w, tau, h, theta=0.0, comp=False, n=3, kp=KP, kd=KD, kff=KFF):
    """Frozen CACC with LEADER feed-forward (Phase 1). Returns [T_0=1, T_1, ..., T_{n-1}]: X_i / X_leader."""
    s = _s(w)
    D = np.exp(-theta * s)
    cx = (1 + theta * s + 0.5 * theta ** 2 * s ** 2) if comp else 1.0
    cv = (1 + theta * s) if comp else 1.0
    P = tau * s ** 3 + s ** 2 + (kp * h + kd) * s + kp
    T = [np.ones_like(s)]
    for _ in range(1, n):
        T.append(D * ((kp * cx + kd * s * cv) * T[-1] + kff * s ** 2) / P)
    return T


def gamma_acc(w, tau, h, kp=ACC_KP, kd=ACC_KD):
    """ACC on the range sensor (no V2V): X_i / X_{i-1}."""
    s = _s(w)
    return (kd * s + kp) / (tau * s ** 3 + s ** 2 + (kp * h + kd) * s + kp)


def gamma_ss(w, tau_f, h, theta=0.0, mode="u", tau_p=None, kp=KP, kd=KD):
    """String-stable CACC variant (ss_cacc.py):  h*du/dt + u = kp*e + kd*de + ff,
         e = x_{i-1}(t-th) - x_i - h v_i,  de = v_{i-1}(t-th) - v_i - h a_i,
         ff = predecessor's COMMANDED acceleration u_{i-1}(t-th)  (mode 'u')
            or its MEASURED acceleration a_{i-1}(t-th)             (mode 'a')."""
    s = _s(w)
    K = kp + kd * s
    gi = s ** 2 * (tau_f * s + 1)
    if mode == "u":
        tp = tau_f if tau_p is None else tau_p
        gp = s ** 2 * (tp * s + 1)
        return np.exp(-theta * s) * (K + gp) / ((1 + h * s) * (K + gi))
    return np.exp(-theta * s) * (K + s ** 2) / ((1 + h * s) * (K + gi))


def peak(G, w=W):
    a = np.abs(G)
    i = int(np.argmax(a))
    return float(a[i]), float(w[i])


def band_frozen(tau, h, kp=KP, kd=KD):
    """Exact amplification band of the frozen law (kff = 1): |Gamma| > 1 iff w_lo < w < w_hi."""
    return math.sqrt(kp * h / tau), math.sqrt((kp * h + 2 * kd) / tau)


def _hmin_from_ratio(R, w=W):
    """Smallest h with R(w) <= |1 + j w h|^2 for all w, i.e. h^2 >= max (R-1)/w^2."""
    return float(math.sqrt(max(0.0, float(np.max((R - 1.0) / w ** 2)))))


def h_min_ss(tau_f, mode="a", tau_p=None, kp=KP, kd=KD):
    """Exact (grid-certified) minimum time gap for ||Gamma||_inf <= 1 of the string-stable variant."""
    s = _s(W)
    K = kp + kd * s
    gi = s ** 2 * (tau_f * s + 1)
    if mode == "u":
        tp = tau_f if tau_p is None else tau_p
        R = np.abs(K + s ** 2 * (tp * s + 1)) ** 2 / np.abs(K + gi) ** 2
    else:
        R = np.abs(K + s ** 2) ** 2 / np.abs(K + gi) ** 2
    return _hmin_from_ratio(R)


def h_min_acc(tau, kp=ACC_KP, kd=ACC_KD):
    """Smallest ACC time gap with ||Gamma_ACC||_inf <= 1 (bisection on h)."""
    lo, hi = 0.0, 5.0
    if peak(gamma_acc(W, tau, hi, kp, kd))[0] > 1.0 + 1e-9:
        return float("inf")
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if peak(gamma_acc(W, tau, mid, kp, kd))[0] <= 1.0 + 1e-9:
            hi = mid
        else:
            lo = mid
    return hi


def h_adaptive_ss(theta, tb=TB):
    """Steady-state time gap of the CHRONO-6 law for a constant delay theta and broadcast period tb
    (mean age = theta + tb/2, peak age = theta + tb)."""
    mean_age, peak_age = theta + tb / 2.0, theta + tb
    if peak_age > PEAK_THRESH:
        return HMAX
    return max(H0, min(HMAX, H0 + KGAIN * (mean_age - S0)))


# ===================================================================================== LTV evidence
def ltv_gain(law, tau, w_in, h_pattern, T=80.0, dt=1e-3, h_lo=H0, h_hi=HMAX, rate=0.20, kp=KP, kd=KD):
    """Time-domain linear simulation of one predecessor->follower pair with a TIME-VARYING h(t).
    law: 'frozen' (predecessor ff, uncompensated) or 'ss_u' (string-stable variant, commanded-accel ff).
    The predecessor's commanded acceleration is sin(w_in t); returns ||a_f||_2 / ||a_p||_2 over t > 20 s.
    h_pattern: 'lo', 'hi', or a period P (s): triangle between h_lo and h_hi at |dh/dt| = rate."""
    n = int(T / dt)
    xp = vp = ap = 0.0
    xf = vf = af = 0.0
    uf = 0.0
    num = den = 0.0
    span = h_hi - h_lo
    for k in range(n):
        t = k * dt
        if h_pattern == "lo":
            h = h_lo
        elif h_pattern == "hi":
            h = h_hi
        else:                                    # triangle wave, slope limited by `rate`
            P = float(h_pattern)
            ph = (t % P) / P
            h = h_lo + span * (2 * ph if ph < 0.5 else 2 * (1 - ph))
            h = min(h_hi, max(h_lo, h))
        up = math.sin(w_in * t)
        ap += dt / tau * (up - ap)
        vp += ap * dt
        xp += vp * dt
        if law == "frozen":
            u = kp * (xp - xf - h * vf) + kd * (vp - vf) + KFF * ap
        else:
            e = xp - xf - h * vf
            de = vp - vf - h * af
            uf += dt / h * (-uf + kp * e + kd * de + up)
            u = uf
        af += dt / tau * (u - af)
        vf += af * dt
        xf += vf * dt
        if t > 20.0:
            num += af * af
            den += ap * ap
    return math.sqrt(num / den) if den > 0 else float("nan")


# ===================================================================================== runtime monitor
class StringMonitor:
    """Empirical string-stability monitor for one running scenario (print-only).

    Feed it every step with the vehicles' states (objects with .x, .y and .vx/.velocity/.speed).
    It samples at 50 Hz, low-passes each speed (tau 0.25 s: keeps the 0-4 rad/s band where platoon
    disturbances live, removes chassis vibration), and for every PAIR of consecutive vehicles in the same
    lane (car ahead 0-60 m in front) it accumulates the acceleration energy of both. Per pair:
        ratio = sqrt(energy_follower / energy_predecessor)   (L2 gain of the measured response)
    < 1  the disturbance shrank going back (string-stable behaviour in this run)
    > 1  it grew.
    If the car ahead hardly moved (RMS acceleration < QUIET_RMS) there was nothing to propagate: the ratio
    would only reflect the follower's own gap adjustments, so the verdict is "quiet ahead" instead.
    Empirical: depends on what disturbances the run contained."""

    QUIET_RMS = 0.05            # m/s^2
    TAU_LP = 0.25               # s

    def __init__(self, name="scenario", t_settle=12.0, couple_gap=60.0, lane_tol=1.8, sample=0.02, quiet=False,
                 pair_settle=12.0):
        self.name, self.t_settle, self.gap, self.lane, self.dt = name, t_settle, couple_gap, lane_tol, sample
        self.quiet = quiet
        self.pair_settle = pair_settle  # a pair formed during the run (join, insertion, re-target) settles first
        self._next = -1e9
        self._pf = None             # previous low-passed speeds {vid: v}
        self._pt = None
        self._born = {}             # pair -> time it was first seen
        self.acc = {}
        self.errors = 0

    @staticmethod
    def _v(s):
        for k in ("vx", "velocity", "speed", "v"):
            if hasattr(s, k):
                return float(getattr(s, k))
        return 0.0

    @staticmethod
    def _id(s, k):
        for a in ("vid", "vehicle_id", "id"):
            if hasattr(s, a):
                return getattr(s, a)
        return k + 1

    def update(self, t, states, ids=None, active=None):
        """states: vehicles (objects with .x .y and .vx/.velocity/.speed); ids: optional ids (default .vid);
        active: optional ids that are CACC-following right now (a joining car's catch-up, a leader or a
        dropped car is then not counted as a follower). Never raises: a bad call is skipped."""
        try:
            self._update(t, states, ids, active)
        except Exception:
            self.errors += 1

    step = update

    def _update(self, t, states, ids, active):
        if t < self._next:
            return
        self._next = t + self.dt
        rec = []
        for k, s in enumerate(states):
            if s is None:
                continue
            vid = ids[k] if ids is not None else self._id(s, k)
            rec.append((vid, float(getattr(s, "x")), float(getattr(s, "y", 0.0)), self._v(s)))
        dt = None if self._pt is None else max(1e-6, t - self._pt)
        al = 1.0 if dt is None else dt / (self.TAU_LP + dt)
        pf = self._pf or {}
        fv = {r[0]: (r[3] if r[0] not in pf else pf[r[0]] + al * (r[3] - pf[r[0]])) for r in rec}
        if dt is not None:
            dv = {k: (fv[k] - pf[k]) / dt for k in fv if k in pf}
            act = None if active is None else set(active)
            order = sorted(rec, key=lambda r: -r[1])
            for a in range(len(order)):
                f = order[a]
                if act is not None and f[0] not in act:
                    continue
                lead = None
                for b in range(a - 1, -1, -1):               # nearest vehicle ahead in the same lane
                    p = order[b]
                    if abs(p[2] - f[2]) < self.lane and 0.0 < p[1] - f[1] < self.gap:
                        if lead is None or p[1] < lead[1]:
                            lead = p
                if lead is None or lead[0] not in dv or f[0] not in dv:
                    continue
                born = self._born.setdefault((lead[0], f[0]), t)
                if t < max(self.t_settle, born + self.pair_settle):
                    continue                                   # launch / a newly formed pair still settling
                e = self.acc.setdefault((lead[0], f[0]), [0.0, 0.0, 0, 0.0, 0.0, 0.0])
                e[0] += dv[f[0]] ** 2 * dt
                e[1] += dv[lead[0]] ** 2 * dt
                e[2] += 1
                e[3] = max(e[3], abs(dv[f[0]]))
                e[4] = max(e[4], abs(dv[lead[0]]))
                e[5] += dt
        self._pf, self._pt = fv, t

    def results(self):
        out = []
        for (p, f), (ef, ep, n, mf, mp, secs) in list(self.acc.items()):     # order = front of the platoon first
            if n < 50 or secs < 3.0 or ep <= 1e-12:
                continue
            r = math.sqrt(ef / ep)
            rms_p, rms_f = math.sqrt(ep / secs), math.sqrt(ef / secs)
            meaningful = rms_p >= self.QUIET_RMS
            lab = (lambda x: f"V{x}" if isinstance(x, int) else str(x))
            if not meaningful:
                verdict = "quiet ahead (nothing to propagate)"
            else:
                verdict = "attenuates" if r <= 1.0 else ("neutral (<5 %)" if r <= 1.05 else "AMPLIFIES")
            out.append({"pair": f"{lab(p)}->{lab(f)}", "seconds": round(secs, 1), "l2_ratio": round(r, 3),
                        "peak_ratio": round(mf / mp, 3) if mp > 1e-9 else None,
                        "a_rms_ahead": round(rms_p, 3), "a_rms_behind": round(rms_f, 3),
                        "meaningful": meaningful, "verdict": verdict})
        return out

    def report(self, path=None):
        """Print the per-pair table (unless quiet) and optionally write it as JSON. Never raises."""
        try:
            res = self.results()
        except Exception:
            return []
        try:
            if not self.quiet:
                print("  " + "-" * 92)
                print(f"  STRING-STABILITY MONITOR ({self.name})  -  speed-disturbance gain car-to-car, "
                      f"t > {self.t_settle:.0f} s")
                if not res:
                    print(f"    (no following pair measured after t = {self.t_settle:.0f} s - the run was shorter, "
                          f"or no car was following)")
                for r in res:
                    g = f"{r['l2_ratio']:6.3f}" if r["meaningful"] else "   n/a"
                    print(f"    {r['pair']:20s} {r['seconds']:6.1f} s   L2 gain {g}   "
                          f"RMS accel ahead {r['a_rms_ahead']:.3f} / behind {r['a_rms_behind']:.3f} m/s2   "
                          f"-> {r['verdict']}")
                if self.errors:
                    print(f"    ({self.errors} samples could not be read and were skipped)")
                print("    empirical: measures this run's own disturbances (launch, events, manoeuvres), not a proof;")
                print("    proofs and the controlled tests: PLATOON-X_String_Stability.md")
        except Exception:
            pass
        if path:
            try:
                with open(path, "w", encoding="utf-8") as fh:
                    json.dump({"scenario": self.name, "t_settle_s": self.t_settle, "pairs": res}, fh, indent=2)
            except Exception:
                pass
        return res

    def summary_line(self):
        """One line for sweeps: worst pair and its L2 gain."""
        try:
            res = [r for r in self.results() if r["meaningful"]]
            if not res:
                return "string-stability monitor: no pair with a disturbance ahead"
            w = max(res, key=lambda r: r["l2_ratio"])
            return f"string-stability monitor: worst {w['pair']} L2 gain {w['l2_ratio']:.3f} ({w['verdict']})"
        except Exception:
            return "string-stability monitor: n/a"


def monitor(name, **kw):
    """Factory used by the scenarios: never raises (returns None if disabled with PLATOONX_SS_MONITOR=0)."""
    if os.environ.get("PLATOONX_SS_MONITOR", "1").strip().lower() in ("0", "false", "no", "off"):
        return None
    try:
        return StringMonitor(name, **kw)
    except Exception:
        return None


# ===================================================================================== analysis + report
SS_KP, SS_KD = 0.4, 1.5          # ss_cacc.py defaults (sscacc); the frozen CACC keeps kp 0.4, kd 0.7

SCENARIOS = [
    ("A, B, C, 9A, 9B, 9D, 11, EMV, 4A, 4B, 5", "frozen CACC, leader feed-forward (baseline)", "lff"),
    ("12A join, 12A+traffic, 12B join-mid, 12B+traffic", "frozen CACC, predecessor feed-forward (baseline)", "pff"),
    ("6/7 adaptive (+dc), multi-strategy baseline", "frozen CACC, leader feed-forward + CHRONO-6B compensation",
     "lff_dc"),
    ("6/7 '+acc' modes, 9A/11 ACC switch, Phase 2 (V2V dark > 0.5 s)", "ACC on the range sensor (acc_fallback)",
     "acc"),
    ("Phase 2 road platoon (default)", "frozen CACC, predecessor feed-forward + compensation", "pff_dc"),
    ("Phase 1, any scenario with --strategy sscacc (6/7: --controller sscacc)",
     "string-stable CACC, measured-acceleration feed-forward", "ss_a"),
    ("Phase 2 with --strategy sscacc", "string-stable CACC, commanded-acceleration feed-forward", "ss_u"),
]


def _ltv_batch(law, ws, pats, lo, hi, tau_p, tau_f, mode="u", kp=KP, kd=KD, T=240.0, dt=4e-3, settle=60.0):
    """Linear time-domain simulation of one predecessor -> follower pair, vectorised over disturbance
    frequencies `ws` and time-gap patterns `pats` ('lo', 'hi' = constant h, or a slew rate in s/s = a
    triangle between lo and hi at that |dh/dt|). The predecessor's commanded acceleration is sin(w t).
    law 'frozen': frozen CACC, predecessor feed-forward, no compensation;
    law 'ss'    : string-stable CACC (mode 'u' commanded / 'a' measured acceleration feed-forward).
    Returns gains[p][w] = ||a_f||_2 / ||a_p||_2 over t > settle."""
    wv = np.asarray(ws, float)[None, :]
    P = len(pats)
    shp = (P, wv.shape[1])
    per = np.array([np.inf if p in ("lo", "hi") else 2.0 * (hi - lo) / float(p) for p in pats])[:, None]
    base = np.array([hi if p == "hi" else lo for p in pats])[:, None]
    span = np.array([0.0 if p in ("lo", "hi") else hi - lo for p in pats])[:, None]
    xp, vp, ap, xf, vf, af, uf = (np.zeros(shp) for _ in range(7))
    num, den = np.zeros(shp), np.zeros(shp)
    for k in range(int(T / dt)):
        t = k * dt
        ph = (t % per) / per
        h = base + span * np.where(ph < 0.5, 2.0 * ph, 2.0 * (1.0 - ph))
        up = np.sin(wv * t)
        ap += dt / tau_p * (up - ap)
        vp += ap * dt
        xp += vp * dt
        if law == "frozen":
            u = kp * (xp - xf - h * vf) + kd * (vp - vf) + ap
        else:
            ff = up if mode == "u" else ap
            uf += dt / h * (-uf + kp * (xp - xf - h * vf) + kd * (vp - vf - h * af) + ff)
            u = uf
        af += dt / tau_f * (u - af)
        vf += af * dt
        xf += vf * dt
        if t > settle:
            num += af * af
            den += ap * ap
    return np.sqrt(num / den)


LTV_CASES = [
    # key, law, mode, kd, tau_p, tau_f, h_lo, h_hi, label
    ("frozen_pff", "frozen", None, KD, 0.35, 0.35, H0, HMAX, "frozen CACC (kd 0.7), h 0.5 <-> 1.2"),
    ("ss_a_hmmwv", "ss", "a", SS_KD, 0.41, 0.41, None, HMAX, "sscacc measured-a ff, HMMWV tau 0.41, h floor <-> 1.2"),
    ("ss_u_same", "ss", "u", SS_KD, 0.35, 0.35, 0.5, 1.2, "sscacc commanded-a ff, identical cars, h 0.5 <-> 1.2"),
]


def ltv_study(quick=False):
    ws = (0.1, 0.3, 1.0) if quick else (0.05, 0.1, 0.2, 0.3, 0.6, 1.0)
    rates = (0.2, 0.01) if quick else (0.2, 0.1, 0.05, 0.02, 0.01)
    pats = ["lo", "hi"] + list(rates)
    out = []
    for key, law, mode, kd, tp, tf, lo, hi, lab in LTV_CASES:
        if lo is None:
            lo = h_min_ss(tf, "a", kd=kd)
        G = _ltv_batch(law, ws, pats, lo, hi, tp, tf, mode=mode or "u", kd=kd)
        rows = []
        for j, p in enumerate(pats):
            rows.append({"pattern": ("h fixed %.3f" % (lo if p == "lo" else hi)) if p in ("lo", "hi")
                         else f"{p} s/s", "gains": [round(float(g), 4) for g in G[j]]})
        out.append({"case": key, "label": lab, "h_lo": round(lo, 3), "h_hi": hi, "w": list(ws), "rows": rows})
    return out


def analyse(outdir=HERE, figs=True, quick=False, sim=None):
    """Compute every table of the report (frequency domain: exact; LTV: simulation). Returns a dict, also
    written to string_stability_results.json. `sim`: optional results of sim_evidence() for figure F6."""
    R = {"gains": {"kp": KP, "kd": KD, "kff": KFF, "acc_kp": ACC_KP, "acc_kd": ACC_KD, "sscacc_kp": SS_KP,
                   "sscacc_kd": SS_KD},
         "adaptive_law": {"H0": H0, "HMAX": HMAX, "S0": S0, "KGAIN": KGAIN, "PEAK": PEAK_THRESH, "TB": TB},
         "tau_identified": TAU_ID, "scenarios": [list(s) for s in SCENARIOS]}
    taus = [0.1, 0.25, 0.31, 0.35, 0.41, 0.5, 0.6]
    hs = [0.5, 0.7, 0.8, 1.0, 1.2, 1.8]
    R["frozen_pff"] = [{"tau": t, "h": h, "peak": round(peak(gamma_frozen_pff(W, t, h))[0], 4),
                        "w_peak": round(peak(gamma_frozen_pff(W, t, h))[1], 3),
                        "band": [round(x, 3) for x in band_frozen(t, h)]} for t in taus for h in hs]
    R["frozen_pff_comp"] = [{"tau": 0.35, "theta": th, "h": h,
                             "peak": round(peak(gamma_frozen_pff(W, 0.35, h, th, True))[0], 4)}
                            for th in (0.05, 0.10, 0.15, 0.20, 0.25) for h in (0.5, 0.8, 1.2)]
    R["delay_invariance_max_diff"] = float(max(
        np.max(np.abs(np.abs(gamma_frozen_pff(W, 0.35, 0.5, th)) - np.abs(gamma_frozen_pff(W, 0.35, 0.5, 0.0))))
        for th in (0.05, 0.1, 0.2, 0.5)))
    R["delay_invariance_ss_max_diff"] = float(max(
        np.max(np.abs(np.abs(gamma_ss(W, 0.41, 0.835, th, "a", kd=SS_KD)) - np.abs(gamma_ss(W, 0.41, 0.835, 0.0, "a",
                                                                                         kd=SS_KD))))
        for th in (0.05, 0.1, 0.2, 0.5)))
    lff = []
    for t in (0.31, 0.35, 0.41):
        for th in (0.05, 0.10, 0.20):
            for comp in (False, True):
                for h in (0.5, 0.8, 1.2):
                    T = gamma_frozen_lff(W, t, h, th, comp, 3)
                    m1, w1 = peak(T[1])
                    G2 = T[2] / T[1]
                    lowband = W < 0.8 * band_frozen(t, h)[0]
                    m2, w2 = peak(G2)
                    lff.append({"tau": t, "theta": th, "comp": comp, "h": h, "T1_peak": round(m1, 4),
                                "T1_w": round(w1, 3), "G2_peak": round(m2, 4), "G2_w": round(w2, 3),
                                "G2_peak_below_band": round(float(np.max(np.abs(G2[lowband]))), 4)})
    R["frozen_lff"] = lff
    R["acc"] = [{"tau": t, "h_min": round(h_min_acc(t), 3),
                 "peak_h0.9": round(peak(gamma_acc(W, t, 0.9))[0], 4)} for t in taus]
    # string-stable variant: floors for the gains considered, the chosen kd = 1.5 marked in the report
    R["ss_measured_a"] = [{"tau": t, **{f"h_min_kd{kd}": round(h_min_ss(t, "a", kd=kd), 3) for kd in (0.7, 1.0, 1.5)}}
                          for t in taus]
    R["ss_gain_grid_tau0.41"] = [{"kp": kp, "kd": kd, "h_min": round(h_min_ss(0.41, "a", kp=kp, kd=kd), 3)}
                                 for kp in (0.2, 0.4, 0.6) for kd in (0.7, 1.0, 1.5, 2.0, 3.0)]
    R["ss_u_identical"] = [{"tau": t, "h_min": round(h_min_ss(t, "u", kd=SS_KD), 4)} for t in taus]
    try:
        sys.path.insert(0, HERE)
        from phase2.fleet import parse_fleet
        fl = parse_fleet()
        R["ss_u_fleet"] = [{"pair": f"{a.kind}->{b.kind}", "tau_p": a.tau, "tau_f": b.tau,
                            "h_min_u_kd1.5": round(h_min_ss(b.tau, "u", a.tau, kd=SS_KD), 3),
                            "h_min_u_kd0.7": round(h_min_ss(b.tau, "u", a.tau, kd=KD), 3),
                            "h_min_a_kd1.5": round(h_min_ss(b.tau, "a", kd=SS_KD), 3),
                            "h_engineering": b.h_min,
                            "floor_used": round(max(b.h_min, h_min_ss(b.tau, "u", a.tau, kd=SS_KD)), 3)}
                           for a, b in zip(fl[:-1], fl[1:])]
    except Exception as e:
        R["ss_u_fleet_error"] = str(e)
    R["adaptive_vs_floor"] = [{"theta": th, "h_adaptive": round(h_adaptive_ss(th), 3),
                               "frozen_peak_at_h_tau0.35": round(peak(gamma_frozen_pff(W, 0.35, h_adaptive_ss(th)))[0], 4),
                               "sscacc_a_h_used": round(max(h_adaptive_ss(th), h_min_ss(0.41, "a", kd=SS_KD)), 3)}
                              for th in (0.0, 0.05, 0.08, 0.10, 0.12, 0.15, 0.20, 0.30)]
    R["ltv"] = ltv_study(quick)
    if sim:
        R["sim_summary"] = {k: v for k, v in sim.items() if k != "phase2_rows"}
    if figs:
        try:
            R["figures"] = _figures(outdir, R, sim)
        except Exception as e:
            R["figures_error"] = str(e)
    with open(os.path.join(outdir, "string_stability_results.json"), "w", encoding="utf-8") as f:
        json.dump(R, f, indent=1)
    return R


# ===================================================================================== simulation evidence
def _p1_pair_test(kind, prof, w=0.6, noise=0.0, T=110.0, seed=1, delay=0.08, loss=0.05, step=0.01):
    """3-vehicle Phase-1-like platoon (identified HMMWV lags 0.35/0.31/0.41 s, the frozen V2V network:
    10 Hz, 80 ms, 5 % loss). kind 'baseline' = frozen CACC (leader ff, h 0.5); 'sscacc' = ss_cacc.py
    (measured-a ff, floor). prof 'sine' (leader +-1 m/s at w) or 'brake' (-3 m/s^2 to 10 m/s, back to 20)."""
    import random
    from src.v2v_network import V2VNetwork, V2VMessage
    from src.cacc_controller import CACCController, PhysicsState
    import ss_cacc
    taus = [0.35, 0.31, 0.41]
    d0, L = 4.0, 4.6
    rng = random.Random(seed)
    net = V2VNetwork(communication_delay=delay, packet_loss_prob=loss, seed=seed)
    if kind == "baseline":
        ctrls = {i: CACCController(time_gap=0.5, standstill_distance=d0, vehicle_length=L) for i in (1, 2)}
        hh = 0.5
    else:
        ctrls = {i: ss_cacc.SSCACC(d0, L, step) for i in (1, 2)}
        hh = ctrls[1].h_floor

    class _E:
        pass
    v, a = [20.0] * 3, [0.0] * 3
    x = [0.0, -(d0 + hh * 20 + L), -2 * (d0 + hh * 20 + L)]
    held, every = {}, int(round(0.1 / step))
    T_, A_, G_ = [], [], []
    for k in range(int(T / step)):
        t = k * step
        if prof == "sine":
            vt = 20.0 + (math.sin(w * (t - 20.0)) if t > 20.0 else 0.0)
            u0 = (vt - v[0]) + (w * math.cos(w * (t - 20.0)) if t > 20 else 0.0)
        else:
            vt = 20.0 if t < 30 else (20 - 3.0 * (t - 30) if t < 30 + 10 / 3.0 else (10.0 if t < 50 else
                                                                                       min(20.0, 10 + 1.5 * (t - 50))))
            u0 = (vt - v[0]) + (-3.0 if 30 <= t < 30 + 10 / 3 else (1.5 if 50 <= t < 50 + 10 / 1.5 else 0.0))
        u = [max(-4, min(3, u0)), 0.0, 0.0]
        if k % every == 0:
            for i in range(3):
                net.broadcast(V2VMessage(sender_id=i + 1, sequence_number=0, sim_time=t, x=x[i], velocity=v[i],
                                         acceleration=a[i] + (rng.gauss(0, noise) if noise else 0.0)), t)
        for sid in (1, 2, 3):
            mm = net.receive(sid, t)
            if mm is not None:
                held[sid] = mm
        for i in (1, 2):
            pm, lm = held.get(i), held.get(1)
            am = a[i] + (rng.gauss(0, noise) if noise else 0.0)
            if kind == "baseline":
                ps = PhysicsState(x=x[i], y=0.0, heading=0.0, velocity=v[i], acceleration=am, yaw_rate=0.0,
                                  wheel_slip=0.0, is_lifted=False)
                u[i] = ctrls[i].compute(ps, pm, lm).desired_acceleration
            else:
                e = _E()
                e.x, e.vx, e.acceleration = x[i], v[i], am
                u[i] = ctrls[i].compute(e, pm, lm, t, 0.5)
        for i in range(3):
            a[i] += step / taus[i] * (u[i] - a[i])
            v[i] = max(0.0, v[i] + a[i] * step)
            x[i] += v[i] * step
        if k % 10 == 0:
            T_.append(t)
            A_.append(list(a))
            G_.append([x[0] - x[1] - L, x[1] - x[2] - L])
    tt, A, G = np.array(T_), np.array(A_), np.array(G_)
    m = tt > 20
    r21 = math.sqrt(np.sum(A[m, 1] ** 2) / np.sum(A[m, 0] ** 2))
    r32 = math.sqrt(np.sum(A[m, 2] ** 2) / np.sum(A[m, 1] ** 2))
    return {"kind": kind, "profile": prof, "w": w if prof == "sine" else None, "noise": noise, "h": round(hh, 3),
            "l2_V1V2": round(r21, 3), "l2_V2V3": round(r32, 3), "min_gap_m": round(float(G[tt > 2].min()), 2)}


def _p2_case(args):
    """One Phase-2 kinematic straight-road disturbance run (6 vehicles): the leader's speed target gets
    +-1.5 m/s at w from t = 30 s; the car-to-car L2 gain of acceleration is measured for t > 45 s."""
    fleet_name, strat, adaptive, w = args
    sys.path.insert(0, HERE)
    from phase2 import road as RR, fleet as FF
    from phase2.kinematic import run_kinematic
    import contextlib
    import io
    specs = FF.parse_fleet()                     # the Phase-2 platoon: 6 identical HMMWVs
    road = RR.RoadPath(np.c_[np.linspace(0, 8000, 4001), np.zeros(4001)], ds=0.5, name="test_straight")
    lane = road.drive_line(1)
    T0, AMP = 30.0, 1.5

    def prof(t, vt):
        return vt + (AMP * math.sin(w * (t - T0)) if t > T0 else 0.0)
    with contextlib.redirect_stdout(io.StringIO()):
        out, log = run_kinematic(lane, specs, duration=170.0, v_cruise=20.0, seed=7, strategy=strat,
                                 adaptive=adaptive, lead_profile=prof)
    T = np.array([r["t"] for r in log])
    V = np.array([r["v"] for r in log])
    m = T > 45
    A = np.diff(V[m], axis=0) / 0.1
    ratios = [round(math.sqrt(np.sum(A[:, i] ** 2) / max(1e-12, np.sum(A[:, i - 1] ** 2))), 3)
              for i in range(1, V.shape[1])]
    return {"fleet": fleet_name, "strategy": strat, "adaptive_h": adaptive, "w": w, "pair_l2": ratios,
            "max_l2": max(ratios), "collision": out["collision"],
            "pairs": [f"{a.kind}->{b.kind}" for a, b in zip(specs[:-1], specs[1:])]}


P2_CASES = [(fl, st, ad, w) for fl in ("homog",) for st in ("baseline", "sscacc") for ad in (True, False)
            for w in (0.3, 0.6, 1.0, 1.5)]


def sim_evidence(outdir=HERE, quick=False, jobs=1, phase2=True):
    """Kinematic evidence for the report (minutes): Phase-1-like 3-vehicle test + Phase-2 6-vehicle
    straight-road disturbance matrix. Written to string_stability_sim.json."""
    res = {"phase1": []}
    for prof, ws in (("sine", (0.3, 0.6, 1.0, 1.5)), ("brake", (0.0,))):
        for w in ws:
            for kind in ("baseline", "sscacc"):
                res["phase1"].append(_p1_pair_test(kind, prof, w=w))
    for kind in ("baseline", "sscacc"):
        res["phase1"].append(_p1_pair_test(kind, "sine", w=0.6, noise=0.3))
    if phase2:
        cases = [c for c in P2_CASES if c[2] and c[3] in (0.6, 1.5)] if quick else list(P2_CASES)
        if jobs > 1:
            import multiprocessing as mp
            with mp.Pool(jobs) as pool:
                res["phase2_rows"] = pool.map(_p2_case, cases)
        else:
            res["phase2_rows"] = [_p2_case(c) for c in cases]
    with open(os.path.join(outdir, "string_stability_sim.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1)
    return res


# ===================================================================================== figures
def _figures(outdir, R, sim=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d = os.path.join(outdir, "string_stability_figs")
    os.makedirs(d, exist_ok=True)
    out = []
    plt.rcParams.update({"font.size": 10})

    def save(fig, name):
        p = os.path.join(d, name)
        fig.tight_layout()
        fig.savefig(p, dpi=130)
        plt.close(fig)
        out.append(p)
    h_a = h_min_ss(0.41, "a", kd=SS_KD)
    # F1: frozen law vs sscacc
    fig, ax = plt.subplots(figsize=(8, 4.2))
    for h, c in ((0.5, "#d62728"), (0.8, "#ff7f0e"), (1.2, "#2ca02c")):
        ax.semilogx(W, np.abs(gamma_frozen_pff(W, 0.35, h)), color=c, label=f"frozen CACC, h = {h} s")
        lo, hi = band_frozen(0.35, h)
        ax.axvspan(lo, hi, color=c, alpha=0.06)
    ax.semilogx(W, np.abs(gamma_ss(W, 0.35, 0.5, mode="u", kd=SS_KD)), "k--",
                label="sscacc, commanded-a ff, h = 0.5 s (Phase 2)")
    ax.semilogx(W, np.abs(gamma_ss(W, 0.41, h_a, mode="a", kd=SS_KD)), "k:",
                label=f"sscacc, measured-a ff, tau 0.41, h = {h_a:.3f} s (Phase 1)")
    ax.axhline(1.0, color="0.4", lw=0.8)
    ax.set_xlim(1e-2, 20)
    ax.set_ylim(0, 1.3)
    ax.set_xlabel("disturbance frequency  w  (rad/s)")
    ax.set_ylabel("|Gamma(jw)|  car-to-car gain")
    ax.set_title("Frozen CACC (tau 0.35 s) amplifies inside its band; sscacc stays <= 1")
    ax.legend(fontsize=7.5)
    save(fig, "F1_frozen_cacc_gain.png")
    # F2: frozen peak vs h
    fig, ax = plt.subplots(figsize=(8, 4.2))
    hg = np.linspace(0.3, 2.0, 40)
    for t, c in ((0.1, "#1f77b4"), (0.25, "#2ca02c"), (0.35, "#ff7f0e"), (0.5, "#d62728")):
        ax.plot(hg, [peak(gamma_frozen_pff(W, t, h))[0] for h in hg], color=c, label=f"tau = {t} s")
        ax.plot(hg, [peak(gamma_frozen_pff(W, t, h, 0.1, True))[0] for h in hg], color=c, ls="--", lw=1)
    ax.axhline(1.0, color="0.4", lw=0.8)
    ax.axvspan(H0, HMAX, color="0.85", alpha=0.5, label="adaptive-law range")
    ax.set_xlabel("time gap h (s)")
    ax.set_ylabel("peak car-to-car gain  ||Gamma||_inf")
    ax.set_title("Frozen CACC peak gain vs time gap (solid: no compensation, dashed: CHRONO-6B, theta 0.1 s)")
    ax.legend(fontsize=8)
    save(fig, "F2_peak_vs_h.png")
    # F3: Phase-1 leader-ff chain
    fig, ax = plt.subplots(figsize=(8, 4.2))
    for h, c in ((0.5, "#d62728"), (1.2, "#2ca02c")):
        T = gamma_frozen_lff(W, 0.35, h, 0.1, False, 3)
        ax.semilogx(W, np.abs(T[1]), color=c, label=f"leader -> V2  (h = {h})")
        ax.semilogx(W, np.abs(T[2] / T[1]), color=c, ls="--", label=f"V2 -> V3  (h = {h})")
    ax.axhline(1.0, color="0.4", lw=0.8)
    ax.set_xlim(1e-2, 20)
    ax.set_ylim(0, 1.3)
    ax.set_xlabel("w (rad/s)")
    ax.set_ylabel("gain")
    ax.set_title("Phase-1 3-vehicle platoon (frozen CACC, leader feed-forward, theta 0.1 s, tau 0.35 s)")
    ax.legend(fontsize=8)
    save(fig, "F3_phase1_chain.png")
    # F4: floors
    fig, ax = plt.subplots(figsize=(8, 4.2))
    tg = np.linspace(0.05, 0.7, 30)
    ax.plot(tg, [h_min_ss(t, "a", kd=SS_KD) for t in tg], color="#d62728",
            label="sscacc, measured-a ff, kd 1.5 (default)")
    ax.plot(tg, [h_min_ss(t, "a", kd=KD) for t in tg], color="#d62728", ls="--", lw=1,
            label="same law with kd 0.7 (frozen-CACC gain)")
    ax.plot(tg, [h_min_ss(t, "u", t, kd=SS_KD) for t in tg], color="#2ca02c",
            label="sscacc, commanded-a ff, identical vehicles (Phase 2): 0, any h > 0")
    ax.plot(tg, [h_min_acc(t) for t in tg], color="#1f77b4", ls=":", label="ACC fallback")
    ax.axhspan(H0, HMAX, color="0.85", alpha=0.5, label="adaptive-law range")
    ax.set_xlabel("follower actuator lag tau (s)")
    ax.set_ylabel("minimum string-stable time gap h_min (s)")
    ax.set_title("Proven string-stability floors (||Gamma||_inf <= 1)")
    ax.legend(fontsize=7.5)
    save(fig, "F4_h_min.png")
    # F5: time-varying h (simulation evidence)
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, key in zip(axs, ("frozen_pff", "ss_a_hmmwv")):
        case = next(c for c in R["ltv"] if c["case"] == key)
        for row in case["rows"]:
            ls = "--" if row["pattern"].startswith("h fixed") else "-"
            ax.plot(case["w"], row["gains"], ls, marker=".", label=row["pattern"])
        ax.axhline(1.0, color="0.4", lw=0.8)
        ax.set_xscale("log")
        ax.set_xlabel("disturbance frequency (rad/s)")
        ax.set_title(case["label"], fontsize=9)
        ax.legend(fontsize=7)
    axs[0].set_ylabel("measured car-to-car L2 gain")
    fig.suptitle("Time-varying time gap h(t): linear simulation (evidence, not proof)", fontsize=10)
    save(fig, "F5_time_varying_h.png")
    # F6: kinematic twin, 6 vehicles
    rows = (sim or {}).get("phase2_rows") or []
    if rows:
        fig, axs = plt.subplots(1, 1, figsize=(5.5, 4.2), squeeze=False)
        axs = axs[0]
        for ax, fl in zip(axs, ("homog",)):
            for st, c in (("baseline", "#d62728"), ("sscacc", "#2ca02c")):
                for ad, ls in ((True, "-"), (False, "--")):
                    rr = sorted([r for r in rows if r["fleet"] == fl and r["strategy"] == st and r["adaptive_h"] == ad],
                                key=lambda r: r["w"])
                    if rr:
                        ax.plot([r["w"] for r in rr], [r["max_l2"] for r in rr], ls, color=c, marker="o",
                                label=f"{st}, {'adaptive h' if ad else 'fixed h'}")
            ax.axhline(1.0, color="0.4", lw=0.8)
            ax.set_xlabel("leader disturbance frequency (rad/s)")
            ax.set_title("6 x HMMWV", fontsize=9)
            ax.legend(fontsize=7)
        axs[0].set_ylabel("worst car-to-car L2 gain in the platoon")
        fig.suptitle("Phase-2 kinematic twin, straight road, V2V 10 Hz / 80 ms / 5 % loss", fontsize=10)
        save(fig, "F6_phase2_twin.png")
    return [os.path.relpath(x, outdir) for x in out]


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="PLATOON-X string-stability analysis (+ optional simulation evidence)")
    ap.add_argument("--quick", action="store_true", help="fewer LTV / simulation cases")
    ap.add_argument("--no-figs", action="store_true")
    ap.add_argument("--sim", action="store_true", help="also run the kinematic evidence (several minutes)")
    ap.add_argument("--jobs", type=int, default=1, help="parallel processes for --sim")
    a = ap.parse_args()
    sim = None
    if a.sim:
        print("running the kinematic evidence (Phase-1 3-vehicle test + Phase-2 6-vehicle matrix) ...", flush=True)
        sim = sim_evidence(HERE, quick=a.quick, jobs=max(1, a.jobs))
        print("wrote string_stability_sim.json")
    else:
        try:
            with open(os.path.join(HERE, "string_stability_sim.json"), encoding="utf-8") as f:
                sim = json.load(f)
        except Exception:
            sim = None
    res = analyse(HERE, figs=not a.no_figs, quick=a.quick, sim=sim)
    print(json.dumps({"delay_invariance_max_diff": res["delay_invariance_max_diff"],
                      "sscacc_floor_measured_a_tau0.41": round(h_min_ss(0.41, "a", kd=SS_KD), 3),
                      "acc": res["acc"]}, indent=1))
    print("wrote string_stability_results.json" + ("" if a.no_figs else " + string_stability_figs/"))
