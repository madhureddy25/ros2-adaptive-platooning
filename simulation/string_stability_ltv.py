# -*- coding: utf-8 -*-
"""
string_stability_ltv.py  --  item 3: a FORMAL string-stability result for the TIME-VARYING time gap h(t)
(the adaptive CHRONO-6 law, the learned CCP policy, manoeuvres), complementing string_stability.py (constant h).

1. Exact decomposition (linear model of string_stability.py: first-order actuator lag tau, identical vehicles).
   For every follower law the spacing error obeys  de/dt = dv - h a_i - m,   m(t) = hdot(t) * v_i(t),
   where v_i is the follower's ABSOLUTE speed. Taken as a signal, m enters linearly, so in deviation coordinates
   (zero initial deviation) the follower's command splits EXACTLY into
         u_i = S_h[ u_{i-1} ]  +  M_h[ m_i ]                       (superposition, any h(t))
   S_h = the string channel (how the predecessor's motion propagates); M_h = the follower's own gap manoeuvre
   (opening/closing the gap at speed v needs the speed difference hdot*v). The predecessor's data may be delayed
   by any constant theta: the delay acts on the input only (an L2 isometry), so the certificates below hold for
   every constant delay; CHRONO-6B delay compensation is modelled exactly (theta enters the model).
2. Certificate (bounded real lemma with a parameter-dependent Lyapunov function V = x' P(h) x, Wu et al. 1996):
   if for all h in [h_lo, h_hi] and both rate bounds hdot in {-rho_dn, +rho_up}
         [ A(h)'P + P A(h) + hdot dP/dh + C'C    P B ]
         [ B'P                                 -g^2 I ]  <= 0,   P(h) > 0,
   then ||S_h u||_2 <= g ||u||_2 for EVERY h(t) with those bounds (the matrix is affine in hdot, so the two
   vertices suffice). P(h) = P0 + h P1 + P2/h; solved by cvxpy on a grid, then VERIFIED a posteriori on a fine
   grid (4001 h values, both vertices) with a Lipschitz margin between the points; the reported g is the
   verified one (it can only be larger than the solver's).
3. Platoon (cascade): ||u_n|| <= g_s^n ||u_0|| + g_m * sum_j g_s^(n-j) ||m_j||, and
   ||m_j||_2^2 <= v_max^2 * max|hdot_j| * (total variation of h_j): slow gap changes cost little manoeuvre energy.
4. Time-domain check: the old LTV table (string_stability.ltv_study) re-simulated with the two channels separated.

Run:  python string_stability_ltv.py            -> string_stability_ltv.json + string_stability_figs/F7_*.png (~3 min)
Needs cvxpy (pip install cvxpy) for the certificates; the time-domain check needs numpy only.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
import warnings

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import string_stability as SS          # noqa: E402

KP, KD_FROZEN, KD_SS, KFF = 0.4, 0.7, 1.5, 1.0


# ===================================================================================== LPV models
def model(law, h, tau=0.41, tau_p=None, theta=0.0, comp=False, mode="u", kp=KP, kd=None, kff=KFF):
    """Follower of `law` behind a predecessor with lag tau_p, in deviation coordinates.
    Inputs: w = predecessor's commanded acceleration (delayed by theta), m = hdot * v (gap-change speed).
    Output: the follower's commanded acceleration u_i.  Returns A, B (w), Bm (m), C.
      frozen : u = kp e_c + kd dv_c + kff a_p   (src/cacc_controller.py, predecessor feed-forward);
               comp=True: CHRONO-6B compensation e_c = e + theta v_p + theta^2 a_p / 2, dv_c = dv + theta a_p.
               states [e_c, dv, a_p, a_i]
      ss     : h du/dt + u = kp e + kd (dv - h a_i) + ff,  ff = w (mode 'u') or a_p (mode 'a')  (ss_cacc.py).
               states [e, dv, a_p, a_i, u]"""
    tp = tau if tau_p is None else tau_p
    if law == "frozen":
        kd = KD_FROZEN if kd is None else kd
        th = theta if comp else 0.0
        c2 = th * th / (2.0 * tp)
        A = np.zeros((4, 4)); B = np.zeros((4, 1)); Bm = np.zeros((4, 1))
        A[0, 1] = 1.0; A[0, 3] = -h; A[0, 2] = th - c2; B[0, 0] = c2; Bm[0, 0] = -1.0
        A[1, 2] = 1.0; A[1, 3] = -1.0
        A[2, 2] = -1.0 / tp; B[2, 0] = 1.0 / tp
        K = np.array([kp, kd, kd * th + kff, 0.0])
        A[3, :] = K / tau; A[3, 3] -= 1.0 / tau
        return A, B, Bm, K.reshape(1, 4)
    kd = KD_SS if kd is None else kd
    A = np.zeros((5, 5)); B = np.zeros((5, 1)); Bm = np.zeros((5, 1))
    A[0, 1] = 1.0; A[0, 3] = -h; Bm[0, 0] = -1.0
    A[1, 2] = 1.0; A[1, 3] = -1.0
    A[2, 2] = -1.0 / tp; B[2, 0] = 1.0 / tp
    A[3, 3] = -1.0 / tau; A[3, 4] = 1.0 / tau
    A[4, 0] = kp / h; A[4, 1] = kd / h; A[4, 3] = -kd; A[4, 4] = -1.0 / h
    if mode == "u":
        B[4, 0] = 1.0 / h
    else:
        A[4, 2] += 1.0 / h
    C = np.zeros((1, 5)); C[0, 4] = 1.0
    return A, B, Bm, C


def hinf(A, B, C, w=None):
    w = np.logspace(-3, 2, 8000) if w is None else w
    I = np.eye(A.shape[0])
    g = np.array([abs((C @ np.linalg.solve(1j * wi * I - A, B))[0, 0]) for wi in w])
    i = int(np.argmax(g))
    return float(g[i]), float(w[i])


# ===================================================================================== certificate
_F = {"1": (lambda h: 1.0, lambda h: 0.0), "h": (lambda h: h, lambda h: 1.0),
      "1/h": (lambda h: 1.0 / h, lambda h: -1.0 / h ** 2), "h2": (lambda h: h * h, lambda h: 2.0 * h)}


def _blocks(law, kw, h, Pv, basis, channel):
    A, B, Bm, C = model(law, h, **kw)
    Bu = B if channel == "w" else Bm
    P = sum(_F[b][0](h) * Pv[b] for b in basis)
    dP = sum(_F[b][1](h) * Pv[b] for b in basis)
    return A, Bu, C, P, dP


def lmi_max_eig(law, kw, h, hd, Pv, basis, channel, gamma):
    A, Bu, C, P, dP = _blocks(law, kw, h, Pv, basis, channel)
    M11 = A.T @ P + P @ A + hd * dP + C.T @ C
    M = np.block([[M11, P @ Bu], [Bu.T @ P, -gamma ** 2 * np.eye(1)]])
    return float(np.linalg.eigvalsh((M + M.T) / 2.0).max()), float(np.linalg.eigvalsh((P + P.T) / 2.0).min())


def solve_certificate(law, kw, h_lo, h_hi, rho_dn, rho_up, channel="w", n_grid=61, basis=("1", "h", "1/h"),
                      eps=1e-3):
    import cvxpy as cp
    hs = np.linspace(h_lo, h_hi, n_grid)
    n = model(law, hs[0], **kw)[0].shape[0]
    Ps = {b: cp.Variable((n, n), symmetric=True) for b in basis}
    g2 = cp.Variable(nonneg=True)
    cons = []
    rates = sorted(set([-abs(rho_dn), abs(rho_up)]))
    for h in hs:
        A, B, Bm, C = model(law, h, **kw)
        Bu = B if channel == "w" else Bm
        P = sum(_F[b][0](h) * Ps[b] for b in basis)
        dP = sum(_F[b][1](h) * Ps[b] for b in basis)
        cons.append(P >> eps * np.eye(n))     # strict margins: the a-posteriori fine-grid check needs room
        for hd in rates:
            M11 = A.T @ P + P @ A + hd * dP + C.T @ C
            cons.append(cp.bmat([[M11, P @ Bu], [Bu.T @ P, -g2 * np.eye(1)]]) << -eps * np.eye(n + 1))
    prob = cp.Problem(cp.Minimize(g2), cons)
    for solver in ("CLARABEL", "SCS"):
        try:
            prob.solve(solver=solver)
        except Exception:
            continue
        if prob.status in ("optimal", "optimal_inaccurate") and g2.value is not None:
            break
    if g2.value is None:
        return None
    return dict(gamma_solver=float(math.sqrt(max(g2.value, 0.0))), status=prob.status,
                P={b: Ps[b].value for b in basis}, basis=basis, rates=rates)


def _stacks(law, kw, hs, Pv, basis, channel, rates):
    """Precompute, for every h of the fine grid and every rate vertex, the gamma-independent LMI blocks."""
    M11s, PBs, Pmin = [], [], np.inf
    for h in hs:
        A, Bu, C, P, dP = _blocks(law, kw, h, Pv, basis, channel)
        base = A.T @ P + P @ A + C.T @ C
        M11s.append([base + hd * dP for hd in rates])
        PBs.append(P @ Bu)
        Pmin = min(Pmin, float(np.linalg.eigvalsh((P + P.T) / 2.0).min()))
    return np.array(M11s), np.array(PBs), Pmin


def verify_certificate(law, kw, h_lo, h_hi, sol, channel="w", n_fine=4001):
    """Smallest gamma for which the solver's P(h) satisfies the LMI on a fine grid (n_fine h values x both rate
    vertices) with a Lipschitz margin between grid points (on each interval lambda_max <= the larger end value
    + L*dh/2, L = 2 x the largest slope on that and the neighbouring intervals). Returns (gamma, min eig of P)."""
    hs = np.linspace(h_lo, h_hi, n_fine)
    M11, PB, pmin = _stacks(law, kw, hs, sol["P"], sol["basis"], channel, sol["rates"])
    if pmin <= 0.0:
        return float("inf"), pmin
    N, R, n, _ = M11.shape

    def worst(gamma):
        M = np.zeros((N, R, n + 1, n + 1))
        M[:, :, :n, :n] = M11
        M[:, :, :n, n] = PB[:, None, :, 0]
        M[:, :, n, :n] = PB[:, None, :, 0]
        M[:, :, n, n] = -gamma ** 2
        lam = np.linalg.eigvalsh((M + np.swapaxes(M, -1, -2)) / 2.0)[..., -1]      # (N, R)
        d = np.abs(np.diff(lam, axis=0))                                            # (N-1, R) per interval
        dl = np.maximum(d, np.maximum(np.vstack([d[:1], d[:-1]]), np.vstack([d[1:], d[-1:]])))
        # on interval k: lambda <= max(end values) + L_k dh / 2 with L_k = 2 x the largest neighbouring slope
        bound = np.maximum(lam[:-1], lam[1:]) + dl
        return float(np.max(bound))

    lo = sol["gamma_solver"] * 0.999
    hi = sol["gamma_solver"] * 1.0005
    k = 0
    while worst(hi) > 0.0 and k < 60:
        hi *= 1.002 if k < 30 else 1.05
        k += 1
    if worst(hi) > 0.0:
        return float("inf"), pmin
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if worst(mid) <= 0.0:
            hi = mid
        else:
            lo = mid
    return float(hi), pmin


def certificate(law, kw, h_lo, h_hi, rho_dn, rho_up, channel="w", n_grid=61, n_fine=4001):
    """Solve, then verify; if the fine-grid check fails, re-solve on a denser grid with a richer P(h)."""
    tries = [(n_grid, ("1", "h", "1/h"), 3e-4), (n_grid, ("1", "h", "1/h"), 1e-3),
             (2 * n_grid - 1, ("1", "h", "1/h", "h2"), 1e-3), (4 * n_grid - 3, ("1", "h", "1/h", "h2"), 1e-3)]
    last = None
    for ng, basis, eps in tries:
        sol = solve_certificate(law, kw, h_lo, h_hi, rho_dn, rho_up, channel, ng, basis, eps)
        if sol is None:
            continue
        g, pmin = verify_certificate(law, kw, h_lo, h_hi, sol, channel, n_fine)
        last = dict(gamma=g, gamma_solver=sol["gamma_solver"], status=sol["status"], p_min=pmin, n_grid=ng,
                    basis=list(basis), margin=eps)
        if math.isfinite(g):
            return last
    return last or dict(gamma=float("inf"), gamma_solver=None, status="infeasible")


# ===================================================================================== time-domain check
def ltv_decomposed(law, ws, rate, lo, hi, tau=0.41, mode="u", T=240.0, dt=4e-3, settle=60.0, kd=None):
    """The setting of string_stability._ltv_batch (predecessor command sin(w t), h a triangle between lo and hi at
    |dh/dt| = rate, deviations around standstill), simulated THREE ways in one pass: the full loop (as before);
    the string channel alone (predecessor input, the hdot*v term removed); the manoeuvre channel alone (no
    predecessor input, driven by the m(t) = hdot*v_f(t) of the full loop). By linearity full = string + manoeuvre
    (checked: 'split_error'). Returns ||u_f|| / ||u_p|| of each, for every w."""
    wv = np.asarray(ws, float)
    per = 2.0 * (hi - lo) / rate if rate > 0 else np.inf
    kd = (KD_FROZEN if law == "frozen" else KD_SS) if kd is None else kd
    n = len(wv)
    st = {k: {v: np.zeros(n) for v in ("e", "dv", "ap", "af", "vf", "uf")} for k in ("full", "str", "man")}
    num = {k: np.zeros(n) for k in st}
    den = np.zeros(n)
    err = np.zeros(n)
    for k in range(int(T / dt)):
        t = k * dt
        if np.isfinite(per):
            ph = (t % per) / per
            h = lo + (hi - lo) * (2.0 * ph if ph < 0.5 else 2.0 * (1.0 - ph))
            hd = rate if ph < 0.5 else -rate
        else:
            h, hd = lo, 0.0
        up = np.sin(wv * t)
        m_full = hd * st["full"]["vf"]                 # the gap-change speed of the full loop at this step
        us = {}
        for key, s in st.items():
            w_in = 0.0 * up if key == "man" else up
            m = m_full if key in ("full", "man") else 0.0
            if law == "frozen":
                u = KP * s["e"] + kd * s["dv"] + KFF * s["ap"]
            else:
                ff = w_in if mode == "u" else s["ap"]
                s["uf"] += dt / h * (-s["uf"] + KP * s["e"] + kd * (s["dv"] - h * s["af"]) + ff)
                u = s["uf"]
            de = s["dv"] - h * s["af"] - m
            s["ap"] += dt / tau * (w_in - s["ap"])
            s["dv"] += (s["ap"] - s["af"]) * dt
            s["e"] += de * dt
            s["af"] += dt / tau * (u - s["af"])
            s["vf"] += s["af"] * dt
            us[key] = u
            if t > settle:
                num[key] += u * u
        err = np.maximum(err, np.abs(us["full"] - us["str"] - us["man"]))
        if t > settle:
            den += up * up
    out = {k: np.sqrt(num[k] / den) for k in num}
    out["split_error"] = err
    return out


# ===================================================================================== study
CASES = [
    # key, law, model kwargs, h range, label
    ("ss_u", "ss", dict(tau=0.41, mode="u"), (0.5, 1.2), "sscacc, commanded-a ff, identical vehicles, h 0.5-1.2 s"),
    ("ss_a", "ss", dict(tau=0.41, mode="a"), (None, 1.2), "sscacc, measured-a ff, tau 0.41 s, h floor-1.2 s"),
    ("frozen", "frozen", dict(tau=0.35), (0.5, 1.2), "frozen CACC, tau 0.35 s, h 0.5-1.2 s (CHRONO-6 law range)"),
    ("frozen_dc", "frozen", dict(tau=0.35, theta=0.1, comp=True), (0.5, 1.2),
     "frozen CACC + CHRONO-6B compensation (age 0.1 s), h 0.5-1.2 s"),
    ("frozen_dc_ccp", "frozen", dict(tau=0.35, theta=0.1, comp=True), (0.5, 0.85),
     "frozen CACC + compensation (age 0.1 s), CCP range h 0.5-0.85 s"),
]
RATES = [(0.0, 0.0), (0.01, 0.01), (0.02, 0.02), (0.05, 0.05), (0.1, 0.1), (0.2, 0.2), (0.02, 0.2)]


def study(quick=False):
    out = {"cases": [], "notes": "gamma = verified induced L2 gain bound of the string channel u_{i-1} -> u_i; "
                                 "gamma_m = bound of the manoeuvre channel m -> u_i (1/s)"}
    rates = RATES if not quick else [(0.0, 0.0), (0.01, 0.01), (0.2, 0.2)]
    for key, law, kw, (lo, hi), label in CASES:
        if lo is None:
            lo = SS.h_min_ss(kw["tau"], "a", kd=KD_SS)
        frozen_peak = max(hinf(*[model(law, h, **kw)[i] for i in (0, 1, 3)])[0] for h in np.linspace(lo, hi, 15))
        rows = []
        for rd, ru in rates:
            t0 = time.time()
            c = certificate(law, kw, lo, hi, rd, ru, "w", n_fine=1201 if quick else 4001)
            cm = certificate(law, kw, lo, hi, rd, ru, "m", n_fine=1201 if quick else 4001)
            rows.append(dict(rho_dn=rd, rho_up=ru, gamma=round(c["gamma"], 5), gamma_solver=c.get("gamma_solver"),
                             gamma_m=round(cm["gamma"], 4), status=c.get("status"), sec=round(time.time() - t0, 1)))
            print(f"  {key:14s} hdot in [-{rd}, +{ru}]: gamma_s {c['gamma']:.4f} (solver {c.get('gamma_solver')})"
                  f"  gamma_m {cm['gamma']:.3f} 1/s", flush=True)
        out["cases"].append(dict(key=key, label=label, law=law, kw=kw, h_lo=round(lo, 4), h_hi=hi,
                                 frozen_peak=round(frozen_peak, 4), rows=rows))
    # time-domain check of the old table, split into the two channels
    chk = []
    ws = (0.05, 0.1, 0.2, 0.3, 0.6, 1.0)
    for key, law, kw, lo, hi in (("ss_u", "ss", dict(tau=0.35, mode="u"), 0.5, 1.2),
                                 ("frozen", "frozen", dict(tau=0.35), 0.5, 1.2)):
        for rate in ((0.2, 0.01) if quick else (0.2, 0.05, 0.01)):
            g = ltv_decomposed(law, ws, rate, lo, hi, tau=kw["tau"], mode=kw.get("mode", "u"))
            chk.append(dict(key=key, rate=rate, w=list(ws), full=[round(float(x), 4) for x in g["full"]],
                            string=[round(float(x), 4) for x in g["str"]], manoeuvre=[round(float(x), 4) for x in g["man"]],
                            split_error=float(np.max(g["split_error"]))))
            print(f"  check {key:7s} {rate:.2f} s/s  full {np.round(g['full'], 3)}  string {np.round(g['str'], 3)}  "
                  f"manoeuvre {np.round(g['man'], 3)}", flush=True)
    out["time_domain_check"] = chk
    return out


def figure(res, outdir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11.5, 4.2))
    col = {"ss_u": "#2ca02c", "ss_a": "#17becf", "frozen": "#7f7f7f", "frozen_dc": "#1f77b4", "frozen_dc_ccp": "#9467bd"}
    for c in res["cases"]:
        sym = [r for r in c["rows"] if r["rho_dn"] == r["rho_up"]]
        ax[0].plot([r["rho_up"] for r in sym], [r["gamma"] for r in sym], "o-", color=col[c["key"]], label=c["label"])
        asy = [r for r in c["rows"] if r["rho_dn"] != r["rho_up"]]
        for r in asy:
            ax[0].plot(r["rho_up"], r["gamma"], "s", mfc="none", color=col[c["key"]], ms=9)
    ax[0].axhline(1.0, color="k", lw=0.8, ls=":")
    ax[0].set_xlabel("bound on |dh/dt| (s/s)  [open squares: closing 0.02, opening 0.2]")
    ax[0].set_ylabel("certified string-channel gain  g_s")
    ax[0].legend(fontsize=7, frameon=False, loc="center left", bbox_to_anchor=(0.0, 0.62))
    ax[0].set_title("Certified car-to-car L2 gain with a time-varying time gap", fontsize=10)
    chk = [c for c in res["time_domain_check"] if c["key"] == "ss_u"]
    for c in chk:
        ax[1].plot(c["w"], c["full"], "o-", label=f"full loop, {c['rate']} s/s")
        ax[1].plot(c["w"], c["string"], "s--", label=f"string channel, {c['rate']} s/s")
    ax[1].set_xscale("log")
    ax[1].axhline(1.0, color="k", lw=0.8, ls=":")
    ax[1].set_xlabel("disturbance frequency (rad/s)")
    ax[1].set_ylabel("measured ||u_f|| / ||u_p||")
    ax[1].set_title("sscacc (identical vehicles): the old 'gain > 1' is the manoeuvre channel", fontsize=10)
    ax[1].legend(fontsize=7, frameon=False)
    os.makedirs(outdir, exist_ok=True)
    p = os.path.join(outdir, "F7_time_varying_certificate.png")
    fig.savefig(p, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return p


def main():
    import argparse
    warnings.filterwarnings("ignore", message="Solution may be inaccurate")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    t0 = time.time()
    res = study(a.quick)
    res["date"] = time.strftime("%Y-%m-%d %H:%M")
    json.dump(res, open(os.path.join(HERE, "string_stability_ltv.json"), "w"), indent=1)
    p = figure(res, os.path.join(HERE, "string_stability_figs"))
    print(f"[string_stability_ltv] done in {time.time() - t0:.0f} s -> string_stability_ltv.json, {os.path.relpath(p, HERE)}")


if __name__ == "__main__":
    main()
