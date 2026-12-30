# -*- coding: utf-8 -*-
"""
train_ccp.py  --  train the continuous comms-state time-gap policy (CCP, item 4) in the fast twin (ccp_twin.py).

Policy:   h* = 0.5 + A * sigmoid(b + w . f~)        f~ = normalised [age_mean, age_peak, age_std, arrival_gap]
          A = 0.7 * sigmoid(.) (learned span: a smooth step from 0.5 s on a good link up to 0.5 + A)
          w = softplus(.) >= 0 (monotone: a worse link never gives a smaller gap);
          gap opens at <= 0.2 s/s (the CHRONO-6 limit), closes at <= rate_dn (learned, 0.02..0.2 s/s).
Search:   CMA-ES (Hansen & Ostermeier 2001; compact implementation below - no extra package), population 10,
          FRESH random episodes every generation (domain randomisation: links, loss bursts, jitter, blackouts,
          leader dips + hard brakes, plant lag 0.30-0.45 s), common random numbers inside a generation.
Cost:     ccp_twin.parity_cost: tracking + capacity (mean h) + comfort + SAFETY PARITY with the reference link
          (each episode is also driven over the CHRONO-7 'baseline' link at h = 0.5; the policy pays for any TIT,
          min-gap or string-gain loss against that run) + collision.
Resumable: state in results/ccp_train_ckpt.json; run again to continue (each call stops after --minutes).
Output:   ccp_policy.json (the CMA-ES mean = the policy; not the luckiest sample) + results/ccp_train_log.csv.

    python train_ccp.py --minutes 9            # repeat until it prints 'done'
    python train_ccp.py --kind mlp --tag mlp   # optional: 6-unit MLP variant (ccp_policy_mlp.json)
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import time

import numpy as np

import ccp_twin as T

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")


# ----------------------------------------------------------------------------- compact CMA-ES
class CMAES:
    """(mu/mu_w, lambda)-CMA-ES with rank-one + rank-mu update and cumulative step-size adaptation
    (Hansen, 'The CMA Evolution Strategy: A Tutorial', default parameters)."""

    def __init__(self, x0, sigma0, lam=None, seed=0):
        n = len(x0)
        self.n = n
        self.lam = lam or 4 + int(3 * math.log(n))
        self.mu = self.lam // 2
        w = math.log(self.mu + 0.5) - np.log(np.arange(1, self.mu + 1))
        self.w = w / w.sum()
        self.mueff = 1.0 / np.sum(self.w ** 2)
        self.cc = (4 + self.mueff / n) / (n + 4 + 2 * self.mueff / n)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.c1 = 2 / ((n + 1.3) ** 2 + self.mueff)
        self.cmu = min(1 - self.c1, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.damps = 1 + 2 * max(0.0, math.sqrt((self.mueff - 1) / (n + 1)) - 1) + self.cs
        self.chiN = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.m = np.asarray(x0, float).copy()
        self.sigma = float(sigma0)
        self.C = np.eye(n)
        self.pc = np.zeros(n)
        self.ps = np.zeros(n)
        self.gen = 0
        self.rng = np.random.default_rng(seed)

    def ask(self):
        self.C = (self.C + self.C.T) / 2
        d, B = np.linalg.eigh(self.C)
        d = np.sqrt(np.maximum(d, 1e-20))
        self._B, self._D = B, d
        self._z = self.rng.standard_normal((self.lam, self.n))
        self._y = self._z @ (B * d).T                    # y = B D z
        return self.m + self.sigma * self._y

    def tell(self, f):
        idx = np.argsort(f)[: self.mu]
        y_w = self.w @ self._y[idx]
        self.m = self.m + self.sigma * y_w
        B, d = self._B, self._D
        invsqrtC_y = B @ ((B.T @ y_w) / d)
        self.ps = (1 - self.cs) * self.ps + math.sqrt(self.cs * (2 - self.cs) * self.mueff) * invsqrtC_y
        hsig = (np.linalg.norm(self.ps) / math.sqrt(1 - (1 - self.cs) ** (2 * (self.gen + 1))) / self.chiN
                < 1.4 + 2 / (self.n + 1))
        self.pc = (1 - self.cc) * self.pc + hsig * math.sqrt(self.cc * (2 - self.cc) * self.mueff) * y_w
        Y = self._y[idx]
        self.C = ((1 - self.c1 - self.cmu) * self.C + self.c1 * (np.outer(self.pc, self.pc)
                  + (1 - hsig) * self.cc * (2 - self.cc) * self.C) + self.cmu * (Y.T * self.w) @ Y)
        self.sigma *= math.exp((self.cs / self.damps) * (np.linalg.norm(self.ps) / self.chiN - 1))
        self.gen += 1

    def state(self):
        return dict(m=self.m.tolist(), sigma=self.sigma, C=self.C.tolist(), pc=self.pc.tolist(),
                    ps=self.ps.tolist(), gen=self.gen, lam=self.lam, rng=self.rng.bit_generator.state)

    @classmethod
    def from_state(cls, st):
        o = cls(st["m"], st["sigma"], st["lam"])
        o.C, o.pc, o.ps = np.array(st["C"]), np.array(st["pc"]), np.array(st["ps"])
        o.gen = st["gen"]
        o.rng.bit_generator.state = st["rng"]
        return o


# ----------------------------------------------------------------------------- objective
def evaluate(thetas, seeds, kind, hidden, noise_seed, extra=()):
    """Mean parity cost of every theta (and of the extra fixed policies) on the episodes `seeds`."""
    E = T.make_episodes(seeds, "train")
    pols = [T.CCP(th, kind, hidden) for th in thetas] + list(extra)
    res = T.simulate(T.with_reference(E, len(pols)), T.MultiPolicy([T.FixedH(T.H0)] + pols, E.B), seed=noise_seed)
    ref = T.split(res, E.B, 0)
    out = []
    for j in range(len(pols)):
        m = T.split(res, E.B, j + 1)
        J = T.parity_cost(m, ref)
        x = T.parity_terms(m, ref)
        out.append(dict(J=float(J.mean()), rms=float(m["rms_own"].mean()), h=float(m["h_mean"].mean()),
                        tit_x=float(x["tit_x"].mean()), gap_x=float(x["gap_x"].mean()), l2_x=float(x["l2_x"].mean()),
                        coll=int(m["collision"].sum()), jerk=float(m["rms_jerk"].mean())))
    return out


def policy_doc(theta, kind, hidden, meta):
    pol = T.CCP(theta, kind, hidden)
    return dict(
        name="CCP - continuous comms-state time-gap policy (item 4)",
        kind=kind, hidden=hidden if kind == "mlp" else 0, theta=[float(v) for v in theta],
        features=list(T.FEATURES), norm_mu=T.NORM_MU.tolist(), norm_sd=T.NORM_SD.tolist(),
        h0=T.H0, hmax=T.HMAX, span=float(pol.span), rate_up=T.HDOT_MAX, rate_dn=float(pol.rate_dn),
        feature_tau_s=T.IA_TAU, peak_window_s=T.PEAK_WIN,
        formula="h* = h0 + span*sigmoid(z); z = theta[0] + sum_i softplus(theta[1+i])*clip((f_i-mu_i)/sd_i,-4,4); "
                "span = (hmax-h0)*sigmoid(theta[-2]); rate_dn = 0.02 + 0.18*sigmoid(theta[-1])"
                if kind == "linear" else "h* = h0 + span*sigmoid(softplus(w2).tanh(softplus(W1) f~ + b1) + b2)",
        weights_normalised=(dict(zip(["bias"] + list(T.FEATURES), [float(pol.linear_weights()[0])]
                                     + [float(v) for v in pol.linear_weights()[1]])) if kind == "linear" else None),
        rate_limit="h follows h* at <= rate_up (opening) / rate_dn (closing) s/s",
        trained=meta)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--minutes", type=float, default=9.0, help="stop this call after N minutes (resumable)")
    ap.add_argument("--gens", type=int, default=60, help="total CMA-ES generations")
    ap.add_argument("--eps", type=int, default=128, help="fresh training episodes per generation")
    ap.add_argument("--lam", type=int, default=10, help="population size")
    ap.add_argument("--kind", default="linear", choices=["linear", "mlp"])
    ap.add_argument("--hidden", type=int, default=6)
    ap.add_argument("--tag", default="", help="suffix of the checkpoint / policy files")
    ap.add_argument("--fresh", action="store_true", help="ignore an existing checkpoint")
    a = ap.parse_args()
    os.makedirs(RES, exist_ok=True)
    sfx = f"_{a.tag}" if a.tag else ""
    ckpt = os.path.join(RES, f"ccp_train_ckpt{sfx}.json")
    logp = os.path.join(RES, f"ccp_train_log{sfx}.csv")
    outp = os.path.join(HERE, f"ccp_policy{sfx}.json")
    n = T.CCP.n_params(a.kind, a.hidden)
    if os.path.exists(ckpt) and not a.fresh:
        st = json.load(open(ckpt))
        es = CMAES.from_state(st["cma"])
        print(f"[train_ccp] resuming at generation {es.gen} (sigma {es.sigma:.3f})")
    else:
        x0 = np.zeros(n)
        if a.kind == "linear":
            x0[0] = -2.0                     # start near h = 0.58 everywhere with small positive feature weights
            x0[1:5] = -2.0                   # softplus(-2) = 0.13; span A = 0.35 (x0[5] = 0)
        else:
            x0 = np.random.default_rng(1).normal(0.0, 0.3, n)
            x0[-3] = -2.0
            x0[-2:] = 0.0
        es = CMAES(x0, 1.0, a.lam, seed=2026)
        if os.path.exists(logp):
            os.replace(logp, logp + ".old")
        print(f"[train_ccp] new run: {n} parameters, population {es.lam}, {a.eps} episodes per generation")
    t_end = time.time() + 60.0 * a.minutes
    new_log = not os.path.exists(logp)
    with open(logp, "a", newline="") as fh:
        wr = csv.writer(fh)
        if new_log:
            wr.writerow(["gen", "sigma", "J_best", "J_median", "J_mean_policy", "h_mean_policy", "rms_mean_policy",
                         "tit_x", "gap_x", "l2_x", "coll", "rate_dn", "theta_mean", "sec"])
        while es.gen < a.gens and time.time() < t_end:
            t0 = time.time()
            X = es.ask()
            seeds = range(100_000 + es.gen * a.eps, 100_000 + (es.gen + 1) * a.eps)
            # the current mean is evaluated on the same episodes (progress of the POLICY, not the best sample)
            res = evaluate(list(X) + [es.m.copy()], seeds, a.kind, a.hidden, noise_seed=es.gen)
            f = np.array([r["J"] for r in res[:-1]])
            pm = res[-1]
            es.tell(f)
            pol_m = T.CCP(es.m, a.kind, a.hidden)
            wr.writerow([es.gen, f"{es.sigma:.4f}", f"{f.min():.4f}", f"{np.median(f):.4f}", f"{pm['J']:.4f}",
                         f"{pm['h']:.3f}", f"{pm['rms']:.3f}", f"{pm['tit_x']:.4f}", f"{pm['gap_x']:.3f}",
                         f"{pm['l2_x']:.4f}", pm["coll"], f"{pol_m.rate_dn:.3f}",
                         " ".join(f"{v:.3f}" for v in es.m), f"{time.time() - t0:.1f}"])
            fh.flush()
            print(f"gen {es.gen:3d}  sigma {es.sigma:.3f}  J best {f.min():.3f} median {np.median(f):.3f} | "
                  f"policy J {pm['J']:.3f} h {pm['h']:.2f} rms {pm['rms']:.2f} titX {pm['tit_x']:.3f} "
                  f"gapX {pm['gap_x']:.2f} coll {pm['coll']}  ({time.time() - t0:.0f} s)", flush=True)
            json.dump(dict(cma=es.state(), kind=a.kind, hidden=a.hidden, eps=a.eps), open(ckpt, "w"))
    meta = dict(generations=es.gen, population=es.lam, episodes_per_generation=a.eps,
                episodes_total=es.gen * a.eps, final_sigma=es.sigma, cost="ccp_twin.parity_cost",
                weights=T.PARITY_W, reference_link=dict(delay_s=T.REF_LINK[0], loss=T.REF_LINK[1], rate_hz=T.REF_LINK[2]),
                plant=dict(ou_sigma=T.PLANT_SIGMA, ou_tau=T.PLANT_TAU, lag_tau="U(0.30, 0.45) s"),
                date=time.strftime("%Y-%m-%d %H:%M"))
    json.dump(policy_doc(es.m, a.kind, a.hidden, meta), open(outp, "w"), indent=2)
    print(f"[train_ccp] wrote {os.path.basename(outp)} (generation {es.gen})")
    print("done" if es.gen >= a.gens else f"paused at generation {es.gen}/{a.gens} - run again to continue")


if __name__ == "__main__":
    main()
