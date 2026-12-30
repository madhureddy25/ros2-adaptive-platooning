# -*- coding: utf-8 -*-
"""
ccp_twin.py  --  fast, vectorised longitudinal twin of the Phase-1 platoon (3 HMMWVs) for TRAINING and
EVALUATING time-gap policies (item 4: a continuous comms-state policy instead of the coarse 3-band RL).

Why a twin: the 3-band policy was trained inside Chrono (train_marl.py, ~13.5 h for 5 conditions) - far too
slow for learning a continuous policy. This twin runs hundreds of episodes in parallel (numpy) in seconds.
It mirrors the Chrono harnesses (chrono_multistrategy.run_new / chrono_six_adaptive) where it matters for the
time-gap decision:
  * the FROZEN CACC law (src/cacc_controller.py: kp 0.4, kd 0.7, k_ff 1.0 on the leader's acceleration,
    clamp -4..+3 m/s^2) with the CHRONO-6B delay compensation (x + v*age + a*age^2/2, v + a*age);
  * the same V2V semantics: each vehicle broadcasts (x, v, a) at the publish rate; 'frozen' channel = the
    frozen V2VNetwork (newest message older than the delay is delivered with prob 1-p at every receive call,
    otherwise the last one is kept); 'packet' channel = per-packet loss (Gilbert-Elliott bursts), per-packet
    jitter (newest generated packet kept, like jitter_channel.py) and blackouts (nobody transmits);
  * the CHRONO-6 adaptive time-gap law (EMA info-age tau 1 s, KGAIN 7, peak override 0.25 s -> 1.2 s,
    rate limit 0.2 s/s) and the 3-band policy exactly as strategies_ext.MARLPolicyController implements it
    (band of the INSTANTANEOUS age, no rate limit, "honour a larger commanded gap" = the law's h);
  * the deterministic ACC fallback on the range sensor (V2V dark > 0.5 s, back after 0.5 s below 0.25 s,
    0.5 s blend; ACC law kp 0.45, kd 0.9 on h = max(0.9, h));
  * the vehicle as IDENTIFIED from the Chrono logs (see PLANT below): power-limited acceleration
    (a_max = p/v, ~0.9 m/s^2 at 20 m/s), a brake map that gives ~1.6x the commanded deceleration, a fast
    actuator lag; training randomises lag, brake gain and power so a policy does not over-fit one plant.
What it does NOT model: tyres, gear shifts (the launch is approximate), lateral motion.
The Chrono runs remain the result; the twin is the training ground (fidelity check: ccp_eval.py --fidelity).

Library use:  eps = make_episodes(...); res = simulate(eps, policy) -> dict of per-episode metrics.
"""
from __future__ import annotations

import math
import random

import numpy as np

DT = 0.01                                     # control + dynamics step of the twin (s)
D0, LV = 4.0, 4.6                             # standstill gap, vehicle length (STANDSTILL_DIST, VEHICLE_LENGTH)
KP, KD, KFF, A_LO, A_HI = 0.4, 0.7, 1.0, -4.0, 3.0         # frozen CACC
KP_V, CRUISE = 1.0, 20.0                       # leader speed loop (Phase-1 scenarios)
H0, HMAX, S0, KGAIN = 0.5, 1.2, 0.10, 7.0      # CHRONO-6 adaptive law (same constants)
PEAK_THRESH, HDOT_MAX, IA_TAU, PEAK_WIN = 0.25, 0.20, 1.0, 1.0
FB_ON, FB_OFF, FB_HOLD, FB_BLEND, ACC_H0 = 0.50, 0.25, 0.50, 0.50, 0.90
ACC_KP, ACC_KD, ACC_LO, ACC_HI = 0.45, 0.9, -4.0, 2.5
SENS_EVERY, SENS_NOISE = 7, 0.04              # ~15 Hz range sensor, 4 cm noise
# ---- upgrade options (upgrade_lab.py; all OFF by default = the current project behaviour). The thresholds are those
#      of fallback2.py (the '+acc2' modes in Chrono), imported so that the twin and Chrono cannot drift apart. ----
import fallback2 as _F2                        # noqa: E402  (pure python)
FB_OFF_FRESH = _F2.FB_OFF                      # fb_release="fresh": hand back once the age stays < 0.40 s (not 0.25 s)
XC_GAP, XC_REL, XC_VEL, XC_T, XC_CLEAR = _F2.XC_GAP, _F2.XC_REL, _F2.XC_VEL, _F2.XC_T, _F2.XC_CLEAR
G_MARGIN, G_GAP, G_MIN_NEED = _F2.G_MARGIN, _F2.G_GAP, _F2.G_MIN_NEED
FB_HARD = _F2.FB_HARD                           # fb_trigger="confirm": switch at once only above this age ...
FB_CLOSE = _F2.FB_CLOSE                         # ... or above FB_ON when the range sensor shows closing > 0.5 m/s
BIAS_TAU = _F2.BIAS_TAU                         # pos_corr (R2): the position bias follows slow drift with this tau
HIST = 1200                                   # message history ring (steps) = 12 s
TTC_STAR = 4.0                                # threshold of the time-integrated TTC (Minderhoud & Bovy 2001)
MARL_TABLE = {"good": 0.5, "degraded": 0.8, "poor": 0.8}    # marl_policy.json (trained, multi-condition)
MARL_HEUR = {"good": 0.5, "degraded": 0.8, "poor": 1.2}     # strategies_ext.HEURISTIC_POLICY
FEATURES = ("age_mean", "age_peak", "age_std", "arrival_gap")


# ============================================================================== plant (identified from Chrono)
# The Chrono HMMWV as driven by the project's low-level map (accel_to_driver / a2d), identified from the logged
# commanded vs measured accelerations of all three vehicles (chrono6_{fixed,adaptive,adaptive_dc}_100ms_10hz_5pct
# .csv, seed 42, t > 22 s; residual 0.195 m/s^2 against 0.95 m/s^2 signal; ccp_eval.py --identify):
#   command u >= 0 : a* = a_max(v) * tanh(u / a_max(v)),  a_max(v) = min(3.0, p_spec / v)   (power-limited)
#   -0.3 < u < 0   : a* = coast * u                       (throttle eased, A_COAST region of a2d)
#   u <= -0.3      : a* = g_brk * u                       (the brake map gives ~1.6x the commanded deceleration)
#   a follows a* with a first-order lag tau.
PLANT = dict(tau=0.05, g_brk=1.60, p_spec=18.0, a_lo_max=3.0, coast=1.2, a_coast=0.30)


def plant_target(u, v, gbrk, pspec):
    am = np.minimum(PLANT["a_lo_max"], pspec / np.maximum(v, 1.0))
    return np.where(u >= 0.0, am * np.tanh(u / am),
                    np.where(u > -PLANT["a_coast"], PLANT["coast"] * u, gbrk * u))


# ============================================================================== episodes
class Episodes:
    """B episodes on a common time grid. All arrays are numpy; see make_episodes()."""

    def __init__(self, B, K):
        self.B, self.K = B, K
        self.t = np.arange(K) * DT
        self.vtgt = np.zeros((B, K))            # leader target speed
        self.gen = np.full((B, 2, K), -1, np.int32)   # held-message generation step: sender 0 (leader), 1 (F1)
        self.tau = np.full((B, 3), PLANT["tau"])         # actuator lag of each vehicle (s)
        self.gbrk = np.full((B, 3), PLANT["g_brk"])      # brake gain: real deceleration / commanded
        self.pspec = np.full((B, 3), PLANT["p_spec"])    # specific traction power (m^2/s^3): a_max = p/v
        self.x0 = np.zeros((B, 3))              # initial positions; with eq_start the followers start at the
        self.eq_start = False                   # equilibrium gap of the policy's initial h (+ the x0 offsets)
        self.v0 = np.zeros((B, 3))
        self.t_eval0 = 5.0                      # metrics from here (after the launch / warm-up)
        self.t_dist0 = np.full(B, 10.0)         # first disturbance onset (string-stability window)
        self.fallback = True                    # deterministic ACC fallback in the loop (default for all episodes)
        self.fb_ep = np.ones(B, bool)           # per-episode: fallback present (training mixes both)
        self.meta = [dict() for _ in range(B)]
        self.feats = None                       # (B, 2, K, 4) comms features of F1's and F2's predecessor
        self.n_tile = 1                         # tile(E0, n): blocks of the same B/n base episodes
        self.xbias = None                       # (B, 2, K) position error in the broadcast of sender 0/1 (fault tests)
        self.ou = None                          # (B/n, K, 3) unit OU plant disturbance of every base episode
        self.sz = None                          # (B/n, K//SENS_EVERY+1, 2, 2) unit range-sensor noise (gap, rate)


def _held_frozen(K, every, delay, loss, rng, black=()):
    """Frozen V2VNetwork semantics on the DT grid: newest message with age >= delay, delivered with prob
    1-loss at every step (else the previously delivered one stays)."""
    bs = np.arange(0, K, every)
    if black:
        tt = bs * DT
        keep = np.ones(len(bs), bool)
        for (b0, bd) in black:
            keep &= ~((tt >= b0) & (tt < b0 + bd))
        bs = bs[keep]
    if len(bs) == 0:
        return np.full(K, -1, np.int32)
    ds = int(math.ceil(delay / DT - 1e-9))
    k = np.arange(K)
    idx = np.searchsorted(bs, k - ds, side="right") - 1
    e = np.where(idx >= 0, bs[np.clip(idx, 0, None)], -1)
    keep = rng.random(K) >= loss
    return np.maximum.accumulate(np.where(keep, e, -1)).astype(np.int32)


def _held_packet(K, segs, rng, black=()):
    """Per-packet channel. segs = [(t_start, rate, delay, loss, burst, jitter), ...] (time-varying link).
    Loss is a Gilbert-Elliott chain (mean loss `loss`, mean burst length `burst` packets); delay of each
    packet = delay + jitter*U(-0.5, 0.5); the receiver keeps the NEWEST generated packet that has arrived."""
    gen_steps, delays, losses = [], [], []
    starts = [s[0] for s in segs] + [K * DT]
    for j, (t0, rate, delay, loss, burst, jit) in enumerate(segs):
        every = max(1, int(round(1.0 / (rate * DT))))
        k0 = int(math.ceil(t0 / DT))
        k1 = int(math.ceil(starts[j + 1] / DT))
        # align the schedule of this segment to its own publish grid
        bs = np.arange(k0 + ((-k0) % every), k1, every)
        if len(bs) == 0:
            continue
        n = len(bs)
        # Gilbert-Elliott: P(bad->good) = 1/burst, P(good->bad) chosen so that the stationary loss = loss
        p_bg = 1.0 / max(1.0, burst)
        p_gb = min(1.0, loss * p_bg / max(1e-9, 1.0 - loss)) if loss > 0 else 0.0
        st = np.empty(n, bool)
        bad = rng.random() < loss
        u = rng.random(n)
        for i in range(n):
            st[i] = bad
            bad = (u[i] >= p_bg) if bad else (u[i] < p_gb)
        gen_steps.append(bs)
        d = delay + jit * (rng.random(n) - 0.5)
        delays.append(np.maximum(0.0, d))
        losses.append(st)
    if not gen_steps:
        return np.full(K, -1, np.int32)
    g = np.concatenate(gen_steps)
    d = np.concatenate(delays)
    lost = np.concatenate(losses)
    if black:
        tt = g * DT
        for (b0, bd) in black:
            lost |= (tt >= b0) & (tt < b0 + bd)       # nobody transmits in a blackout
    arr = g + np.ceil(d / DT - 1e-9).astype(np.int64)
    ok = (~lost) & (arr < K)
    best = np.full(K, -1, np.int64)
    np.maximum.at(best, arr[ok], g[ok])
    return np.maximum.accumulate(best).astype(np.int32)


def _cos_dips(t, dips):
    v = np.zeros_like(t)
    for (ds, du, dp) in dips:
        m = (t >= ds) & (t < ds + du)
        v[m] -= 0.5 * dp * (1.0 - np.cos(2.0 * np.pi * (t[m] - ds) / du))
    return v


def features_from_gen(gen, warm=False):
    """Comms-state features the receiver can compute from its own held messages, for every step.
    gen: (N, K) generation steps. Returns (N, K, 4) float32:
      age_mean    EMA (tau 1 s) of the information age              (the CHRONO-6 law's input)
      age_peak    max of the information age over the last 1 s      (the CHRONO-6 override input)
      age_std     sqrt of the EMA (tau 1 s) of (age - age_mean)^2   (jitter / burstiness)
      arrival_gap EMA (tau 1 s, per arrival) of the time between two fresh messages (rate + loss)
    The SAME update rules run online in strategies_ext.CCPPolicyController (exact exponential EMAs, so the
    result does not depend on the step size).
    warm=True starts the filters in the link's steady state (statistics of the first 2 s), as if the platoon had
    been driving on this link before t = 0 (training / stress episodes that start at cruise); warm=False starts
    them at zero like a Chrono run that launches from standstill."""
    N, K = gen.shape
    kk = np.arange(K)[None, :]
    age = np.where(gen >= 0, (kk - gen) * DT, 0.0).astype(np.float64)   # as Chrono: age 0 until the first message
    a = 1.0 - math.exp(-DT / IA_TAU)
    m = np.zeros(N)
    v = np.zeros(N)
    ia = np.full(N, 0.1)
    last_arr = np.zeros(N)
    if warm:
        K2 = min(K, int(round(2.0 / DT)))
        k_first = np.argmax(gen[:, :K2] >= 0, axis=1)
        valid = (gen[:, :K2] >= 0)
        aw = np.where(valid, age[:, :K2], np.nan)
        m = np.nan_to_num(np.nanmean(aw, axis=1), nan=0.0)
        v = np.nan_to_num(np.nanvar(aw, axis=1), nan=0.0)
        g2 = gen[:, :K2]
        n_arr = np.array([len(np.unique(r[r >= 0])) for r in g2])
        ia = np.where(n_arr > 1, (K2 - k_first) * DT / np.maximum(1, n_arr - 1), 0.1)
        age[:, :K2] = np.where(valid, age[:, :K2], m[:, None])     # before the first arrival: the steady state
    prev = gen[:, 0].copy()
    M = np.empty((N, K))
    S = np.empty((N, K))
    I = np.empty((N, K))
    for k in range(K):
        x = age[:, k]
        m += a * (x - m)
        v += a * ((x - m) ** 2 - v)
        g = gen[:, k]
        arr = (g != prev) & (g >= 0)
        if arr.any():
            gap = k * DT - last_arr[arr]
            w = 1.0 - np.exp(-gap / IA_TAU)
            ia[arr] += w * (gap - ia[arr])
            last_arr[arr] = k * DT
        prev = g
        M[:, k] = m
        S[:, k] = np.sqrt(np.maximum(v, 0.0))
        I[:, k] = np.maximum(ia, k * DT - last_arr)     # a silent link counts as a growing arrival gap
    # 1-s running max by doubling (window W steps)
    W = int(round(PEAK_WIN / DT))
    P = age.copy()
    span, acc = 1, age.copy()
    out = np.full_like(age, -1e9)
    rem, off = W, 0
    pw = []
    while span <= W:
        pw.append((span, acc.copy()))
        nxt = acc.copy()
        nxt[:, span:] = np.maximum(acc[:, span:], acc[:, :-span])
        acc = nxt
        span *= 2
    for span_i, arr_i in reversed(pw):
        if rem >= span_i:
            sh = off
            if sh == 0:
                out = np.maximum(out, arr_i)
            else:
                tmp = np.full_like(arr_i, -1e9)
                tmp[:, sh:] = arr_i[:, :-sh]
                out = np.maximum(out, tmp)
            off += span_i
            rem -= span_i
    P = np.maximum(out, age)
    return np.stack([M, P, S, I], axis=-1).astype(np.float32)


def make_episodes(seeds, profile="train", cond=None, fallback=True, T=None, tau=None):
    """profile 'train'  : start at cruise, random dips + hard brakes, random (time-varying) links, blackouts.
       profile 'chrono' : the per-seed scenario of chrono_multistrategy.run_new (launch 1-19 s, 2-4 dips from
                          24 s, spawn jitter, 64 s) with the FROZEN channel of `cond` = (delay, loss, rate).
       profile 'stress' : chrono-like cruise + a V2V blackout with a hard leader brake inside it (cond adds
                          'blackout' (t0, dur), 'brake_offset', 'brake_depth') on the packet channel.
       profile 'link'   : cruise + dips on a packet channel given by cond['segs'] (jitter / bursts / variation).
    `cond` (dict) overrides the random link of the profile. Returns an Episodes object with features."""
    seeds = list(seeds)
    B = len(seeds)
    T = T or (64.0 if profile == "chrono" else 50.0)
    K = int(round(T / DT))
    E = Episodes(B, K)
    E.fallback = fallback
    E.fb_ep[:] = fallback
    t = E.t
    for b, sd in enumerate(seeds):
        rng = np.random.default_rng(10_000_019 * (1 + sd) + {"train": 1, "chrono": 2, "stress": 3, "link": 4}[profile])
        meta = {"seed": sd, "profile": profile}
        if profile == "chrono":
            r = random.Random(20250915 + 1000 * sd)         # identical formula to run_new / run_scenario
            dips = [(r.uniform(24.0, 54.0), r.uniform(4.0, 9.0), r.uniform(3.0, 7.0)) for _ in range(r.randint(2, 4))]
            jit = [0.0, r.uniform(-1.5, 1.5), r.uniform(-1.5, 1.5)]
            v = np.where(t < 19.0, np.maximum(0.0, CRUISE * (t - 1.0) / 18.0), CRUISE + _cos_dips(t, dips))
            E.vtgt[b] = np.maximum(0.0, v)
            G = D0 + LV
            E.x0[b] = [0.0, -G + jit[1], -2 * G + jit[2]]
            E.v0[b] = 0.0
            E.t_eval0 = 20.0
            E.t_dist0[b] = min(d[0] for d in dips)
            delay, loss, rate = cond if cond is not None else (0.1, 0.05, 10.0)
            every = max(1, int(round(1.0 / (rate * DT))))
            for s in (0, 1):
                E.gen[b, s] = _held_frozen(K, every, delay, loss, rng)
            meta.update(delay=delay, loss=loss, rate=rate, dips=dips)
        else:
            v_c = rng.uniform(15.0, 25.0) if profile == "train" else CRUISE
            dips = [(rng.uniform(10.0, T - 10.0), rng.uniform(3.0, 9.0), rng.uniform(2.0, 7.0))
                    for _ in range(rng.integers(2, 5))]
            brakes = []
            if profile == "train":
                for _ in range(rng.integers(0, 3)):
                    brakes.append((rng.uniform(10.0, T - 8.0), rng.uniform(2.0, 4.0), rng.uniform(4.0, min(10.0, v_c - 2.0))))
            black = []
            famB = profile == "train" and cond is None and rng.random() < 0.5
            if profile == "stress":
                b0, bd = cond.get("blackout", (20.0, 3.0))
                black = [(b0, bd)]
                brakes = [(b0 + cond.get("brake_offset", 0.5), 4.0, cond.get("brake_depth", 8.0))]
                dips = [d for d in dips if not (b0 - 6.0 < d[0] < b0 + bd + 6.0)]
            elif famB:
                for _ in range(rng.poisson(0.5)):
                    black.append((rng.uniform(10.0, T - 8.0), float(np.clip(rng.exponential(1.5), 0.3, 6.0))))
            vv = v_c + _cos_dips(t, dips + brakes)
            E.vtgt[b] = np.maximum(0.0, vv)
            jit = rng.uniform(-1.0, 1.0, 3)
            E.x0[b] = [0.0, jit[1], jit[1] + jit[2]]          # offsets from the equilibrium of the initial h
            E.eq_start = True
            E.v0[b] = v_c
            E.t_eval0 = 8.0
            ons = [d[0] for d in dips + brakes] + [bb[0] for bb in black]
            E.t_dist0[b] = min(ons) if ons else 10.0
            if profile == "train" and cond is None:
                # two families (50/50): (A) the Chrono condition matrices - FROZEN channel, no fallback
                # (chrono_multistrategy / montecarlo_strategies, where the 3-band RL runs); (B) per-packet links
                # with bursts, jitter, time variation and blackouts, ACC fallback present ('+acc' modes, Phase 2).
                E.fb_ep[b] = famB and fallback
                nseg = int(rng.integers(1, 4)) if famB else 1
                cuts = sorted(rng.uniform(5.0, T - 5.0, nseg - 1))
                segs = []
                for j, ts in enumerate([0.0] + list(cuts)):
                    rate = float(rng.choice([10.0, 20.0, 50.0, 100.0, 500.0], p=[0.35, 0.25, 0.2, 0.1, 0.1]))
                    delay = float(rng.uniform(0.02, 0.25))
                    if famB:
                        loss = float(rng.uniform(0.0, 0.20)) if rng.random() < 0.6 else float(rng.uniform(0.0, 0.05))
                        burst = float(rng.uniform(1.0, 4.0))
                        jit_s = float(rng.uniform(0.0, 0.12)) if rng.random() < 0.5 else 0.0
                    else:
                        loss, burst, jit_s = float(rng.uniform(0.0, 0.10)), 1.0, 0.0
                    segs.append((ts, rate, delay, loss, burst, jit_s))
                frozen = not famB
            else:
                segs = (cond or {}).get("segs", [(0.0, 10.0, 0.1, 0.05, 1.0, 0.0)])
                frozen = bool((cond or {}).get("frozen", False))
            for s in (0, 1):
                if frozen:
                    r0 = segs[0]
                    every = max(1, int(round(1.0 / (r0[1] * DT))))
                    E.gen[b, s] = _held_frozen(K, every, r0[2], max(r0[3], 0.0), rng, black)
                else:
                    E.gen[b, s] = _held_packet(K, segs, rng, black)
            meta.update(segs=segs, frozen=frozen, black=black, brakes=brakes, dips=dips, v_c=v_c, fb=bool(E.fb_ep[b]))
        if tau is not None:
            E.tau[b] = tau
        elif profile == "train":                       # domain randomisation around the identified plant
            E.tau[b] = rng.uniform(0.03, 0.15, 3)
            E.gbrk[b] = rng.uniform(1.40, 1.80, 3)
            E.pspec[b] = rng.uniform(15.0, 21.0, 3)
        E.meta[b] = meta
    F = features_from_gen(E.gen.reshape(B * 2, K), warm=(profile != "chrono"))
    E.feats = F.reshape(B, 2, K, 4)
    _attach_noise(E, seeds, profile)
    return E


def _attach_noise(E, seeds, profile):
    """Plant disturbance (unit-variance OU, tau PLANT_TAU, stationary start) and range-sensor noise of every
    episode, drawn from the episode's own seed: an episode is the same wherever it sits in a batch."""
    B, K = E.B, E.K
    code = {"train": 1, "chrono": 2, "stress": 3, "link": 4}[profile]
    Z = np.empty((B, K, 3), np.float32)
    E.sz = np.empty((B, K // SENS_EVERY + 1, 2, 2), np.float32)
    for b, sd in enumerate(seeds):
        r = np.random.default_rng([int(sd) & 0x7FFFFFFF, 99, code])
        Z[b] = r.standard_normal((K, 3))
        E.sz[b] = r.standard_normal((K // SENS_EVERY + 1, 2, 2))
    a = math.exp(-DT / PLANT_TAU)
    s_ = math.sqrt(1.0 - a * a)
    d = Z[:, 0, :].astype(np.float64)                 # stationary start
    for k in range(K):
        if k:
            d = a * d + s_ * Z[:, k, :]
        Z[:, k, :] = d
    E.ou = Z


# ============================================================================== policies
class Policy:
    """A time-gap policy: target(E, age) -> h target (B, 2, K); h follows the target at most rate_up (s/s) when
    rising and rate_dn when falling (rate_limited=False: h = target at once); honour (3-band rule)."""
    name = "policy"
    rate_limited = True
    honour = False
    hmax_pol = HMAX
    rate_up = HDOT_MAX
    rate_dn = HDOT_MAX

    def target(self, E, age):
        raise NotImplementedError


class FixedH(Policy):
    def __init__(self, h=H0):
        self.h = h
        self.name = f"fixed {h:.2f} s".replace("0 s", " s") if round(h, 1) != h else f"fixed {h:.1f} s"

    def target(self, E, age):
        return np.full(age.shape, self.h)


class Chrono6Law(Policy):
    name = "CHRONO-6 law"

    def target(self, E, age):
        m = E.feats[..., 0].astype(np.float64)
        p = E.feats[..., 1].astype(np.float64)
        h = np.clip(H0 + KGAIN * (m - S0), H0, HMAX)
        return np.where(p > PEAK_THRESH, HMAX, h)


class ThreeBand(Policy):
    """strategies_ext.MARLPolicyController: band of the INSTANTANEOUS age, no rate limit; honour=True also
    reproduces its rule 'use a larger commanded h' (in the harnesses that is the CHRONO-6 law's h)."""
    rate_limited = False
    rate_up = rate_dn = np.inf

    def __init__(self, table=None, honour=True, name=None):
        self.table = dict(table or MARL_TABLE)
        self.honour = honour
        self.hmax_pol = max(self.table.values())
        self.name = name or ("3-band RL" + ("" if honour else " (pure)"))

    def target(self, E, age):
        return np.where(age < 0.12, self.table["good"], np.where(age < 0.25, self.table["degraded"], self.table["poor"]))


NORM_MU = np.array([0.15, 0.22, 0.03, 0.12])
NORM_SD = np.array([0.10, 0.15, 0.04, 0.10])


RDN_MIN, RDN_MAX = 0.02, 0.20                  # closing-rate range of the CCP (s/s); opening is HDOT_MAX


def softplus(x):
    return np.logaddexp(0.0, x)


class CCP(Policy):
    """Continuous comms-state policy:  h* = H0 + A * sigmoid(z),   A = (HMAX - H0) * sigmoid(theta[-2]) (learned span)
         linear: z = b + w . f~                      w = softplus(theta[1:5]) >= 0
         mlp:    z = w2 . tanh(W1 f~ + b1) + b2       W1, w2 = softplus(.) >= 0
       f~ = clip((features - mu) / sd, -4, 4). MONOTONE by construction: a staler / slower / burstier link never
       gives a smaller gap (every feature is a 'worse link' measure). The gap OPENS at most HDOT_MAX (0.2 s/s, the CHRONO-6 limit) and
       CLOSES at most rate_dn = RDN_MIN + (RDN_MAX - RDN_MIN) * sigmoid(theta[-1]) - also learned, because closing
       a gap makes the follower approach its predecessor (closing speed = rate * v).
       A smooth step: h* = H0 on a good link, rising with the link-risk index z and saturating at H0 + A.
       Parameter vector theta (shared by both followers): linear 5 + 2, mlp 4H + H + H + 1 + 2."""

    def __init__(self, theta, kind="linear", hidden=6, name="CCP (learned)"):
        self.theta = np.asarray(theta, float)
        self.kind, self.hidden, self.name = kind, hidden, name
        self.rate_dn = RDN_MIN + (RDN_MAX - RDN_MIN) / (1.0 + math.exp(-float(self.theta[-1])))
        self.span = (HMAX - H0) / (1.0 + math.exp(-float(self.theta[-2])))

    @staticmethod
    def n_params(kind="linear", hidden=6):
        return (5 if kind == "linear" else 4 * hidden + hidden + hidden + 1) + 2

    def z(self, f):
        x = np.clip((f - NORM_MU) / NORM_SD, -4.0, 4.0)
        th = self.theta
        if self.kind == "linear":
            return th[0] + x @ softplus(th[1:5])
        H = self.hidden
        W1 = softplus(th[:4 * H].reshape(4, H))
        b1 = th[4 * H:5 * H]
        w2 = softplus(th[5 * H:6 * H])
        b2 = th[6 * H]
        return np.tanh(x @ W1 + b1) @ w2 + b2

    def h_of(self, f):
        return H0 + self.span / (1.0 + np.exp(-self.z(f)))

    def linear_weights(self):
        """(bias, [w_age_mean, w_age_peak, w_age_std, w_arrival_gap]) of the linear policy (normalised units)."""
        return float(self.theta[0]), softplus(self.theta[1:5])

    def target(self, E, age):
        return self.h_of(E.feats.astype(np.float64))


class MultiPolicy(Policy):
    """Several policies evaluated in ONE simulation: the episode batch E must be tile(E0, len(pols)); block j
    (episodes j*B0 .. (j+1)*B0-1) is driven by pols[j] (common random numbers: same links, disturbances, noise)."""

    def __init__(self, pols, B0):
        self.pols, self.B0 = list(pols), int(B0)
        # per-episode switches (the simulator broadcasts them): policies with different rules can share a batch
        self.rate_limited = np.repeat([bool(p.rate_limited) for p in pols], self.B0)
        self.honour = np.repeat([bool(p.honour) for p in pols], self.B0)
        self.hmax_pol = np.repeat([float(p.hmax_pol) for p in pols], self.B0)
        self.rate_up = np.repeat([float(p.rate_up) for p in pols], self.B0)
        self.rate_dn = np.repeat([float(p.rate_dn) for p in pols], self.B0)
        self.name = f"{len(pols)} policies"

    def target(self, E, age):
        out = np.empty(age.shape)
        for j, p in enumerate(self.pols):
            sl = slice(j * self.B0, (j + 1) * self.B0)
            sub = _View(E, sl)
            out[sl] = p.target(sub, age[sl])
        return out


class _View:
    """Minimal slice of an Episodes object (what Policy.target() reads)."""

    def __init__(self, E, sl):
        self.feats = E.feats[sl]


def tile(E, n):
    """n copies of the episodes of E (common random numbers for comparing n policies)."""
    T = Episodes(E.B * n, E.K)
    T.vtgt = np.tile(E.vtgt, (n, 1))
    T.gen = np.tile(E.gen, (n, 1, 1))
    T.tau = np.tile(E.tau, (n, 1))
    T.gbrk = np.tile(E.gbrk, (n, 1))
    T.pspec = np.tile(E.pspec, (n, 1))
    T.x0 = np.tile(E.x0, (n, 1))
    T.v0 = np.tile(E.v0, (n, 1))
    T.t_eval0, T.fallback, T.eq_start = E.t_eval0, E.fallback, E.eq_start
    T.fb_ep = np.tile(E.fb_ep, n)
    T.n_tile = E.n_tile * n
    T.xbias = None if E.xbias is None else np.tile(E.xbias, (n, 1, 1))
    T.ou, T.sz = E.ou, E.sz                              # shared, not copied (indexed per base episode)
    T.t_dist0 = np.tile(E.t_dist0, n)
    T.meta = E.meta * n
    T.feats = np.tile(E.feats, (n, 1, 1, 1))
    return T


# ============================================================================== simulation
PLANT_SIGMA, PLANT_TAU = 0.0, 1.0              # optional OU acceleration disturbance (m/s^2, s); 0 = the identified
                                                # plant alone (Chrono is deterministic at cruise; robustness: sigma>0)


def simulate(E, pol, record=False, comp=True, sigma=None, tau_d=None, seed=None,
             fb_release="age", xcheck=False, guard=False, acc_h0=ACC_H0, fb_trigger="age",
             xc_fresh=False, pos_corr=False):
    """Run all episodes of E under policy `pol` (shared by both followers). comp: CHRONO-6B delay
    compensation of the messages (True in every learned/baseline arm; False = the 'fixed'/'adaptive' modes of
    CHRONO-8). The plant is a first-order lag plus an Ornstein-Uhlenbeck acceleration disturbance
    (sigma, tau PLANT_TAU) standing in for the powertrain / gear / tyre effects of the Chrono HMMWV. All noise
    belongs to the episodes (make_episodes), so `seed` is unused (kept for old call sites).
    Upgrade options (defaults = the project as it is):
      fb_release "age"   hand back to CACC after the age stayed < FB_OFF (0.25 s) for 0.5 s (chrono_six_adaptive)
                 "fresh" ... < FB_OFF_FRESH (0.40 s): a steady 0.2-0.3 s latency no longer keeps ACC on for ever
      xcheck     also switch to ACC when the V2V-predicted gap / relative speed disagrees with the range sensor
                 (> XC_GAP + XC_REL*gap m or > XC_VEL m/s for XC_T s); back only after XC_CLEAR s of agreement
      guard      always-on collision guard on the range sensor (phase2/control.py _guard)
      acc_h0     ACC time-gap floor (0.9 s now; 1.0 s is string stable for lags up to 0.49 s, design lag 0.41 s)
      fb_trigger "age"     ACC as soon as the age > 0.5 s (now)
                 "confirm" (needs xcheck) stay on CACC through short outages while the V2V picture still agrees
                           with the range sensor and the sensor shows no closing; ACC when they disagree for XC_T s,
                           when the age > FB_ON and the gap closes faster than FB_CLOSE, or when the age > FB_HARD
      xc_fresh   (R1, needs xcheck) only a disagreement on fresh data (age < FB_OFF_FRESH) restarts the agreement clock
      pos_corr   (R2, needs xcheck) a fresh position-only disagreement in the dangerous direction (V2V gap > sensor
                 gap) is removed from the predecessor position (CACC on the smaller gap, V2V speed/acceleration kept)
                 instead of switching to ACC; = fallback2.FallbackV3 ('+acc3')
    Returns per-episode metrics (numpy arrays of length B) and, with record=True, traces."""
    sigma = PLANT_SIGMA if sigma is None else sigma
    tau_d = PLANT_TAU if tau_d is None else tau_d
    B, K = E.B, E.K
    kk = np.arange(K)
    age = np.where(E.gen >= 0, (kk[None, None, :] - E.gen) * DT, 0.0)       # (B, 2, K); 0 before the first message (Chrono ia_now)
    htgt = pol.target(E, age)
    lawt = Chrono6Law().target(E, age)
    rl = np.broadcast_to(np.asarray(pol.rate_limited, bool), (B,))[:, None]      # per-episode policy rules
    r_up = np.broadcast_to(np.asarray(pol.rate_up, float), (B,))[:, None] * DT
    r_dn = np.broadcast_to(np.asarray(pol.rate_dn, float), (B,))[:, None] * DT
    hon = np.broadcast_to(np.asarray(pol.honour, bool), (B,))[:, None]
    hmx = np.broadcast_to(np.asarray(pol.hmax_pol, float), (B,))[:, None]
    x = E.x0.copy()
    v = E.v0.copy()
    h = np.full((B, 2), H0)
    if E.eq_start:            # start in equilibrium at the policy's own initial gap (no artificial opening transient)
        h0 = np.where(hon & (lawt[:, :, 0] > hmx + 1e-9), lawt[:, :, 0], htgt[:, :, 0])
        h = h0.copy()
        g1 = D0 + h0[:, 0] * v[:, 1] + LV
        g2 = D0 + h0[:, 1] * v[:, 2] + LV
        x = np.stack([E.x0[:, 0], E.x0[:, 1] - g1, E.x0[:, 2] - g1 - g2], axis=1)
    a = np.zeros((B, 3))
    a_meas = np.zeros((B, 3))               # what the messages carry (acc_filt in Chrono)
    alpha = 1.0 - np.exp(-DT / E.tau)
    hx = np.zeros((B, HIST, 3))
    hv = np.zeros((B, HIST, 3))
    ha = np.zeros((B, HIST, 3))
    hl = np.full((B, 2), H0) if not E.eq_start else lawt[:, :, 0].copy()
    bi = np.arange(B)
    fb = np.zeros((B, 2), bool)
    fb_ok = np.full((B, 2), -1.0)
    fb_from = np.full((B, 2), -1e9)
    sens_g = np.zeros((B, 2))
    sens_r = np.zeros((B, 2))
    xc_bad = np.zeros((B, 2))                 # time the V2V picture has disagreed with the range sensor
    xc_good = np.full((B, 2), 99.0)           # time it has agreed
    xc_trig = np.zeros(B)
    g_steps = np.zeros(B)
    corr = np.zeros((B, 2), bool)              # R2 state (pos_corr)
    bias = np.zeros((B, 2))
    pos_t = np.zeros((B, 2))
    clr_t = np.zeros((B, 2))
    corr_ev = np.zeros(B)
    corr_steps = np.zeros(B)
    k_b = min(1.0, DT / BIAS_TAU)
    need_sens = (E.fallback and E.fb_ep.any()) or guard or xcheck
    off_thr = FB_OFF if fb_release == "age" else FB_OFF_FRESH
    nt = max(1, int(getattr(E, "n_tile", 1)))
    if E.ou is None or abs(tau_d - PLANT_TAU) > 1e-12:
        raise ValueError("episodes carry their own OU noise (tau PLANT_TAU); build them with make_episodes()")

    def rep_(z):
        """per-base-episode values -> every tile (common random numbers)."""
        return np.tile(z, (nt,) + (1,) * (z.ndim - 1)) if nt > 1 else z
    dist = np.zeros((B, 3))
    k0 = int(round(E.t_eval0 / DT))
    # accumulators
    se_own = np.zeros((B, 2)); se_law = np.zeros((B, 2)); n_ev = 0
    min_gap = np.full(B, np.inf); min_ttc = np.full(B, np.inf); tit = np.zeros(B)
    collided = np.zeros(B, bool); t_coll = np.full(B, np.nan)
    jerk2 = np.zeros(B); h_sum = np.zeros((B, 2)); h_tv = np.zeros((B, 2)); fb_steps = np.zeros(B)
    a_prev = np.zeros((B, 3))
    ades2 = np.zeros(B)
    V = np.zeros((B, 3, K), np.float32)
    if record:
        rec = {k: np.zeros((B, K), np.float32) for k in ("g1", "g2", "h1", "h2", "hl2", "age2", "fb1", "fb2", "e2")}
    for k in range(K):
        tk = k * DT
        # ---- time gaps: CHRONO-6 law state (always) + the policy
        hl += np.clip(lawt[:, :, k] - hl, -HDOT_MAX * DT, HDOT_MAX * DT)
        h_prev = h.copy()
        h = np.where(rl, h + np.clip(htgt[:, :, k] - h, -r_dn, r_up), htgt[:, :, k])
        h = np.where(hon & (hl > hmx + 1e-9), hl, h)
        # ---- broadcast history (x, v, measured a)
        s = k % HIST
        hx[:, s, :] = x; hv[:, s, :] = v; ha[:, s, :] = a_meas
        # ---- leader
        u = np.empty((B, 3))
        u[:, 0] = np.clip(KP_V * (E.vtgt[:, k] - v[:, 0]), A_LO, A_HI)
        # ---- followers
        gl = E.gen[:, 0, k]
        l_ok = gl >= 0
        aL = np.where(l_ok, ha[bi, np.maximum(gl, 0) % HIST, 0], 0.0)
        for f in (1, 2):
            g = E.gen[:, f - 1, k]
            ok = g >= 0
            gi = np.maximum(g, 0) % HIST
            ag = np.where(ok, (k - g) * DT, 0.0)
            xp = hx[bi, gi, f - 1]; vp = hv[bi, gi, f - 1]; ap = ha[bi, gi, f - 1]
            if E.xbias is not None:
                xp = xp + E.xbias[:, f - 1, k]                # faulty broadcast (e.g. a GPS jump)
            if comp:
                xp_c = xp + vp * ag + 0.5 * ap * ag * ag      # CHRONO-6B delay compensation
                vp_c = vp + ap * ag
            else:
                xp_c, vp_c = xp, vp
            hf = h[:, f - 1]
            xp_u = xp_c - np.where(corr[:, f - 1], bias[:, f - 1], 0.0) if pos_corr else xp_c   # R2 correction
            e = (xp_u - x[:, f] - LV) - (D0 + hf * v[:, f])
            a_cacc = np.where(ok, KP * e + KD * (vp_c - v[:, f]) + KFF * np.where(l_ok, aL, ap), 0.0)
            a_cacc = np.clip(a_cacc, A_LO, A_HI)
            a_cmd = a_cacc
            if need_sens and k % SENS_EVERY == 0:
                zs = E.sz[:, k // SENS_EVERY, f - 1, :]
                sens_g[:, f - 1] = (x[:, f - 1] - x[:, f] - LV) + SENS_NOISE * rep_(zs[:, 0])
                sens_r[:, f - 1] = (v[:, f - 1] - v[:, f]) + 0.05 * rep_(zs[:, 1])
            if E.fallback and E.fb_ep.any():
                a_acc = np.clip(ACC_KP * (sens_g[:, f - 1] - (D0 + np.maximum(acc_h0, hf) * v[:, f]))
                                + ACC_KD * sens_r[:, f - 1], ACC_LO, ACC_HI)
                on = fb[:, f - 1]
                if fb_trigger == "confirm" and xcheck:
                    go_on = (~on) & ((ag > FB_HARD) | ((ag > FB_ON) & (sens_r[:, f - 1] < -FB_CLOSE))) & E.fb_ep
                else:
                    go_on = (~on) & (ag > FB_ON) & E.fb_ep
                below = on & (ag < off_thr)
                if xcheck:
                    gap_v2v = xp_c - x[:, f] - LV
                    tol = XC_GAP + XC_REL * np.abs(sens_g[:, f - 1])
                    diff = gap_v2v - sens_g[:, f - 1]
                    vel_bad = np.abs((vp_c - v[:, f]) - sens_r[:, f - 1]) > XC_VEL
                    fresh = ag < FB_OFF_FRESH
                    if pos_corr:                                 # R2 state machine (= FallbackV2._corr_update)
                        j = f - 1
                        fv = ok & fresh & ~vel_bad
                        resid0 = diff - np.where(corr[:, j], bias[:, j], 0.0)
                        pos_t[:, j] = np.where(fv & (resid0 > tol), pos_t[:, j] + DT, 0.0)
                        setb = fv & (pos_t[:, j] > XC_T)
                        corr_ev += setb & ~corr[:, j]
                        track = fv & ~setb & corr[:, j]
                        bias[:, j] = np.where(setb, np.maximum(0.0, diff),
                                              np.where(track, bias[:, j] + k_b * (np.maximum(0.0, diff) - bias[:, j]),
                                                       bias[:, j]))
                        clr_t[:, j] = np.where(setb, 0.0, np.where(track, np.where(diff < tol, clr_t[:, j] + DT, 0.0),
                                                                   clr_t[:, j]))
                        corr[:, j] = corr[:, j] | setb
                        pos_t[:, j] = np.where(setb, 0.0, pos_t[:, j])
                        drop = track & (clr_t[:, j] >= XC_CLEAR)
                        corr[:, j] = corr[:, j] & ~drop
                        bias[:, j] = np.where(drop, 0.0, bias[:, j])
                        clr_t[:, j] = np.where(drop, 0.0, clr_t[:, j])
                        resid = diff - np.where(corr[:, j], bias[:, j], 0.0)
                        bad = ok & (vel_bad | ((np.abs(resid) > tol) & ~fresh))
                    else:
                        bad = ok & ((np.abs(diff) > tol) | vel_bad)
                    xc_bad[:, f - 1] = np.where(bad, xc_bad[:, f - 1] + DT, 0.0)
                    if xc_fresh:                                 # R1: only fresh disagreement restarts the clock
                        xc_good[:, f - 1] = np.where(bad, np.where(fresh, 0.0, xc_good[:, f - 1]), xc_good[:, f - 1] + DT)
                    else:
                        xc_good[:, f - 1] = np.where(bad, 0.0, xc_good[:, f - 1] + DT)
                    trig = (~on) & (xc_bad[:, f - 1] > XC_T) & E.fb_ep
                    xc_trig += trig
                    go_on = go_on | trig
                    below = below & (xc_good[:, f - 1] >= XC_CLEAR)
                start_ok = below & (fb_ok[:, f - 1] < 0)
                fb_ok[start_ok, f - 1] = tk
                release = below & (fb_ok[:, f - 1] >= 0) & (tk - fb_ok[:, f - 1] >= FB_HOLD)
                fb_ok[on & ~below, f - 1] = -1.0
                fb[go_on, f - 1] = True
                fb_ok[go_on, f - 1] = -1.0
                fb[release, f - 1] = False
                fb_from[release, f - 1] = tk
                blend = (~fb[:, f - 1]) & (tk - fb_from[:, f - 1] < FB_BLEND)
                w = np.clip((tk - fb_from[:, f - 1]) / FB_BLEND, 0.0, 1.0)
                a_cmd = np.where(fb[:, f - 1], a_acc,
                                 np.where(blend, np.minimum(w * a_cacc + (1.0 - w) * a_acc, a_cacc), a_cacc))
            if guard:                                          # always-on collision guard (range sensor)
                d_s = sens_g[:, f - 1]
                closing = -sens_r[:, f - 1]
                room = np.maximum(0.2, d_s - G_MARGIN)
                need = closing * closing / (2.0 * room)
                lim = np.where((closing > 0.05) & (need > G_MIN_NEED), -need - 0.3, np.inf)
                near = d_s < G_GAP
                lim = np.where(near, np.minimum(lim, 0.0), lim)
                lim = np.where(near & (closing > 0.01), np.minimum(lim, -0.5 - need), lim)
                lim = np.where((d_s < G_MARGIN) & (closing > 0.0), -4.0, lim)
                g_steps += (lim < a_cmd) & (k >= k0)
                a_cmd = np.minimum(a_cmd, lim)
                a_cmd = np.maximum(a_cmd, A_LO)
            u[:, f] = a_cmd
            if f == 2:
                ades2 += np.where(k >= k0, a_cmd * a_cmd, 0.0)
        # ---- plant (first-order lag + OU disturbance)
        a_prev[:] = a
        if sigma > 0:
            dist = sigma * rep_(E.ou[:, k, :])
        a = a + alpha * (plant_target(u, v, E.gbrk, E.pspec) - a)
        a_eff = a + dist
        a_meas = a_eff
        v = np.maximum(0.0, v + a_eff * DT)
        x = x + v * DT
        V[:, :, k] = v
        # ---- metrics
        g12 = x[:, 0] - x[:, 1] - LV
        g23 = x[:, 1] - x[:, 2] - LV
        newc = (~collided) & ((g12 < 0) | (g23 < 0))
        t_coll[newc] = tk
        collided |= newc
        if k >= k0:
            n_ev += 1
            for f, gg, vp_, vf_ in ((1, g12, v[:, 0], v[:, 1]), (2, g23, v[:, 1], v[:, 2])):
                hu = np.where(fb[:, f - 1], np.maximum(ACC_H0, h[:, f - 1]), h[:, f - 1])   # gap actually kept
                se_own[:, f - 1] += (gg - (D0 + hu * vf_)) ** 2
                se_law[:, f - 1] += (gg - (D0 + hl[:, f - 1] * vf_)) ** 2
                min_gap = np.minimum(min_gap, gg)
                clo = vf_ - vp_
                ttc = np.where(clo > 0.05, np.maximum(gg, 0.0) / np.maximum(clo, 1e-6), np.inf)
                min_ttc = np.minimum(min_ttc, ttc)
                tit += np.where(ttc < TTC_STAR, (TTC_STAR - ttc) * DT, 0.0)
            jerk2 += (((a[:, 1] - a_prev[:, 1]) / DT) ** 2 + ((a[:, 2] - a_prev[:, 2]) / DT) ** 2) * 0.5
            corr_steps += (corr & ~fb).any(axis=1)
            h_sum += h
            h_tv += np.abs(h - h_prev)
            fb_steps += fb.any(axis=1)
        if record:
            rec["g1"][:, k] = g12; rec["g2"][:, k] = g23; rec["h1"][:, k] = h[:, 0]; rec["h2"][:, k] = h[:, 1]
            rec["hl2"][:, k] = hl[:, 1]; rec["age2"][:, k] = age[:, 1, k]; rec["fb2"][:, k] = fb[:, 1]
            rec["fb1"][:, k] = fb[:, 0]
            rec["e2"][:, k] = g23 - (D0 + h[:, 1] * v[:, 2])
    n = max(1, n_ev)
    # ---- string stability: L2 ratio of speed deviations after the first disturbance (as Chrono)
    l2_21 = np.full(B, np.nan); l2_32 = np.full(B, np.nan)
    for b in range(B):
        t0 = E.t_dist0[b]
        base = (E.t >= t0 - 4.0) & (E.t <= t0 - 0.5)
        win = E.t >= t0
        if base.sum() < 5 or win.sum() < 5:
            continue
        en = []
        for i in range(3):
            bv = V[b, i, base].mean()
            en.append(float(np.sum((V[b, i, win] - bv) ** 2)))
        l2_21[b] = math.sqrt(en[1] / en[0]) if en[0] > 1e-9 else np.nan
        l2_32[b] = math.sqrt(en[2] / en[1]) if en[1] > 1e-9 else np.nan
    out = dict(rms_own2=np.sqrt(se_own[:, 1] / n), rms_own=np.sqrt(se_own.mean(axis=1) / n),
               rms_law2=np.sqrt(se_law[:, 1] / n), min_gap=min_gap, min_ttc=min_ttc, tit=tit,
               collision=collided, t_coll=t_coll, rms_jerk=np.sqrt(jerk2 / n), h_mean=h_sum.mean(axis=1) / n,
               h2_mean=h_sum[:, 1] / n, guard_frac=g_steps / (2.0 * n), xcheck_triggers=xc_trig,
               h_tv=h_tv.mean(axis=1) / (n * DT), fb_frac=fb_steps / n, l2_21=l2_21, l2_32=l2_32,
               rms_ades2=np.sqrt(ades2 / n), corr_frac=corr_steps / n, corr_events=corr_ev)
    if record:
        rec["v"] = V
        out["rec"] = rec
    return out


# ============================================================================== reference link (safety parity)
REF_LINK = (0.10, 0.05, 500.0)    # CHRONO-7 'baseline' link (delay, loss, rate): the operating point at which every
                                  # arm of the project runs the nominal gap H0 (the CHRONO-6 law gives exactly H0)


def with_reference(E, n):
    """tile(E, n + 1) whose block 0 drives the SAME episodes (same leader, plant, noise) over the reference link
    (no blackouts) at the nominal gap: the 'as designed' safety level each episode is compared with."""
    T = tile(E, n + 1)
    B0, K = E.B, E.K
    rng = np.random.default_rng(777)
    every = max(1, int(round(1.0 / (REF_LINK[2] * DT))))
    g = np.stack([_held_frozen(K, every, REF_LINK[0], REF_LINK[1], rng) for _ in range(2 * B0)])
    T.gen[:B0] = g.reshape(B0, 2, K)
    T.feats[:B0] = features_from_gen(g, warm=True).reshape(B0, 2, K, 4)
    return T


def split(res, B0, j):
    """Metrics of block j of a tiled run."""
    sl = slice(j * B0, (j + 1) * B0)
    return {k: v[sl] for k, v in res.items() if k != "rec"}


# ============================================================================== cost
COST_W = dict(w_h=2.0, w_tit=0.5, w_gap=0.5, g_safe=5.0, w_ss=10.0, w_jerk=0.05, collision=1000.0)


def episode_cost(m, w=None):
    """Per-episode cost (lower is better). Spacing error vs the policy's OWN gap + time-gap usage (capacity)
    + time-integrated TTC below 4 s + squared min-gap shortfall below g_safe + string-stability excess
    (L2 gain V2->V3 above 1) + jerk + collision. Weights: COST_W (see PLATOON-X_Continuous_Policy.md)."""
    w = dict(COST_W, **(w or {}))
    l2 = np.nan_to_num(m["l2_32"], nan=1.0)
    return (m["rms_own"] + w["w_h"] * (m["h_mean"] - H0) + w["w_tit"] * m["tit"]
            + w["w_gap"] * np.maximum(0.0, w["g_safe"] - m["min_gap"]) ** 2
            + w["w_ss"] * np.maximum(0.0, l2 - 1.0) + w["w_jerk"] * m["rms_jerk"]
            + w["collision"] * m["collision"])


PARITY_W = dict(w_rms=1.0, w_h=2.0, w_jerk=0.05, w_tit=5.0, w_gap=1.0, w_ss=10.0, collision=1000.0)


def parity_terms(m, ref):
    """Safety-parity violations of a policy against the reference run (same episodes): TIT above the reference
    TIT, min clear gap below the reference min gap (m), string-stability gain V2->V3 above max(1, reference)."""
    l2 = np.nan_to_num(m["l2_32"], nan=1.0)
    l2r = np.nan_to_num(ref["l2_32"], nan=1.0)
    return dict(tit_x=np.maximum(0.0, m["tit"] - ref["tit"]),
                gap_x=np.maximum(0.0, ref["min_gap"] - m["min_gap"]),
                l2_x=np.maximum(0.0, l2 - np.maximum(1.0, l2r)))


def parity_cost(m, ref, w=None):
    """Per-episode training cost: tracking (rms vs the gap actually kept) + capacity (mean h above H0) + comfort
    (jerk) + SAFETY PARITY with the reference link (see parity_terms) + collision. Weights PARITY_W."""
    w = dict(PARITY_W, **(w or {}))
    x = parity_terms(m, ref)
    return (w["w_rms"] * m["rms_own"] + w["w_h"] * (m["h_mean"] - H0) + w["w_jerk"] * m["rms_jerk"]
            + w["w_tit"] * x["tit_x"] + w["w_gap"] * x["gap_x"] ** 2 + w["w_ss"] * x["l2_x"]
            + w["collision"] * m["collision"])


if __name__ == "__main__":
    import time
    t0 = time.time()
    E = make_episodes(range(8), "chrono", cond=(0.1, 0.05, 20.0))
    print(f"8 chrono episodes built in {time.time() - t0:.1f} s")
    for pol in (FixedH(), Chrono6Law(), ThreeBand()):
        t0 = time.time()
        r = simulate(E, pol)
        print(f"{pol.name:14s} rms_own {r['rms_own2'].mean():.2f}  rms_vs_law {r['rms_law2'].mean():.2f}  "
              f"h {r['h_mean'].mean():.2f}  minGap {r['min_gap'].min():.1f}  h_tv {r['h_tv'].mean():.2f}/s  "
              f"coll {int(r['collision'].sum())}   ({time.time() - t0:.1f} s)")
