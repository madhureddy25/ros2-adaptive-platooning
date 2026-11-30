#!/usr/bin/env python3
"""
test_equivalence_v3.py - the 2026-11-30 additions compute the SAME as the simulation code they were ported from.

  1. fallback_v3.FallbackV3 (FallbackConfig.sim)            == original_sim_code/fallback2.FallbackV3   ('+acc3')
  2. fallback_v3.FallbackV3(fresh_clock=False, pos_correct=False) == fallback2.FallbackV2                 ('+acc2')
  3. fallback_v3.guard_limit                                 == fallback2.guard_limit
  4. sscacc.SSCACC (SSCACCConfig.sim)                        == original_sim_code/ss_cacc.SSCACC (modes a / u,
                                                                hdot_open None / 0.2), at 2 ms and at 10 Hz
  5. stability.py (pure Python)                              == string_stability.py (numpy; skipped without numpy)
  6. the v1 path is untouched: FollowerController with fallback_version "v1" still uses FallbackSwitch

    python tests/test_equivalence_v3.py
"""
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "original_sim_code"))

import platoonx_ctrl as P                     # noqa: E402
from platoonx_ctrl import fallback_v3 as N3   # noqa: E402
from platoonx_ctrl import sscacc as NSS       # noqa: E402
from platoonx_ctrl import stability as NST    # noqa: E402

import acc_fallback as OAF                    # noqa: E402  (original)
import fallback2 as OF2                       # noqa: E402  (original)
import ss_cacc as OSS                         # noqa: E402  (original)

results = []


def check(name, ok, detail=""):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


D0 = 4.0


def fallback_sequence(seed, n=60000, dt=2e-3):
    """Random but structured inputs: link phases (good / slow / bursty / blackout), LiDAR tracks with dropouts,
    V2V pictures with position and speed faults, a CACC demand and a time gap."""
    rng = random.Random(seed)
    t = 0.0
    age = 0.0
    phase, left = "good", 0.0
    gap, rate = 20.0, 0.0
    since = 0.0
    pos_bias, vel_bias = 0.0, 0.0
    for k in range(n):
        if left <= 0.0:
            phase = rng.choice(["good", "good", "slow", "bursty", "blackout", "posfault", "velfault"])
            left = rng.uniform(0.5, 4.0)
            pos_bias = rng.uniform(1.0, 6.0) * rng.choice([1, -1]) if phase == "posfault" else 0.0
            vel_bias = rng.uniform(1.0, 4.0) * rng.choice([1, -1]) if phase == "velfault" else 0.0
        left -= dt
        period = {"good": 0.1, "slow": 0.2, "bursty": 0.1, "blackout": 99.0, "posfault": 0.1, "velfault": 0.1}[phase]
        if phase == "bursty" and rng.random() < 0.3 * dt / 0.1:
            age += 0.4                                     # a burst of lost packets
        age = age + dt
        if age >= period + 0.05 and phase != "blackout":
            age = 0.05
        rate += rng.gauss(0.0, 0.05)
        rate = max(-6.0, min(6.0, rate))
        gap = max(0.5, gap + rate * dt)
        since = since + dt if rng.random() < 0.05 else 0.0
        trk = (gap if rng.random() > 0.002 else None, rate, since)
        pv = None if rng.random() < 0.01 else (gap + pos_bias + rng.gauss(0, 0.1), rate + vel_bias + rng.gauss(0, 0.05))
        a_cacc = rng.uniform(-3.0, 2.0)
        h = rng.choice([0.5, 0.7, 1.2]) + 0.05 * math.sin(t)
        yield t, dt, age, a_cacc, 15.0 + 3 * math.sin(0.1 * t), trk, h, pv
        t += dt


def compare_fallback(name, o, nf, seed):
    bad = 0
    worst = 0.0
    for t, dt, age, a_c, v, trk, h, pv in fallback_sequence(seed):
        ao, mo = o.step(t, dt, age, a_c, v, trk, h, pv)
        an, mn = nf.step(t, dt, age, a_c, v, trk, h, pv)
        worst = max(worst, abs(ao - an))
        if mo != mn or o.on != nf.on or o.corr != nf.corr or abs(o.bias - nf.bias) > 1e-12:
            bad += 1
    same_counts = (o.switches, o.xc_triggers, o.corr_events, o.guard_steps) == \
                  (nf.switches, nf.xc_triggers, nf.corr_events, nf.guard_steps)
    check(name, bad == 0 and worst < 1e-12 and same_counts,
          f"(60k steps: {bad} mode/state mismatches, max |da| {worst:.1e}; switches {nf.switches}, xc {nf.xc_triggers}, "
          f"corr events {nf.corr_events}, guard steps {nf.guard_steps})")


def sim_sensor_acc():
    return P.SensorACC(D0, 0.45, 0.9, -4.0, 2.5, OAF.LOST_GRACE, -1.0)


# ---------------------------------------------------------------- 1-2. switching
for seed in (1, 2):
    compare_fallback(f"FallbackV3 (+acc3) identical to fallback2.FallbackV3, seed {seed}",
                     OF2.FallbackV3(D0), N3.FallbackV3(sim_sensor_acc(), P.FallbackConfig.sim(), a_min=-4.0), seed)
compare_fallback("FallbackV3(fresh_clock=False, pos_correct=False) identical to fallback2.FallbackV2 (+acc2)",
                 OF2.FallbackV2(D0), N3.FallbackV3(sim_sensor_acc(), P.FallbackConfig.sim(), a_min=-4.0,
                                                   fresh_clock=False, pos_correct=False), 3)

# ---------------------------------------------------------------- 3. guard
rng = random.Random(9)
worst, mism = 0.0, 0
cfg = P.FallbackConfig.sim()
for _ in range(200000):
    trk = (rng.choice([None, rng.uniform(0.0, 40.0)]), rng.uniform(-8, 3), rng.choice([0.0, rng.uniform(0, 1.2)]))
    lo, ln = OF2.guard_limit(trk), N3.guard_limit(trk, cfg)
    if (lo is None) != (ln is None):
        mism += 1
    elif lo is not None:
        worst = max(worst, abs(lo - ln))
check("guard_limit identical to fallback2.guard_limit", mism == 0 and worst < 1e-12,
      f"(200k random tracks, {mism} mismatches, max diff {worst:.1e})")


# ---------------------------------------------------------------- 4. string-stable CACC
class _OEgo:
    def __init__(self, x, v, a):
        self.x, self.vx, self.acceleration = x, v, a


def ss_scenario(seed, n, step, rate_hz=10.0):
    rng = random.Random(seed)
    xe, ve, xp, vp = 0.0, 18.0, 25.0, 20.0
    ap, ae = 0.0, 0.0
    held = None
    t = 0.0
    every = max(1, int(round(1.0 / (rate_hz * step))))
    for k in range(n):
        t = k * step
        if k % max(1, int(1.0 / step)) == 0:
            ap = rng.uniform(-2.0, 1.5)
        if not 30.0 <= t < 33.0:                    # 30-33 s: a predecessor that does not do what it commands
            vp = max(0.0, vp + ap * step)
        xp += vp * step
        ae = 0.8 * ae + 0.2 * rng.uniform(-1.0, 1.0)
        ve = max(0.0, ve + ae * step)
        xe += ve * step
        if k % every == 0 and rng.random() > 0.05 and not 40.0 <= t < 41.5:   # 40-41.5 s: blackout
            held = P.V2VMessage(1, k, t, xp, vp, ap)
        h = 0.5 + (0.7 if 10.0 <= t < 20.0 else 0.0) + 0.2 * math.sin(0.3 * t)
        yield t, (xe, ve, ae), held, h


def compare_ss(mode, hdot_open, step, n, seed):
    o = OSS.SSCACC(D0, 4.6, step=step, kp=0.4, kd=1.5, mode=mode, tau=0.41, h_floor=0.835 if mode == "a" else 0.6,
                   hdot=0.01, a_min=-4.0, a_max=3.0, hdot_open=hdot_open)
    nc = NSS.SSCACC(D0, 4.6, P.SSCACCConfig.sim(mode=mode, tau=0.41, h_floor=0.835 if mode == "a" else 0.6,
                                                 hdot_open=hdot_open, step=step))
    worst = 0.0
    for t, (xe, ve, ae), pm, h in ss_scenario(seed, n, step):
        uo = o.compute(_OEgo(xe, ve, ae), pm, None, t, h)
        un = nc.compute(P.EgoState(xe, ve, ae), pm, None, t, h, step)
        worst = max(worst, abs(uo - un))
    same = abs(o.last_h - nc.last_h) < 1e-12 and o.distrust == nc.distrust
    check(f"SSCACC mode {mode}, hdot_open {hdot_open}, step {step:g} s identical to ss_cacc.SSCACC",
          worst < 1e-12 and same, f"(max diff {worst:.1e})")


old_env = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith("PLATOONX_SS_")}
for mode in ("a", "u"):
    for ho in (None, 0.2):
        compare_ss(mode, ho, 2e-3, 30000, 5)
compare_ss("u", 0.2, 0.1, 600, 6)                   # rover loop rate (10 Hz)
os.environ.update(old_env)

# ---------------------------------------------------------------- 5. stability numbers
try:
    import string_stability as OST            # noqa: E402  (numpy)
    pairs = []
    for tau in (0.10, 0.25, 0.41):
        for mode in ("a", "u"):
            pairs.append((f"h_min_ss({tau},{mode})", OST.h_min_ss(tau, mode, kp=0.4, kd=1.5),   # sscacc gains
                          NST.h_min_ss(tau, mode, kp=0.4, kd=1.5)))
    pairs.append(("h_min_ss(0.41,a,kd 0.7)", OST.h_min_ss(0.41, "a"), NST.h_min_ss(0.41, "a", kd=0.7)))
    pairs.append(("h_min_acc(0.41)", OST.h_min_acc(0.41), NST.h_min_acc(0.41)))
    worst = max(abs(a - b) for _, a, b in pairs)
    check("stability.py identical to string_stability.py (h_min of sscacc and ACC)", worst < 1e-9,
          "(" + ", ".join(f"{n} {b:.4f}" for n, _, b in pairs if "0.41" in n) + f"; max diff {worst:.1e})")
    tm = NST.tau_max_acc(1.0)
    check("ACC with h = 1.0 s string stable up to lag 0.49 s (project value 0.4928 s)",
          abs(tm - 0.4928) < 1e-3 and OST.h_min_acc(tm) <= 1.0 + 1e-6, f"(tau_max {tm:.4f} s)")
except ImportError as e:
    print(f"[SKIP] stability vs string_stability.py ({e}; needs numpy - run this check on the PC)")
    tm = NST.tau_max_acc(1.0)
    check("ACC with h = 1.0 s string stable up to lag 0.49 s (pure Python)", abs(tm - 0.4928) < 1e-3,
          f"(tau_max {tm:.4f} s)")

# ---------------------------------------------------------------- 6. v1 untouched
f1 = P.FollowerController(P.ROVER)
f3 = P.FollowerController(P.ROVER_V3)
check("ROVER keeps the original switch (v1), ROVER_V3 uses FallbackV3",
      f1.fb3 is None and isinstance(f3.fb3, P.FallbackV3) and P.ROVER.fallback_version == "v1")

ok = all(r[1] for r in results)
print("\nEQUIVALENCE V3:", "ALL PASS" if ok else "SOME FAIL", f"({sum(r[1] for r in results)}/{len(results)})")
sys.exit(0 if ok else 1)
