#!/usr/bin/env python3
"""
test_equivalence.py - proves the rover package computes the SAME control actions as the simulation
code it was ported from (original_sim_code/), when run at the simulation's fixed 2 ms step.

    python tests/test_equivalence.py
"""
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "original_sim_code"))
sys.path.insert(0, os.path.join(ROOT, "lab_kit", "original_sim_code"))   # reference simulation code lives in lab_kit/

import platoonx_ctrl as P                      # noqa: E402
from platoonx_ctrl import strategies as NS     # noqa: E402
from platoonx_ctrl.link_envelope import EnvelopeConfig, EstimatorConfig  # noqa: E402

import strategies_ext as OS                    # noqa: E402  (original)
import link_envelope as OLE                    # noqa: E402  (original)
import acc_fallback as OAF                     # noqa: E402  (original)
from src.cacc_controller import CACCController as OCACC, PhysicsState  # noqa: E402
from src.v2v_network import V2VMessage as OMsg  # noqa: E402

STEP = 2e-3
D0, L = 4.0, 4.6
TOL = 1e-9
results = []


def check(name, ok, detail=""):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


class _OEgo:
    def __init__(self, x, v, a):
        self.x, self.vx, self.acceleration = x, v, a


def scenario(n=6000, seed=1):
    """Random but smooth ego/predecessor/leader trajectories with stale, held messages."""
    rng = random.Random(seed)
    t = 0.0
    xe, ve, xp, vp, xl, vl = 0.0, 18.0, 25.0, 20.0, 50.0, 20.0
    ap = al = 0.0
    held = None
    for k in range(n):
        t = k * STEP
        if k % 50 == 0:
            ap = rng.uniform(-2.0, 1.5)
            al = rng.uniform(-2.0, 1.5)
        vp = max(0.0, vp + ap * STEP); xp += vp * STEP
        vl = max(0.0, vl + al * STEP); xl += vl * STEP
        ae = rng.uniform(-1.0, 1.0)
        ve = max(0.0, ve + ae * STEP); xe += ve * STEP
        if k % 50 == 0 and rng.random() > 0.05:          # 10 Hz broadcast, 5% loss, 100 ms delay
            held = (t, xp, vp, ap, xl, vl, al)
        if held is None:
            yield t, (xe, ve, ae), None, None
            continue
        ts, hxp, hvp, hap, hxl, hvl, hal = held
        yield t, (xe, ve, ae), (ts, hxp, hvp, hap), (ts, hxl, hvl, hal)


def omsg(sid, m):
    return None if m is None else OMsg(sid, 0, m[0], m[1], m[2], m[3])


def nmsg(sid, m):
    return None if m is None else P.V2VMessage(sid, 0, m[0], m[1], m[2], m[3])


# ---------------------------------------------------------------- 1. baseline CACC law
o = OCACC(time_gap=0.7, standstill_distance=D0, vehicle_length=L)
n = P.CACCController(time_gap=0.7, standstill_distance=D0, vehicle_length=L)
worst = 0.0
for t, (xe, ve, ae), pm, lm in scenario():
    ps = PhysicsState(x=xe, y=0.0, heading=0.0, velocity=ve, acceleration=ae, yaw_rate=0.0,
                      wheel_slip=0.0, is_lifted=False)
    a_o = o.compute(ps, omsg(1, pm), omsg(0, lm)).desired_acceleration
    a_n = n.compute(P.EgoState(xe, ve, ae), nmsg(1, pm), nmsg(0, lm)).desired_acceleration
    worst = max(worst, abs(a_o - a_n))
check("CACC law identical to src/cacc_controller.py", worst < TOL, f"(max diff {worst:.2e})")

# ---------------------------------------------------------------- 2-5. strategies
pairs = {
    "dmpc": (OS.DMPCController(d0=D0, L=L, sim_step=STEP), NS.DMPCController(D0, L, -4.0, 3.0)),
    "consensus": (OS.ConsensusController(d0=D0, L=L, sim_step=STEP), NS.ConsensusController(D0, L, -4.0, 3.0)),
    "ftc": (OS.FTCController(d0=D0, L=L, sim_step=STEP), NS.FTCController(D0, L, -4.0, 3.0)),
    "marl": (OS.MARLPolicyController(d0=D0, L=L, policy=OS.load_policy(os.path.join(ROOT, "platoonx_ctrl", "marl_policy.json"))),
             NS.MARLPolicyController(D0, L, -4.0, 3.0, policy=NS.load_policy(os.path.join(ROOT, "platoonx_ctrl", "marl_policy.json")))),
}
for name, (oc, nc) in pairs.items():
    worst = 0.0
    for t, (xe, ve, ae), pm, lm in scenario(seed=7):
        h = 0.5 + 0.3 * math.sin(t)
        a_o = oc.compute(_OEgo(xe, ve, ae), omsg(1, pm), omsg(0, lm), t, h)
        a_n = nc.compute(P.EgoState(xe, ve, ae), nmsg(1, pm), nmsg(0, lm), t, h, STEP)
        worst = max(worst, abs(a_o - a_n))
    check(f"{name} identical to strategies_ext.py", worst < 1e-6, f"(max diff {worst:.2e})")

# ---------------------------------------------------------------- 6. estimator + envelope
oe = OLE.LinkReliabilityEstimator(STEP)
ne = P.LinkReliabilityEstimator(EstimatorConfig())
mism = 0
t = 0.0
rng = random.Random(3)
for age, dur in ((0.08, 3), (0.18, 3), (0.32, 3), (0.70, 0.5), (0.08, 6), (0.15, 2), (0.6, 1), (0.05, 4)):
    for _ in range(int(dur / STEP)):
        a = age + rng.uniform(-0.02, 0.02)
        mism += oe.update(a, t) != ne.update(a, t, STEP)
        t += STEP
check("link estimator bands identical to link_envelope.py", mism == 0, f"({mism} mismatching steps)")

cfg = EnvelopeConfig()
oenv, nenv = OLE.LinkAwareEnvelope(STEP), P.LinkAwareEnvelope(cfg)
worst = 0.0
for _ in range(20000):
    a, v, vc = rng.uniform(-6, 4), rng.uniform(0, 25), rng.uniform(10, 20)
    b = rng.choice([P.NORMAL, P.WARNING, P.CRITICAL])
    worst = max(worst, abs(oenv.apply(a, v, b, vc) - nenv.apply(a, v, b, vc)))
ffw = max(abs(OLE.ff_accel(a, g) - P.ff_accel(a, g, cfg))
          for a in (-3, -0.5, 0.0, 0.4, 2.0) for g in (0.0, 0.05, 0.1, 0.2, 0.5, 1.0))
check("envelope + feed-forward trust identical", worst < TOL and ffw < TOL, f"(max diff {max(worst, ffw):.2e})")

ocap, ncap = OLE.SpeedCap(20.0, STEP), P.SpeedCap(20.0, cfg)
worst = 0.0
for k in range(5000):
    b = P.CRITICAL if 1000 <= k < 3000 else P.NORMAL
    worst = max(worst, abs(ocap.update(b) - ncap.update(b, STEP)))
check("speed cap identical", worst < 1e-9, f"(max diff {worst:.2e})")

# ---------------------------------------------------------------- 7. alpha-beta tracker + sensor ACC
import range_sensor as RS  # noqa: E402
sens = RS.RangeSensor(sim_step=STEP, seed=11)
otr, ntr = OAF.RangeTracker(STEP), P.RangeTracker()
oacc, nacc = OAF.SensorACC(D0), P.SensorACC(D0)
worst = 0.0
ego, pred = 0.0, 25.0
last = None
for k in range(5000):
    t = k * STEP
    pred += 9.0 * STEP; ego += 10.0 * STEP
    rd = sens.measure(ego, pred, t)
    new = rd is not last
    last = rd
    so = otr.update(rd, t)
    sn = ntr.update(rd.distance, rd.valid, t, new)
    if so[0] is not None:
        worst = max(worst, abs(so[0] - sn[0]), abs(so[1] - sn[1]),
                    abs(oacc.command(10.0, so, 0.9) - nacc.command(10.0, sn, 0.9)))
check("alpha-beta tracker + sensor ACC identical to acc_fallback.py", worst < 1e-6, f"(max diff {worst:.2e})")

# ---------------------------------------------------------------- 8. adaptive gap + fallback switch (vs chrono_six_adaptive loop)
from collections import deque  # noqa: E402
H0, HMAX, S0, KGAIN, PEAK, HDOT, TAU = 0.5, 1.2, 0.10, 7.0, 0.25, 0.20, 1.0
ia_mean, win, h_ref = 0.0, deque(maxlen=int(1.0 / STEP)), H0
ag = P.AdaptiveTimeGap()
fb_on, ok_since, blend_from = False, None, None
sw = P.FallbackSwitch()
worst_h = 0.0; mism = 0
t = 0.0
for age, dur in ((0.06, 4), (0.2, 4), (0.9, 2), (0.06, 6), (0.35, 3), (0.05, 5)):
    for _ in range(int(dur / STEP)):
        ia = age + 0.04 * math.sin(40 * t)
        a = STEP / TAU; ia_mean = (1 - a) * ia_mean + a * ia
        win.append(ia); pk = max(win)
        ht = max(H0, min(HMAX, H0 + KGAIN * (ia_mean - S0)))
        if pk > PEAK: ht = HMAX
        h_ref += max(-HDOT * STEP, min(HDOT * STEP, ht - h_ref))
        worst_h = max(worst_h, abs(h_ref - ag.update(ia, t, STEP)))
        if not fb_on:
            if ia > 0.5: fb_on, ok_since, blend_from = True, None, None
        elif ia < 0.25:
            if ok_since is None: ok_since = t
            elif t - ok_since >= 0.5: fb_on, blend_from = False, t
        else:
            ok_since = None
        mode_ref = "ACC" if fb_on else ("BLEND" if blend_from is not None and t - blend_from < 0.5 else "CACC")
        mism += mode_ref != sw.update(ia, t)
        t += STEP
check("adaptive time gap identical to chrono_six_adaptive.py law", worst_h < 2e-3, f"(max diff {worst_h:.2e} s; window edge)")
check("CACC->ACC switch identical to chrono_six_adaptive.py logic", mism == 0, f"({mism} mismatching steps)")

ok = all(r[1] for r in results)
print("\nEQUIVALENCE:", "ALL PASS" if ok else "SOME FAIL", f"({sum(r[1] for r in results)}/{len(results)})")
sys.exit(0 if ok else 1)
