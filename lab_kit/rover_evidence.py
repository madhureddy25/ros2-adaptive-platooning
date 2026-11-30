#!/usr/bin/env python3
"""
rover_evidence.py - turn rover run logs (platoonx_ctrl.RunLogger CSVs) into the evidence the safety case asks for.

Pure Python 3 (no numpy), runs on the Pi or the PC. Every analysis prints its numbers and a PASS / FAIL / INFO line
against the acceptance criterion of PLATOON-X_Rover_Test_Kit.md, and `--json FILE` writes an evidence record.

  lag     T1  actuator lag of one rover: fits  a_real = g * a_des(t - theta) through a first-order lag tau
              to the odometry POSITION (the logged v and a are EMA-filtered, so they cannot be used for this);
              acceptance: tau + theta <= 0.49 s (ACC with h = 1.0 s string stable, stability.tau_max_acc)
  brake   T2  strongest stop of each rover (average deceleration v0^2 / 2d from the odometry) and the
              follower / predecessor ratio; acceptance: every follower brakes at least as hard as its predecessor,
              otherwise the extra gap the deficit needs is reported
  comm    T3  information age (mean, p50/p95/p99/max), packet loss from the sequence numbers, broadcast rate,
              V2V outages (age > 0.5 s: count, length) and clock offset; INFO for the hazard model
  sensor  T4  LiDAR validity and age, LiDAR gap against the odometry gap (bias, spread, p99.9), and the cross-check
              tolerance that leaves no false alarm; acceptance: p99.9 |LiDAR - odometry| < half the tolerance
  switch  T5  every CACC -> ACC switch: what triggered it (age / cross-check), latency after the age passed 0.5 s;
              every hand-back: time after the age fell below 0.40 s; acceptance: switch by age <= 1.0 s + 1 cycle,
              hand-back <= 1.5 s + 2 cycles, no cross-check switch in a run marked nominal (--nominal)
  string  T6  string stability during a leader speed dip: peak and L2 ratios of the speed deviations R2/R1, R3/R2;
              acceptance at rover scale: ratios <= 1.10 (noise margin; qualitative at 0.2 m/s)
  safety  T7  minimum LiDAR clear gap, minimum time-to-collision, CAUTION / STOP events and their reasons;
              acceptance: clear gap > 0.35 m in every run
  all         everything that the given files allow

A run is the three CSVs <base>_R1.csv, <base>_R2.csv, <base>_R3.csv (use --run <base>), or any list of CSVs.

    python rover_evidence.py lag    logs/t1_R2_steps.csv
    python rover_evidence.py all    --run logs/p8_blackout_s3 --json evidence/p8_blackout_s3.json
    python rover_evidence.py switch logs/t5_nominal_s1_R2.csv --nominal
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

FB_ON, FB_HARD, FB_OFF, FB_HOLD, XC_CLEAR = 0.50, 1.00, 0.40, 0.50, 1.00   # FallbackConfig (time values)
EMERGENCY_GAP = 0.35            # m  P4 LiDAR stop distance
LAG_LIMIT = 0.49                # s  stability.tau_max_acc(1.0)
STRING_TOL = 1.10
NUMERIC = {"t", "x", "v", "a", "odl", "odr", "yaw_deg", "battery_v", "lidar_gap", "lidar_age", "pred_seq",
           "pred_age", "lead_seq", "lead_age", "clock_offset_ms", "h", "v_cap", "a_law", "a_des", "tracked_gap",
           "pwm_desired", "pwm_final", "pwm_l", "pwm_r", "loop_ms", "fb_bias", "a_tx",
           "lidar_raw", "esp_age", "hb_age", "v_ref", "v_target", "tx"}          # rover_lab columns (2026-11-30)


# ----------------------------------------------------------------------------------------------- input
def read_log(path):
    rows = []
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            d = {}
            for k, v in r.items():
                if k in NUMERIC:
                    try:
                        d[k] = float(v) if v not in ("", None) else None
                    except ValueError:
                        d[k] = None
                elif k == "lidar_valid":
                    d[k] = str(v).strip().lower() in ("1", "true", "yes")
                else:
                    d[k] = v
            if d.get("t") is not None:
                rows.append(d)
    rows.sort(key=lambda d: d["t"])
    name = os.path.basename(path)
    rover = next((r["rover"] for r in rows if r.get("rover")), None)
    if not rover:
        for tok in ("R1", "R2", "R3"):
            if f"_{tok}" in name or name.startswith(tok):
                rover = tok
    return dict(path=path, name=name, rover=rover or "?", rows=rows)


def run_files(base):
    fs = [f"{base}_{r}.csv" for r in ("R1", "R2", "R3")]
    return [f for f in fs if os.path.exists(f)]


def pct(xs, q):
    xs = sorted(xs)
    if not xs:
        return float("nan")
    k = (len(xs) - 1) * q / 100.0
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def series(log, key):
    return [(r["t"], r[key]) for r in log["rows"] if r.get(key) is not None]


def raw_speed(log, span=0.2):
    """Speed from odometry position differences over +-span s (unfiltered, unlike the logged v)."""
    xs = series(log, "x")
    out = []
    j0 = j1 = 0
    for i, (t, _) in enumerate(xs):
        while xs[j0][0] < t - span:
            j0 += 1
        while j1 + 1 < len(xs) and xs[j1 + 1][0] <= t + span:
            j1 += 1
        if xs[j1][0] - xs[j0][0] > 1e-6:
            out.append((t, (xs[j1][1] - xs[j0][1]) / (xs[j1][0] - xs[j0][0])))
    return out


def at(seq, t):
    """Value of a time series at time t (nearest earlier sample; None outside)."""
    lo, hi = 0, len(seq) - 1
    if not seq or t < seq[0][0] or t > seq[-1][0] + 0.15:
        return None
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if seq[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    return seq[lo][1]


def verdict(ok):
    return "INFO" if ok is None else ("PASS" if ok else "FAIL")


# ----------------------------------------------------------------------------------------------- T1 lag
def analyse_lag(log, window=3.0, taus=None, max_dead=3):
    """One rover; `log` may be a single log or a list of logs of the same rover (short runs in a 4 m lane: their
    windows are fitted jointly)."""
    logs = log if isinstance(log, list) else [log]
    return _fit_lag(logs, window, taus, max_dead)


def _window_sums(t, x, u, tau, dead, nwin):
    """Least-squares sums of one log for a given (tau, dead time): the lag state runs over the whole log (unit gain),
    the input-driven position S restarts at every window; v0 per window is eliminated (projection on t)."""
    n = len(t)
    dts = [t[k + 1] - t[k] for k in range(n - 1)]
    starts = list(range(0, n - nwin, nwin))
    ws = set(starts)
    a = 0.0
    S = [0.0] * n
    vs = ss = 0.0
    for k in range(n - 1):
        if k in ws:
            vs = ss = 0.0
        S[k] = ss
        U = u[k - dead] if k - dead >= 0 else u[0]
        h = dts[k]
        E = math.exp(-h / tau)
        ss += vs * h + 0.5 * U * h * h + (a - U) * tau * (h - tau * (1.0 - E))
        vs += U * h + (a - U) * tau * (1.0 - E)
        a = U + (a - U) * E
        S[k + 1] = ss
    syz = szz = syy = 0.0
    for w0 in starts:
        idx = range(w0, w0 + nwin)                                 # windows do not share points
        ts = [t[k] - t[w0] for k in idx]
        ys = [x[k] - x[w0] for k in idx]
        zs = [S[k] for k in idx]
        stt = sum(q * q for q in ts) or 1e-12
        cy = sum(q * y for q, y in zip(ts, ys)) / stt
        cz = sum(q * z for q, z in zip(ts, zs)) / stt
        for q, y, z in zip(ts, ys, zs):
            yy, zz = y - q * cy, z - q * cz
            syz += yy * zz
            szz += zz * zz
            syy += yy * yy
    return syz, szz, syy


def _fit_lag(logs, window, taus, max_dead):
    """Fit tau (first-order lag), theta (dead time, whole cycles) and gain g from a_des to the odometry position:
        tau * da/dt = g * a_des(t - theta) - a,   dv/dt = a,   dx/dt = v,   a_des held over each control cycle.
    The lag, speed and position are propagated EXACTLY over every cycle (zero-order hold; Euler would bias tau by
    ~20 % at 10 Hz). Multiple shooting: in each window x = x0 + v0 t + g * S(t), with v0 free per window (the start
    speed is not trusted) and g global - a linear least-squares problem per (tau, theta), solved in closed form; the
    grid minimum is reported with R^2 of the position fit. With 1-cm odometry ticks the lag signature is only a few mm:
    use >= 120 s of +-0.12 m/s^2 steps (test T1); the synthetic check recovers tau within 0.01 s from such a log."""
    rover = logs[0]["rover"]
    segs = []
    for lg in logs:
        rows = [r for r in lg["rows"] if r.get("x") is not None and r.get("a_des") is not None]
        steps = [r for r in rows if ":steps" in str(r.get("phase") or "")]
        if len(steps) >= 20:          # rover_lab T1 logs: fit only the step phase (not the start ramp or the final stop)
            rows = steps
        if len(rows) >= 20:
            segs.append(([r["t"] for r in rows], [r["x"] for r in rows], [r["a_des"] for r in rows]))
    if sum(len(sg[0]) for sg in segs) < 50:
        return dict(test="T1 lag", rover=rover, verdict="INFO", note="too few samples with x and a_des")
    dt = st.median([sg[0][k + 1] - sg[0][k] for sg in segs for k in range(len(sg[0]) - 1)])
    taus = taus or [0.02 + 0.01 * k for k in range(119)]           # 0.02 .. 1.20 s
    nwin = max(2, int(round(window / dt)))
    best = None
    for dead in range(0, max_dead + 1):
        for tau in taus:
            syz = szz = syy = 0.0
            for t, x, u in segs:
                a_, b_, c_ = _window_sums(t, x, u, tau, dead, nwin)
                syz, szz, syy = syz + a_, szz + b_, syy + c_
            if szz <= 0:
                continue
            g = syz / szz
            sse = syy - 2 * g * syz + g * g * szz
            r2 = 1.0 - sse / syy if syy > 0 else float("nan")
            if best is None or sse < best[0]:
                best = (sse, tau, dead * dt, g, r2)
    if best is None:
        return dict(test="T1 lag", rover=rover, verdict="INFO", note="no excitation (a_des constant?)")
    _, tau, theta, g, r2 = best
    eff = tau + theta
    try:
        from platoonx_ctrl import stability
        h_acc = stability.h_min_acc(eff)
        h_ss = stability.h_min_ss(tau, "a")
    except Exception:                                    # pragma: no cover
        h_acc = h_ss = float("nan")
    ok = eff <= LAG_LIMIT and r2 > 0.9
    return dict(test="T1 lag", rover=rover, logs=len(segs), tau_s=round(tau, 3), dead_time_s=round(theta, 3),
                gain=round(g, 3),
                r2_position=round(r2, 4), tau_plus_dead_s=round(eff, 3), acc_h_min_s=round(h_acc, 3),
                sscacc_a_h_floor_s=round(h_ss, 3), criterion=f"tau + dead time <= {LAG_LIMIT} s and R^2 > 0.9",
                verdict=verdict(ok),
                note=("ACC with h = 1.0 s string stable for this rover (dead time counted as lag: approximation)"
                      if eff <= LAG_LIMIT else
                      "lag too large: ACC 1.0 s not string stable - raise acc_h0 to acc_h_min_s or retune AccelToPWM"))


# ----------------------------------------------------------------------------------------------- T2 brake
def stop_events(log, v_hi=0.10, v_stop=0.02, look=3.0):
    """Every stop from cruise: effective deceleration v0^2 / (2 * stopping distance) from the brake onset to rest
    (robust at rover scale, where a stop lasts ~0.3-0.5 s; includes the rover's own lag, as a real stop does).
    Onset = the first strong brake command (a_des <= half the strongest command of the stop) when a_des is logged,
    else the last time the speed was >= 90 % of its value before the stop.
    2026-11-30 (rover_lab, additive): when the commanded deceleration stayed weak (> -0.10 m/s^2) and the final PWM
    was cut from >= 15 to 0 inside the window (T2b PWM-cut stop, or a safety STOP), the onset is that cut."""
    vs = raw_speed(log)
    xs = series(log, "x")
    us = series(log, "a_des")
    pw = series(log, "pwm_final")
    ev = []
    moving_since = None
    for i, (t, v) in enumerate(vs):
        if v >= v_hi:
            moving_since = t
        elif v <= v_stop and moving_since is not None and t - moving_since < look:
            win = [(tt, vv) for tt, vv in vs if t - look <= tt <= t]
            vmax = max(vv for _, vv in win)
            uw = [(tt, uu) for tt, uu in us if t - look <= tt <= t]
            umin = min((uu for _, uu in uw), default=0.0)
            cuts = [t2 for (t1, p1), (t2, p2) in zip(pw, pw[1:]) if t - look <= t2 <= t and p1 >= 15 and p2 == 0]
            if umin > -0.10 and cuts:
                t_on = cuts[-1]
            elif umin < -1e-3:
                t_on = next(tt for tt, uu in uw if uu <= 0.5 * umin)
            else:
                t_on = max(tt for tt, vv in win if vv >= 0.9 * vmax)
            v_on = at(vs, t_on) or vmax
            x_on, x_end = at(xs, t_on), at(xs, t)
            if x_on is not None and x_end is not None and x_end - x_on > 1e-3:
                ev.append(dict(t=round(t_on, 2), v0=round(v_on, 3), dist=round(x_end - x_on, 4),
                               decel=v_on * v_on / (2.0 * (x_end - x_on))))
            moving_since = None
    return ev


def max_decel(log):
    ev = stop_events(log)
    return max((e["decel"] for e in ev), default=0.0)


def analyse_brake(logs, v_cruise=0.22, h=0.5, d0=0.90):
    by = {lg["rover"]: max_decel(lg) for lg in logs}
    out = dict(test="T2 brake", max_decel_mps2={k: round(v, 3) for k, v in sorted(by.items())})
    pairs = []
    ok = True
    for lead, fol in (("R1", "R2"), ("R2", "R3")):
        if lead in by and fol in by and by[lead] > 0 and by[fol] > 0:
            ratio = by[lead] / by[fol]
            need = 0.5 * v_cruise ** 2 * max(0.0, 1.0 / by[fol] - 1.0 / by[lead])
            margin = d0 + h * v_cruise - EMERGENCY_GAP
            pairs.append(dict(pair=f"{lead}->{fol}", leader_over_follower=round(ratio, 3),
                              extra_gap_needed_m=round(need, 3), gap_margin_m=round(margin, 3)))
            ok &= ratio <= 1.0 or need < margin
    out["pairs"] = pairs
    out["criterion"] = ("follower decelerates at least as hard as its predecessor, or the stopping-distance deficit "
                        "fits in the gap margin above the 0.35 m stop distance")
    out["verdict"] = verdict(ok if pairs else None)
    return out


# ----------------------------------------------------------------------------------------------- T3 comm
def outages(log, thr=FB_ON):
    ages = series(log, "pred_age")
    res, start = [], None
    for t, a in ages:
        if a is None:
            continue
        if a > thr and start is None:
            start = t - a                                    # the silence began when the last message was sent
        elif a <= thr and start is not None:
            res.append((t - a) - start)                      # until the newly received message was sent
            start = None
    if start is not None:
        res.append(ages[-1][0] - start)
    return res


def analyse_comm(log):
    ages = [a for _, a in series(log, "pred_age") if a is not None and math.isfinite(a)]
    seqs = sorted({int(s) for _, s in series(log, "pred_seq") if s is not None and s >= 0})
    out = dict(test="T3 comm", rover=log["rover"])
    if ages:
        out.update(age_mean_ms=round(1000 * st.mean(ages), 1), age_p50_ms=round(1000 * pct(ages, 50), 1),
                   age_p95_ms=round(1000 * pct(ages, 95), 1), age_p99_ms=round(1000 * pct(ages, 99), 1),
                   age_max_ms=round(1000 * max(ages), 1))
    if len(seqs) > 1:
        span = seqs[-1] - seqs[0] + 1
        out["loss_pct"] = round(100.0 * (1.0 - len(seqs) / span), 2)
        lost_short = sum(b - a - 1 for a, b in zip(seqs, seqs[1:]) if 1 < b - a <= 5)   # runs < 0.5 s at 10 Hz
        out["loss_pct_outside_outages"] = round(100.0 * lost_short / span, 2)
        ts = series(log, "t")
        dur = ts[-1][1] - ts[0][1] if ts else 0.0
        out["rate_hz"] = round((span - 1) / dur, 2) if dur > 0 else None
    o = outages(log)
    out["outages_over_0.5s"] = len(o)
    if o:
        out.update(outage_mean_s=round(st.mean(o), 3), outage_max_s=round(max(o), 3))
    offs = [c for _, c in series(log, "clock_offset_ms") if c is not None]
    if offs:
        out["clock_offset_ms_max_abs"] = round(max(abs(c) for c in offs), 2)
    out["criterion"] = "INFO for the hazard model (blackout length L ~ truncated exponential, mean 1.5 s, <= 12 s)"
    out["verdict"] = "INFO"
    if o and max(o) > 12.0:
        out["verdict"] = "FAIL"
        out["note"] = "an outage longer than the hazard model's 12 s support: widen the model before using it"
    return out


# ----------------------------------------------------------------------------------------------- T4 sensor
def analyse_sensor(fol, pred, xc_gap=0.25, xc_rel=0.05):
    rows = fol["rows"]
    n = len(rows)
    val = [r for r in rows if r.get("lidar_valid")]
    out = dict(test="T4 sensor", rover=fol["rover"], lidar_valid_pct=round(100.0 * len(val) / max(1, n), 2))
    ages = [r["lidar_age"] for r in rows if r.get("lidar_age") is not None]
    if ages:
        out["lidar_age_p99_ms"] = round(1000 * pct(ages, 99), 1)
    if pred is None:
        out.update(verdict="INFO", note="give the predecessor's CSV too (--run) for LiDAR vs odometry")
        return out
    xp = series(pred, "x")
    diffs, gaps = [], []
    for r in val:
        if r.get("lidar_gap") is None or r.get("x") is None:
            continue
        xpt = at(xp, r["t"])
        if xpt is None:
            continue
        diffs.append(r["lidar_gap"] - (xpt - r["x"]))
        gaps.append(r["lidar_gap"])
    if not diffs:
        out.update(verdict="INFO", note="no overlapping samples")
        return out
    ad = [abs(d - st.mean(diffs)) for d in diffs]
    tol = xc_gap + xc_rel * min(gaps)
    p999 = pct([abs(d) for d in diffs], 99.9)
    out.update(lidar_minus_odo_bias_m=round(st.mean(diffs), 4), lidar_minus_odo_sd_m=round(st.pstdev(diffs), 4),
               abs_diff_p999_m=round(p999, 4), abs_diff_p999_debiased_m=round(pct(ad, 99.9), 4),
               xc_tolerance_m=round(tol, 3),
               criterion="p99.9 |LiDAR - odometry gap| < half the cross-check tolerance (no false alarms)",
               verdict=verdict(p999 < 0.5 * tol))
    if p999 >= 0.5 * tol:
        out["note"] = (f"raise FallbackConfig.xc_gap to >= {2 * p999 - xc_rel * min(gaps):.2f} m or fix the start "
                       f"frame / odometry calibration (bias {st.mean(diffs):+.3f} m)")
    return out


# ----------------------------------------------------------------------------------------------- T5 switch
def analyse_switch(log, nominal=False):
    rows = [r for r in log["rows"] if r.get("mode")]
    if not rows:
        return dict(test="T5 switch", rover=log["rover"], verdict="INFO", note="no mode column")
    dt = st.median([rows[i + 1]["t"] - rows[i]["t"] for i in range(len(rows) - 1)]) if len(rows) > 1 else 0.1
    sw, hb = [], []
    over_since = None
    under_since = None
    t_first = rows[0]["t"]
    for i, r in enumerate(rows):
        age = r.get("pred_age")
        age = math.inf if age is None else age
        if age > FB_ON and over_since is None:
            over_since = r["t"] - (age - FB_ON if math.isfinite(age) else 0.0)
        if age <= FB_ON:
            over_since = None
        if age < FB_OFF and under_since is None:
            under_since = r["t"]
        if age >= FB_OFF:
            under_since = None
        if i == 0:
            continue
        prev, cur = rows[i - 1]["mode"], r["mode"]
        if prev != "ACC" and cur == "ACC" and r["t"] - t_first > 1.0:
            reason = "age" if age > FB_ON else "cross-check"
            lat = (r["t"] - over_since) if (reason == "age" and over_since is not None) else None
            sw.append(dict(t=round(r["t"], 2), reason=reason, age_s=round(age, 3) if math.isfinite(age) else None,
                           latency_after_0p5s=round(lat, 3) if lat is not None else None))
        if prev == "ACC" and cur != "ACC":
            lat = (r["t"] - under_since) if under_since is not None else None
            hb.append(dict(t=round(r["t"], 2), after_fresh_s=round(lat, 3) if lat is not None else None))
    lat_sw = [s["latency_after_0p5s"] for s in sw if s["latency_after_0p5s"] is not None]
    lat_hb = [h["after_fresh_s"] for h in hb if h["after_fresh_s"] is not None]
    xc = sum(s["reason"] == "cross-check" for s in sw)
    ok = all(s["age_s"] is None or s["age_s"] <= FB_HARD + dt + 1e-6 for s in sw if s["reason"] == "age")
    ok &= all(x <= FB_HOLD + XC_CLEAR + 2 * dt + 1e-6 for x in lat_hb)
    if nominal:
        ok &= xc == 0
    flags = [r.get("fb_flags") or "" for r in rows]
    return dict(test="T5 switch", rover=log["rover"], switches=len(sw), by_cross_check=xc, handbacks=len(hb),
                switch_latency_max_s=round(max(lat_sw), 3) if lat_sw else None,
                handback_after_fresh_max_s=round(max(lat_hb), 3) if lat_hb else None,
                corr_cycles=sum("+corr" in f for f in flags), guard_cycles=sum("+guard" in f for f in flags),
                acc_share_pct=round(100.0 * sum(r["mode"] == "ACC" for r in rows) / len(rows), 2),
                events=sw[:20],
                criterion=(f"switch by age while age <= {FB_HARD} s + 1 cycle; hand-back <= {FB_HOLD + XC_CLEAR} s + "
                           f"2 cycles after the age is < {FB_OFF} s" + ("; no cross-check switch (nominal run)"
                                                                         if nominal else "")),
                verdict=verdict(ok))


# ----------------------------------------------------------------------------------------------- T6 string
def analyse_string(logs, pre=3.0, span=12.0):
    by = {lg["rover"]: raw_speed(lg) for lg in logs}
    if "R1" not in by or len(by) < 2:
        return dict(test="T6 string", verdict="INFO", note="needs R1 and at least one follower")
    v1 = by["R1"]
    vmax = max(v for _, v in v1)
    t_peak = None
    base1 = None
    for i, (t, v) in enumerate(v1):                     # the dip: speed falls > 30 % below its 3-s median
        win = [vv for tt, vv in v1 if t - pre <= tt < t - 0.5]
        if len(win) < 5:
            continue
        b = st.median(win)
        if b > 0.5 * vmax and v < 0.7 * b:
            t_peak, base1 = t, b
            break
    if t_peak is None:
        return dict(test="T6 string", verdict="INFO", note="no leader speed dip found (> 30 % below cruise)")
    t0 = t_peak - 1.0
    t1 = t0 + span
    res = {}
    acc = sorted({lg["rover"] for lg in logs for r in lg["rows"]
                  if t0 <= r["t"] <= t1 and r.get("mode") not in (None, "", "CACC")})
    peak, l2 = {}, {}
    for rv, vs in sorted(by.items()):
        base = st.median([v for t, v in vs if t0 - pre <= t < t0 - 0.5] or [0.0])
        dev = [v - base for t, v in vs if t0 <= t <= t1]
        if not dev:
            continue
        peak[rv] = max(abs(d) for d in dev)
        l2[rv] = math.sqrt(sum(d * d for d in dev))
    for a, b in (("R1", "R2"), ("R2", "R3")):
        if a in peak and b in peak and peak[a] > 1e-6:
            res[f"{b}/{a}"] = dict(peak_ratio=round(peak[b] / peak[a], 3), l2_ratio=round(l2[b] / l2[a], 3))
    ok = all(v["peak_ratio"] <= STRING_TOL and v["l2_ratio"] <= STRING_TOL for v in res.values()) if res else None
    out = dict(test="T6 string", dip_at_s=round(t_peak, 2), leader_base_mps=round(base1, 3), window_s=[round(t0, 2),
               round(t1, 2)], ratios=res, criterion=f"peak and L2 ratios <= {STRING_TOL} (rover scale, qualitative)",
               verdict=verdict(ok))
    if acc:
        out["note"] = f"not CACC throughout the window ({', '.join(acc)}): repeat the dip without other events"
        out["verdict"] = "INFO"
    return out


# ----------------------------------------------------------------------------------------------- T7 safety
def analyse_safety(log):
    rows = log["rows"]
    gaps = [(r["t"], r["lidar_gap"]) for r in rows if r.get("lidar_valid") and r.get("lidar_gap") is not None]
    out = dict(test="T7 safety", rover=log["rover"])
    states = {}
    for r in rows:
        s = r.get("safety_state")
        if s and s not in ("MOVE", "NOMINAL"):
            key = f"{s}: {r.get('safety_reason') or ''}".strip()
            states[key] = states.get(key, 0) + 1
    out["safety_events_cycles"] = states
    if not gaps:
        out.update(verdict="INFO", note="no valid LiDAR gap (leader?)")
        return out
    mg = min(g for _, g in gaps)
    ttc = math.inf
    tr = [(r["t"], r["tracked_gap"]) for r in rows if r.get("tracked_gap") is not None]
    for i in range(1, len(tr)):
        dtt = tr[i][0] - tr[i - 1][0]
        if dtt <= 0:
            continue
        closing = -(tr[i][1] - tr[i - 1][1]) / dtt
        if closing > 0.01:
            ttc = min(ttc, tr[i][1] / closing)
    out.update(min_clear_gap_m=round(mg, 3), min_ttc_s=(round(ttc, 2) if math.isfinite(ttc) else None),
               criterion=f"clear gap > {EMERGENCY_GAP} m", verdict=verdict(mg > EMERGENCY_GAP))
    return out


# ----------------------------------------------------------------------------------------------- driver
def main(argv=None):
    ap = argparse.ArgumentParser(description="rover log analyser for the PLATOON-X safety case")
    ap.add_argument("what", choices=["lag", "brake", "comm", "sensor", "switch", "string", "safety", "all"])
    ap.add_argument("files", nargs="*", help="RunLogger CSVs (or use --run)")
    ap.add_argument("--run", default=None, help="base name: <base>_R1.csv, <base>_R2.csv, <base>_R3.csv")
    ap.add_argument("--nominal", action="store_true", help="T5: the run had no injected fault")
    ap.add_argument("--xc-gap", type=float, default=0.25, help="T4: FallbackConfig.xc_gap in use (m)")
    ap.add_argument("--json", default=None, help="write the evidence record here")
    a = ap.parse_args(argv)
    files = []
    if a.run:
        files += run_files(a.run)
    for f in a.files:
        files += sorted(glob.glob(f)) or [f]
    logs = [read_log(f) for f in files if os.path.exists(f)]
    if not logs:
        print("no log files found")
        return 1
    by = {lg["rover"]: lg for lg in logs}
    out = []
    w = a.what
    if w in ("lag", "all"):
        groups = {}
        for lg in logs:
            groups.setdefault(lg["rover"], []).append(lg)
        out += [analyse_lag(g) for _, g in sorted(groups.items())]
    if w in ("brake", "all"):
        out.append(analyse_brake(logs))
    fols = [lg for lg in logs if lg["rover"] in ("R2", "R3")] or logs
    if w in ("comm", "all"):
        out += [analyse_comm(lg) for lg in fols]
    if w in ("sensor", "all"):
        pred = {"R2": "R1", "R3": "R2"}
        out += [analyse_sensor(lg, by.get(pred.get(lg["rover"], ""), None), a.xc_gap) for lg in fols]
    if w in ("switch", "all"):
        out += [analyse_switch(lg, a.nominal) for lg in fols]
    if w in ("string", "all"):
        out.append(analyse_string(logs))
    if w in ("safety", "all"):
        out += [analyse_safety(lg) for lg in fols]
    fails = 0
    for o in out:
        v = o.get("verdict", "INFO")
        fails += v == "FAIL"
        head = f"[{v}] {o['test']}" + (f" {o['rover']}" if "rover" in o else "")
        body = {k: val for k, val in o.items() if k not in ("test", "rover", "verdict", "events")}
        print(head + "  " + json.dumps(body, default=str))
    if a.json:
        os.makedirs(os.path.dirname(os.path.abspath(a.json)), exist_ok=True)
        json.dump(dict(files=[lg["name"] for lg in logs], results=out), open(a.json, "w"), indent=1, default=str)
        print(f"evidence record -> {a.json}")
    print(f"\n{len(out)} analyses, {fails} FAIL")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
