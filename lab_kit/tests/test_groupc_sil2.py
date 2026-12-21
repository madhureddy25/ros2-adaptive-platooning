#!/usr/bin/env python3
"""
test_groupc_sil2.py - software-in-the-loop checks of the Group C add-ons other than the election (that one is
test_groupc_sil.py), with the real RoverNode code and simulated rover physics. Every add-on is OFF by default.

Heading-hold integral (option --yaw-ki; the sim's optional yaw model: the rover needs PWM L - R = 10 to go straight):
  Y1  option off: P-only hold keeps a steady (measured) yaw error ~ d / (2 kp) = 1.43 deg; no yaw_i column
  Y2  --yaw-ki 2: the measured yaw error goes to ~0, the I trim settles near d / 2 = 5 PWM, yaw_i logged, ki in the
      run spec
  The true sideways drift is printed, not checked: it also depends on the gyro heading-estimate error (bias estimate,
  0.15 deg/s deadband, noise, 10 Hz sampling of the start transient), which no heading controller can see. Measured
  2026-12-21 over 8 seeds: mean drift +6.7 cm (off) -> +1.6 cm (on), mean |drift| 6.7 -> 4.4 cm, on-range -5.8...+10.1.
  (First version of Y1/Y2 also checked the true drift of one run; changed after that 8-seed measurement.)
Lift fault, scenario 9A (plan LIFT, --lift-monitor on; the sim lifts R2 at 6 s: body held, wheels still turning):
  F1  lift: R2 STOP LIFT_FAULT 0.5-1.2 s after the lift, R3 STOP UPSTREAM_STOP, R1 DONE, no contact; R2's wheels
      stopped after the latch
  F2  no lift (plan cond nolift, and a dip + brake profile): everyone DONE, no LIFT_FAULT
  F3  monitor off, same lift: no LIFT_FAULT; R2's wheels still turning 2 s after the lift (what the monitor adds)
Rear join, scenario 7 (plan JOIN: R3 starts 1.8 m behind R2, --join candidate; R1 --join admit):
  JG  good link: R3 REQUEST -> ACCEPTED (h 0.5) -> ADMITTED, R1 RX -> RESPONSE -> ACK; R3 drives ACC before the
      admission and CACC after it; everyone DONE, no contact
  JD  degraded link (R3 hears 0.05 s late; first 0.18 s, then 0.13 s, see join.py): admitted; h 0.8 when the
      reported median age is above 0.12 s (DEGRADED), else 0.5; age within 0.10-0.25 s (never POOR)
  JP  poor link (0.32 s late): deferred (>= 2), never admitted, R3 stays on ACC; everyone DONE, no contact
Rejoin, scenario 2 part 2 (plan REJOIN, --order R2,R3,R1: R2 leads, R1 starts 1.8 m behind R3 and rejoins):
  RJ  R1 admitted by R2 at the tail; everyone DONE in the order R2, R3, R1; no contact
Combined, scenario 3 (plan COMBINED, one run; the rejoin part is the separate REJOIN run - no overtaking on the rovers):
  CB  followers hear 0.05 s late; R1 silent from 6 s -> R2 promoted once (6.0-6.8 s), R3 follows R2; R3 lifted at 9 s
      -> R3 STOP LIFT_FAULT 0.5-1.3 s later; R1 and R2 DONE; no contact
Road events (plan ROAD: leader --road-events rule|scripted, stop line 1.5 m, zone 2.0-3.0 m at 0.12 m/s, box 3.5 m):
  RR  rule-aware: R1 stops at the line (+-5 cm), dwells >= 2 s, zone <= 0.135 m/s, stops 0.70-0.85 m before the box
      without the safety caution; everyone DONE, no contact
  RS  scripted (the current leader): passes the line and the zone at cruise; the safety floor stops it at the box:
      CAUTION (gap < 0.65 m, not latched), standstill between 0.35 and 0.65 m, everyone DONE at the time limit, no
      contact. (First written as "R1 STOP LIDAR_STOP": the SIL showed the caution-zone stall instead, see ROAD plan.)

    python tests/test_groupc_sil2.py            (all checks)
    python tests/test_groupc_sil2.py Y1 Y2      (selected checks)
"""
from __future__ import annotations

import csv
import os
import sys
import tempfile

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)
sys.path.insert(0, os.path.join(KIT, "sil"))
sys.path.insert(0, os.path.join(KIT, "laptop"))

import sil_platoon as S  # noqa: E402

LOG = tempfile.mkdtemp(prefix="groupc_sil2_")
RES = []
CHECKS = {}
SHARED = {}


def check(name, ok, detail=""):
    RES.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


def case(key):
    def deco(fn):
        CHECKS[key] = fn
        return fn
    return deco


def header(run_id, rover):
    with open(os.path.join(LOG, f"{run_id}_{rover}.csv"), newline="") as fh:
        for line in fh:
            if not line.startswith("#"):
                return next(csv.reader([line]))
    return []


def last_rows(run_id, rover, n=30, vmin=0.15):
    """The last n rows while DRIVING (RUN, v > vmin). 2026-12-21: first the last n CSV rows, which include ~2 s of
    standstill after DONE where the I term is frozen and the yaw estimate drifts with gyro noise (one Y2 run: 0.38 deg
    over those rows, 0.04 deg over the driving rows) - that measured the stop, not the steady heading error."""
    with open(os.path.join(LOG, f"{run_id}_{rover}.csv"), newline="") as fh:
        rows = list(csv.DictReader(l for l in fh if not l.startswith("#")))
    drv = [r for r in rows if r.get("phase", "").startswith("RUN") and float(r.get("v") or 0) > vmin]
    return drv[-n:]


def lane_run(run_id, extra=()):
    """R2 alone on the lane, cruise 3 m; sim yaw model: 1 deg/s per PWM of L - R, needs L - R = +10 to go straight."""
    w = S.SimWorld(names=["R2"])
    ro = w.r["R2"]
    ro.yaw_gain, ro.steer_asym = 1.0, 10.0
    c = ["--run-id", run_id, "--log-dir", LOG, "--quiet", "--solo", "--profile", "cruise", "--distance", "3.0",
         "--heartbeat", "off", "--autostart", "2"] + list(extra)
    res = S.run({"R2": c}, world=w, heartbeat=False, timeout=60)
    return res, ro


@case("Y1")
def y1():
    res, ro = lane_run("sil2_yaw_off")
    s = res["summaries"]["R2"] or {}
    cols = header("sil2_yaw_off", "R2")
    yaw_tail = [float(r["yaw_deg"]) for r in last_rows("sil2_yaw_off", "R2") if r.get("yaw_deg") not in ("", None)]
    m = sum(yaw_tail) / len(yaw_tail) if yaw_tail else float("nan")
    SHARED["y_off"] = ro.y
    ok = s.get("outcome") == "DONE" and "yaw_i" not in cols and 1.0 < m < 2.0
    check("Y1 heading option off: P-only steady measured yaw error ~1.4 deg, no yaw_i column", ok,
          f"({s.get('outcome')}, mean logged yaw {m:+.2f} deg (d / 2kp = {10 / 7:.2f}), true yaw {ro.yaw:+.2f} deg, "
          f"sideways {100 * ro.y:+.1f} cm, yaw_i column {'yaw_i' in cols})")


@case("Y2")
def y2():
    if "y_off" not in SHARED:
        y1()
    res, ro = lane_run("sil2_yaw_ki2", ["--yaw-ki", "2.0"])
    s = res["summaries"]["R2"] or {}
    cols = header("sil2_yaw_ki2", "R2")
    tail = last_rows("sil2_yaw_ki2", "R2")
    yaw_tail = [float(r["yaw_deg"]) for r in tail if r.get("yaw_deg") not in ("", None)]
    yi_tail = [float(r["yaw_i"]) for r in tail if r.get("yaw_i") not in ("", None)]
    m = sum(abs(x) for x in yaw_tail) / len(yaw_tail) if yaw_tail else float("nan")
    meta_ki = None
    try:
        import json
        with open(os.path.join(LOG, "sil2_yaw_ki2_R2_meta.json")) as fh:
            meta_ki = json.load(fh)["spec"].get("yaw_ki")
    except Exception:
        pass
    y_off = SHARED["y_off"]
    ok = s.get("outcome") == "DONE" and "yaw_i" in cols and m < 0.3
    ok &= meta_ki == 2.0 and bool(yi_tail) and 3.5 <= yi_tail[-1] <= 6.5
    check("Y2 --yaw-ki 2: measured yaw error ~0, I trim ~ d/2, yaw_i logged, ki in the run spec", ok,
          f"({s.get('outcome')}, mean |logged yaw| {m:.2f} deg, true yaw {ro.yaw:+.2f} deg, sideways "
          f"{100 * ro.y:+.1f} cm vs {100 * y_off:+.1f} cm off, yaw_i at the end "
          f"{yi_tail[-1] if yi_tail else None} PWM, meta yaw_ki {meta_ki})")


def plan_run(plan, cond, seed=1):
    import campaigns as CP
    r = next(x for x in CP.plan(plan, seeds=[seed]) if x.cond == cond)
    return r, {n: r.argv(n, log_dir=LOG, sil=True) for n in r.rovers}


def outcomes(res):
    return {n: ((s or {}).get("outcome"), str((s or {}).get("reason", ""))[:40]) for n, s in res["summaries"].items()}


def events(res, rover, name):
    return [e for e in ((res["summaries"].get(rover) or {}).get("events", [])) if e.get("event") == name]


def rows_all(run_id, rover):
    with open(os.path.join(LOG, f"{run_id}_{rover}.csv"), newline="") as fh:
        return list(csv.DictReader(l for l in fh if not l.startswith("#")))


def wheel_speed_at(run_id, rover, t_run):
    """R2's logged wheel speed v at t_run (s after its first RUN row)."""
    rows = [r for r in rows_all(run_id, rover) if r.get("phase", "").startswith(("RUN", "DONE", "STOP"))]
    if not rows:
        return None
    t0 = float(rows[0]["t"])
    best = min(rows, key=lambda r: abs(float(r["t"]) - t0 - t_run))
    return float(best["v"])


@case("F1")
def f1():
    r, argv = plan_run("LIFT", "lift")
    res = S.run(argv, timeout=60, **r.sil_kwargs())
    o = outcomes(res)
    bad = r.check(res["summaries"], res["contact"])
    ev = events(res, "R2", "LIFT_FAULT")
    t_lift = r.sil_world["lift"][1]
    lat = (ev[0]["event_t_run"] - t_lift) if ev else None
    v_after = wheel_speed_at(r.run_id, "R2", t_lift + 2.5)
    ok = not bad and lat is not None and 0.5 <= lat <= 1.2 and v_after is not None and abs(v_after) < 0.02
    check("F1 lift: R2 STOP LIFT_FAULT 0.5-1.2 s after the lift, R3 UPSTREAM_STOP, R1 DONE, wheels stopped", ok,
          f"({o}; latency {None if lat is None else round(lat, 2)} s; {ev[0]['reason'] if ev else ''}; R2 wheel v "
          f"2.5 s after the lift {v_after}; true min gap {res['true_min_gap']}; problems {bad})")


@case("F2")
def f2():
    r, argv = plan_run("LIFT", "nolift")
    res = S.run(argv, timeout=60, **r.sil_kwargs())
    o1, b1 = outcomes(res), r.check(res["summaries"], res["contact"])
    lf1 = sum(len(events(res, n, "LIFT_FAULT")) for n in r.rovers)
    argv2 = {n: [("dip" if x == "cruise" else x) for x in a] for n, a in argv.items()}
    argv2["R1"] = [("brake" if x == "dip" else x) for x in argv2["R1"]] + ["--brake-at", "9", "--brake-decel", "-0.6"]
    res2 = S.run(argv2, timeout=60)
    o2 = outcomes(res2)
    lf2 = sum(len(events(res2, n, "LIFT_FAULT")) for n in r.rovers)
    ok = not b1 and lf1 == 0 and lf2 == 0 and all(v[0] == "DONE" for v in o2.values()) and not res2["contact"]
    check("F2 no lift (cruise; leader brake -0.6 m/s^2): everyone DONE, no LIFT_FAULT", ok,
          f"(cruise {o1}; brake {o2}; LIFT_FAULT events {lf1} / {lf2})")


@case("F3")
def f3():
    r, argv = plan_run("LIFT", "lift")
    argv = {n: list(a) for n, a in argv.items()}
    for n in argv:
        i = argv[n].index("--lift-monitor")
        argv[n][i + 1] = "off"
    res = S.run(argv, timeout=60, **r.sil_kwargs())
    o = outcomes(res)
    lf = sum(len(events(res, n, "LIFT_FAULT")) for n in r.rovers)
    t_lift = r.sil_world["lift"][1]
    v_after = wheel_speed_at(r.run_id, "R2", t_lift + 2.0)
    ok = lf == 0 and v_after is not None and v_after > 0.10 and not res["contact"]
    check("F3 monitor off, same lift: no LIFT_FAULT, R2's wheels still turning 2 s after the lift", ok,
          f"({o}; R2 wheel v 2 s after the lift {v_after}; true min gap {res['true_min_gap']})")


def join_events(res, rover):
    return [e for e in ((res["summaries"].get(rover) or {}).get("events", [])) if str(e.get("event", "")).startswith("JOIN_")]


def modes(run_id, rover):
    rows = [r for r in rows_all(run_id, rover) if r.get("phase", "").startswith("RUN")]
    t0 = float(rows[0]["t"])
    return [(float(r["t"]) - t0, r.get("mode", ""), r.get("lidar_gap", "")) for r in rows]


def _join_case(plan, cond, cand, admit, extra_cand=()):
    r, argv = plan_run(plan, cond)
    argv = {n: list(a) for n, a in argv.items()}
    argv[cand] += list(extra_cand)
    res = S.run(argv, timeout=70, **r.sil_kwargs())
    ec, ea = join_events(res, cand), join_events(res, admit)
    adm = [e for e in ec if e["event"] == "JOIN_ADMITTED"]
    t_adm = adm[0]["event_t_run"] if adm else None
    ms = modes(r.run_id, cand)
    before = {m for t, m, g in ms if t_adm is not None and t < t_adm - 0.2} if t_adm else {m for t, m, g in ms}
    after = {m for t, m, g in ms if t_adm is not None and t > t_adm + 0.3}
    return r, res, ec, ea, adm, before, after


@case("JG")
def jg():
    r, res, ec, ea, adm, before, after = _join_case("JOIN", "good", "R3", "R1")
    bad = r.check(res["summaries"], res["contact"])
    ok = (not bad and [e["event"] for e in ec] == ["JOIN_REQUEST", "JOIN_ACCEPTED", "JOIN_ADMITTED"]
          and [e["event"] for e in ea] == ["JOIN_REQUEST_RX", "JOIN_RESPONSE", "JOIN_ACK"] and adm[0]["h"] == 0.5
          and before == {"ACC"} and after == {"CACC"})
    req = next((e for e in ec if e["event"] == "JOIN_REQUEST"), {})
    check("JG rear join, good link: R3 admitted at h 0.5 (ACC before, CACC after), everyone DONE, no contact", ok,
          f"({outcomes(res)}; R3 {[(e['event'][5:], e.get('event_t_run')) for e in ec]}; request gap {req.get('gap')} "
          f"m dv {req.get('dv')} age {req.get('age')}; handshake {adm[0].get('handshake_s') if adm else None} s; "
          f"modes before {before} after {after}; true min gap {res['true_min_gap']}; problems {bad})")


@case("JD")
def jd():
    r, res, ec, ea, adm, before, after = _join_case("JOIN", "degraded", "R3", "R1")
    req = [e for e in ec if e["event"] == "JOIN_REQUEST"]
    age = req[-1].get("age") if req else None
    h_want = 0.8 if (age is not None and age > 0.12) else 0.5
    ok = (not r.check(res["summaries"], res["contact"]) and bool(adm) and after == {"CACC"} and age is not None
          and 0.10 <= age <= 0.25 and adm[0]["h"] == h_want)
    check("JD rear join, degraded link (0.05 s): admitted, h matches the reported age's band (0.8 above 0.12 s)", ok,
          f"({outcomes(res)}; reported median age {age} s -> h {adm[0]['h'] if adm else None}; "
          f"R3 {[(e['event'][5:], e.get('h') or e.get('why')) for e in ec]}; true min gap {res['true_min_gap']})")


@case("JP")
def jp():
    r, res, ec, ea, adm, before, after = _join_case("JOIN", "good", "R3", "R1", ["--inject-delay", "0.32"])
    o = outcomes(res)
    dfr = [e for e in ec if e["event"] == "JOIN_DEFERRED"]
    ok = (len(dfr) >= 2 and not adm and before == {"ACC"} and all(v[0] == "DONE" for v in o.values())
          and not res["contact"] and min(res["true_min_gap"].values()) > 0.35
          and all("POOR link" in str(e.get("why")) for e in dfr))      # every failed criterion is named
    check("JP rear join, poor link (0.32 s): deferred, never admitted, R3 stays on ACC, everyone DONE", ok,
          f"({o}; deferred {len(dfr)} x, why {dfr[0].get('why') if dfr else None}; modes {before}; "
          f"true min gap {res['true_min_gap']})")


@case("RJ")
def rj():
    r, res, ec, ea, adm, before, after = _join_case("REJOIN", "rejoin", "R1", "R2")
    bad = r.check(res["summaries"], res["contact"])
    ok = (not bad and bool(adm) and adm[0]["h"] == 0.5 and before == {"ACC"} and after == {"CACC"}
          and [e["event"] for e in ea] == ["JOIN_REQUEST_RX", "JOIN_RESPONSE", "JOIN_ACK"]
          and list(res["true_min_gap"]) == ["R3", "R1"])
    check("RJ rejoin at the tail (order R2, R3, R1): R1 admitted by R2, everyone DONE, no contact", ok,
          f"({outcomes(res)}; R1 {[(e['event'][5:], e.get('event_t_run')) for e in ec]}; true min gap "
          f"{res['true_min_gap']}; problems {bad})")


def leader_course(run_id):
    """R1's rows in RUN: [(x, v, lidar_gap, safety_state)]."""
    rows = [r for r in rows_all(run_id, "R1") if r.get("phase", "").startswith("RUN")]
    return [(float(r["x"]), float(r["v"]), float(r["lidar_gap"]) if r.get("lidar_gap") else None,
             r.get("safety_state", "")) for r in rows]


@case("CB")
def cb():
    r, argv = plan_run("COMBINED", "combined")
    res = S.run(argv, timeout=80, **r.sil_kwargs())
    bad = r.check(res["summaries"], res["contact"])
    ev = {n: [e for e in ((res["summaries"].get(n) or {}).get("events", []))] for n in r.rovers}
    prom = [e for e in ev["R2"] if e["event"] == "ELECTION_PROMOTE"]
    lift = [e for e in ev["R3"] if e["event"] == "LIFT_FAULT"]
    r3el = [e["event"][9:] for e in ev["R3"] if e["event"].startswith("ELECTION_")]
    t_l = r.sil_world["lift"][1]
    lat = (lift[0]["event_t_run"] - t_l) if lift else None
    ok = (not bad and len(prom) == 1 and 6.0 < prom[0]["event_t_run"] < 6.8 and r3el and lat is not None
          and 0.5 <= lat <= 1.3 and min(res["true_min_gap"].values()) > 0.35)
    check("CB combined: degraded link + R1 dropout -> R2 promoted, then R3 lifted -> R3 LIFT_FAULT; R1, R2 DONE", ok,
          f"({outcomes(res)}; R2 promote {prom[0]['event_t_run'] if prom else None} s; R3 election {r3el}; lift "
          f"latency {None if lat is None else round(lat, 2)} s; true min gap {res['true_min_gap']}; problems {bad})")


@case("RR")
def rr():
    r, argv = plan_run("ROAD", "rule")
    res = S.run(argv, timeout=80, **r.sil_kwargs())
    bad = r.check(res["summaries"], res["contact"])
    ev = {e["event"]: e for e in ((res["summaries"].get("R1") or {}).get("events", []))}
    line, rel, obs = (ev.get(k, {}) for k in ("ROAD_STOP_LINE", "ROAD_STOP_RELEASED", "ROAD_OBSTACLE_STOP"))
    course = leader_course(r.run_id)
    caution = sum(1 for x, v, g, s in course if s != "MOVE")
    rows = [r_ for r_ in rows_all(r.run_id, "R1") if r_.get("phase", "").startswith("RUN")]
    tx = [(float(q["t"]), float(q["x"])) for q in rows]
    vz = [(tx[i][1] - tx[i - 5][1]) / (tx[i][0] - tx[i - 5][0]) for i in range(5, len(tx)) if 2.0 <= tx[i][1] <= 3.0]
    i_in = next((i for i in range(5, len(tx)) if tx[i][1] >= 2.0), None)
    v_in = (tx[i_in][1] - tx[i_in - 5][1]) / (tx[i_in][0] - tx[i_in - 5][0]) if i_in else None
    ok = (not bad and line and abs(line.get("error_m", 9)) <= 0.05 and rel.get("dwell_s", 0) >= 2.0
          and vz and max(vz) <= 0.135 and v_in is not None and 0.08 <= v_in <= 0.135
          and obs and 0.70 <= obs.get("gap_m", 0) <= 0.85 and caution == 0 and min(res["true_min_gap"].values()) > 0.35)
    check("RR road events, rule-aware leader: line, dwell, zone, box stop outside the caution; all DONE", ok,
          f"({outcomes(res)}; line error {line.get('error_m')} m, dwell {rel.get('dwell_s')} s, zone max 0.5-s speed "
          f"{max(vz) if vz else None:.3f} m/s, entry {v_in if v_in is None else round(v_in, 3)} m/s, box gap "
          f"{obs.get('gap_m')} m, R1 rows not MOVE {caution}; true min gap {res['true_min_gap']}; problems {bad})")


@case("RS")
def rs():
    r, argv = plan_run("ROAD", "scripted")
    res = S.run(argv, timeout=80, **r.sil_kwargs())
    bad = r.check(res["summaries"], res["contact"])
    course = leader_course(r.run_id)
    v_line = min((v for x, v, g, s in course if 1.2 <= x <= 1.55), default=None)
    v_zone = max((v for x, v, g, s in course if 2.0 <= x <= 3.0), default=None)
    caution = sum(1 for x, v, g, s in course if s == "CAUTION")
    g_end = course[-1][2] if course else None
    ok = (not bad and v_line is not None and v_line > 0.15 and v_zone is not None and v_zone > 0.18 and caution > 0
          and g_end is not None and 0.35 < g_end < 0.65 and min(res["true_min_gap"].values()) > 0.35)
    check("RS road events, scripted leader: ignores line and zone, the caution zone stops it at the box", ok,
          f"({outcomes(res)}; min speed at the line {v_line}, max speed in the zone {v_zone}; CAUTION rows {caution}, "
          f"final box gap {g_end}; true min gap {res['true_min_gap']}; problems {bad})")


def main() -> int:
    keys = [k.upper() for k in sys.argv[1:]] or list(CHECKS)
    for k in keys:
        try:
            CHECKS[k]()
        except Exception as e:                       # a crash is a FAIL, not an abort
            check(k, False, f"EXCEPTION {e!r}")
    n_fail = RES.count(False)
    print(f"\n{len(RES)} checks, {n_fail} FAIL; logs in {LOG}")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
