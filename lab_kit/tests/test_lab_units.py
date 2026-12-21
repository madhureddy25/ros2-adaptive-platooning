#!/usr/bin/env python3
"""
test_lab_units.py - fast offline checks of the rover runtime (rover_lab) - run on the laptop AND on every Pi.

  1  LD19 protocol: CRC-8 table, packet encode/decode round trip, scan assembly, corrupted packet rejected
  2  cone gap estimator (forward 90.4 +- 15 deg; one stray return cannot move it)
  3  ESP32 telemetry helpers: battery (V / cV), tilt, ticks
  4  safety rules in P4 order (+ C6 V2V-lost-with-LiDAR -> keep going, heartbeat, battery debounce, latch, CAUTION x0.4)
  5  heading hold = the P4 function for forward PWM; reverse keeps the sign
  6  profiles: dip shape, distance governor, T1 steps inside 0.10-0.22 m/s, PWM steps, cut stop
  7  injector delay schedule (P7 ramp) + V2V extra fields / arrival time over UDP loopback
  8  calibration file merge (temporary file) and the campaign plans parse with rover_main's own parser
 11  2026-12-07 review: leader link grading from the first follower message (opt-in, legacy unchanged), new options
     reach the parameters, P9NL command lines and run order unchanged, run states (result vs invalid vs expected)
    python tests/test_lab_units.py
"""
from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import time

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)
sys.path.insert(0, os.path.join(KIT, "laptop"))

import platoonx_ctrl as P  # noqa: E402
from rover_lab import config as C  # noqa: E402
from rover_lab.esp32 import battery_voltage, ticks, tilt_deg  # noqa: E402
from rover_lab.heading import apply_yaw_hold  # noqa: E402
from rover_lab.lidar import LD19Parser, cone_gap, crc8, decode_packet, encode_packet  # noqa: E402
from rover_lab.profiles import Profile  # noqa: E402
from rover_lab.safety import SafetyCore, SafetyInputs  # noqa: E402

RES = []


def check(name, ok, detail=""):
    RES.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


def t1_ld19():
    ok = crc8(b"\x01") == 0x4D and crc8(b"\x02") == 0x9A
    d = [0.5 + 0.01 * k for k in range(12)]
    pkt = encode_packet(80.0, 91.0, d)
    st, en, pts = decode_packet(pkt)
    ok &= abs(st - 80.0) < 1e-9 and abs(en - 91.0) < 1e-9 and all(abs(p[1] - x) < 1e-3 for p, x in zip(pts, d))
    ok &= abs(pts[11][0] - 91.0) < 1e-6 and abs(pts[1][0] - 81.0) < 1e-6
    ps = LD19Parser()
    stream = b""
    for rot in range(3):
        for k in range(30):
            a0 = k * 12.0
            stream += encode_packet(a0, a0 + 11.0, [1.0] * 12)
    bad = bytearray(encode_packet(10.0, 21.0, [1.0] * 12))
    bad[10] ^= 0xFF
    cut = 47 * 10                                     # a corrupted packet between two packets, junk at the start
    scans = ps.feed(b"\x00\x13" + stream[:cut]) + ps.feed(bytes(bad) + stream[cut:])
    ok &= len(scans) == 2 and ps.bad_crc >= 1 and all(len(s) == 360 for s in scans)
    check("1  LD19 CRC / packet round trip / scan assembly / bad CRC rejected", ok,
          f"(scans {len(scans)}, bad crc {ps.bad_crc})")


def t2_cone():
    pts = [(a * 1.0, 2.0, 200) for a in range(360)]
    pts = [(a, (1.0 if 76 <= a <= 105 else d), i) for a, d, i in pts]
    pts.append((90.0, 0.30, 200))                    # one stray return
    g, n = cone_gap(pts, 90.4, 15.0)
    g_min, _ = cone_gap(pts, 90.4, 15.0, estimator="min")
    g_none, _ = cone_gap([(90.0, 0.02, 200)] * 5, 90.4, 15.0)
    check("2  cone gap: robust low median ignores one stray point; min / out-of-range options",
          abs(g - 1.0) < 1e-9 and abs(g_min - 0.30) < 1e-9 and g_none is None, f"(gap {g}, n {n}, min {g_min})")


def t3_telemetry():
    ok = battery_voltage({"v": 11.24}) == 11.24 and abs(battery_voltage({"v": 1124}) - 11.24) < 1e-9
    ok &= battery_voltage({"T": 1001}) is None and battery_voltage({"v": "nan"}) is None
    ok &= tilt_deg({"ax": 0, "ay": 0, "az": 16384}) == 0.0 and abs(tilt_deg({"ax": 16384, "ay": 0, "az": 16384}) - 45) < 1e-9
    ok &= ticks({"odl": 12, "odr": 14}) == (12.0, 14.0) and ticks({"odl": None, "odr": 1}) is None
    check("3  ESP32 helpers: battery V / centivolts, tilt, ticks", ok)


def base_inputs(**kw):
    d = dict(desired_pwm=60, requested="RUN", role="follower", esp_age=0.05, battery_v=11.0, lidar_gap=1.0,
             lidar_valid=True, lidar_age=0.05, est_gap=1.0, pred_age=0.05, fallback_on=True, hb_required=True, hb_age=0.1)
    d.update(kw)
    return SafetyInputs(**d)


def t4_safety():
    cases = [
        (dict(), "MOVE", "OK"),
        (dict(estop=True), "STOP", "OPERATOR_ESTOP"),
        (dict(hb_age=1.5), "STOP", "OPERATOR_LINK_LOST"),
        (dict(hb_required=False, hb_age=99.0), "MOVE", "OK"),
        (dict(loop_overrun=True, loop_period=0.3), "STOP", "CONTROL_LOOP_OVERRUN"),
        (dict(esp_age=0.30), "STOP", "ESP32_TELEMETRY_STALE"),
        (dict(battery_v=None), "STOP", "BATTERY_TELEMETRY_MISSING"),
        (dict(est_gap=0.30), "STOP", "ESTIMATED_GAP_EMERGENCY"),
        (dict(est_gap=0.30, pred_age=0.9), "MOVE", "V2V_LOST_ACC_FALLBACK"),     # stale V2V picture: not used
        (dict(lidar_age=0.6), "STOP", "LIDAR_MISSING_OR_STALE"),
        (dict(lidar_valid=False, lidar_gap=None), "STOP", "LIDAR_NO_VALID_FORWARD_RETURN"),
        (dict(upstream_stop="R1 STOP"), "STOP", "UPSTREAM_STOP"),
        (dict(requested="STOP"), "STOP", "REQUESTED_STOP"),
        (dict(requested="STANDBY", pred_age=math.inf), "STANDBY", "standby"),
        (dict(pred_age=0.8), "MOVE", "V2V_LOST_ACC_FALLBACK"),                    # plan C6
        (dict(pred_age=0.8, fallback_on=False), "STOP", "V2V_TIMEOUT"),           # P4 rule unchanged without fallback
        (dict(pred_age=3.2), "STOP", "V2V_TIMEOUT"),                              # C6 hard limit 3.0 s
        (dict(pred_age=0.8, lidar_valid=False, lidar_gap=None, lidar_required=False), "STOP", "V2V_TIMEOUT"),
        (dict(lidar_gap=0.30), "STOP", "LIDAR_STOP"),
        (dict(lidar_gap=0.50), "CAUTION", "LIDAR_CAUTION"),
        (dict(role="leader", pred_age=math.inf, est_gap=None), "MOVE", "OK"),
    ]
    bad = []
    for kw, state, reason in cases:
        sc = SafetyCore()
        pwm, st, rs = sc.decide(base_inputs(**kw), now=0.0)
        if st != state or reason not in rs:
            bad.append(f"{kw} -> {st} {rs}")
    sc = SafetyCore()
    pwm, st, _ = sc.decide(base_inputs(lidar_gap=0.50), now=0.0)
    caution_ok = pwm == 24
    sc = SafetyCore()
    sc.decide(base_inputs(esp_age=0.3), now=0.0)
    _, st2, rs2 = sc.decide(base_inputs(), now=0.1)
    latch_ok = st2 == "STOP" and rs2.startswith("FAULT_LATCHED: ESP32")
    sc = SafetyCore()
    seq = [sc.decide(base_inputs(battery_v=9.5), now=t)[1] for t in (0.0, 0.5, 0.9)]
    seq.append(sc.decide(base_inputs(battery_v=9.5), now=1.05)[1])
    deb_ok = seq == ["MOVE", "MOVE", "MOVE", "STOP"]
    sc = SafetyCore()
    blip = [sc.decide(base_inputs(battery_v=v), now=t)[1] for t, v in ((0, 9.5), (0.6, 10.5), (1.2, 9.5), (1.8, 9.5))]
    blip_ok = blip == ["MOVE"] * 4
    check("4  safety rules (P4 order + C6 + heartbeat), CAUTION x0.4, latch, battery debounce",
          not bad and caution_ok and latch_ok and deb_ok and blip_ok,
          f"({len(cases)} cases{'; BAD ' + str(bad) if bad else ''}; caution pwm {pwm}; debounce {seq}; blip {blip})")


def p4_apply_yaw_hold(base_pwm, yaw_deg, max_pwm=90):     # verbatim P4 report 5.2
    if base_pwm <= 0:
        return 0, 0
    trim = max(-12, min(12, int(round(2.5 * yaw_deg))))
    return max(0, min(max_pwm, base_pwm + trim)), max(0, min(max_pwm, base_pwm - trim))


def t5_heading():
    ok = all(apply_yaw_hold(b, y) == p4_apply_yaw_hold(b, y) for b in range(0, 91, 3) for y in
             [x / 4.0 for x in range(-30, 31)])
    l, r = apply_yaw_hold(-40, 2.0)
    ok &= l < 0 and r < 0 and l > r and apply_yaw_hold(-5, 10.0)[0] <= 0
    check("5  heading hold identical to P4 for forward PWM; reverse keeps the sign", ok, f"(reverse -40 @ 2 deg -> {l},{r})")


def t6_profiles():
    p = Profile("dip", distance=10.0)
    vs = [p.target(t / 10.0, 0.0, 0.2)[1] for t in range(0, 200)]
    ok = abs(max(vs) - 0.22) < 1e-9 and abs(min(vs[60:120]) - 0.10) < 1e-9 and abs(vs[-1] - 0.22) < 1e-9
    g = Profile("cruise", distance=3.0)
    ok &= g.target(10.0, 2.99, 0.2)[1] < 0.05 and g.target(10.0, 1.0, 0.2)[1] == 0.22
    s = Profile("asteps", distance=50.0, seed=3)
    a_lo = [s.target(2.0 + k, 1.0, 0.05)[1] for k in range(20)]
    s2 = Profile("asteps", distance=50.0, seed=3)
    a_hi = [s2.target(2.0 + k, 1.0, 0.25)[1] for k in range(20)]
    ok &= all(a > 0 for a in a_lo) and all(a < 0 for a in a_hi)
    w = Profile("pwmsteps", distance=10.0)
    ok &= [w.target(t, 0.0, 0.1)[1] for t in (0.5, 3.5, 6.5, 9.5, 12.5, 15.5)] == [30, 45, 60, 75, 90, 0]
    c = Profile("cutstop", distance=10.0, brake_at=6.0)
    ok &= c.target(5.0, 1.0, 0.2)[0] == "v" and c.target(6.1, 1.2, 0.2) == ("pwm", 0, "cut")
    check("6  profiles: dip 0.22->0.10->0.22, distance governor, T1 band, PWM steps, cut stop", ok)


def t7_injector_link():
    inj = P.DisturbanceInjector(seed=1, delay_schedule=[(0, 0.0), (10, 0.3), (12, 0.3), (14, 0.0)])
    ok = abs(inj.delay_at(5) - 0.15) < 1e-9 and inj.delay_at(11) == 0.3 and inj.delay_at(20) == 0.0
    ok &= "delay_schedule" in inj.profile() and P.DisturbanceInjector(seed=1).delay_at(5) == 0.0
    a = P.V2VLink(1, 15991, bind_ip="127.0.0.1", downstream=[("127.0.0.1", 15992)])
    b = P.V2VLink(2, 15992, bind_ip="127.0.0.1")
    try:
        a.send_state(P.V2VMessage(1, 7, 100.0, 1.0, 0.2, 0.0), extra=dict(st="RUN", x=999))
        time.sleep(0.05)
        b.poll(123.4)
        m = b.latest(1)
        ok &= m is not None and m.x == 1.0 and b.latest_extra(1).get("st") == "RUN" and b.arrival_time(1) == 123.4
    finally:
        a.close()
        b.close()
    check("7  injector delay schedule; V2V extra fields + arrival time (loopback)", ok)


def t8_config_campaigns():
    import campaigns as CP
    import rover_main as RM
    fd, p = tempfile.mkstemp(suffix=".json")
    os.close(fd)
    with open(p, "w") as fh:
        json.dump({"R2": {"pwm_per_mps": 300.0, "lidar_offset_m": 0.03, "lidar_port": "/dev/ttyUSB1", "bogus": 1}}, fh)
    cfg = C.load("R2", calib_file=p)
    ok = cfg.drive.pwm_per_mps == 300.0 and cfg.hw.lidar_offset_m == 0.03 and cfg.hw.lidar_port == "/dev/ttyUSB1"
    ok &= "bogus" in cfg.calib_source and C.load("R1", calib_file=p).drive.pwm_per_mps == 263.0
    C.save_calibration("R3", {"pwm_deadband": 12.0}, path=p, note="test")
    ok &= C.load("R3", calib_file=p).drive.pwm_deadband == 12.0 and C.load("R2", calib_file=p).drive.pwm_per_mps == 300
    os.remove(p)
    n = 0
    for name in CP.PLANS:
        for r in CP.plan(name):
            for rv in r.rovers:
                a = RM.build_parser().parse_args(["--rover", rv] + r.argv(rv))
                RM.spec_from_args(a)
                n += 1
    check("8  calibration merge / save; every plan's command line parses with rover_main", ok, f"({n} rover commands)")


def t9_raw_recording():
    """Raw sensor recording: every ESP32 line (rx + tx) and every full LiDAR scan lands in gzip JSON lines,
    a bad line is counted not fatal, the file is readable while still open (sync flush), archive never overwrites."""
    import gzip
    import shutil
    from rover_lab.esp32 import ESP32Link
    from rover_lab.lidar import LD19
    from rover_lab.rawlog import RawRecorder, archive_previous, read_records
    d = tempfile.mkdtemp()
    try:
        p_esp, p_lid = os.path.join(d, "x_R2_esp32.jsonl.gz"), os.path.join(d, "x_R2_lidar.jsonl.gz")
        esp = ESP32Link()
        esp.recorder = RawRecorder(p_esp, flush_s=0.0)
        esp._handle(b'{"T":1001,"L":0,"R":0,"odl":12,"odr":13,"gz":0.5,"ax":0.1,"ay":0,"az":9.8,"v":11.9}')
        esp._handle(b"garbage{")
        esp._handle(b'{"T":1002,"x":1}')
        mid = read_records(p_esp)                       # readable before close
        esp.recorder.close()
        recs = read_records(p_esp)
        ok = len(mid) == 2 and len(recs) == 2 and recs[0]["d"]["gz"] == 0.5 and recs[0]["dir"] == "rx"
        ok &= recs[1]["d"]["T"] == 1002 and all("tm" in r and "tw" in r for r in recs)
        ok &= esp.stats["bad"] == 1 and esp.latest()[0]["odl"] == 12
        hw = C.load("R2").hw
        lid = LD19(hw)
        lid.recorder = RawRecorder(p_lid, flush_s=0.0)
        scan = [(80.0 + k, 0.9, 200) for k in range(21)] + [(270.0, 1.5, 200)]
        lid._on_scan(scan, time.monotonic())
        lid.recorder.close()
        ls = read_records(p_lid)
        ok &= len(ls) == 1 and len(ls[0]["pts"]) == 22 and ls[0]["pts"][0] == [80.0, 900, 200]
        ok &= ls[0]["gap"] is not None and lid.read().valid
        with gzip.open(p_lid, "rb") as fh:                # a plain gzip file anyone can open
            ok &= fh.read().count(b"\n") == 1
        r = RawRecorder(os.path.join(d, "bad", "\0", "f.gz"))   # unopenable path: disabled, never raises
        r.write({"a": 1})
        r.close()
        ok &= not r.enabled
        for fn in ("run7_R1.csv", "run7_R1_meta.json", "run7_R10.csv", "other_R1.csv"):
            open(os.path.join(d, fn), "w").close()
        moved = archive_previous(d, "run7_R1")
        left = sorted(os.listdir(d))
        ok &= sorted(os.path.basename(m) for m in moved) == ["run7_R1.csv", "run7_R1_meta.json"]
        ok &= "run7_R10.csv" in left and "other_R1.csv" in left and "run7_R1.csv" not in left
        ok &= archive_previous(d, "run7_R1") == []
        from rover_lab.rawlog import close_run_recorders, open_run_recorders
        esp2, plain = ESP32Link(), object()
        recs = open_run_recorders(d, "run8_R3", dict(esp32=esp2, lidar=plain))
        esp2._handle(b'{"T":1001,"v":12.1}')
        info = close_run_recorders(recs, dict(esp32=esp2, lidar=plain))
        ok &= list(recs) == ["esp32"] and esp2.recorder is None and info["esp32"]["records"] == 1
        ok &= os.path.exists(os.path.join(d, "run8_R3_esp32.jsonl.gz"))
    finally:
        shutil.rmtree(d, ignore_errors=True)
    check("9  raw recording: ESP32 rx/tx + full LiDAR scans to gzip JSONL; re-runs archived, never overwritten", ok)


FAKE_LIDAR_MODULE = '''
import time
class LidarModule:                      # same get_forward_gap_info() keys as rover/lidar_module.py (P3)
    def __init__(self):
        self.gap, self.t_scan, self.frames = 1.0, None, 0
    def start(self):
        return True
    def stop(self):
        pass
    def get_forward_gap_info(self, max_staleness=0.5):
        now = time.monotonic()
        age = (now - self.t_scan) if self.t_scan else float("inf")
        stale = age > max_staleness
        gap = self.gap if not stale else None
        return {"gap_m": gap, "valid": gap is not None and not stale, "stale": stale,
                "scan_age": round(age, 3), "frames": self.frames}
class LidarModuleTS(LidarModule):       # a module that reports a timestamp instead (older adapter path)
    def get_forward_gap_info(self, max_staleness=0.5):
        return {"gap_m": self.gap, "valid": True, "stale": False, "timestamp": self.t_scan}
'''


def t10_lab_lidar():
    import shutil
    import types
    from rover_lab.lidar import LabLidar
    d = tempfile.mkdtemp(prefix="lablidar_")
    with open(os.path.join(d, "fake_p3_lidar_module.py"), "w") as fh:
        fh.write(FAKE_LIDAR_MODULE)
    try:
        hw = types.SimpleNamespace(lab_lidar_path=d, lab_lidar_module="fake_p3_lidar_module",
                                   lab_lidar_class="LidarModule")
        lid = LabLidar(hw)
        m = lid.m
        m.t_scan = time.monotonic() - 0.15
        r1 = lid.read()
        r1b = lid.read()                                  # the same revolution, read again
        m.t_scan += 0.10                                  # the next revolution, with the SAME gap to the millimetre
        r2 = lid.read()
        ok = r1.valid and abs(r1.gap - 1.0) < 1e-9 and 0.10 <= r1.age <= 0.30
        ok &= r1b.stamp == r1.stamp and r2.stamp != r1.stamp and r2.valid and r2.age < r1.age
        m.t_scan = time.monotonic() - 0.8                 # stale (> 0.5 s)
        r3 = lid.read()
        ok &= (not r3.valid) and r3.gap is None and r3.age > 0.5
        m.t_scan = None                                   # no revolution yet
        r4 = lid.read()
        ok &= (not r4.valid) and r4.age > 0.5
        hw2 = types.SimpleNamespace(lab_lidar_path=d, lab_lidar_module="fake_p3_lidar_module",
                                    lab_lidar_class="LidarModuleTS")
        lt = LabLidar(hw2)
        lt.m.t_scan = 100.0
        s1 = lt.read()
        lt.m.t_scan = 100.1
        s2 = lt.read()
        ok &= s1.valid and s2.stamp != s1.stamp
    finally:
        if d in sys.path:
            sys.path.remove(d)
        sys.modules.pop("fake_p3_lidar_module", None)
        shutil.rmtree(d, ignore_errors=True)
    check("10 LabLidar on the P3 LidarModule API: age = scan_age, a new revolution counts even with a repeated gap, "
          "stale -> invalid", ok, f"(ages {r1.age:.3f} / {r2.age:.3f} / {r3.age:.2f} s)")


def t11_review_20261207():
    import shutil
    from dataclasses import replace
    import campaigns as CP
    import rover_main as RM
    import seed_check as SC
    from rover_lab.node import build_params
    ok = True
    caps_of = {}
    for wait in (False, True):                      # 3 s with no follower heard, then 3 s of fresh messages
        lc = P.LeaderController(replace(P.ROVER, leader_wait_first_msg=wait))
        for k in range(30):
            lc.step(k * 0.1, 0.1, 0.0, 0.22, None)
        caps = []
        for k in range(30, 60):
            lc.step(k * 0.1, 0.1, 0.1, 0.22, P.V2VMessage(1, k, k * 0.1 - 0.05, 0.0, 0.1, 0.0))
            caps.append(lc.cap.v_cap)
        caps_of[wait] = min(caps)
        ok &= (min(caps) >= 0.22 - 1e-9 and lc.est.band == "NORMAL") if wait else (min(caps) < 0.20)
    a = RM.build_parser().parse_args(["--rover", "R1", "--run-id", "x", "--envelope-start", "first-msg",
                                      "--hdot-max", "100"])
    prm = build_params(RM.spec_from_args(a), C.load("R1"))
    ok &= prm.leader_wait_first_msg and prm.hdot_max == 100.0
    prm0 = build_params(RM.spec_from_args(RM.build_parser().parse_args(["--rover", "R1", "--run-id", "x"])),
                        C.load("R1"))
    ok &= (not prm0.leader_wait_first_msg) and prm0.hdot_max == 0.20
    r = next(x for x in CP.plan("P9NL", seeds=[4]) if x.run_id == "p9nl_sscacc_deg_s4")
    ok &= r.argv("R2") == ["--run-id", "p9nl_sscacc_deg_s4", "--stage", "P9NL", "--cond", "deg", "--distance", "3.0",
                           "--profile", "dip", "--strategy", "sscacc", "--inject-delay", "0.1", "--inject-loss",
                           "0.05", "--seed", "4", "--fallback", "off"] and r.argv("R1")[-2:] == ["--strategy", "sscacc"]
    first = {k: CP.ordered(CP.plan("P9NL", seeds=[k]))[0].run_id for k in (1, 2, 3)}
    ok &= first == {1: "p9nl_baseline_nom_s1", 2: "p9nl_sscacc_nom_s2", 3: "p9nl_consensus_nom_s3"}
    ok &= all(x.arm for name in CP.PLANS for x in CP.plan(name))
    d = tempfile.mkdtemp(prefix="states_")
    try:
        def put(run_id, **outs):
            for rv, (oc, why) in outs.items():
                with open(os.path.join(d, f"{run_id}_{rv}_summary.json"), "w") as fh:
                    json.dump(dict(outcome=oc, reason=why), fh)
        put("a", R1=("DONE", "DONE"), R2=("DONE", "DONE"), R3=("DONE", "DONE"))
        put("b", R1=("DONE", "DONE"), R2=("STOP", "V2V_TIMEOUT (0.649s)"), R3=("STOP", "UPSTREAM_STOP (R2 STOP)"))
        put("c", R1=("DONE", "DONE"), R2=("GATE_FAIL", "START_GATE: battery"), R3=("ABORT", "NO_START"))
        put("d", R1=("STOP", "OPERATOR_ESTOP"), R2=("STOP", "OPERATOR_ESTOP"), R3=("STOP", "OPERATOR_ESTOP"))
        put("e", R1=("DONE", "DONE"), R2=("STOP", "V2V_TIMEOUT (0.62s)"), R3=("STOP", "V2V_TIMEOUT (0.60s)"))
        put("f", R1=("DONE", "DONE"), R2=("DONE", "DONE"))
        put("g", R1=("DONE", "DONE"), R2=("STOP", "FAULT_LATCHED: LOW_BATTERY (9.80V < 9.90V)"), R3=("DONE", "DONE"))
        p8 = next(x for x in CP.plan("P8", seeds=[1]) if x.run_id == "p8_fboff_bo15_s1")
        got = {k: SC.run_state(os.path.join(d, k)) for k in "abcdfg"}
        got["e"] = SC.run_state(os.path.join(d, "e"), p8.rovers, p8.check)
        got["z"] = SC.run_state(os.path.join(d, "z"))
        ok &= got == dict(a="DONE", b="STOP", c="INVALID", d="INVALID", e="AS EXPECTED", f="INCOMPLETE",
                          g="INVALID", z="")
    finally:
        shutil.rmtree(d, ignore_errors=True)
    check("11 2026-12-07 review: leader grades its link from the first follower message (opt-in), --envelope-start / "
          "--hdot-max reach the parameters, P9NL unchanged, run states", ok,
          f"(leader cap min: legacy {caps_of[False]:.3f}, first-msg {caps_of[True]:.3f} m/s; states {got})")


def main():
    t1_ld19()
    t2_cone()
    t3_telemetry()
    t4_safety()
    t5_heading()
    t6_profiles()
    t7_injector_link()
    t8_config_campaigns()
    t9_raw_recording()
    t10_lab_lidar()
    t11_review_20261207()
    print(f"\nLAB UNITS: {'ALL PASS' if all(RES) else 'SOME FAIL'} ({sum(RES)}/{len(RES)})")
    return 0 if all(RES) else 1


if __name__ == "__main__":
    sys.exit(main())
