#!/usr/bin/env python3
"""
preflight.py - T0 pre-flight check of ONE rover (plan checklist E2). Never drives the motors (sends PWM 0 only).

    python3 hw_tests/preflight.py --rover R2                 # ~10 s
    python3 hw_tests/preflight.py --rover R2 --with-tests    # + offline test suites + T9 compute load (~1-3 min)

Checks: code + pyserial; calibration block; ESP32 telemetry rate / fields / battery vs the start gate; LiDAR scan rate,
forward return and rear return; clock (chrony, or the software sync to R1); network reachability of the other
rovers; the V2V / operator ports are free (no old rover_main still running); disk space for logs.
Last line: PREFLIGHT {json} (the laptop orchestrator reads it). Exit 0 = no FAIL.
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
import time

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

from rover_lab import config as C  # noqa: E402

RES = []


def rec(name, status, detail=""):
    RES.append(dict(check=name, status=status, detail=detail))
    print(f"[{status:4s}] {name:28s} {detail}", flush=True)


def check_ports(cfg):
    busy = []
    for port in (cfg.v2v_port, cfg.op_port):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("0.0.0.0", port))
        except OSError:
            busy.append(port)
        finally:
            s.close()
    rec("UDP ports free", "FAIL" if busy else "PASS",
        f"in use: {busy} - an old rover_main / P4 script is still running (kill it)" if busy
        else f"{cfg.v2v_port}, {cfg.op_port}")


def ping(ip):
    try:
        out = subprocess.run(["ping", "-c", "3", "-W", "1", ip], capture_output=True, text=True, timeout=6).stdout
        for line in out.splitlines():
            if "min/avg/max" in line:
                return line.split("=")[1].split("/")[1]
        return None
    except Exception:
        return None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="T0 pre-flight of one rover")
    ap.add_argument("--rover", required=True, choices=list(C.ORDER))
    ap.add_argument("--with-tests", action="store_true")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--lidar", default=None, choices=["ld19", "lab", "none"])
    ap.add_argument("--laptop", default=None, help="laptop IP to ping")
    a = ap.parse_args(argv)
    ov = {"lidar_backend": a.lidar} if a.lidar else None
    cfg = C.load(a.rover, overrides=ov)
    rec("python", "PASS", platform.python_version())
    try:
        import platoonx_ctrl as P  # noqa: F401
        rec("platoonx_ctrl import", "PASS", f"{len(P.STRATEGIES_V3)} strategies")
    except Exception as e:
        rec("platoonx_ctrl import", "FAIL", repr(e))
    try:
        import serial
        rec("pyserial", "PASS", getattr(serial, "__version__", "?"))
    except Exception:
        rec("pyserial", "FAIL", "pip3 install pyserial")
    cal = C.read_calibration().get(a.rover, {})
    rec("calibration block", "PASS" if cal else "WARN",
        f"pwm_per_mps {cfg.drive.pwm_per_mps}, deadband {cfg.drive.pwm_deadband}, lidar offset "
        f"{cfg.hw.lidar_offset_m} m (source {cfg.calib_source})")
    if cfg.drive.pwm_per_mps == 263.0 and cfg.drive.pwm_deadband == 10.0:
        rec("PWM map calibrated (C5)", "WARN", "still the one-point default 263 / 10 - run C5 before CACC runs")
    check_ports(cfg)
    # ---------------- ESP32
    from rover_lab.esp32 import ESP32Link, battery_voltage, ticks, tilt_deg
    esp = ESP32Link(cfg.hw.esp32_port, cfg.hw.esp32_baud, cfg.hw.esp32_init)
    batt = None
    try:
        ok = esp.start()
        if not ok:
            rec("ESP32 telemetry", "FAIL", f"no T:1001 on {cfg.hw.esp32_port}")
        else:
            t0 = time.monotonic()
            while time.monotonic() - t0 < a.seconds:
                esp.drive(0, 0)
                time.sleep(0.1)
            tel, age = esp.latest()
            hz = esp.rate_hz(a.seconds)
            rec("ESP32 telemetry rate", "PASS" if hz >= 10 else "FAIL", f"{hz:.1f} Hz, age {age * 1000:.0f} ms")
            tk = ticks(tel)
            rec("ESP32 odometry fields", "PASS" if tk else "FAIL", f"odl/odr {tk}")
            rec("ESP32 gyro gz", "PASS" if tel and "gz" in tel else "WARN", f"gz {tel.get('gz') if tel else None}")
            batt = battery_voltage(tel)
            s = cfg.safety
            st = "FAIL" if (batt is None or batt < s.battery_min_v) else ("WARN" if batt < s.battery_start_v else "PASS")
            rec("battery", st, f"{batt} V (start gate {s.battery_start_v} V, cutoff {s.battery_min_v} V)")
            tl = tilt_deg(tel)
            rec("tilt", "PASS" if tl is not None and tl < 10 else "WARN", f"{tl if tl is None else round(tl, 1)} deg")
    except Exception as e:
        rec("ESP32", "FAIL", repr(e))
    finally:
        try:
            esp.close()
        except Exception:
            pass
    # ---------------- LiDAR
    from rover_lab.lidar import make_lidar
    try:
        lid = make_lidar(cfg.hw)
        ok = lid.start()
        gaps, rears = [], []
        t0 = time.monotonic()
        last = None
        n = 0
        while time.monotonic() - t0 < a.seconds:
            r = lid.read()
            if r.stamp != last:
                last = r.stamp
                n += 1
                if r.valid:
                    gaps.append(r.gap)
                if r.rear_gap is not None:
                    rears.append(r.rear_gap)
            time.sleep(0.02)
        hz = n / a.seconds
        rec("LiDAR scans", "PASS" if ok and hz >= 7 else "FAIL",
            f"{hz:.1f} Hz on {getattr(lid, 'port', '?')} ({cfg.hw.lidar_backend})")
        if gaps:
            sd = (sum((g - sum(gaps) / len(gaps)) ** 2 for g in gaps) / len(gaps)) ** 0.5
            rec("LiDAR forward return", "PASS", f"{min(gaps):.3f}-{max(gaps):.3f} m (sd {1000 * sd:.1f} mm), "
                f"{100 * len(gaps) / max(1, n):.0f} % valid")
        else:
            rec("LiDAR forward return", "FAIL", "no valid return in the forward cone (put a target / the rover ahead)")
        rec("LiDAR rear return", "PASS" if rears else "INFO", f"{(min(rears), max(rears)) if rears else None}")
        lid.stop()
    except Exception as e:
        rec("LiDAR", "FAIL", repr(e))
    # ---------------- clock
    from rover_lab.clock import chrony_status, ping_offset
    ch = chrony_status()
    if a.rover == "R1":
        rec("clock (reference)", "PASS" if ch.get("ok") or "error" in ch else "WARN",
            f"R1 is the time reference; chrony {ch}")
    elif ch.get("ok") and abs(ch.get("offset_ms", 99)) < 3.0:
        rec("clock chrony", "PASS", f"offset {ch['offset_ms']:.2f} ms, ref {ch.get('ref')}")
    else:
        lead = C.load("R1")
        r = ping_offset((lead.ip, lead.time_port), n=20)
        if r:
            rec("clock software sync", "PASS" if r["rtt_min_ms"] < 20 else "WARN",
                f"offset to R1 {1000 * r['offset_s']:+.2f} ms, uncertainty {r['rtt_min_ms'] / 2:.2f} ms")
        else:
            rec("clock", "WARN", f"chrony {ch}; R1 time server not running (normal unless R1's rover_main runs) - "
                "the runs fall back to the software sync automatically")
    # ---------------- network
    for n2, pc in C.peers(a.rover).items():
        rtt = ping(pc.ip)
        rec(f"ping {n2} {pc.ip}", "PASS" if rtt else "FAIL", f"{rtt} ms" if rtt else "no reply")
    if a.laptop:
        rtt = ping(a.laptop)
        rec(f"ping laptop {a.laptop}", "PASS" if rtt else "WARN", f"{rtt} ms" if rtt else "no reply")
    # ---------------- disk
    logs = os.path.join(KIT, "logs")
    os.makedirs(logs, exist_ok=True)
    free = shutil.disk_usage(logs).free / 1e6
    rec("disk for logs", "PASS" if free > 200 else "FAIL", f"{free:.0f} MB free")
    # ---------------- offline tests
    if a.with_tests:
        for t in ("tests/test_v2v_link.py", "tests/test_rover_closed_loop_v3.py", "tests/test_lab_units.py",
                  "hw_tests/compute_load.py"):
            p = os.path.join(KIT, t)
            if not os.path.exists(p):
                continue
            r = subprocess.run([sys.executable, p], capture_output=True, text=True, cwd=KIT)
            last = (r.stdout.strip().splitlines() or ["?"])[-1]
            rec(f"test {os.path.basename(t)}", "PASS" if r.returncode == 0 else "FAIL", last)
    fails = [r for r in RES if r["status"] == "FAIL"]
    print("PREFLIGHT " + json.dumps(dict(rover=a.rover, ok=not fails, battery_v=batt, results=RES)), flush=True)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
