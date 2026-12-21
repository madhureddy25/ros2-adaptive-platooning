#!/usr/bin/env python3
"""
rover_main.py - run ONE rover of a PLATOON-X experiment (all stages P5-P9 and the test profiles of T0-T10).

The same command line runs on R1, R2 and R3; the rover's role follows from --rover (R1 leader, R2 / R3 followers) or
--solo (single-rover tests). Normally the laptop orchestrator starts it over SSH; you can also run it by hand.
Each rover writes  <log-dir>/<run-id>_<R?>.csv  (+ _meta.json, _summary.json) - the file names rover_evidence.py
and laptop/analyze_runs.py expect.

Platoon examples (start R1 first, then R2, R3; then START from the GUI / orchestrator):
  python3 rover_main.py --rover R2 --run-id p5_baseline_cruise_s1 --strategy baseline --adaptive off \
      --envelope off --fallback off --profile cruise
  python3 rover_main.py --rover R2 --run-id p6_a1c1_d100_s3 --adaptive on --comp on --envelope off --fallback off \
      --inject-delay 0.1 --inject-loss 0.05 --seed 3 --profile dip
  python3 rover_main.py --rover R2 --run-id p8_fb_bo25_s2 --inject-blackout 8.5,2.5 --seed 2 --profile blackout-brake
Single-rover tests (R2 alone on the floor):
  python3 rover_main.py --rover R2 --solo --run-id c5_R2_steps --profile pwmsteps --heartbeat off --autostart 3
  python3 rover_main.py --rover R2 --solo --run-id t1_R2_r1 --profile asteps --seed 1 --heartbeat off --autostart 3
Exit codes: 0 done, 2 stopped by the safety layer, 3 start gate failed, 4 aborted.
"""
from __future__ import annotations

import argparse
import os
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import platoonx_ctrl as P  # noqa: E402
from rover_lab import config as C  # noqa: E402
from rover_lab.node import SW_FAULTS, RoverNode, RunSpec  # noqa: E402
from rover_lab.profiles import PROFILES  # noqa: E402


def _onoff(s: str) -> bool:
    return str(s).lower() in ("on", "1", "true", "yes")


def _pairs(s: str, sep: str = ","):
    a, b = s.split(sep)
    return float(a), float(b)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="PLATOON-X rover runtime (one rover)",
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    g = ap.add_argument_group("run")
    g.add_argument("--rover", required=True, choices=list(C.ORDER))
    g.add_argument("--run-id", required=True, help="same on all rovers of a run; files <run-id>_<rover>.csv")
    g.add_argument("--stage", default="")
    g.add_argument("--cond", default="")
    g.add_argument("--solo", action="store_true", help="single-rover test (no V2V, leader-style profile)")
    g = ap.add_argument_group("controller (followers)")
    g.add_argument("--strategy", default="baseline", choices=P.STRATEGIES_V3)
    g.add_argument("--config", default="rover_v3", choices=["rover", "rover_v3"],
                   help="rover = original CACC<->ACC switch, rover_v3 = refined '+acc3' switching")
    for layer, hlp in (("adaptive", "adaptive time gap"), ("comp", "V2V delay compensation"),
                       ("envelope", "link estimator + envelope"), ("fallback", "ACC fallback on the LiDAR")):
        g.add_argument(f"--{layer}", default="on", choices=["on", "off"], help=hlp)
    g.add_argument("--h0", type=float, default=0.5, help="time gap (s); the fixed gap when --adaptive off")
    g.add_argument("--d0", type=float, default=0.90, help="standstill clear gap (m)")
    g.add_argument("--event-eps-v", type=float, default=0.02)
    g.add_argument("--event-eps-a", type=float, default=0.03)
    g.add_argument("--event-silence", type=float, default=0.30, help="s; keep below the 0.5 s fallback threshold")
    g.add_argument("--envelope-start", default="legacy", choices=["legacy", "first-msg"],
                   help="leader: legacy = 'nothing heard yet' counts as a dark link (the start-up cap of the P9NL "
                        "runs); first-msg = grade the link only after the first follower message")
    g.add_argument("--hdot-max", type=float, default=None,
                   help="adaptive time-gap rate limit (s/s); default 0.2 (thesis). Plan W2 uses a large value to "
                        "switch the gap in steps")
    g = ap.add_argument_group("leader / solo profile")
    g.add_argument("--profile", default="cruise", choices=PROFILES)
    g.add_argument("--v-cruise", type=float, default=0.22)
    g.add_argument("--distance", type=float, default=3.5, help="lane length for the leader (m): at rest by then")
    g.add_argument("--duration", type=float, default=60.0)
    g.add_argument("--dip-at", type=float, default=6.0)
    g.add_argument("--dip-v", type=float, default=0.10)
    g.add_argument("--dip-hold", type=float, default=2.0)
    g.add_argument("--brake-at", type=float, default=8.0)
    g.add_argument("--brake-decel", type=float, default=-0.60)
    g.add_argument("--hold-pwm", type=int, default=40)
    g.add_argument("--pwm-levels", default="30,45,60,75,90")
    g.add_argument("--step-s", type=float, default=3.0)
    g = ap.add_argument_group("seeded V2V degradation (receive side, followers, from START)")
    g.add_argument("--inject-delay", type=float, default=0.0)
    g.add_argument("--inject-jitter", type=float, default=0.0)
    g.add_argument("--inject-loss", type=float, default=0.0)
    g.add_argument("--inject-burst", default="0,1", help="Gilbert p_enter,p_exit")
    g.add_argument("--inject-keep-every", type=int, default=1)
    g.add_argument("--inject-blackout", action="append", default=[], help="t0,dur (repeatable)")
    g.add_argument("--inject-schedule", default="", help="delay ramp t:d,t:d,... (e.g. 0:0,6:0.15,12:0.3,18:0)")
    g.add_argument("--seed", type=int, default=0)
    g = ap.add_argument_group("faults")
    g.add_argument("--fault", default="none", choices=["none", "pos", "vel"], help="T8, R1 only (sender side)")
    g.add_argument("--fault-start", type=float, default=8.0)
    g.add_argument("--fault-len", type=float, default=6.0)
    g.add_argument("--fault-size", type=float, default=None)
    g.add_argument("--sw-fault", action="append", default=[], help=f"kind@t, kind in {SW_FAULTS} (T0 checks)")
    g = ap.add_argument_group("Group C topology (add-on, off by default)")
    g.add_argument("--election", default="off", choices=["on", "off"],
                   help="leader election: 3 missed V2V heartbeats (0.35 s) -> the front-most survivor leads")
    g.add_argument("--v2v-mute", action="append", default=[],
                   help="t0,dur (repeatable): this rover sends no V2V from t0 for dur s after START; dur <= 0 = to the "
                        "end (scenario 1 / 5 leader dropout, scenario 6 flapping)")
    g = ap.add_argument_group("Group C heading option (off by default)")
    g.add_argument("--yaw-ki", type=float, default=0.0,
                   help="integral gain of the heading hold, PWM per (deg*s); 0 = P-only hold as before (R2 lane drift)")
    g.add_argument("--yaw-i-max", type=float, default=8.0, help="limit of the integral trim, PWM")
    g = ap.add_argument_group("Group C join / rejoin, scenarios 7 and 2 (off by default)")
    g.add_argument("--join", default="off", choices=["off", "candidate", "admit"],
                   help="candidate: start behind the tail, ACC until the leader admits it (handshake), then CACC; "
                        "admit: the leader answers join requests")
    g.add_argument("--order", default="", help="platoon order front to back, e.g. R2,R3,R1 (default R1,R2,R3); "
                                               "not with --election on")
    g = ap.add_argument_group("Group C road events, leader only (off by default)")
    g.add_argument("--road-events", default="off", choices=["off", "rule", "scripted"],
                   help="rule: stop line 1.5 m (2 s), zone 2-3 m at 0.12 m/s, stop 0.75 m before the box; "
                        "scripted: the current leader, logged as the baseline")
    g = ap.add_argument_group("Group C lift-fault monitor, scenario 9A (off by default)")
    g.add_argument("--lift-monitor", default="off", choices=["on", "off"],
                   help="followers: wheels turn but the body (V2V position ahead - LiDAR gap) does not -> STOP LIFT_FAULT")
    g = ap.add_argument_group("start / safety")
    g.add_argument("--initial-gap", type=float, default=0.90)
    g.add_argument("--gap-tol", type=float, default=0.15)
    g.add_argument("--clock", default="auto", choices=["auto", "wall", "ping", "arrival"])
    g.add_argument("--heartbeat", default="on", choices=["on", "off"], help="STOP if the operator link is lost")
    g.add_argument("--tilt-guard", action="store_true")
    g.add_argument("--lidar-required", default="on", choices=["on", "off"], help="off: BENCH ONLY (wheels clear)")
    g.add_argument("--min-battery", type=float, default=None, help="run cutoff V (default 9.9)")
    g.add_argument("--start-battery", type=float, default=None, help="start gate V (default 10.4)")
    g.add_argument("--autostart", type=float, default=None, help="start S s after READY without an operator START")
    g.add_argument("--start-timeout", type=float, default=600.0)
    g.add_argument("--gate-timeout", type=float, default=30.0)
    g.add_argument("--log-dir", default=os.path.join(HERE, "logs"))
    g.add_argument("--quiet", action="store_true")
    g = ap.add_argument_group("hardware")
    g.add_argument("--calib", default=None, help="calibration file (default rover_lab/rover_calib.json)")
    g.add_argument("--lidar", default=None, choices=["ld19", "lab", "none"])
    g.add_argument("--lidar-port", default=None)
    g.add_argument("--esp32-port", default=None)
    return ap


def spec_from_args(a) -> RunSpec:
    sw = []
    for s in a.sw_fault:
        k, t = s.split("@")
        if k not in SW_FAULTS:
            raise SystemExit(f"--sw-fault kind must be one of {SW_FAULTS}")
        sw.append((k, float(t)))
    sched = []
    if a.inject_schedule:
        for item in a.inject_schedule.split(","):
            t, d = item.split(":")
            sched.append((float(t), float(d)))
    return RunSpec(rover=a.rover, run_id=a.run_id, stage=a.stage, cond=a.cond, strategy=a.strategy, config=a.config,
                   adaptive=_onoff(a.adaptive), comp=_onoff(a.comp), envelope=_onoff(a.envelope),
                   fallback=_onoff(a.fallback), h0=a.h0, d0=a.d0, solo=a.solo, profile=a.profile,
                   v_cruise=a.v_cruise, distance=a.distance, duration=a.duration, dip_at=a.dip_at, dip_v=a.dip_v,
                   dip_hold=a.dip_hold, brake_at=a.brake_at, brake_decel=a.brake_decel, hold_pwm=a.hold_pwm,
                   pwm_levels=[int(x) for x in a.pwm_levels.split(",") if x.strip()], step_s=a.step_s,
                   inj_delay=a.inject_delay, inj_jitter=a.inject_jitter, inj_loss=a.inject_loss,
                   inj_burst=_pairs(a.inject_burst), inj_keep=a.inject_keep_every,
                   inj_blackouts=[_pairs(b) for b in a.inject_blackout], inj_schedule=sched, seed=a.seed,
                   fault=a.fault, fault_start=a.fault_start, fault_len=a.fault_len, fault_size=a.fault_size,
                   sw_faults=sw, initial_gap=a.initial_gap, gap_tol=a.gap_tol, clock=a.clock,
                   heartbeat=_onoff(a.heartbeat), tilt_guard=a.tilt_guard, lidar_required=_onoff(a.lidar_required),
                   min_battery=a.min_battery, start_battery=a.start_battery, autostart=a.autostart,
                   start_timeout=a.start_timeout, gate_timeout=a.gate_timeout, log_dir=a.log_dir, quiet=a.quiet,
                   event_eps_v=a.event_eps_v, event_eps_a=a.event_eps_a, event_silence=a.event_silence,
                   hdot_max=a.hdot_max, envelope_start=a.envelope_start,
                   election=_onoff(a.election), mute_windows=[_pairs(m) for m in a.v2v_mute],
                   yaw_ki=max(0.0, a.yaw_ki), yaw_i_max=max(0.0, a.yaw_i_max),
                   lift_monitor=_onoff(a.lift_monitor),
                   order=[x.strip().upper() for x in a.order.split(",") if x.strip()], join=a.join,
                   road_events=a.road_events)


def hw_overrides(a) -> dict:
    o = {}
    if a.lidar:
        o["lidar_backend"] = a.lidar
    if a.lidar_port:
        o["lidar_port"] = a.lidar_port
    if a.esp32_port:
        o["esp32_port"] = a.esp32_port
    return o


def _to_interrupt(signum, frame):
    raise KeyboardInterrupt(f"signal {signum}")


def main(argv=None) -> int:
    a = build_parser().parse_args(argv)
    spec = spec_from_args(a)
    rcfg = C.load(a.rover, calib_file=a.calib, overrides=hw_overrides(a))
    peers = C.peers(a.rover)
    from rover_lab.esp32 import ESP32Link
    from rover_lab.lidar import make_lidar
    esp = ESP32Link(rcfg.hw.esp32_port, rcfg.hw.esp32_baud, rcfg.hw.esp32_init)
    lidar = make_lidar(rcfg.hw)
    for sig in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, sig):
            signal.signal(getattr(signal, sig), _to_interrupt)      # SSH closed / killed -> motors to 0, logs saved
    node = RoverNode(spec, rcfg, esp, lidar, peers)
    return node.run()


if __name__ == "__main__":
    sys.exit(main())
