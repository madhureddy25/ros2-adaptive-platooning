#!/usr/bin/env python3
"""PLATOON-X P5-P7: Full Simulation-Equivalent Rover Platoon Controller.

Wires the pure-Python `platoonx_ctrl` simulation stack (CACC, adaptive time gap,
delay compensation, link reliability estimator & envelope, LiDAR ACC fallback,
and all 6 strategies: baseline, event, dmpc, consensus, ftc, marl) directly into
the validated P4 UGV hardware layer:
  - Direct non-blocking ESP32 UART (`ESP32Link` on /dev/ttyAMA0 @ 115200)
  - Live STL-19P LiDAR (`LidarModule`, 90.4 deg +/- 15 deg)
  - Multi-hop UDP V2V (port 5000): R1 -> R2 & R3; R2 -> R3 & R1; R3 -> R2
  - Dedicated operator GUI UDP E-Stop (port 5005, compatible with p4_estop_gui.py)
  - Fail-closed `SafetyGuard` + `safe_decision()` retaining final authority
  - Per-rover calibrated odometry (CPM), gyro bias (IMU gz heading-hold), and
    empirical PWM-to-speed linear maps from P2 calibration

Progressive validation stages (matching PLATOON-X_Rover_Controllers/README.md):
  --stage p5   : Fixed time-gap CACC (no adaptive gap, no envelope, no fallback)
  --stage p5b  : CACC + adaptive time gap + delay compensation
  --stage p6   : CACC + adaptive gap + link reliability estimator & envelope
  --stage p7   : Full stack + LiDAR ACC fallback (allows ACC during V2V blackout
                 while LiDAR is valid & fresh; latches STOP if LiDAR also fails)

Usage:
  python p5_platoon_controller.py test
  python p5_platoon_controller.py R1 --stage p5 --strategy baseline --distance 3.0
  python p5_platoon_controller.py R2 --stage p5 --strategy baseline --initial-gap-m 1.0
  python p5_platoon_controller.py R3 --stage p5 --strategy baseline --initial-gap-m 1.0
"""

from __future__ import annotations

import argparse
from collections import deque
import dataclasses
import json
import math
import os
import socket
import sys
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

try:
    import serial
except ImportError:
    serial = None

# Locate both rover hardware modules and platoonx_ctrl locally or on the Pis
_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (
    "/home/ws/ugv_rpi",
    "/home/ragul",
    _HERE,
    os.path.dirname(_HERE),
    os.path.join(_HERE, "PLATOON-X_Rover_Controllers", "PLATOON-X_Rover_Controllers"),
    os.path.join(_HERE, "PLATOON-X_Rover_Controllers"),
):
    if os.path.exists(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import platoonx_ctrl as P  # noqa: E402
from rover_ai_layer import AdvisoryOutput, SafetyGuard  # noqa: E402

# ---------------------------------------------------------------------------
# Fleet & Calibrated Hardware Constants (from P1/P2/P3/P4 calibration)
# ---------------------------------------------------------------------------
ROVER_IPS: Dict[str, str] = {
    "R1": "172.17.80.170",
    "R2": "172.17.80.126",
    "R3": "172.17.80.171",
}
ROVER_NUM: Dict[str, int] = {"R1": 0, "R2": 1, "R3": 2}
IP_TO_NUM: Dict[str, int] = {ip: ROVER_NUM[rid] for rid, ip in ROVER_IPS.items()}

# Calibrated wheel odometry ticks/m
ROVER_CPM: Dict[str, float] = {"R1": 104.00, "R2": 103.50, "R3": 103.03}

# Calibrated stationary gyro Z bias (LSB @ 16.4 LSB/(deg/s))
GYRO_Z_BIAS_LSB: Dict[str, float] = {"R1": -18.3574, "R2": -5.4588, "R3": 4.7229}
GYRO_SENS_LSB_PER_DPS = 16.4
GYRO_DEADBAND_DPS = 0.15
KP_YAW_PWM_PER_DEG = 3.5
MAX_STEER_PWM = 14

# Empirical linear PWM maps fitted from logs/p2_3_to_6_motion_calibration.json:
#   PWM = pwm_deadband + pwm_per_mps * v
ROVER_PWM_CAL: Dict[str, Tuple[float, float]] = {
    "R1": (209.60, 25.23),
    "R2": (208.25, 9.18),
    "R3": (170.23, 28.48),
}

# Hardware & Safety Parameters
UART = "/dev/ttyAMA0"
BAUD = 115200
UDP_PORT = 5000
ESTOP_PORT = 5005
HZ = 10.0
PERIOD = 1.0 / HZ
COMM_TIMEOUT = 0.60
ESP_TIMEOUT = 0.25
LOOP_OVERRUN = 0.25
LIDAR_MAX_AGE = 0.50
LIDAR_STOP = 0.35
LIDAR_WARN = 0.65
EMERGENCY_GAP = 0.35
DEFAULT_GAP = 1.00
GAP_TOL = 0.20
DEFAULT_MIN_BATTERY_V = 9.6
MAX_FOLLOW_PWM = 95
PWM_RAMP_UP = 18
STANDBY_TIME_LIMIT = 120.0
MOTION_TIME_LIMIT = 45.0


# ---------------------------------------------------------------------------
# Numeric & Parameter Helpers
# ---------------------------------------------------------------------------
def finite_number(x: Any) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x))


def json_float(x: Any, ndigits: int = 4) -> Optional[float]:
    return round(float(x), ndigits) if finite_number(x) else None


def build_rover_params(
    stage: str,
    cruise_speed: float = 0.22,
    d0: float = 0.90,
    h0: float = 0.50,
) -> P.PlatoonParams:
    """Build PlatoonParams for the requested progressive validation stage."""
    stage = stage.lower()
    if stage not in ("p5", "p5b", "p6", "p7"):
        raise ValueError(f"Unknown stage {stage!r}; choose from p5, p5b, p6, p7")
    return dataclasses.replace(
        P.ROVER,
        d0=float(d0),
        h0=float(h0),
        cruise_speed=float(cruise_speed),
        use_adaptive_gap=stage in ("p5b", "p6", "p7"),
        use_envelope=stage in ("p6", "p7"),
        use_fallback=stage == "p7",
    )


def validate_params(
    distance: float,
    initial_gap: float,
    d0: float,
    h0: float,
    cruise_speed: float,
    tolerance: float,
    stop_lidar_m: float = 0.0,
) -> None:
    vals = (distance, initial_gap, d0, h0, cruise_speed, tolerance, stop_lidar_m)
    if not all(finite_number(v) for v in vals):
        raise ValueError("All numeric parameters must be finite numbers")
    if not 0.10 <= distance <= 15.0:
        raise ValueError("--distance must be between 0.10 and 15.0 m")
    if not EMERGENCY_GAP < initial_gap <= 3.0:
        raise ValueError(f"--initial-gap-m must be > {EMERGENCY_GAP} and <= 3.0 m")
    if not EMERGENCY_GAP < d0 <= 2.5:
        raise ValueError(f"--d0 must be > {EMERGENCY_GAP} and <= 2.5 m")
    if stop_lidar_m != 0.0 and not (LIDAR_STOP < stop_lidar_m <= 3.0):
        raise ValueError(f"--stop-lidar-m must be 0 or between {LIDAR_STOP} and 3.0 m")
    if not 0.10 <= h0 <= 2.0:
        raise ValueError("--h0 must be between 0.10 and 2.0 s")
    if not 0.08 <= cruise_speed <= 0.40:
        raise ValueError("--cruise-speed must be between 0.08 and 0.40 m/s")
    if not 0.02 <= tolerance <= 0.50:
        raise ValueError("--gap-tol-m must be between 0.02 and 0.50 m")


# ---------------------------------------------------------------------------
# Direct Non-Blocking ESP32 UART Link (from P4)
# ---------------------------------------------------------------------------
class ESP32Link:
    """Non-blocking-to-control-loop UART adapter with a dedicated RX thread."""

    def __init__(self, port: str = UART, baud: int = BAUD):
        if serial is None:
            raise RuntimeError("pyserial is not installed; run: pip install pyserial")
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.05, write_timeout=0.25)
        self.lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.latest: Optional[Dict[str, Any]] = None
        self.latest_rx = 0.0
        self.last_error: Optional[str] = None
        self.running = True
        self.thread = threading.Thread(target=self._reader, name="ESP32TelemetryReader", daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        buf = bytearray()
        while self.running:
            try:
                chunk = self.ser.read(128)
                if not chunk:
                    continue
                for b in chunk:
                    if b == 10:
                        raw = bytes(buf).strip()
                        buf.clear()
                        if not raw:
                            continue
                        try:
                            pkt = json.loads(raw.decode("utf-8"))
                            if isinstance(pkt, dict) and pkt.get("T") == 1001:
                                with self.state_lock:
                                    self.latest = pkt
                                    self.latest_rx = time.monotonic()
                                    self.last_error = None
                        except (UnicodeDecodeError, json.JSONDecodeError):
                            with self.state_lock:
                                self.last_error = "Malformed UART JSON telemetry"
                    elif len(buf) < 8192:
                        buf.append(b)
                    else:
                        buf.clear()
                        with self.state_lock:
                            self.last_error = "UART line exceeded 8192 bytes; buffer reset"
            except Exception as exc:
                with self.state_lock:
                    self.last_error = f"UART RX failure: {exc}"
                time.sleep(0.05)

    def snapshot(self) -> Tuple[Optional[Dict[str, Any]], float, Optional[str]]:
        with self.state_lock:
            pkt = dict(self.latest) if self.latest is not None else None
            return pkt, self.latest_rx, self.last_error

    def send(self, packet: Dict[str, Any]) -> None:
        payload = (json.dumps(packet, separators=(",", ":")) + "\n").encode("utf-8")
        with self.lock:
            written = self.ser.write(payload)
            self.ser.flush()
            if written != len(payload):
                raise IOError(f"Short UART write: {written}/{len(payload)} bytes")

    def close(self) -> None:
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=0.5)
        try:
            self.ser.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Telemetry, Heading-Hold & Safety Helpers
# ---------------------------------------------------------------------------
def battery_voltage(pkt: Optional[Dict[str, Any]]) -> Optional[float]:
    if not isinstance(pkt, dict):
        return None
    raw = pkt.get("v")
    if not finite_number(raw):
        return None
    value = float(raw) / 100.0 if float(raw) > 50.0 else float(raw)
    return value if math.isfinite(value) and 0.0 < value < 30.0 else None


def tilt_from_accel(pkt: Optional[Dict[str, Any]]) -> Optional[float]:
    if not isinstance(pkt, dict) or not all(k in pkt for k in ("ax", "ay", "az")):
        return None
    try:
        ax, ay, az = (float(pkt[k]) for k in ("ax", "ay", "az"))
        if not all(math.isfinite(v) for v in (ax, ay, az)) or math.sqrt(ax * ax + ay * ay + az * az) < 1e-6:
            return None
        return math.degrees(math.atan2(math.hypot(ax, ay), abs(az)))
    except (TypeError, ValueError):
        return None


def ramp_pwm(previous: int, target: int) -> int:
    if target <= previous:
        return max(0, target)
    return min(target, previous + PWM_RAMP_UP)


def update_yaw_deg(
    yaw_deg: float,
    tel: Optional[Dict[str, Any]],
    rover_id: str,
    dt_s: float,
    bias_override: Optional[float] = None,
) -> float:
    """Integrates bias-corrected gz (positive=CCW/Left) with noise deadband."""
    if not isinstance(tel, dict) or not finite_number(tel.get("gz")) or dt_s <= 0.0 or dt_s > 0.5:
        return yaw_deg
    bias = bias_override if bias_override is not None else GYRO_Z_BIAS_LSB.get(rover_id, 0.0)
    rate_dps = (float(tel["gz"]) - bias) / GYRO_SENS_LSB_PER_DPS
    if abs(rate_dps) <= GYRO_DEADBAND_DPS:
        return yaw_deg
    return yaw_deg + rate_dps * dt_s


def apply_yaw_hold(base_pwm: int, yaw_deg: float, max_pwm: int = MAX_FOLLOW_PWM) -> Tuple[int, int]:
    """Applies differential heading-hold trim. Positive yaw (Left) trims Right (L > R)."""
    if base_pwm <= 0:
        return 0, 0
    trim = max(-MAX_STEER_PWM, min(MAX_STEER_PWM, int(round(KP_YAW_PWM_PER_DEG * yaw_deg))))
    adj_base = min(base_pwm, max_pwm - abs(trim))
    pwm_l = max(0, min(max_pwm, adj_base + trim))
    pwm_r = max(0, min(max_pwm, adj_base - trim))
    return pwm_l, pwm_r


def check_estop_packet(packet: Any, rover_id: str) -> bool:
    if not isinstance(packet, dict):
        return False
    return packet.get("type") == "ESTOP" and packet.get("target") in ("ALL", rover_id)


# ---------------------------------------------------------------------------
# V2V Wire Protocol (V2VMessage + platoon_state for P5-P7)
# ---------------------------------------------------------------------------
def encode_v2v_packet(
    msg: P.V2VMessage,
    platoon_state: str,
    guard_reason: str = "",
) -> bytes:
    """Encodes a platoonx_ctrl V2VMessage plus platoon_state into JSON bytes."""
    payload = {
        "type": "STATE",
        "schema_version": 2,
        "sender_id": int(msg.sender_id),
        "sequence_number": int(msg.sequence_number),
        "sim_time": float(msg.sim_time),
        "x": round(float(msg.x), 5),
        "velocity": round(float(msg.velocity), 5),
        "acceleration": round(float(msg.acceleration), 5),
        "platoon_state": platoon_state,
        "guard_reason": guard_reason[:120],
    }
    return json.dumps(payload, separators=(",", ":")).encode("utf-8")


def decode_v2v_packet(
    raw: bytes,
    sender_ip: str,
    local_now: float,
    clock_mode: str = "receive_age",
) -> Tuple[bool, Optional[P.V2VMessage], str, str]:
    """Validates and decodes an incoming V2V UDP packet.

    Returns (ok, V2VMessage_or_None, platoon_state, reason).
    In `receive_age` mode, `sim_time` is stamped with `local_now` on receipt so
    information age works cleanly even when Raspberry Pi wall clocks are unsynced.
    In `wall` mode, the sender's `sim_time` (time.time()) is preserved.
    """
    expected_id = IP_TO_NUM.get(sender_ip)
    if expected_id is None:
        return False, None, "STANDBY", f"unknown sender IP {sender_ip}"
    try:
        d = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return False, None, "STANDBY", "malformed JSON"
    if not isinstance(d, dict) or d.get("type") != "STATE":
        return False, None, "STANDBY", "invalid packet type"
    sid = d.get("sender_id")
    if isinstance(sid, bool) or not isinstance(sid, int) or sid != expected_id:
        return False, None, "STANDBY", "sender_id mismatch"
    seq = d.get("sequence_number")
    if isinstance(seq, bool) or not isinstance(seq, int) or seq <= 0:
        return False, None, "STANDBY", "invalid sequence_number"
    state = d.get("platoon_state", "MOVE")
    if state not in ("STANDBY", "MOVE", "STOP"):
        return False, None, "STANDBY", "invalid platoon_state"
    vals = (d.get("sim_time"), d.get("x"), d.get("velocity"), d.get("acceleration"))
    if not all(finite_number(v) for v in vals):
        return False, None, "STANDBY", "non-finite kinematic field"
    sim_t = float(d["sim_time"]) if clock_mode == "wall" else float(local_now)
    msg = P.V2VMessage(
        sender_id=sid,
        sequence_number=seq,
        sim_time=sim_t,
        x=float(d["x"]),
        velocity=float(d["velocity"]),
        acceleration=float(d["acceleration"]),
    )
    return True, msg, state, "OK"


def v2v_targets_for(rover_id: str) -> List[str]:
    """Unicast V2V destinations:
      - R1 sends to R2 and R3 (followers need both predecessor and leader state)
      - R2 sends to R3 (successor) and R1 (leader link-reliability grading)
      - R3 sends to R2 (status)
    """
    if rover_id == "R1":
        return [ROVER_IPS["R2"], ROVER_IPS["R3"]]
    if rover_id == "R2":
        return [ROVER_IPS["R3"], ROVER_IPS["R1"]]
    return [ROVER_IPS["R2"]]


# ---------------------------------------------------------------------------
# Fail-Closed Safety Wrapper (P4 Authority + P7 ACC Fallback Support)
# ---------------------------------------------------------------------------
def safe_decision(
    desired_pwm: int,
    requested_state: str,
    guard: SafetyGuard,
    comm_age: float,
    esp_age: float,
    telemetry: Optional[dict],
    lidar: Optional[dict],
    estimated_gap: Optional[float],
    loop_overrun: bool,
    enable_tilt_guard: bool,
    allow_lidar_acc_fallback: bool = False,
) -> Tuple[int, str, str]:
    """Final safety authority. All hard faults latch STOP until restart.

    When `allow_lidar_acc_fallback` is True (stage P7), a V2V timeout does NOT
    latch STOP as long as local LiDAR is valid, fresh, and above LIDAR_STOP.
    If LiDAR becomes stale/invalid, or any other fault occurs, STOP latches.
    """

    def stop(reason: str) -> Tuple[int, str, str]:
        guard.fault_latched = True
        guard.latch_reason = reason
        return 0, "STOP", reason

    if guard.fault_latched:
        return 0, "STOP", f"FAULT_LATCHED: {guard.latch_reason}"
    if loop_overrun:
        return stop("CONTROL_LOOP_OVERRUN")
    if telemetry is None or not math.isfinite(esp_age) or esp_age > ESP_TIMEOUT:
        return stop(f"ESP32_TELEMETRY_STALE ({esp_age:.3f}s)")
    volt = battery_voltage(telemetry)
    if volt is None:
        return stop("BATTERY_TELEMETRY_MISSING_OR_INVALID")
    tilt = tilt_from_accel(telemetry)
    if enable_tilt_guard and tilt is None:
        return stop("IMU_TILT_UNAVAILABLE")
    if not isinstance(lidar, dict) or lidar.get("stale", True):
        return stop("LIDAR_MISSING_OR_STALE")
    gap = lidar.get("gap_m")
    if not lidar.get("valid", False) or not finite_number(gap) or float(gap) <= 0:
        return stop("LIDAR_NO_VALID_FORWARD_RETURN")
    if estimated_gap is not None and (not math.isfinite(estimated_gap) or estimated_gap <= EMERGENCY_GAP):
        return stop(f"ESTIMATED_GAP_EMERGENCY ({estimated_gap:.3f}m)")
    if requested_state == "STOP":
        return stop("REQUESTED_STOP")
    if requested_state == "STANDBY":
        return 0, "STANDBY", "Waiting for predecessor"

    # In P7 (ACC fallback enabled), LiDAR above is confirmed valid & fresh;
    # mask comm_age for SafetyGuard so FollowerController can run SensorACC.
    effective_comm_age = 0.0 if allow_lidar_acc_fallback else comm_age
    adv = AdvisoryOutput(band="GOOD", scale=1.0, reason="P5-P7 controller")
    decision = guard.evaluate(
        info_age=effective_comm_age,
        advisory=adv,
        volt=volt,
        tilt=tilt if enable_tilt_guard else None,
        lidar_info=lidar,
        lidar_stop_gap=LIDAR_STOP,
        lidar_warn_gap=LIDAR_WARN,
    )
    if decision.mode == "STOP":
        guard.fault_latched = True
        guard.latch_reason = decision.reason
        return 0, "STOP", decision.reason
    if decision.mode == "CAUTION":
        return max(0, int(round(desired_pwm * decision.scale))), "MOVE", decision.reason
    return max(0, desired_pwm), "MOVE", decision.reason


def make_log_entry(
    t_s: float,
    seq: int,
    ego: P.EgoState,
    ctrl_out: Optional[P.FollowerOutput],
    a_des: float,
    lidar_info: Optional[dict],
    esp_age: float,
    comm_age: float,
    cmd_l: int,
    cmd_r: int,
    yaw_deg: float,
    effective: str,
    reason: str,
    tel: Optional[dict],
    rx_error: Optional[str],
    tx_sent: bool,
) -> dict:
    return {
        "t_s": round(t_s, 3),
        "sequence": seq,
        "x_m": json_float(ego.x),
        "v_mps": json_float(ego.v),
        "a_mps2": json_float(ego.a),
        "a_des_mps2": json_float(a_des),
        "ctrl": (
            {
                "mode": ctrl_out.mode,
                "h_s": json_float(ctrl_out.h, 3),
                "band": ctrl_out.band,
                "v_cap_mps": json_float(ctrl_out.v_cap, 3),
                "pred_age_s": json_float(ctrl_out.pred_age, 3),
                "limited_by": ctrl_out.limited_by,
                "tracked_gap_m": json_float(ctrl_out.tracked_gap, 3),
                "a_law_mps2": json_float(ctrl_out.a_law, 4),
            }
            if ctrl_out is not None
            else None
        ),
        "lidar": {
            "valid": bool(lidar_info.get("valid", False)) if isinstance(lidar_info, dict) else False,
            "stale": bool(lidar_info.get("stale", True)) if isinstance(lidar_info, dict) else True,
            "gap_m": json_float(lidar_info.get("gap_m")) if isinstance(lidar_info, dict) else None,
            "scan_age_s": json_float(lidar_info.get("scan_age")) if isinstance(lidar_info, dict) else None,
        },
        "esp32_age_s": json_float(esp_age),
        "v2v_age_s": json_float(comm_age),
        "pwm": int((cmd_l + cmd_r) // 2),
        "pwm_l": int(cmd_l),
        "pwm_r": int(cmd_r),
        "yaw_deg": json_float(yaw_deg, 2),
        "state": effective,
        "reason": reason,
        "battery_v": json_float(battery_voltage(tel), 3),
        "tilt_deg": json_float(tilt_from_accel(tel), 2),
        "uart_rx_error": rx_error,
        "v2v_tx_sent": bool(tx_sent),
    }


def send_stop_relay(
    sock: Optional[socket.socket],
    targets: List[str],
    sender_id: int,
    sequence: int,
    ego: P.EgoState,
    now_clk: float,
) -> int:
    if sock is None or not targets:
        return sequence
    for _ in range(5):
        msg = P.V2VMessage(sender_id, sequence, now_clk, ego.x, 0.0, 0.0)
        raw = encode_v2v_packet(msg, "STOP", "STOP_RELAY_OR_SHUTDOWN")
        for ip in targets:
            try:
                sock.sendto(raw, (ip, UDP_PORT))
            except OSError as exc:
                print(f"[WARN] STOP relay UDP send to {ip} failed: {exc}", file=sys.stderr)
        sequence += 1
        time.sleep(0.04)
    return sequence


# ---------------------------------------------------------------------------
# Hardware Control Loop (R1 / R2 / R3)
# ---------------------------------------------------------------------------
def run_node(
    rover_id: str,
    stage: str,
    strategy: str,
    distance_m: float,
    initial_gap_m: float,
    d0: float,
    h0: float,
    cruise_speed: float,
    gap_tol_m: float,
    min_battery_v: float,
    enable_tilt_guard: bool,
    clock_mode: str,
    inject_delay_s: float,
    inject_blackout_start_s: float,
    inject_blackout_dur_s: float,
    stop_lidar_m: float,
    uart: str,
) -> None:
    from lidar_module import LidarModule

    validate_params(distance_m, initial_gap_m, d0, h0, cruise_speed, gap_tol_m, stop_lidar_m)
    params = build_rover_params(stage, cruise_speed=cruise_speed, d0=d0, h0=h0)

    me = ROVER_NUM[rover_id]
    pred_num = me - 1 if me > 0 else None
    targets = v2v_targets_for(rover_id)

    pwm_per_mps, pwm_deadband = ROVER_PWM_CAL[rover_id]
    odo = P.OdometryState(ticks_per_m=ROVER_CPM[rover_id], x0=-initial_gap_m * me)
    drive = P.AccelToPWM(
        pwm_per_mps=pwm_per_mps,
        pwm_deadband=pwm_deadband,
        v_max=max(0.35, cruise_speed + 0.12),
        max_pwm=MAX_FOLLOW_PWM,
    )
    rx = P.ClockedReceiver()

    ctrl: Optional[P.FollowerController] = None
    lead: Optional[P.LeaderController] = None
    if me == 0:
        lead = P.LeaderController(params)
    else:
        ctrl = P.FollowerController(params, strategy=strategy)
        # README Section 4.5: FTC tuned for 10 Hz instead of 500 Hz
        if strategy == "ftc" and hasattr(ctrl.law, "beta") and hasattr(ctrl.law, "leak"):
            ctrl.law.beta = 0.3
            ctrl.law.leak = 0.05

    # README Section 4.4: Event-triggered broadcast with max_silence <= 0.15 s
    ev_trig = P.EventTrigger(eps_v=0.02, eps_a=0.05, max_silence=0.15) if strategy == "event" else None

    guard = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    guard.MIN_VOLTAGE = float(min_battery_v)

    seq = 1
    previous_pwm = 0
    yaw_deg = 0.0
    pred_state = "STANDBY"
    lead_state = "STANDBY"
    running_motion = False
    motion_t0: Optional[float] = None
    last_lidar_scan_time = 0.0
    delay_queue: Deque[Tuple[float, P.V2VMessage, str]] = deque()
    logs: List[dict] = []

    start_meta: Dict[str, Any] = {
        "rover_id": rover_id,
        "stage": stage,
        "strategy": strategy,
        "distance_target_m": distance_m,
        "initial_gap_m": initial_gap_m,
        "d0_m": d0,
        "h0_s": h0,
        "cruise_speed_mps": cruise_speed,
        "use_adaptive_gap": params.use_adaptive_gap,
        "use_envelope": params.use_envelope,
        "use_fallback": params.use_fallback,
        "pwm_per_mps": pwm_per_mps,
        "pwm_deadband": pwm_deadband,
        "clock_mode": clock_mode,
        "inject_delay_s": inject_delay_s,
        "inject_blackout_start_s": inject_blackout_start_s,
        "inject_blackout_dur_s": inject_blackout_dur_s,
        "min_battery_v": min_battery_v,
    }

    link = lidar = sock = estop_sock = None
    try:
        link = ESP32Link(uart)
        lidar = LidarModule()
        if not lidar.start():
            raise RuntimeError("LiDAR failed to start")

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", UDP_PORT))
        sock.setblocking(False)

        estop_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        estop_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        estop_sock.bind(("0.0.0.0", ESTOP_PORT))
        estop_sock.setblocking(False)

        # Initialize ESP32 & wait for fresh T:1001
        link.send({"T": 900, "main": 2, "module": 0})
        time.sleep(0.15)
        link.send({"T": 11, "L": 0, "R": 0})
        deadline = time.monotonic() + 5.0
        tel, tel_rx, _ = link.snapshot()
        while (tel is None or time.monotonic() - tel_rx > ESP_TIMEOUT) and time.monotonic() < deadline:
            time.sleep(0.02)
            tel, tel_rx, _ = link.snapshot()
        if tel is None or time.monotonic() - tel_rx > ESP_TIMEOUT:
            raise RuntimeError("No fresh T:1001 telemetry within 5 seconds; aborting")

        # Wait for fresh valid forward LiDAR
        lidar_info = lidar.get_forward_gap_info(max_staleness=LIDAR_MAX_AGE)
        deadline = time.monotonic() + 3.0
        while (lidar_info.get("stale", True) or not lidar_info.get("valid", False)) and time.monotonic() < deadline:
            time.sleep(0.05)
            lidar_info = lidar.get_forward_gap_info(max_staleness=LIDAR_MAX_AGE)
        if lidar_info.get("stale", True) or not lidar_info.get("valid", False):
            raise RuntimeError("No valid fresh forward LiDAR return at startup; aborting")

        if me > 0:
            measured = lidar_info.get("gap_m")
            if not finite_number(measured) or abs(float(measured) - initial_gap_m) > gap_tol_m:
                raise RuntimeError(
                    f"Initial forward LiDAR distance {measured!r} does not match --initial-gap-m "
                    f"{initial_gap_m:.2f}m within +/-{gap_tol_m:.2f}m."
                )

        if not finite_number(tel.get("odl")) or not finite_number(tel.get("odr")):
            raise RuntimeError("Initial odometry ticks missing/invalid")

        # Live stationary gyro Z bias calibration (~0.6 s while wheels are stopped)
        gz_samples: List[float] = []
        cal_end = time.monotonic() + 0.6
        last_cal_rx = 0.0
        while time.monotonic() < cal_end:
            ctel, crx, _ = link.snapshot()
            if ctel is not None and crx != last_cal_rx and finite_number(ctel.get("gz")):
                gz_samples.append(float(ctel["gz"]))
                last_cal_rx = crx
            time.sleep(0.02)
        live_gyro_bias = (
            sum(gz_samples) / len(gz_samples)
            if len(gz_samples) >= 5
            else GYRO_Z_BIAS_LSB.get(rover_id, 0.0)
        )

        t0 = last_tick = time.monotonic()
        next_tick = t0
        now_clk = time.time() if clock_mode == "wall" else 0.0
        odo.update(tel["odl"], tel["odr"], now_clk)
        last_lidar_scan_time = lidar.last_scan_time

        start_meta.update({
            "initial_lidar_gap_m": json_float(lidar_info.get("gap_m")),
            "start_odl": int(tel["odl"]),
            "start_odr": int(tel["odr"]),
            "gyro_bias_lsb": round(live_gyro_bias, 3),
            "host": socket.gethostname(),
        })
        print(
            f"[{rover_id}] Ready ({stage}/{strategy}). "
            f"LiDAR={lidar_info['gap_m']:.3f}m, x0={odo.x:+.3f}m, "
            f"PWM_cal=({pwm_per_mps:.1f}, {pwm_deadband:.1f})"
        )

        if me == 0:
            motion_t0 = t0

        while True:
            now_mono = time.monotonic()
            now_clk = time.time() if clock_mode == "wall" else (now_mono - t0)

            # 1. Dedicated operator GUI E-Stop socket (highest priority)
            while True:
                try:
                    eraw, _ = estop_sock.recvfrom(1024)
                    epkt = json.loads(eraw.decode("utf-8"))
                    if check_estop_packet(epkt, rover_id):
                        guard.fault_latched = True
                        guard.latch_reason = "OPERATOR_GUI_ESTOP"
                        link.send({"T": 11, "L": 0, "R": 0})
                except BlockingIOError:
                    break
                except Exception:
                    break

            # 2. Drain non-blocking V2V UDP socket
            in_blackout = (
                inject_blackout_dur_s > 0.0
                and motion_t0 is not None
                and inject_blackout_start_s <= (now_mono - motion_t0) < (inject_blackout_start_s + inject_blackout_dur_s)
            )
            while True:
                try:
                    raw, addr = sock.recvfrom(4096)
                except BlockingIOError:
                    break
                except OSError:
                    break
                if in_blackout:
                    continue
                ok, msg, pstate, _why = decode_v2v_packet(raw, addr[0], now_clk, clock_mode=clock_mode)
                if not ok or msg is None:
                    continue
                if inject_delay_s > 0.0:
                    delay_queue.append((now_mono + inject_delay_s, msg, pstate))
                else:
                    rx.push(msg, now_clk)
                    if pred_num is not None and msg.sender_id == pred_num:
                        pred_state = pstate
                    if msg.sender_id == 0:
                        lead_state = pstate

            # Deliver any software-delayed packets whose release time has arrived
            while delay_queue and delay_queue[0][0] <= now_mono:
                _, dmsg, dpstate = delay_queue.popleft()
                rx.push(dmsg, now_clk)
                if pred_num is not None and dmsg.sender_id == pred_num:
                    pred_state = dpstate
                if dmsg.sender_id == 0:
                    lead_state = dpstate

            if now_mono < next_tick:
                time.sleep(min(0.003, next_tick - now_mono))
                continue

            loop_dt = now_mono - last_tick
            last_tick = now_mono
            next_tick += PERIOD
            overrun = loop_dt > LOOP_OVERRUN and len(logs) > 2

            # 3. Sample ESP32 odometry & LiDAR
            tel, tel_rx, rx_error = link.snapshot()
            esp_age = now_mono - tel_rx if tel is not None and tel_rx > 0 else float("inf")
            if tel is not None and finite_number(tel.get("odl")) and finite_number(tel.get("odr")):
                odo.update(tel["odl"], tel["odr"], now_clk)
            ego = P.EgoState(odo.x, odo.v, odo.a)

            lidar_info = lidar.get_forward_gap_info(max_staleness=LIDAR_MAX_AGE)
            lidar_new = lidar.last_scan_time != last_lidar_scan_time
            last_lidar_scan_time = lidar.last_scan_time

            # 4. Run LeaderController or FollowerController
            ctrl_out: Optional[P.FollowerOutput] = None
            a_des = 0.0
            estimated_gap: Optional[float] = None
            comm_age = 0.0

            if me == 0:
                traveled = odo.x - odo.x0
                lidar_stop_hit = (
                    stop_lidar_m > 0.0
                    and bool(lidar_info.get("valid", False))
                    and finite_number(lidar_info.get("gap_m"))
                    and float(lidar_info["gap_m"]) <= stop_lidar_m
                )
                if not math.isfinite(traveled) or traveled >= distance_m or lidar_stop_hit:
                    desired_pwm, requested = 0, "STOP"
                else:
                    assert lead is not None
                    a_des = lead.step(now_clk, loop_dt, ego.v, params.cruise_speed, rx.get(1))
                    desired_pwm = drive.update(a_des, ego.v, loop_dt)
                    requested = "MOVE"
            else:
                assert ctrl is not None and pred_num is not None
                pred_msg = rx.get(pred_num)
                lead_msg = rx.get(0)
                comm_age = P.info_age(pred_msg, now_clk) if running_motion else 0.0

                if pred_state == "STOP" or lead_state == "STOP":
                    desired_pwm, requested = 0, "STOP"
                elif pred_state == "MOVE" or running_motion:
                    if not running_motion:
                        running_motion = True
                        motion_t0 = now_mono
                    ctrl_out = ctrl.step(
                        now_clk,
                        loop_dt,
                        ego,
                        pred_msg,
                        lead_msg,
                        lidar_gap=lidar_info.get("gap_m"),
                        lidar_valid=bool(lidar_info.get("valid", False)),
                        lidar_new=lidar_new,
                    )
                    a_des = ctrl_out.a_des
                    desired_pwm = drive.update(a_des, ego.v, loop_dt)
                    requested = "MOVE"
                    if pred_msg is not None and not params.use_fallback:
                        estimated_gap = pred_msg.x - ego.x
                else:
                    desired_pwm, requested = 0, "STANDBY"

            # 5. Final safety authority (P4 guard + P7 ACC fallback rule)
            pwm, effective, reason = safe_decision(
                desired_pwm=desired_pwm,
                requested_state=requested,
                guard=guard,
                comm_age=comm_age,
                esp_age=esp_age,
                telemetry=tel,
                lidar=lidar_info,
                estimated_gap=estimated_gap,
                loop_overrun=overrun,
                enable_tilt_guard=enable_tilt_guard,
                allow_lidar_acc_fallback=params.use_fallback,
            )

            if me > 0 and running_motion and (not params.use_fallback) and comm_age >= COMM_TIMEOUT:
                guard.fault_latched = True
                guard.latch_reason = f"V2V_TIMEOUT ({comm_age:.3f}s)"
                pwm, effective, reason = 0, "STOP", guard.latch_reason

            if effective == "STOP":
                drive.reset(0.0)

            cmd = 0 if effective == "STOP" else ramp_pwm(previous_pwm, pwm)
            previous_pwm = cmd
            if cmd > 0:
                yaw_deg = update_yaw_deg(yaw_deg, tel, rover_id, loop_dt, bias_override=live_gyro_bias)
            cmd_l, cmd_r = apply_yaw_hold(cmd, yaw_deg)
            link.send({"T": 11, "L": int(cmd_l), "R": int(cmd_r)})

            # 6. Broadcast V2VMessage (event-triggered if strategy == "event", always on STOP)
            should_tx = True
            if ev_trig is not None and effective == "MOVE":
                should_tx = ev_trig.should_send(ego.v, ego.a, now_clk)
            if should_tx:
                out_msg = P.V2VMessage(me, seq, now_clk, ego.x, ego.v, ego.a)
                raw_out = encode_v2v_packet(out_msg, effective, reason)
                for ip in targets:
                    try:
                        sock.sendto(raw_out, (ip, UDP_PORT))
                    except OSError as exc:
                        print(f"[{rover_id}] UDP send to {ip} failed: {exc}", file=sys.stderr)

            logs.append(
                make_log_entry(
                    now_mono - t0,
                    seq,
                    ego,
                    ctrl_out,
                    a_des,
                    lidar_info,
                    esp_age,
                    comm_age,
                    cmd_l,
                    cmd_r,
                    yaw_deg,
                    effective,
                    reason,
                    tel,
                    rx_error,
                    should_tx,
                )
            )
            seq += 1

            if effective == "STOP" and len(logs) > 3:
                break
            if motion_t0 is not None and (now_mono - motion_t0) >= MOTION_TIME_LIMIT:
                guard.fault_latched = True
                guard.latch_reason = "MOTION_TIME_LIMIT"
                break
            if motion_t0 is None and (now_mono - t0) >= STANDBY_TIME_LIMIT:
                guard.fault_latched = True
                guard.latch_reason = "STANDBY_TIME_LIMIT"
                break

    finally:
        if link is not None:
            for _ in range(3):
                try:
                    link.send({"T": 11, "L": 0, "R": 0})
                except Exception:
                    pass
                time.sleep(0.03)
        now_clk_end = time.time() if clock_mode == "wall" else 0.0
        if sock is not None:
            send_stop_relay(sock, targets, me, seq, P.EgoState(odo.x, odo.v, odo.a), now_clk_end)
        for obj in (lidar, sock, estop_sock, link):
            if obj is not None:
                try:
                    if hasattr(obj, "stop"):
                        obj.stop()
                    else:
                        obj.close()
                except Exception:
                    pass

        log_path = os.path.abspath(f"{stage}_{strategy}_{rover_id.lower()}_log.json")
        tmp_path = log_path + ".tmp"
        try:
            with open(tmp_path, "w", encoding="utf-8") as f:
                json.dump({"meta": start_meta, "samples": logs}, f, indent=2, allow_nan=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp_path, log_path)
            print(f"[{rover_id}] Log saved: {log_path}")
        except Exception as exc:
            print(f"[{rover_id}] CRITICAL: failed to persist log {log_path}: {exc}", file=sys.stderr)


# ---------------------------------------------------------------------------
# Built-In Offline Verification Suite
# ---------------------------------------------------------------------------
def run_tests() -> None:
    # 1. Stage preset construction
    for st, exp in (
        ("p5", (False, False, False)),
        ("p5b", (True, False, False)),
        ("p6", (True, True, False)),
        ("p7", (True, True, True)),
    ):
        p = build_rover_params(st)
        assert (p.use_adaptive_gap, p.use_envelope, p.use_fallback) == exp, st

    # 2. All 6 strategies instantiate and step cleanly with FollowerController + AccelToPWM
    ego = P.EgoState(x=-1.0, v=0.20, a=0.0)
    pmsg = P.V2VMessage(0, 10, 1.00, 0.0, 0.22, 0.0)
    for strat in P.STRATEGIES:
        fc = P.FollowerController(build_rover_params("p7"), strategy=strat)
        out = fc.step(1.05, 0.1, ego, pmsg, pmsg, lidar_gap=1.0, lidar_valid=True, lidar_new=True)
        assert math.isfinite(out.a_des) and out.mode == "CACC"
        drv = P.AccelToPWM(*ROVER_PWM_CAL["R2"])
        pwm = drv.update(out.a_des, ego.v, 0.1)
        assert 0 <= pwm <= 95

    # 3. V2V wire encode / decode & IP authentication
    m = P.V2VMessage(0, 5, 12.34, 1.5, 0.22, 0.01)
    raw = encode_v2v_packet(m, "MOVE", "OK")
    ok, dec, pstate, _ = decode_v2v_packet(raw, ROVER_IPS["R1"], local_now=99.0, clock_mode="receive_age")
    assert ok and dec is not None and dec.sender_id == 0 and pstate == "MOVE" and dec.sim_time == 99.0
    ok_bad, _, _, _ = decode_v2v_packet(raw, ROVER_IPS["R2"], local_now=99.0)
    assert not ok_bad  # R1 sender_id from R2 IP must be rejected

    # 4. SafetyGuard: P5/P6 latches STOP on V2V timeout; P7 stays active in ACC while LiDAR valid
    good_tel = {"v": 1120, "ax": 0, "ay": 0, "az": 1000}
    good_lidar = {"valid": True, "stale": False, "gap_m": 1.0, "scan_age": 0.02}
    bad_lidar = {"valid": False, "stale": True, "gap_m": None, "scan_age": 0.9}

    g_p5 = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    pwm, st, _ = safe_decision(60, "MOVE", g_p5, 0.80, 0.02, good_tel, good_lidar, 1.0, False, False, False)
    assert pwm == 0 and st == "STOP" and g_p5.fault_latched

    g_p7 = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    pwm, st, _ = safe_decision(60, "MOVE", g_p7, 0.80, 0.02, good_tel, good_lidar, None, False, False, True)
    assert pwm == 60 and st == "MOVE" and not g_p7.fault_latched
    # If LiDAR ALSO fails during V2V blackout in P7 -> immediate latched STOP
    pwm, st, _ = safe_decision(60, "MOVE", g_p7, 0.80, 0.02, good_tel, bad_lidar, None, False, False, True)
    assert pwm == 0 and st == "STOP" and g_p7.fault_latched

    # 5. JSON log serialization safety (allow_nan=False)
    entry = make_log_entry(
        1.0, 1, ego, None, float("nan"), bad_lidar, float("inf"), float("inf"),
        0, 0, 0.0, "STOP", "FAULT", None, "err", False,
    )
    json.dumps(entry, allow_nan=False)
    print("P5_ROVER_CONTROLLER_TESTS_PASS")


def main() -> None:
    ap = argparse.ArgumentParser(description="PLATOON-X P5-P7 Hardware Platoon Controller")
    ap.add_argument("role", nargs="?", choices=("R1", "R2", "R3", "test"), default="test")
    ap.add_argument("--stage", default="p5", choices=("p5", "p5b", "p6", "p7"))
    ap.add_argument("--strategy", default="baseline", choices=tuple(P.STRATEGIES))
    ap.add_argument("--distance", type=float, default=3.0, help="Leader travel distance (m)")
    ap.add_argument("--initial-gap-m", type=float, default=DEFAULT_GAP)
    ap.add_argument("--d0", type=float, default=0.90, help="Standstill gap d0 (m)")
    ap.add_argument("--h0", type=float, default=0.50, help="Nominal time gap h0 (s)")
    ap.add_argument("--cruise-speed", type=float, default=0.22, help="Leader cruise speed (m/s)")
    ap.add_argument("--gap-tol-m", type=float, default=GAP_TOL)
    ap.add_argument("--min-battery-v", type=float, default=DEFAULT_MIN_BATTERY_V)
    ap.add_argument("--clock-mode", default="receive_age", choices=("receive_age", "wall"))
    ap.add_argument("--inject-delay-s", type=float, default=0.0, help="Software V2V RX delay (s) for P5b/P6")
    ap.add_argument("--inject-blackout-start-s", type=float, default=0.0, help="V2V blackout start after MOVE (s)")
    ap.add_argument("--inject-blackout-dur-s", type=float, default=0.0, help="V2V blackout duration (s) for P7")
    ap.add_argument("--stop-lidar-m", type=float, default=0.0, help="R1 safe LiDAR stop threshold (m; 0 disables)")
    ap.add_argument("--uart", default=UART)
    ap.add_argument("--enable-tilt-guard", action="store_true")
    args = ap.parse_args()

    if args.role == "test":
        run_tests()
    else:
        run_node(
            rover_id=args.role,
            stage=args.stage,
            strategy=args.strategy,
            distance_m=args.distance,
            initial_gap_m=args.initial_gap_m,
            d0=args.d0,
            h0=args.h0,
            cruise_speed=args.cruise_speed,
            gap_tol_m=args.gap_tol_m,
            min_battery_v=args.min_battery_v,
            enable_tilt_guard=args.enable_tilt_guard,
            clock_mode=args.clock_mode,
            inject_delay_s=args.inject_delay_s,
            inject_blackout_start_s=args.inject_blackout_start_s,
            inject_blackout_dur_s=args.inject_blackout_dur_s,
            stop_lidar_m=args.stop_lidar_m,
            uart=args.uart,
        )


if __name__ == "__main__":
    main()

