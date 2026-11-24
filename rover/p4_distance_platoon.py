#!/usr/bin/env python3
"""PLATOON-X P4: three-rover distance platooning.

R1 is leader; R2 follows R1; R3 follows R2.

This version talks directly to the ESP32 UART instead of importing base_ctrl.py.
That avoids its blocking 1-second reads and asynchronous command queue while
preserving the Waveshare JSON UART protocol: T:900 startup/module command and
T:11 open-loop PWM command.

IMPORTANT: offline tests do not approve physical motion. Start with one rover,
wheels safely raised/restrained, then validate stop behavior at low speed in a
clear test area. Do not run three moving rovers until each stage is validated.
"""

from __future__ import annotations
import argparse
import json
import math
import os
import socket
import sys
import threading
import time
from typing import Any, Dict, Optional, Tuple

try:
    import serial
except ImportError:
    serial = None

for _p in ("/home/ws/ugv_rpi", "/home/ragul", os.getcwd()):
    if os.path.exists(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

from rover_ai_layer import SafetyGuard, AdvisoryOutput, CommMonitor

ROVER_IPS = {"R1": "172.17.80.170", "R2": "172.17.80.126", "R3": "172.17.80.171"}
ROVER_CPM = {"R1": 104.00, "R2": 103.50, "R3": 103.03}
GYRO_Z_BIAS_LSB = {"R1": -18.3574, "R2": -5.4588, "R3": 4.7229}
GYRO_SENS_LSB_PER_DPS = 16.4
GYRO_DEADBAND_DPS = 0.50
KP_YAW_PWM_PER_DEG = 2.5
MAX_STEER_PWM = 12
MIN_BATTERY_V = 8.0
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
DEFAULT_GAP = 0.70
GAP_TOL = 0.15
LEADER_PWM = 60
MAX_FOLLOW_PWM = 90
PWM_RAMP_UP = 15
STANDBY_TIME_LIMIT = 120.0
MOTION_TIME_LIMIT = 30.0


def finite_number(x: Any) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x))


def json_float(x: Any, ndigits: int = 4) -> Optional[float]:
    return round(float(x), ndigits) if finite_number(x) else None


def validate_params(distance: float, initial_gap: float, target_gap: float, tolerance: float) -> None:
    vals = (distance, initial_gap, target_gap, tolerance)
    if not all(finite_number(v) for v in vals):
        raise ValueError("All numeric parameters must be finite numbers")
    if not 0.10 <= distance <= 10.0:
        raise ValueError("--distance must be between 0.10 and 10.0 m")
    if not EMERGENCY_GAP < initial_gap <= 3.0:
        raise ValueError(f"--initial-gap-m must be > {EMERGENCY_GAP} and <= 3.0 m")
    if not EMERGENCY_GAP < target_gap <= 3.0:
        raise ValueError(f"--target-gap-m must be > {EMERGENCY_GAP} and <= 3.0 m")
    if not 0.02 <= tolerance <= 0.50:
        raise ValueError("--gap-tol-m must be between 0.02 and 0.50 m")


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


def battery_voltage(pkt: Optional[Dict[str, Any]]) -> Optional[float]:
    if not isinstance(pkt, dict):
        return None
    raw = pkt.get("v")
    if not finite_number(raw):
        return None
    value = float(raw) / 100.0 if float(raw) > 50.0 else float(raw)
    return value if math.isfinite(value) and 0.0 < value < 30.0 else None


def tilt_from_accel(pkt: Optional[Dict[str, Any]]) -> Optional[float]:
    """Approximate gravity-vector tilt. Not reliable during strong acceleration."""
    if not isinstance(pkt, dict) or not all(k in pkt for k in ("ax", "ay", "az")):
        return None
    try:
        ax, ay, az = (float(pkt[k]) for k in ("ax", "ay", "az"))
        if not all(math.isfinite(v) for v in (ax, ay, az)) or math.sqrt(ax*ax + ay*ay + az*az) < 1e-6:
            return None
        return math.degrees(math.atan2(math.hypot(ax, ay), abs(az)))
    except (TypeError, ValueError):
        return None


def compute_gap(initial_gap: float, predecessor_distance: float, own_distance: float) -> float:
    return initial_gap + predecessor_distance - own_distance


def follower_pwm(predecessor_pwm: int, predecessor_distance: float, own_distance: float,
                 initial_gap: float, target_gap: float, kp: float = 100.0) -> Tuple[int, float]:
    gap = compute_gap(initial_gap, predecessor_distance, own_distance)
    if not math.isfinite(gap) or gap <= EMERGENCY_GAP:
        return 0, gap
    target = int(round(predecessor_pwm + kp * (gap - target_gap)))
    return max(0, min(MAX_FOLLOW_PWM, target)), gap


def ramp_pwm(previous: int, target: int) -> int:
    if target <= previous:
        return max(0, target)
    return min(target, previous + PWM_RAMP_UP)


def update_yaw_deg(yaw_deg: float, tel: Optional[Dict[str, Any]], rover_id: str, dt_s: float) -> float:
    """Integrates bias-corrected gz (positive=CCW/Left) with noise deadband."""
    if not isinstance(tel, dict) or not finite_number(tel.get("gz")) or dt_s <= 0.0 or dt_s > 0.5:
        return yaw_deg
    bias = GYRO_Z_BIAS_LSB.get(rover_id, 0.0)
    rate_dps = (float(tel["gz"]) - bias) / GYRO_SENS_LSB_PER_DPS
    if abs(rate_dps) <= GYRO_DEADBAND_DPS:
        return yaw_deg
    return yaw_deg + rate_dps * dt_s


def apply_yaw_hold(base_pwm: int, yaw_deg: float, max_pwm: int = MAX_FOLLOW_PWM) -> Tuple[int, int]:
    """Applies differential heading-hold trim. Positive yaw (Left) trims Right (L > R)."""
    if base_pwm <= 0:
        return 0, 0
    trim = max(-MAX_STEER_PWM, min(MAX_STEER_PWM, int(round(KP_YAW_PWM_PER_DEG * yaw_deg))))
    pwm_l = max(0, min(max_pwm, base_pwm + trim))
    pwm_r = max(0, min(max_pwm, base_pwm - trim))
    return pwm_l, pwm_r


def validate_v2v(packet: Any, sender_ip: str, predecessor_id: str, predecessor_ip: str,
                 monitor: CommMonitor, rx_time: float) -> Tuple[bool, Optional[dict], str]:
    if sender_ip != predecessor_ip:
        return False, None, "sender IP mismatch"
    if not isinstance(packet, dict) or packet.get("schema_version") != 1:
        return False, None, "invalid packet/schema"
    if packet.get("rover_id") != predecessor_id:
        return False, None, "predecessor ID mismatch"
    seq = packet.get("sequence")
    if isinstance(seq, bool) or not isinstance(seq, int) or seq <= 0:
        return False, None, "invalid sequence"
    state = packet.get("platoon_state")
    if state not in ("STANDBY", "MOVE", "STOP"):
        return False, None, "invalid platoon state"
    dist, pwm = packet.get("platoon_dist_m"), packet.get("platoon_pwm")
    if not finite_number(dist) or float(dist) < 0:
        return False, None, "invalid distance"
    if isinstance(pwm, bool) or not isinstance(pwm, int) or not 0 <= pwm <= 255:
        return False, None, "invalid PWM"
    if not monitor.on_packet(seq, rx_time):
        return False, None, "duplicate/out-of-order sequence"
    return True, {"seq": seq, "state": state, "dist": float(dist), "pwm": pwm}, "OK"


def safe_decision(desired_pwm: int, requested_state: str, guard: SafetyGuard,
                  comm_age: float, esp_age: float, telemetry: Optional[dict],
                  lidar: Optional[dict], estimated_gap: Optional[float],
                  loop_overrun: bool, enable_tilt_guard: bool) -> Tuple[int, str, str]:
    """Return (PWM, effective state, reason). All hard faults latch until restart."""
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
    if estimated_gap is not None and (not math.isfinite(estimated_gap) or estimated_gap <= EMERGENCY_GAP):
        return stop(f"ESTIMATED_GAP_EMERGENCY ({estimated_gap:.3f}m)")
    if not isinstance(lidar, dict) or lidar.get("stale", True):
        return stop("LIDAR_MISSING_OR_STALE")
    gap = lidar.get("gap_m")
    if not lidar.get("valid", False) or not finite_number(gap) or float(gap) <= 0:
        return stop("LIDAR_NO_VALID_FORWARD_RETURN")
    if requested_state == "STOP":
        return stop("REQUESTED_STOP")
    if requested_state == "STANDBY":
        return 0, "STANDBY", "Waiting for predecessor"

    adv = AdvisoryOutput(band="GOOD", scale=1.0, reason="P4 distance controller")
    decision = guard.evaluate(
        info_age=comm_age, advisory=adv, volt=volt,
        tilt=tilt if enable_tilt_guard else None,
        lidar_info=lidar, lidar_stop_gap=LIDAR_STOP, lidar_warn_gap=LIDAR_WARN,
    )
    if decision.mode == "STOP":
        guard.fault_latched = True
        guard.latch_reason = decision.reason
        return 0, "STOP", decision.reason
    if decision.mode == "CAUTION":
        return max(0, int(round(desired_pwm * decision.scale))), "MOVE", decision.reason
    return max(0, desired_pwm), "MOVE", decision.reason


def make_packet(rover_id: str, seq: int, state: str, distance: float, pwm: int,
                guard_reason: str = "") -> dict:
    return {
        "schema_version": 1, "rover_id": rover_id, "sequence": seq,
        "timestamp_monotonic_ns": time.monotonic_ns(),
        "platoon_state": state, "platoon_dist_m": round(distance, 4),
        "platoon_pwm": int(pwm), "guard_reason": guard_reason[:160],
    }


def make_log_entry(t_s: float, seq: int, distance: float, estimated_gap: Optional[float],
                   lidar_info: Optional[dict], esp_age: float, comm_age: float,
                   cmd_l: int, cmd_r: int, yaw_deg: float, effective: str, reason: str,
                   tel: Optional[dict], rx_error: Optional[str]) -> dict:
    return {
        "t_s": round(t_s, 3),
        "sequence": seq,
        "distance_m": json_float(distance),
        "estimated_gap_m": json_float(estimated_gap),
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
    }


def check_estop_packet(packet: Any, rover_id: str) -> bool:
    """Returns True if an incoming UDP packet is a valid E-Stop for ALL or this rover."""
    if not isinstance(packet, dict):
        return False
    return packet.get("type") == "ESTOP" and packet.get("target") in ("ALL", rover_id)


def send_stop_relay(sock: Optional[socket.socket], downstream_ip: Optional[str],
                    rover_id: str, sequence: int, distance: float) -> int:
    if sock is None or downstream_ip is None:
        return sequence
    for _ in range(5):
        try:
            sock.sendto(json.dumps(make_packet(rover_id, sequence, "STOP", distance, 0,
                                               "STOP_RELAY_OR_SHUTDOWN")).encode(),
                        (downstream_ip, UDP_PORT))
        except OSError as exc:
            print(f"[WARN] STOP relay UDP send failed: {exc}", file=sys.stderr)
        sequence += 1
        time.sleep(0.04)
    return sequence


def run_tests() -> None:
    assert abs(compute_gap(0.7, 1.0, 1.0) - 0.7) < 1e-9
    p, g = follower_pwm(60, 0.3, 1.0, 0.7, 0.7)
    assert p == 0 and abs(g - 0.0) < 1e-9
    assert ramp_pwm(0, 60) == 15 and ramp_pwm(60, 0) == 0
    assert battery_voltage({"v": 1180}) == 11.8
    assert battery_voltage({"v": float("nan")}) is None
    assert tilt_from_accel({"ax": 0, "ay": 0, "az": 1000}) == 0.0

    # V2V validation: IP, duplicate, seq=None, negative/NaN dist
    monitor = CommMonitor(comm_timeout=COMM_TIMEOUT)
    good = {"schema_version": 1, "rover_id": "R1", "sequence": 1,
            "platoon_state": "MOVE", "platoon_dist_m": 0.5, "platoon_pwm": 60}
    ok, parsed, _ = validate_v2v(good, ROVER_IPS["R1"], "R1", ROVER_IPS["R1"], monitor, 1.0)
    assert ok and parsed["state"] == "MOVE"
    assert not validate_v2v(good, ROVER_IPS["R1"], "R1", ROVER_IPS["R1"], monitor, 1.1)[0]
    assert not validate_v2v({**good, "sequence": 2}, "127.0.0.1", "R1", ROVER_IPS["R1"], monitor, 1.2)[0]
    assert not validate_v2v({**good, "sequence": None}, ROVER_IPS["R1"], "R1", ROVER_IPS["R1"], monitor, 1.2)[0]
    assert not validate_v2v({**good, "sequence": 2, "platoon_dist_m": -0.1}, ROVER_IPS["R1"], "R1", ROVER_IPS["R1"], monitor, 1.2)[0]
    assert not validate_v2v({**good, "sequence": 2, "platoon_dist_m": float("nan")}, ROVER_IPS["R1"], "R1", ROVER_IPS["R1"], monitor, 1.2)[0]

    good_tel = {"v": 1180, "ax": 0, "ay": 0, "az": 1000}
    good_lidar = {"valid": True, "stale": False, "gap_m": 1.0, "scan_age": 0.02}

    # Nominal + CAUTION (no minimum PWM floor)
    guard = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    pwm, state, _ = safe_decision(60, "MOVE", guard, 0.05, 0.05, good_tel, good_lidar, 0.7, False, False)
    assert pwm == 60 and state == "MOVE"
    caut_lidar = {"valid": True, "stale": False, "gap_m": 0.50, "scan_age": 0.02}
    pwm_c, state_c, _ = safe_decision(60, "MOVE", guard, 0.05, 0.05, good_tel, caut_lidar, 0.7, False, False)
    assert pwm_c == 24 and state_c == "MOVE"  # 60 * 0.40 = 24, no floor

    # Emergency gap latches STOP
    guard2 = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    pwm, state, reason = safe_decision(60, "MOVE", guard2, 0.05, 0.05, good_tel, good_lidar, 0.3, False, False)
    assert pwm == 0 and state == "STOP" and guard2.fault_latched and "EMERGENCY" in reason
    pwm, state, _ = safe_decision(60, "MOVE", guard2, 0.05, 0.05, good_tel, good_lidar, 0.7, False, False)
    assert pwm == 0 and state == "STOP"  # remains latched

    # Stale ESP32 + invalid LiDAR
    guard3 = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    pwm, state, _ = safe_decision(60, "MOVE", guard3, 0.05, 0.30, good_tel, good_lidar, 0.7, False, False)
    assert pwm == 0 and state == "STOP"
    guard4 = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    bad_lidar = {"valid": False, "stale": False, "gap_m": None}
    pwm, state, _ = safe_decision(60, "MOVE", guard4, 0.05, 0.05, good_tel, bad_lidar, 0.7, False, False)
    assert pwm == 0 and state == "STOP"

    # End-to-end R1 -> R2 -> R3 STOP relay (R2 emergency gap triggers STOP relayed to R3)
    g_r2 = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    g_r3 = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    m_r2 = CommMonitor(comm_timeout=COMM_TIMEOUT)
    m_r3 = CommMonitor(comm_timeout=COMM_TIMEOUT)
    pkt_r1 = make_packet("R1", 10, "MOVE", 0.50, 60)
    ok2, p1, _ = validate_v2v(pkt_r1, ROVER_IPS["R1"], "R1", ROVER_IPS["R1"], m_r2, 5.0)
    assert ok2
    des2, gap2 = follower_pwm(p1["pwm"], p1["dist"], 0.90, 0.70, 0.70)
    pwm2, st2, rsn2 = safe_decision(des2, "MOVE", g_r2, 0.02, 0.02, good_tel, good_lidar, gap2, False, False)
    assert pwm2 == 0 and st2 == "STOP" and g_r2.fault_latched
    pkt_r2 = make_packet("R2", 10, st2, 0.90, pwm2, rsn2)
    ok3, p2, _ = validate_v2v(pkt_r2, ROVER_IPS["R2"], "R2", ROVER_IPS["R2"], m_r3, 5.05)
    assert ok3 and p2["state"] == "STOP" and p2["pwm"] == 0
    pwm3, st3, _ = safe_decision(0, p2["state"], g_r3, 0.02, 0.02, good_tel, good_lidar, 0.70, False, False)
    assert pwm3 == 0 and st3 == "STOP" and g_r3.fault_latched

    # JSON serialization safety (allow_nan=False) even with NaN/inf inputs
    entry = make_log_entry(1.0, 1, float("nan"), float("inf"), {"valid": False, "stale": True, "gap_m": float("nan"), "scan_age": float("inf")}, float("inf"), float("inf"), 0, 0, 0.0, "STOP", "FAULT", None, "err")
    json.dumps(entry, allow_nan=False)

    # IMU gyro heading-hold tests
    assert update_yaw_deg(0.0, {"gz": -18.3574}, "R1", 0.1) == 0.0  # Deadband filters noise
    y_left = update_yaw_deg(0.0, {"gz": -18.3574 + 164.0}, "R1", 0.1)  # +10 deg/s * 0.1s = +1.0 deg
    assert abs(y_left - 1.0) < 1e-4
    pl, pr = apply_yaw_hold(60, 4.0)  # Drifted Left -> trim Right (L > R)
    assert pl > 60 and pr < 60
    assert apply_yaw_hold(0, 4.0) == (0, 0)  # STOP never drives wheels

    # Operator GUI E-Stop helper
    assert check_estop_packet({"type": "ESTOP", "target": "ALL"}, "R2")
    assert check_estop_packet({"type": "ESTOP", "target": "R2"}, "R2")
    assert not check_estop_packet({"type": "ESTOP", "target": "R1"}, "R2")

    validate_params(2.0, 0.7, 0.7, 0.15)
    for args in ((float("nan"), .7, .7, .15), (2, .2, .7, .15)):
        try:
            validate_params(*args)
            raise AssertionError("bad parameters were accepted")
        except ValueError:
            pass
    print("P4_OFFLINE_TESTS_PASS")


def run_node(rover_id: str, distance_m: float, initial_gap_m: float,
             target_gap_m: float, gap_tol_m: float, enable_tilt_guard: bool,
             uart: str) -> None:
    from lidar_module import LidarModule

    validate_params(distance_m, initial_gap_m, target_gap_m, gap_tol_m)
    pred_id = {"R2": "R1", "R3": "R2"}.get(rover_id)
    downstream_id = {"R1": "R2", "R2": "R3"}.get(rover_id)
    pred_ip = ROVER_IPS[pred_id] if pred_id else None
    downstream_ip = ROVER_IPS[downstream_id] if downstream_id else None
    seq = 1
    distance = 0.0
    previous_pwm = 0
    logs = []
    start_meta = {
        "rover_id": rover_id, "distance_target_m": distance_m,
        "initial_gap_assumption_m": initial_gap_m,
        "target_gap_m": target_gap_m, "gap_tolerance_m": gap_tol_m,
        "tilt_guard_enabled": enable_tilt_guard,
        "warning": "Initial spacing is an operator-measured assumption; forward LiDAR return is not proof of predecessor identity.",
    }
    link = lidar = sock = estop_sock = None
    guard = SafetyGuard(comm_timeout=COMM_TIMEOUT, latch_faults=True)
    guard.MIN_VOLTAGE = MIN_BATTERY_V
    comm = CommMonitor(comm_timeout=COMM_TIMEOUT)
    pred_state, pred_distance, pred_pwm = "STANDBY", 0.0, 0
    running_motion = False
    motion_t0: Optional[float] = None
    yaw_deg = 0.0
    try:
        link = ESP32Link(uart)
        lidar = LidarModule()
        if not lidar.start():
            raise RuntimeError("LiDAR failed to start")
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", UDP_PORT))
        sock.settimeout(0.01)

        estop_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        estop_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        estop_sock.bind(("0.0.0.0", ESTOP_PORT))
        estop_sock.setblocking(False)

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

        lidar_info = lidar.get_forward_gap_info(max_staleness=LIDAR_MAX_AGE)
        deadline = time.monotonic() + 3.0
        while (lidar_info.get("stale", True) or not lidar_info.get("valid", False)) and time.monotonic() < deadline:
            time.sleep(0.05)
            lidar_info = lidar.get_forward_gap_info(max_staleness=LIDAR_MAX_AGE)
        if lidar_info.get("stale", True) or not lidar_info.get("valid", False):
            raise RuntimeError("No valid fresh forward LiDAR return at startup; aborting")
        if rover_id != "R1":
            measured = lidar_info.get("gap_m")
            if not finite_number(measured) or abs(float(measured) - initial_gap_m) > gap_tol_m:
                raise RuntimeError(
                    f"Initial forward LiDAR distance {measured!r} does not match operator gap "
                    f"{initial_gap_m:.2f}m within {gap_tol_m:.2f}m. Confirm sensor sees predecessor rear face."
                )
        start_odl = tel.get("odl")
        start_odr = tel.get("odr")
        if not finite_number(start_odl) or not finite_number(start_odr):
            raise RuntimeError("Initial odometry ticks missing/invalid")
        start_meta.update({
            "initial_lidar_forward_return_m": json_float(lidar_info.get("gap_m")),
            "start_odl": int(start_odl), "start_odr": int(start_odr),
            "uart": uart, "host": socket.gethostname(),
        })
        print(f"[{rover_id}] Ready. Initial LiDAR return={lidar_info['gap_m']:.3f}m; "
              f"configured gap={initial_gap_m:.3f}m. Verify this is the predecessor, not another obstacle.")

        t0 = last_tick = time.monotonic()
        next_tick = t0
        if rover_id == "R1":
            motion_t0 = t0
        while True:
            now = time.monotonic()
            # Check dedicated operator GUI E-Stop socket first
            if estop_sock is not None:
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

            if pred_ip:
                while True:
                    try:
                        raw, addr = sock.recvfrom(8192)
                    except socket.timeout:
                        break
                    except OSError as exc:
                        print(f"[{rover_id}] UDP receive failure: {exc}", file=sys.stderr)
                        break
                    try:
                        pkt = json.loads(raw.decode("utf-8"))
                        ok, parsed, why = validate_v2v(pkt, addr[0], pred_id, pred_ip, comm, time.monotonic())
                        if ok and parsed:
                            pred_state, pred_distance, pred_pwm = parsed["state"], parsed["dist"], parsed["pwm"]
                        else:
                            print(f"[{rover_id}] rejected V2V packet: {why}", file=sys.stderr)
                    except (UnicodeDecodeError, json.JSONDecodeError):
                        print(f"[{rover_id}] rejected malformed V2V JSON", file=sys.stderr)

            if now < next_tick:
                time.sleep(min(0.003, next_tick - now))
                continue
            loop_dt = now - last_tick
            last_tick = now
            next_tick += PERIOD
            overrun = loop_dt > LOOP_OVERRUN and len(logs) > 2

            tel, tel_rx, rx_error = link.snapshot()
            esp_age = now - tel_rx if tel is not None and tel_rx > 0 else float("inf")
            if tel is not None and finite_number(tel.get("odl")) and finite_number(tel.get("odr")):
                distance = (((float(tel["odl"]) - float(start_odl)) +
                             (float(tel["odr"]) - float(start_odr))) / 2.0) / ROVER_CPM[rover_id]
            else:
                distance = float("nan")
            lidar_info = lidar.get_forward_gap_info(max_staleness=LIDAR_MAX_AGE)

            if rover_id == "R1":
                if not math.isfinite(distance) or distance >= distance_m:
                    desired, estimated_gap, requested = 0, None, "STOP"
                else:
                    desired, estimated_gap, requested = LEADER_PWM, None, "MOVE"
                comm_age = 0.0
            else:
                comm_age = comm.get_info_age(now) if running_motion else 0.0
                if pred_state == "STOP":
                    desired, requested = 0, "STOP"
                    estimated_gap = compute_gap(initial_gap_m, pred_distance, distance) if math.isfinite(distance) else None
                elif pred_state == "MOVE":
                    if not running_motion:
                        running_motion = True
                        motion_t0 = now
                    if not math.isfinite(distance):
                        desired, estimated_gap, requested = 0, None, "STOP"
                    else:
                        desired, estimated_gap = follower_pwm(pred_pwm, pred_distance, distance,
                                                              initial_gap_m, target_gap_m)
                        requested = "MOVE"
                else:
                    desired, estimated_gap, requested = 0, None, "STANDBY"

            pwm, effective, reason = safe_decision(
                desired, requested, guard, comm_age, esp_age, tel, lidar_info,
                estimated_gap, overrun, enable_tilt_guard)
            if rover_id != "R1" and running_motion and comm_age >= COMM_TIMEOUT:
                guard.fault_latched = True
                guard.latch_reason = f"V2V_TIMEOUT ({comm_age:.3f}s)"
                pwm, effective, reason = 0, "STOP", guard.latch_reason

            if requested == "STOP" and not guard.fault_latched:
                guard.fault_latched = True
                guard.latch_reason = "PREDECESSOR_STOP_OR_MISSION_COMPLETE"
                pwm, effective, reason = 0, "STOP", guard.latch_reason

            cmd = 0 if effective == "STOP" else ramp_pwm(previous_pwm, pwm)
            previous_pwm = cmd
            if cmd > 0:
                yaw_deg = update_yaw_deg(yaw_deg, tel, rover_id, loop_dt)
            cmd_l, cmd_r = apply_yaw_hold(cmd, yaw_deg)
            link.send({"T": 11, "L": int(cmd_l), "R": int(cmd_r)})

            out = make_packet(rover_id, seq, effective, distance if math.isfinite(distance) else 0.0, cmd, reason)
            if downstream_ip:
                try:
                    sock.sendto(json.dumps(out).encode("utf-8"), (downstream_ip, UDP_PORT))
                except OSError as exc:
                    print(f"[{rover_id}] downstream UDP send failed: {exc}", file=sys.stderr)
                    guard.fault_latched = True
                    guard.latch_reason = f"DOWNSTREAM_SEND_FAILURE: {exc}"
                    link.send({"T": 11, "L": 0, "R": 0})
                    cmd_l = cmd_r = 0
                    effective, reason = "STOP", guard.latch_reason

            logs.append(make_log_entry(now - t0, seq, distance, estimated_gap, lidar_info,
                                       esp_age, comm_age, cmd_l, cmd_r, yaw_deg, effective, reason, tel, rx_error))
            seq += 1
            if effective == "STOP" and len(logs) > 3:
                break
            if motion_t0 is not None and (now - motion_t0) >= MOTION_TIME_LIMIT:
                guard.fault_latched = True
                guard.latch_reason = "MOTION_TIME_LIMIT"
                break
            if motion_t0 is None and (now - t0) >= STANDBY_TIME_LIMIT:
                guard.fault_latched = True
                guard.latch_reason = "STANDBY_TIME_LIMIT"
                break

    finally:
        if link is not None:
            for _ in range(3):
                try:
                    link.send({"T": 11, "L": 0, "R": 0})
                except Exception as exc:
                    print(f"[{rover_id}] UART STOP write failed: {exc}", file=sys.stderr)
                time.sleep(0.03)
        if sock is not None:
            seq = send_stop_relay(sock, downstream_ip, rover_id, seq, distance if math.isfinite(distance) else 0.0)
        if lidar is not None:
            try:
                lidar.stop()
            except Exception as exc:
                print(f"[{rover_id}] LiDAR shutdown error: {exc}", file=sys.stderr)
        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass
        if estop_sock is not None:
            try:
                estop_sock.close()
            except Exception:
                pass
        if link is not None:
            link.close()
        log_path = os.path.abspath(f"p4_{rover_id.lower()}_log.json")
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


def main() -> None:
    parser = argparse.ArgumentParser(description="PLATOON-X P4 distance platooning")
    parser.add_argument("role", nargs="?", choices=("R1", "R2", "R3", "test"), default="test")
    parser.add_argument("--distance", type=float, default=2.0, help="Leader travel distance in metres")
    parser.add_argument("--initial-gap-m", type=float, default=DEFAULT_GAP)
    parser.add_argument("--target-gap-m", type=float, default=DEFAULT_GAP)
    parser.add_argument("--gap-tol-m", type=float, default=GAP_TOL)
    parser.add_argument("--uart", default=UART)
    parser.add_argument("--enable-tilt-guard", action="store_true",
                        help="Enable uncalibrated accelerometer tilt threshold; validate first")
    args = parser.parse_args()
    if args.role == "test":
        run_tests()
    else:
        run_node(args.role, args.distance, args.initial_gap_m, args.target_gap_m,
                 args.gap_tol_m, args.enable_tilt_guard, args.uart)


if __name__ == "__main__":
    main()
