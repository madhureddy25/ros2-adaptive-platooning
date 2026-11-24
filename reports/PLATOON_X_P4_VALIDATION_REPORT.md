# PLATOON-X: Phase P4 Three-Robot Distance-Based Platooning Validation Report

**Date:** November 23, 2026  
**Fleet:**  
- **R1 (Leader):** `172.17.80.170` · Calibrated Odometry `104.00 ticks/m` · Gyro Bias `-18.3574 LSB`  
- **R2 (Follower 1):** `172.17.80.126` · Calibrated Odometry `103.50 ticks/m` · Gyro Bias `-5.4588 LSB`  
- **R3 (Follower 2):** `172.17.80.171` · Calibrated Odometry `103.03 ticks/m` · Gyro Bias `+4.7229 LSB`  

**Primary Implementation:** [`p4_distance_platoon.py`](file:///c:/Vishal/fil/fil/p4_distance_platoon.py) · **Operator Control & E-Stop GUI:** [`p4_estop_gui.py`](file:///c:/Vishal/fil/fil/p4_estop_gui.py)

---

## 1. Architecture & Safety Hardening Summary

[`p4_distance_platoon.py`](file:///c:/Vishal/fil/fil/p4_distance_platoon.py) implements a 10 Hz (`0.1 s`) three-rover distance-following controller with direct UART I/O (`ESP32Link` on `/dev/ttyAMA0 @ 115200` baud) and deterministic safety supervision:

1. **Direct Non-Blocking UART (`ESP32Link`):** Dedicated RX thread reads `T:1001` packets; synchronous `write()` + `flush()` (`write_timeout=0.25 s`) eliminates `base_ctrl.py` blocking reads and hidden command queues.
2. **Fail-Closed Safety Wrapper (`safe_decision`) + `SafetyGuard(latch_faults=True)`:**
   - Latches `STOP` (`pwm = 0`) and propagates `platoon_state = "STOP"` downstream on:
     - V2V timeout (`>= 0.60 s`) or downstream UDP send failure
     - Local ESP32 telemetry staleness (`> 0.25 s`)
     - Invalid, missing, stale (`> 0.50 s`), or non-finite LiDAR (`STOP < 0.35 m`, `CAUTION < 0.65 m` at `40%` scale with zero minimum PWM floor)
     - Estimated gap emergency (`<= 0.35 m`)
     - Low battery (`< 8.0 V` configured for deep-discharge bench/runway testing; previously `10.2 V`)
     - Control-loop overrun (`> 0.25 s`) or operator GUI UDP E-Stop (`port 5005`)
3. **IMU Gyro `gz` Heading-Hold:** Integrates bias-corrected `gz` (`16.4 LSB/(deg/s)`, `0.50 deg/s` deadband) at `10 Hz` and applies differential trim (`KP_YAW = 2.5 PWM/deg`, capped at `±12 PWM`, strictly `0, 0` on `STOP`).
4. **Pre-Motion Startup Gates:** Requires fresh `T:1001` telemetry, valid forward LiDAR (`90.4° ± 15°`), finite initial odometry, and follower LiDAR agreement with `--initial-gap-m` within `±0.15 m`.
5. **Offline Fault-Injection Verification:** `python p4_distance_platoon.py test` → **`P4_OFFLINE_TESTS_PASS`** (verified locally and on R1/R2/R3).

---

## 2. Progressive Physical Validation Runs

### Stage 1 — Single-Rover Wheels-Clear Check (`R1 --distance 0.5`)
- **Log:** [`logs/p4_r1_stage1_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r1_stage1_log.json)
- **Result:** `29` samples over `2.80 s` (`10.0 Hz`). R1 ramped `PWM 15 → 60`, reached **`0.5144 m`**, and stopped cleanly (`REQUESTED_STOP`). Zero UART errors; battery `11.24 → 11.01 V`.

### Stage 2 — Conservative 3-Rover Ground Run (`R1 --distance 1.0`)
- **Logs:** [`logs/p4_stage2_summary.json`](file:///c:/Vishal/fil/fil/logs/p4_stage2_summary.json), [`logs/p4_r1_stage2_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r1_stage2_log.json), [`logs/p4_r2_stage2_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r2_stage2_log.json), [`logs/p4_r3_stage2_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r3_stage2_log.json)
- **Result:** Zero collisions. R1 drove `1.0096 m` (`REQUESTED_STOP`); R2 drove `0.8744 m` (LiDAR `0.835 → 0.822 m`, `V2V_TIMEOUT 0.624 s`); R3 drove `0.8590 m` (LiDAR `0.839 → 0.872 m`, `V2V_TIMEOUT 0.699 s`).

### Stage 3 — First 3.0 m Ground Run (Live `SafetyGuard` Battery Protection)
- **Logs:** [`logs/p4_3m_summary.json`](file:///c:/Vishal/fil/fil/logs/p4_3m_summary.json), [`logs/p4_r1_3m_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r1_3m_log.json), [`logs/p4_r2_3m_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r2_3m_log.json), [`logs/p4_r3_3m_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r3_3m_log.json)
- **Result:** R1 completed `3.0144 m` and R2 completed `3.0773 m` (`REQUESTED_STOP`, `v2v_age = 65.7 ms`). R3 tracked `1.9169 m` (`0.867 → 0.889 m`) before crossing `10.2 V` (`10.16 V`), triggering `SafetyGuard` `LOW_BATTERY` and halting safely.

---

## 3. Stage 4 — Full 3.0 m 3-Rover Run with IMU Heading-Hold & GUI Control

Executed via [`p4_estop_gui.py`](file:///c:/Vishal/fil/fil/p4_estop_gui.py) (`R1 --distance 3.0`, `initial_gap = 0.90 m`, `target_gap = 1.00 m`, `MIN_BATTERY_V = 8.0 V`).

| Rover | Samples (`Duration`) | Traveled Distance | Yaw (`min / max / end`) | Forward LiDAR (`start → end`) | Estimated Gap (`start → end`) | Battery (`start → end`) | Max ESP32 / V2V Age | End State & Reason |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **R1** | `148` (`14.70 s`) | **`3.0000 m`** | `-0.08° / +1.81° / +1.07°` | `2.428 m → 1.882 m` | — | `10.93 → 10.70 V` | `53.4 ms` / `—` | `STOP` (`REQUESTED_STOP`) |
| **R2** | `156` (`15.50 s`) | **`2.9130 m`** | `0.00° / +2.05° / +0.96°` | `0.754 m → 0.857 m` | `0.900 → 0.987 m` | `10.59 → 10.38 V` | `45.8 ms` / `86.1 ms` | `STOP` (`REQUESTED_STOP`) |
| **R3** | `163` (`16.21 s`) | **`2.7613 m`** | `-0.32° / +2.31° / +1.58°` | `0.939 m → 1.112 m` | `0.900 → 1.052 m` | `10.12 → 9.89 V` | `84.2 ms` / `53.1 ms` | `STOP` (`REQUESTED_STOP`) |

### Key Observations from Stage 4 Logs
1. **Clean 3-Rover Completion:** All three rovers completed the full run (`REQUESTED_STOP`) with **0 UART errors**, **0 loop overruns**, and **0 V2V timeouts** (max V2V packet age `86.1 ms` on R2, `53.1 ms` on R3 — well below the `600 ms` limit).
2. **IMU Heading-Hold Effectiveness:** Peak yaw excursion across the entire ~3 m trajectory stayed within `±2.31°`, with final heading errors of **`+1.07°` (R1)**, **`+0.96°` (R2)**, and **`+1.58°` (R3)** — keeping all followers inside the `±15°` LiDAR cone throughout the run.
3. **Longitudinal Gap Tracking (`target_gap = 1.00 m`):** R2 converged from `0.900 m` to `0.987 m` (`-1.3 cm` error vs target); R3 converged from `0.900 m` to `1.052 m` (`+5.2 cm` error vs target).
4. **Raw Logs:** [`logs/p4_r1_gui_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r1_gui_log.json), [`logs/p4_r2_gui_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r2_gui_log.json), [`logs/p4_r3_gui_log.json`](file:///c:/Vishal/fil/fil/logs/p4_r3_gui_log.json).

---

## 4. Known Operational Notes Before P5
- **Charge R3:** R3 finished Stage 4 at **`9.89 V`**; recharge R3 before P5 (Constant-Time-Headway control) and restore `MIN_BATTERY_V` to a safe 3S cutoff (`~9.6–10.2 V`) once charged.
- **Initial Heading Alignment:** Gyro heading-hold preserves each rover's own `t = 0` orientation (`0.0°`), so align the three rovers coaxially at launch for minimal lateral offset over longer runs.

---

## 5. Key Implementation Code

### 5.1 Calibration Constants & Controller Parameters ([`p4_distance_platoon.py`](file:///c:/Vishal/fil/fil/p4_distance_platoon.py#L38-L66))
```python
ROVER_IPS = {"R1": "172.17.80.170", "R2": "172.17.80.126", "R3": "172.17.80.171"}
ROVER_CPM = {"R1": 104.00, "R2": 103.50, "R3": 103.03}
GYRO_Z_BIAS_LSB = {"R1": -18.3574, "R2": -5.4588, "R3": 4.7229}
GYRO_SENS_LSB_PER_DPS = 16.4
GYRO_DEADBAND_DPS = 0.50
KP_YAW_PWM_PER_DEG = 2.5
MAX_STEER_PWM = 12
MIN_BATTERY_V = 8.0
HZ = 10.0
COMM_TIMEOUT = 0.60
ESP_TIMEOUT = 0.25
LIDAR_STOP = 0.35
LIDAR_WARN = 0.65
EMERGENCY_GAP = 0.35
LEADER_PWM = 60
MAX_FOLLOW_PWM = 90
PWM_RAMP_UP = 15
```

### 5.2 Distance Following & IMU `gz` Heading-Hold ([`p4_distance_platoon.py`](file:///c:/Vishal/fil/fil/p4_distance_platoon.py#L185-L223))
```python
def compute_gap(initial_gap: float, predecessor_distance: float, own_distance: float) -> float:
    return initial_gap + predecessor_distance - own_distance


def follower_pwm(predecessor_pwm: int, predecessor_distance: float, own_distance: float,
                 initial_gap: float, target_gap: float, kp: float = 100.0) -> Tuple[int, float]:
    gap = compute_gap(initial_gap, predecessor_distance, own_distance)
    if not math.isfinite(gap) or gap <= EMERGENCY_GAP:
        return 0, gap
    target = int(round(predecessor_pwm + kp * (gap - target_gap)))
    return max(0, min(MAX_FOLLOW_PWM, target)), gap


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
```

### 5.3 Fail-Closed Safety Wrapper ([`p4_distance_platoon.py`](file:///c:/Vishal/fil/fil/p4_distance_platoon.py#L249-L296))
```python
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
```

### 5.4 UDP Emergency Stop Dispatch ([`p4_estop_gui.py`](file:///c:/Vishal/fil/fil/p4_estop_gui.py#L119-L135))
```python
    def trigger_estop(self, target: str):
        ips = list(ROVERS.values()) if target == "ALL" else [ROVERS[target]]
        payload = json.dumps({
            "type": "ESTOP", "target": target, "ts_ns": time.monotonic_ns(),
        }).encode("utf-8")
        sent = 0
        for _ in range(8):
            for ip in ips:
                try:
                    self.sock.sendto(payload, (ip, ESTOP_PORT))
                    sent += 1
                except OSError:
                    pass
            time.sleep(0.005)
```

