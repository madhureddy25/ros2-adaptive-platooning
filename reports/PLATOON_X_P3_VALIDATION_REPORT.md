# PLATOON-X: Phase P3 Safety, LiDAR Watchdog & ESP32 Failsafe Validation Report

**Dates:** November 18–23, 2026  
**Fleet:**  
- **R1:** `172.17.80.170` · Calibrated Odometry `104.00 ticks/m`  
- **R2:** `172.17.80.126` · Calibrated Odometry `103.50 ticks/m`  
- **R3:** `172.17.80.171` · Calibrated Odometry `103.03 ticks/m`  

**Validation Scripts:**  
- **P3.1 / P3.2 / P3.4 Stationary Suite:** [`p3_stationary_validation.py`](file:///c:/Vishal/fil/fil/p3_stationary_validation.py)  
- **P3.3 Low-Speed Obstacle-Stop:** [`p3_3_obstacle_stop.py`](file:///c:/Vishal/fil/fil/p3_3_obstacle_stop.py)  
- **P3.4 Elevated ESP32 Watchdog & Serial-Loss Failsafe:** [`p3_4_esp32_failsafe.py`](file:///c:/Vishal/fil/fil/p3_4_esp32_failsafe.py)  
- **P3.2 Continuous LiDAR Streamer:** [`test_p3_2_continuous_lidar.py`](file:///c:/Vishal/fil/fil/test_p3_2_continuous_lidar.py)

---

## 1. Executive Summary

Phase P3 validated the three-layer safety and perception stack across the PLATOON-X fleet prior to multi-rover closed-loop platooning (P4):
1. **State Transitions & Fault Latching (`RoverAI` / `SafetyGuard`):** Verified `NOMINAL → CAUTION (40%) → STOP (0%)` transitions and strict fault latching until explicit operator/software reset (`reset_fault_latch()`).
2. **P3.2 Live Stale-LiDAR Watchdog:** Stopping `LidarModule` mid-stream triggered `LIDAR_STALE` within **`465–504 ms`** across all three rovers and kept `STOP` latched even after LiDAR restart.
3. **P3.3 Physical Low-Speed Obstacle-Stop (`R2`, `R3`):** Approaching an obstacle at `105 PWM` triggered `CAUTION` (`42 PWM`) below `0.60 m` and `STOP` (`0 PWM`) below `0.30 m`, halting both rovers with **`0.0097 m` (`9.7 mm`)** post-trigger displacement and zero collision.
4. **P3.4 ESP32 Hardware Watchdog & Serial-Link Loss (`R1`, `R2`, `R3`):** Proved that the Waveshare ESP32 firmware automatically cuts drive output ~**`3.0 s`** after `T:11` command cessation or complete `/dev/ttyAMA0` serial closure, with **`0` ticks** post-reopen drift.

---

## 2. P3.1 / P3.2 / P3.4 — Stationary Fleet Validation (Zero Wheel Motion)

Executed via [`p3_stationary_validation.py`](file:///c:/Vishal/fil/fil/p3_stationary_validation.py) (`PWM = 0` throughout).  
**Log:** [`logs/p3_stationary_validation.json`](file:///c:/Vishal/fil/fil/logs/p3_stationary_validation.json)

| Rover | `RoverAI` Unit Transitions | P3.4 Stationary Silence (`2.5 s`) Max Speed / Motion | P3.2 Live LiDAR Gap (`before → after`) | P3.2 Stale-LiDAR Detect Latency | Latched After LiDAR Restart? | Mode After `reset_fault_latch()` |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **R1** | `PASS` | `0.0 m/s` (`zero_motion = true`) | `3.010 m → 3.198 m` | **`486.41 ms`** (`age = 0.51 s`) | `STOP` (`FAULT_LATCHED`) | `NOMINAL` |
| **R2** | `PASS` | `0.0 m/s` (`zero_motion = true`) | `2.610 m → 2.613 m` | **`504.42 ms`** (`age = 0.51 s`) | `STOP` (`FAULT_LATCHED`) | `NOMINAL` |
| **R3** | `PASS` | `0.0 m/s` (`zero_motion = true`) | `2.020 m → 2.015 m` | **`465.03 ms`** (`age = 0.52 s`) | `STOP` (`FAULT_LATCHED`) | `NOMINAL` |

- **Telemetry Throughput During Silence:** R1 (`16.0 → 20.0 → 20.0 Hz`), R2 (`15.33 → 20.0 → 20.0 Hz`), R3 (`13.33 → 14.8 → 15.0 Hz`) across Phase A (TX), Phase B (`2.5 s` silence), and Phase C (resume).

---

## 3. P3.3 — Single-Rover Low-Speed LiDAR Obstacle-Stop

Executed via [`p3_3_obstacle_stop.py`](file:///c:/Vishal/fil/fil/p3_3_obstacle_stop.py) (`DRIVE_PWM = 105`, `CAUTION = 42` below `0.60 m`, `STOP = 0` below `0.30 m`, `LidarModule` `90.4° ± 15°`).

| Rover | Start Gap (`NOMINAL`) | `CAUTION` Trigger (`t`, `gap`, `dist`) | `STOP` Trigger (`t`, `gap`, `dist`) | Settled Gap | Post-Trigger Displacement | Final Speed (`L / R`) | Fault Latched? | Log |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **R2** | `2.165 m` (`105 PWM`) | `3.6652 s` · `0.576 m` · `1.6184 m` (`42 PWM`) | `5.1892 s` · `0.286 m` · `1.8792 m` (`0 PWM`) | **`0.259 m`** | **`0.0097 m`** (`9.7 mm`) | `0 / 0 m/s` | `true` | [`logs/p3_3_r2_obstacle_stop.json`](file:///c:/Vishal/fil/fil/logs/p3_3_r2_obstacle_stop.json) |
| **R3** | `2.050 m` (`105 PWM`) | `3.7487 s` · `0.572 m` · `1.5190 m` (`42 PWM`) | `5.3805 s` · `0.299 m` · `1.7616 m` (`0 PWM`) | **`0.275 m`** | **`0.0097 m`** (`9.7 mm`) | `0 / 0 m/s` | `true` | [`logs/p3_3_r3_obstacle_stop.json`](file:///c:/Vishal/fil/fil/logs/p3_3_r3_obstacle_stop.json) |

> [!NOTE]
> `logs/p3_3_r2_obstacle_stop.json` and `logs/p3_3_r3_obstacle_stop.json` are recorded in `logs/`; R1's equivalent single-rover LiDAR obstacle-stop validation was previously verified under P6 (`P6_safety_test_*.csv` / `PLATOON_X_P3_TO_P6_VALIDATION_REPORT.md`).

---

## 4. P3.4 — Elevated ESP32 Watchdog & Serial-Link Loss Failsafe

Executed via [`p3_4_esp32_failsafe.py`](file:///c:/Vishal/fil/fil/p3_4_esp32_failsafe.py) with wheels clear of the floor (`DRIVE_PWM = 55` for `0.6 s`, followed by `4.0 s` fault injection).

### 4.1 Test A — Stale `T:11` Command Silence (`4.0 s`) + Command Resumption

| Rover | Last Odom Advance | `T:1001` `L/R=0` Seen | Encoder Delta During `4.0 s` (`L / R` ticks) | Resumed on New `T:11`? (`L / R` ticks) | Log |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **R1** | **`3.070 s`** | `0.001 s` | `80 / 86` | `true` (`11 / 11`) | [`logs/p3_4_r1_esp32_failsafe.json`](file:///c:/Vishal/fil/fil/logs/p3_4_r1_esp32_failsafe.json) |
| **R2** | **`2.987 s`** | `0.001 s` | `90 / 85` | `true` (`11 / 12`) | [`logs/p3_4_r2_esp32_failsafe.json`](file:///c:/Vishal/fil/fil/logs/p3_4_r2_esp32_failsafe.json) |
| **R3** | **`3.003 s`** | `0.001 s` | `76 / 71` | `true` (`11 / 10`) | [`logs/p3_4_r3_esp32_failsafe.json`](file:///c:/Vishal/fil/fil/logs/p3_4_r3_esp32_failsafe.json) |

### 4.2 Test B — Complete `/dev/ttyAMA0` Serial-Link Closure (`4.0 s`)

| Rover | Encoder Delta During `4.0 s` Blackout (`L / R` ticks) | Settled Speed After Reopen (`L / R`) | Post-Reopen Drift (`L / R` ticks) |
| :---: | :---: | :---: | :---: |
| **R1** | `85 / 90` | `[0, 0]` | **`[0, 0]`** |
| **R2** | `92 / 83` | `[0, 0]` | **`[0, 0]`** |
| **R3** | `77 / 76` | `[0, 0]` | **`[0, 0]`** |

**Key Engineering Takeaway:** The ESP32 firmware implements an internal **~3.0 s** motor heartbeat watchdog (`2.987–3.070 s`). Because `3.0 s` is too long for close-range platooning, P4 enforces a **software `0.25 s` ESP32 telemetry timeout** and **synchronous `T:11` stop commands** (`ESP32Link`) on top of the hardware watchdog.

---

## 5. Key Implementation Code

### 5.1 Live Stale-LiDAR Watchdog & Fault Latching ([`p3_stationary_validation.py`](file:///c:/Vishal/fil/fil/p3_stationary_validation.py#L100-L135))
```python
lidar = LidarModule()
started = lidar.start()
time.sleep(1.0)
live_info_before = lidar.get_forward_gap_info(max_staleness=0.5)

guard = SafetyGuard(comm_timeout=0.5, latch_faults=True)
adv = AdvisoryOutput(band="GOOD", scale=1.0, reason="Cruise")
dec_before = guard.evaluate(info_age=0.02, advisory=adv, lidar_info=live_info_before)

# Freeze / stop LiDAR driver to inject real stale-data fault
t_freeze = time.monotonic()
lidar.stop()

while time.monotonic() - t_freeze < 1.5:
    info = lidar.get_forward_gap_info(max_staleness=0.5)
    dec = guard.evaluate(info_age=0.02, advisory=adv, lidar_info=info)
    if dec.mode == "STOP" and "LIDAR_STALE" in dec.reason:
        detect_ms = round((time.monotonic() - t_freeze) * 1000.0, 2)
        dec_stall = dec.reason
        break
    time.sleep(0.02)

# Restart LiDAR and verify fault stays LATCHED until explicit reset
lidar2 = LidarModule()
lidar2.start()
time.sleep(1.0)
live_info_after = lidar2.get_forward_gap_info(max_staleness=0.5)
dec_while_latched = guard.evaluate(info_age=0.02, advisory=adv, lidar_info=live_info_after)
guard.reset_fault_latch()
dec_after_reset = guard.evaluate(info_age=0.02, advisory=adv, lidar_info=live_info_after)
```

### 5.2 Closed-Loop LiDAR Obstacle-Stop Control Loop ([`p3_3_obstacle_stop.py`](file:///c:/Vishal/fil/fil/p3_3_obstacle_stop.py#L86-L132))
```python
while True:
    now = time.monotonic()
    elapsed = now - t0
    if elapsed > max_run_s:
        base.send_command({"T": 11, "L": 0, "R": 0})
        transitions.append({"t_s": round(elapsed, 4), "event": "SAFETY_TIMEOUT_STOP"})
        break

    d = base.feedback_data()
    if d and isinstance(d, dict) and d.get("T") == 1001:
        latest_tel = d

    linfo = lidar.get_forward_gap_info(max_staleness=0.5)
    dec = guard.evaluate(info_age=0.02, advisory=adv, lidar_info=linfo)
    cmd_pwm = int(round(DRIVE_PWM * dec.scale))

    if dec.mode == "STOP":
        cmd_pwm = 0
    base.send_command({"T": 11, "L": cmd_pwm, "R": cmd_pwm})
```

### 5.3 ESP32 Stale `T:11` & Serial-Loss Watchdog Probe ([`p3_4_esp32_failsafe.py`](file:///c:/Vishal/fil/fil/p3_4_esp32_failsafe.py#L69-L90))
```python
    # Drive 0.6s at PWM 55
    t_drv = time.monotonic()
    while time.monotonic() - t_drv < 0.6:
        ser.write(f'{{"T":11,"L":{DRIVE_PWM},"R":{DRIVE_PWM}}}\n'.encode())
        time.sleep(0.05)

    # Stop sending T:11 for 4.0s, log T:1001
    t_stop_tx = time.monotonic()
    samples = []
    last_odl, last_odr = odl0, odr0
    last_move_t = 0.0
    while time.monotonic() - t_stop_tx < 4.0:
        d = read_t1001(ser)
        if d:
            el = round(time.monotonic() - t_stop_tx, 3)
            odl = int(d.get('odl', last_odl))
            odr = int(d.get('odr', last_odr))
            if odl != last_odl or odr != last_odr:
                last_move_t = el
                last_odl, last_odr = odl, odr
            samples.append({"t_s": el, "L": d.get("L"), "R": d.get("R"), "odl": odl, "odr": odr})
        time.sleep(0.02)
```

