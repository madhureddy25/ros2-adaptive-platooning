"""
config.py - per-rover constants (End-to-End plan, checklist E1) and the calibration file.

Defaults come from the P3 / P4 validation reports. Values measured with the calibration tools (C5 PWM map, T4b LiDAR
offset, T1 lag, T2 braking) are stored in rover_lab/rover_calib.json, one block per rover, and override the defaults.
Edit that file (or let the laptop tools write it) and copy it to the rovers with deploy/deploy_to_rovers.ps1.

Safety values are the P4 values, with two changes asked for by the review and the plan:
  * battery: run cutoff 9.9 V (3S, about 3.3 V per cell under load) instead of P4's temporary 8.0 V, and a start gate
    of 10.4 V so every run starts in the same battery band (motor gain depends on the voltage);
  * V2V: plan C6 - V2V lost keeps the follower moving in ACC on the LiDAR while the LiDAR is valid, STOP after 3.0 s.
"""
from __future__ import annotations

import copy
import json
import os
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "rover_calib.json")

ORDER = ("R1", "R2", "R3")                      # platoon order: R1 leader, R2 follower 1, R3 follower 2
ROVERS = {
    "R1": dict(id=0, ip="172.17.80.170", cpm=104.00, gyro_bias=-18.3574),
    "R2": dict(id=1, ip="172.17.80.126", cpm=103.50, gyro_bias=-5.4588),
    "R3": dict(id=2, ip="172.17.80.171", cpm=103.03, gyro_bias=4.7229),
}
V2V_PORT = 5000          # rover <-> rover state packets
OP_PORT = 5005           # operator: ESTOP (same packet as p4_estop_gui.py), HB, START, STOP, PING
TIME_PORT = 5007         # R1 time server for the software clock sync
STATUS_PORT = 5010       # laptop: live status from every rover
HZ = 10.0


@dataclass
class SafetyConfig:
    comm_timeout: float = 0.60       # s  V2V age that P4 treated as lost
    v2v_hard_timeout: float = 3.0    # s  plan C6: even in ACC, STOP if V2V has been dark this long
    esp_timeout: float = 0.25        # s  ESP32 telemetry staleness -> STOP (P3.4: hardware watchdog is ~3 s)
    lidar_stop: float = 0.35         # m  clear gap -> STOP
    lidar_warn: float = 0.65         # m  clear gap -> CAUTION
    caution_scale: float = 0.40      # PWM scale in CAUTION (P4: 40 %, no minimum floor)
    lidar_stale: float = 0.50        # s  LiDAR scan age -> STOP
    emergency_gap: float = 0.35      # m  V2V-estimated clear gap -> STOP
    loop_overrun: float = 0.25       # s  control period -> STOP
    hb_timeout: float = 1.00         # s  operator heartbeat lost -> STOP (new: R1 had no operator-link fail-safe)
    battery_min_v: float = 9.9       # V  run cutoff (3S); P4 ran at 8.0 V temporarily
    battery_debounce_s: float = 1.0  # s  below the cutoff this long (load sag spikes do not trip it)
    battery_start_v: float = 10.4    # V  start gate: do not start a run below this
    tilt_max_deg: float = 25.0       # deg tilt guard (off unless --tilt-guard)


@dataclass
class DriveConfig:
    max_pwm: int = 90                # P4 MAX_FOLLOW_PWM
    pwm_ramp_up: int = 15            # P4 slew limit per cycle (upwards)
    pwm_per_mps: float = 263.0       # C5 calibration (default: one R1 point, 0.19 m/s at PWM 60)
    pwm_deadband: float = 10.0
    pi_kp: float = 120.0             # AccelToPWM speed PI
    pi_ki: float = 60.0
    v_max: float = 0.35              # m/s speed-reference ceiling
    gyro_sens: float = 16.4          # LSB per deg/s
    gyro_deadband: float = 0.15      # deg/s (validated in 5 m P5 runs to prevent slow drift)
    kp_yaw: float = 3.5              # PWM per deg (validated in 5 m P5 runs)
    max_steer: int = 14              # PWM (validated in 5 m P5 runs)


@dataclass
class HwConfig:
    esp32_port: str = "/dev/ttyAMA0"
    esp32_baud: int = 115200
    esp32_init: List[dict] = field(default_factory=lambda: [{"T": 900, "main": 2, "module": 0}, {"T": 131, "cmd": 1}])
    lidar_backend: str = "ld19"      # ld19 (built-in driver) | lab (your validated LidarModule) | none
    lidar_port: str = ""             # "" = auto-detect (/dev/ttyUSB*, /dev/ttyACM*)
    lidar_baud: int = 230400
    lab_lidar_module: str = ""       # e.g. "lidar_module" (folder of p4_distance_platoon.py must be on sys.path)
    lab_lidar_class: str = "LidarModule"
    lab_lidar_path: str = ""         # folder that contains the lab module (added to sys.path)
    fwd_center_deg: float = 90.4     # forward cone (P3)
    fwd_half_deg: float = 15.0
    rear_center_deg: float = 270.4   # rear cone (auto-return only)
    rear_half_deg: float = 15.0
    min_range_m: float = 0.05
    max_range_m: float = 8.0
    min_intensity: int = 0
    gap_estimator: str = "low5median"   # min | low5median | median
    lidar_offset_m: float = 0.0      # T4b: sensor distance - tape (bumper) distance at the same target
    lidar_scale: float = 1.0         # T4b: slope of sensor vs tape (1.0 = none)


@dataclass
class RoverConfig:
    name: str
    id: int
    ip: str
    cpm: float
    gyro_bias: float
    v2v_port: int = V2V_PORT
    op_port: int = OP_PORT
    time_port: int = TIME_PORT
    status_port: int = STATUS_PORT
    hw: HwConfig = field(default_factory=HwConfig)
    drive: DriveConfig = field(default_factory=DriveConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    lag_tau_s: Optional[float] = None       # T1 result (informational; sets sscacc tau if given)
    lag_dead_s: Optional[float] = None
    brake_decel_mps2: Optional[float] = None   # T2 result (informational)
    calib_source: str = "defaults"

    def to_dict(self) -> dict:
        return asdict(self)


def read_calibration(path: Optional[str] = None) -> Dict[str, dict]:
    p = path or CALIB_FILE
    if not os.path.exists(p):
        return {}
    with open(p) as fh:
        d = json.load(fh)
    return {k: v for k, v in d.items() if k in ROVERS and isinstance(v, dict)}


def _apply(cfg: RoverConfig, upd: dict) -> List[str]:
    unknown = []
    for k, v in upd.items():
        if k.startswith("_"):
            continue
        for obj in (cfg.hw, cfg.drive, cfg.safety, cfg):
            if hasattr(obj, k) and k not in ("hw", "drive", "safety", "name"):
                cur = getattr(obj, k)
                if isinstance(cur, bool):
                    v = bool(v)
                elif isinstance(cur, int) and not isinstance(v, bool) and v is not None and not isinstance(cur, float):
                    v = int(v)
                elif isinstance(cur, float) and v is not None:
                    v = float(v)
                setattr(obj, k, v)
                break
        else:
            unknown.append(k)
    return unknown


def load(name: str, calib_file: Optional[str] = None, overrides: Optional[dict] = None) -> RoverConfig:
    if name not in ROVERS:
        raise ValueError(f"rover must be one of {list(ROVERS)}, not {name!r}")
    base = ROVERS[name]
    cfg = RoverConfig(name=name, id=base["id"], ip=base["ip"], cpm=base["cpm"], gyro_bias=base["gyro_bias"])
    cal = read_calibration(calib_file).get(name, {})
    if cal:
        bad = _apply(cfg, cal)
        cfg.calib_source = os.path.basename(calib_file or CALIB_FILE) + (f" (ignored: {bad})" if bad else "")
    if overrides:
        _apply(cfg, overrides)
    return cfg


def peers(name: str, overrides_by_rover: Optional[Dict[str, dict]] = None) -> Dict[str, RoverConfig]:
    """Configs of the other rovers (their IP and ports), with the same overrides the harness uses."""
    ob = overrides_by_rover or {}
    return {n: load(n, overrides=ob.get(n)) for n in ORDER if n != name}


def save_calibration(name: str, updates: dict, path: Optional[str] = None, note: str = "") -> str:
    """Merge measured values into rover_calib.json (keeps everything else)."""
    p = path or CALIB_FILE
    cur = {}
    if os.path.exists(p):
        with open(p) as fh:
            cur = json.load(fh)
    blk = dict(cur.get(name, {}))
    blk.update(updates)
    if note:
        notes = list(blk.get("_notes", []))
        notes.append(note)
        blk["_notes"] = notes[-20:]
    cur[name] = blk
    tmp = p + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(cur, fh, indent=2, sort_keys=True)
    os.replace(tmp, p)
    return p


def clone(cfg: RoverConfig) -> RoverConfig:
    return copy.deepcopy(cfg)
