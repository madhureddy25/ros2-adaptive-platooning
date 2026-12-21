"""
run_logger.py - one CSV row per control cycle + a JSON header with the run configuration, so every
hardware run can be reloaded and compared (same columns for every controller and condition).

    log = RunLogger("logs/p7_R2_adaptive_dc_seed3", meta={...})
    log.row(t=..., x=..., v=..., ...)      # any keys; columns fixed by the first row
    log.close()
"""
from __future__ import annotations

import csv
import json
import os
import time
from typing import Optional, Sequence

COLUMNS = [
    "t", "rover", "role", "strategy",
    # own state
    "x", "v", "a", "odl", "odr", "yaw_deg", "battery_v",
    # perception
    "lidar_gap", "lidar_valid", "lidar_age",
    # V2V
    "pred_seq", "pred_age", "lead_seq", "lead_age", "clock_offset_ms",
    # controller
    "mode", "h", "band", "v_cap", "a_law", "a_des", "limited_by", "tracked_gap",
    # actuation and safety
    "pwm_desired", "pwm_final", "pwm_l", "pwm_r", "safety_state", "safety_reason", "loop_ms",
    # 2026-11-30 (appended): refined switching (ROVER_V3) - "+corr" / "+guard" flags, LiDAR-corrected position bias,
    # and the acceleration this rover broadcast (commanded for sscacc mode "u", else measured)
    "fb_flags", "fb_bias", "a_tx",
    # 2026-11-30 (appended, rover_lab runtime): raw LiDAR distance before the bumper offset, ESP32 telemetry age,
    # operator-heartbeat age, AccelToPWM speed reference, leader target speed, 1 if a V2V packet was sent this cycle,
    # the predecessor's / leader's reported platoon state, and the run phase (STANDBY / RUN / DONE / STOP)
    "lidar_raw", "esp_age", "hb_age", "v_ref", "v_target", "tx", "upstream", "phase",
]


class RunLogger:
    def __init__(self, path_base: str, meta: Optional[dict] = None, extra_columns: Sequence[str] = ()) -> None:
        """extra_columns (2026-12-14, Group C add-on): appended after COLUMNS, only for runs that use them (election);
        empty (default) = exactly the columns of every earlier run."""
        os.makedirs(os.path.dirname(path_base) or ".", exist_ok=True)
        self.csv_path = path_base + ".csv"
        self.meta_path = path_base + "_meta.json"
        self.columns = list(COLUMNS) + [c for c in extra_columns if c not in COLUMNS]
        meta = dict(meta or {})
        meta.setdefault("created_unix", time.time())
        meta.setdefault("columns", self.columns)
        with open(self.meta_path, "w") as fh:
            json.dump(meta, fh, indent=2, default=str)
        self._fh = open(self.csv_path, "w", newline="")
        self._w = csv.DictWriter(self._fh, fieldnames=self.columns, extrasaction="ignore")
        self._w.writeheader()
        self._n = 0

    def row(self, **kw) -> None:
        self._w.writerow({k: kw.get(k, "") for k in self.columns})
        self._n += 1
        if self._n % 20 == 0:
            self._fh.flush()

    def close(self) -> None:
        self._fh.flush()
        self._fh.close()
