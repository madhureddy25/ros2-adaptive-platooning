"""
safety.py - final authority over the motors (P4 safe_decision() + SafetyGuard latch, ported rule by rule).

Order of the checks (first match wins), as in p4_distance_platoon.safe_decision():
   0  fault latched                      -> STOP  "FAULT_LATCHED: <first reason>"   (until the process restarts)
   1  operator E-stop                    -> STOP  latch   (also applied at once by the E-stop thread)
   2  operator heartbeat lost (> 1.0 s)  -> STOP  latch   NEW: the leader had no operator-link fail-safe
   3  control-loop overrun (> 0.25 s)    -> STOP  latch
   4  ESP32 telemetry stale (> 0.25 s)   -> STOP  latch
   5  battery missing / below cutoff     -> STOP  latch   (cutoff 9.9 V for 1.0 s, P4 used 8.0 V temporarily)
   6  tilt guard (optional)              -> STOP  latch
   7  V2V-estimated gap <= 0.35 m        -> STOP  latch   (only while the V2V picture is fresh)
   8  LiDAR missing / stale (> 0.5 s)    -> STOP  latch
   9  LiDAR no valid forward return      -> STOP  latch
  10  predecessor / leader reports STOP  -> STOP  latch   (P4 propagated platoon_state STOP downstream)
  11  requested STOP                     -> STOP  latch "REQUESTED_STOP"
  12  requested STANDBY                  -> PWM 0, not latched (before START and after a normal finish)
  13  V2V lost (follower, age >= 0.60 s): plan C6 - with the ACC fallback on and the LiDAR valid, keep moving
      (state MOVE, reason V2V_LOST_ACC_FALLBACK) until 3.0 s, then STOP latch; without the fallback STOP latch at
      once (exactly P4)
  14  LiDAR clear gap < 0.35 m           -> STOP  latch
  15  LiDAR clear gap < 0.65 m           -> CAUTION: PWM x 0.40 (no minimum floor)
  16  otherwise                          -> MOVE with the desired PWM
Rules 7-13 apply when moving forward with a LiDAR in use; a solo / bench run can switch the LiDAR requirement off
(--lidar-required off, bench only). The ACC fallback itself is in the controller; this layer only decides whether
the rover may move at all.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from .config import SafetyConfig


@dataclass
class SafetyInputs:
    desired_pwm: int
    requested: str = "RUN"                 # RUN / STANDBY / STOP
    role: str = "follower"                 # leader / follower / solo
    esp_age: float = math.inf
    battery_v: Optional[float] = None
    tilt_deg: Optional[float] = None
    lidar_gap: Optional[float] = None      # clear gap (m)
    lidar_valid: bool = False
    lidar_age: float = math.inf
    lidar_required: bool = True
    est_gap: Optional[float] = None        # V2V clear gap (m); None if no fresh V2V picture
    pred_age: float = math.inf             # follower: predecessor information age (s)
    fallback_on: bool = False              # ACC fallback layer enabled
    upstream_stop: str = ""                # reason text if the predecessor / leader reports STOP
    estop: bool = False
    hb_required: bool = False
    hb_age: float = math.inf
    loop_overrun: bool = False
    loop_period: float = 0.0
    tilt_guard: bool = False
    reverse: bool = False                  # auto-return: the rear cone takes the forward cone's place


@dataclass
class SafetyCore:
    cfg: SafetyConfig = field(default_factory=SafetyConfig)
    latched: bool = False
    latch_reason: str = ""
    latch_time: Optional[float] = None
    events: List[dict] = field(default_factory=list)
    _low_since: Optional[float] = None

    def latch(self, reason: str, now: Optional[float] = None) -> None:
        if not self.latched:
            self.latched = True
            self.latch_reason = reason
            self.latch_time = now
            self.events.append(dict(t=now, event="LATCH", reason=reason))

    def _stop(self, reason: str, now: Optional[float]) -> Tuple[int, str, str]:
        self.latch(reason, now)
        return 0, "STOP", reason

    def decide(self, s: SafetyInputs, now: Optional[float] = None) -> Tuple[int, str, str]:
        c = self.cfg
        if self.latched:
            return 0, "STOP", f"FAULT_LATCHED: {self.latch_reason}"
        if s.estop:
            return self._stop("OPERATOR_ESTOP", now)
        if s.hb_required and not (s.hb_age <= c.hb_timeout):
            return self._stop(f"OPERATOR_LINK_LOST ({s.hb_age:.2f}s)", now)
        if s.loop_overrun:
            return self._stop(f"CONTROL_LOOP_OVERRUN ({s.loop_period:.3f}s)", now)
        if not (s.esp_age <= c.esp_timeout):
            return self._stop(f"ESP32_TELEMETRY_STALE ({s.esp_age:.3f}s)", now)
        if s.battery_v is None or not math.isfinite(s.battery_v):
            return self._stop("BATTERY_TELEMETRY_MISSING_OR_INVALID", now)
        if s.battery_v < c.battery_min_v:
            if now is not None:
                self._low_since = now if self._low_since is None else self._low_since
                if now - self._low_since >= c.battery_debounce_s:
                    return self._stop(f"LOW_BATTERY ({s.battery_v:.2f}V < {c.battery_min_v:.2f}V)", now)
            else:
                return self._stop(f"LOW_BATTERY ({s.battery_v:.2f}V < {c.battery_min_v:.2f}V)", now)
        else:
            self._low_since = None
        if s.tilt_guard:
            if s.tilt_deg is None:
                return self._stop("IMU_TILT_UNAVAILABLE", now)
            if s.tilt_deg > c.tilt_max_deg:
                return self._stop(f"TILT ({s.tilt_deg:.1f}deg)", now)
        fresh_v2v = s.pred_age < c.comm_timeout
        if s.est_gap is not None and fresh_v2v and (not math.isfinite(s.est_gap) or s.est_gap <= c.emergency_gap):
            return self._stop(f"ESTIMATED_GAP_EMERGENCY ({s.est_gap:.3f}m)", now)
        lidar_ok = s.lidar_valid and s.lidar_gap is not None and math.isfinite(s.lidar_gap) and s.lidar_gap > 0
        if s.lidar_required:
            if not (s.lidar_age <= c.lidar_stale):
                return self._stop(f"LIDAR_MISSING_OR_STALE ({s.lidar_age:.2f}s)", now)
            if not lidar_ok:
                return self._stop("LIDAR_NO_VALID_FORWARD_RETURN" if not s.reverse else "LIDAR_NO_VALID_REAR_RETURN",
                                  now)
        if s.upstream_stop:
            return self._stop(f"UPSTREAM_STOP ({s.upstream_stop})", now)
        if s.requested == "STOP":
            return self._stop("REQUESTED_STOP", now)
        if s.requested == "STANDBY":                 # P4: STANDBY returns before the V2V / LiDAR distance rules
            return 0, "STANDBY", "standby"
        reason = "OK"
        if s.role == "follower" and not fresh_v2v:
            if s.fallback_on and lidar_ok and s.pred_age < c.v2v_hard_timeout:
                reason = "V2V_LOST_ACC_FALLBACK"
            else:
                age = s.pred_age if math.isfinite(s.pred_age) else float("inf")
                return self._stop(f"V2V_TIMEOUT ({age:.3f}s)", now)
        pwm = int(s.desired_pwm)
        if lidar_ok and s.lidar_required:
            if s.lidar_gap < c.lidar_stop:
                return self._stop(f"LIDAR_STOP ({s.lidar_gap:.3f}m)", now)
            if s.lidar_gap < c.lidar_warn:
                scaled = int(round(pwm * c.caution_scale))
                return scaled, "CAUTION", f"LIDAR_CAUTION ({s.lidar_gap:.3f}m)"
        return pwm, "MOVE", reason
