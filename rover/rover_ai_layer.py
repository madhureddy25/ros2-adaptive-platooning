#!/usr/bin/env python3
"""
rover_ai_layer.py  --  AI decision layer for PLATOON-X physical UGV rovers.

Adheres strictly to the foundational project invariant:
    "AI Advises, Deterministic Decides"

Architecture:
  1. CommMonitor   -- Tracks packet arrivals, detects packet loss/seq-gaps,
                      and computes info-age using local monotonic clock (skew-safe).
                      Rejects out-of-order or duplicate packets.
  2. AdvisoryAgent -- Evaluates communication degradation and telemetry to advise
                      an operational band (GOOD / DEGRADED / POOR) and speed scale.
  3. SafetyGuard   -- Deterministic authority. Evaluates hard safety invariants:
                      communication loss, battery voltage, excessive roll/tilt,
                      and LiDAR forward distance. Can override anything to STOP.
  4. RoverAI       -- Unified runtime interface used in the 10 Hz control loop.
"""

import time
from dataclasses import dataclass
from typing import Optional, Dict, Any


@dataclass
class AdvisoryOutput:
    band: str           # "GOOD", "DEGRADED", "POOR", "TIMEOUT"
    scale: float        # Suggested speed multiplier in [0.0, 1.0]
    reason: str         # Advisory rationale


@dataclass
class Decision:
    mode: str           # "NOMINAL", "DEGRADED", "STOP"
    scale: float        # Final speed scale applied to command
    reason: str         # Authoritative justification
    info_age: float     # Measured info age (seconds)
    proposed: AdvisoryOutput


class CommMonitor:
    """Monitors V2V wireless link quality, info-age, and packet sequencing."""
    def __init__(self, comm_timeout: float = 0.5):
        self.comm_timeout = comm_timeout
        self.last_seq: Optional[int] = None
        self.last_rx_time: Optional[float] = None
        self.total_packets = 0
        self.dropped_packets = 0

    def on_packet(self, seq: Optional[int], rx_time: float) -> bool:
        """Process an incoming packet header. Returns True if valid, False if rejected."""
        if seq is not None and self.last_seq is not None:
            # Reject stale or out-of-order packets
            if seq <= self.last_seq:
                return False
            # Check for sequence gaps
            gap = seq - (self.last_seq + 1)
            if gap > 0:
                self.dropped_packets += gap

        self.last_seq = seq
        self.last_rx_time = rx_time
        self.total_packets += 1
        return True

    def get_info_age(self, now: float) -> float:
        """Returns age of predecessor information in seconds using local monotonic clock."""
        if self.last_rx_time is None:
            return float("inf")
        return max(0.0, now - self.last_rx_time)

    def classify_band(self, info_age: float) -> str:
        """Classify communications into QoS bands based on info-age."""
        if info_age >= self.comm_timeout:
            return "TIMEOUT"
        elif info_age > 0.35:
            return "POOR"
        elif info_age > 0.15:
            return "DEGRADED"
        return "GOOD"


class AdvisoryAgent:
    """AI advisory module suggesting dynamic speed scaling and mode adjustments."""
    def __init__(self):
        pass

    def advise(self, comm_band: str, info_age: float, volt: Optional[float] = None) -> AdvisoryOutput:
        if comm_band == "TIMEOUT":
            return AdvisoryOutput(
                band="TIMEOUT",
                scale=0.0,
                reason=f"Comms lost (age {info_age*1000:.0f}ms >= timeout)"
            )
        elif comm_band == "POOR":
            return AdvisoryOutput(
                band="POOR",
                scale=0.5,
                reason=f"High latency (age {info_age*1000:.0f}ms), reducing speed"
            )
        elif comm_band == "DEGRADED":
            return AdvisoryOutput(
                band="DEGRADED",
                scale=0.8,
                reason=f"Moderate delay (age {info_age*1000:.0f}ms), soft throttle"
            )
        else:
            return AdvisoryOutput(
                band="GOOD",
                scale=1.0,
                reason="Nominal communication link"
            )


class SafetyGuard:
    """Deterministic, hard safety supervisor holding ultimate command authority."""
    MIN_VOLTAGE = 10.2       # Volts: low battery threshold for 3S LiPo
    MAX_TILT_DEG = 30.0      # Degrees: excessive tilt/rollover threshold
    LIDAR_WARN_GAP = 0.60    # Meters: caution threshold (throttle speed by 40%)
    LIDAR_STOP_GAP = 0.30    # Meters: hard emergency brake threshold

    def __init__(self, comm_timeout: float = 0.5, latch_faults: bool = False):
        self.comm_timeout = comm_timeout
        self.latch_faults = latch_faults
        self.fault_latched = False
        self.latch_reason = ""

    def reset_fault_latch(self):
        """Explicitly clears a latched safety fault after operator/system verification."""
        self.fault_latched = False
        self.latch_reason = ""

    def evaluate(self, info_age: float, advisory: AdvisoryOutput,
                 volt: Optional[float] = None, tilt: Optional[float] = None,
                 lidar_gap: Optional[float] = None,
                 lidar_info: Optional[dict] = None,
                 lidar_stop_gap: Optional[float] = None,
                 lidar_warn_gap: Optional[float] = None) -> Decision:
        """
        Evaluates deterministic safety invariants with hierarchical priority:
          1. Communication timeout failsafe
          2. Low battery protection (< 10.2V)
          3. Excessive tilt/rollover protection (> 30 deg)
          4. LiDAR sensor staleness / driver failure
          5. LiDAR emergency obstacle stop (< 0.30m)
          6. LiDAR caution distance throttle (< 0.60m)
          7. Nominal / Degraded pass-through of AI advisory
        """
        stop_gap = lidar_stop_gap if lidar_stop_gap is not None else self.LIDAR_STOP_GAP
        warn_gap = lidar_warn_gap if lidar_warn_gap is not None else self.LIDAR_WARN_GAP

        def _stop(reason_str: str) -> Decision:
            if self.latch_faults:
                self.fault_latched = True
                self.latch_reason = reason_str
            return Decision(
                mode="STOP",
                scale=0.0,
                reason=reason_str,
                info_age=info_age,
                proposed=advisory,
            )

        # Invariant 1: Communication loss
        if info_age >= self.comm_timeout:
            return _stop(f"COMM_TIMEOUT ({info_age*1000:.0f}ms >= {self.comm_timeout*1000:.0f}ms)")

        # Invariant 2: Low battery failsafe
        if volt is not None and volt < self.MIN_VOLTAGE:
            return _stop(f"LOW_BATTERY ({volt:.2f}V < {self.MIN_VOLTAGE:.1f}V)")

        # Invariant 3: Rollover / excessive tilt
        if tilt is not None and abs(tilt) > self.MAX_TILT_DEG:
            return _stop(f"EXCESSIVE_TILT ({abs(tilt):.1f}° > {self.MAX_TILT_DEG:.1f}°)")

        # Invariant 4: LiDAR Staleness & Obstacle Proximity
        gap = lidar_gap
        if isinstance(lidar_info, dict):
            if lidar_info.get("stale", False):
                return _stop(f"LIDAR_STALE (Driver communication lost, age={lidar_info.get('scan_age', 0):.2f}s)")
            if lidar_info.get("valid", False):
                gap = lidar_info.get("gap_m")

        if gap is not None:
            if gap < stop_gap:
                return _stop(f"LIDAR_EMERGENCY_STOP ({gap:.2f}m < {stop_gap:.2f}m)")
            elif gap < warn_gap:
                if self.latch_faults and self.fault_latched:
                    return Decision(
                        mode="STOP",
                        scale=0.0,
                        reason=f"FAULT_LATCHED ({self.latch_reason})",
                        info_age=info_age,
                        proposed=advisory,
                    )
                caution_scale = min(advisory.scale, 0.40)
                return Decision(
                    mode="CAUTION",
                    scale=caution_scale,
                    reason=f"LIDAR_CAUTION ({gap:.2f}m < {warn_gap:.2f}m: speed scaled to 40%)",
                    info_age=info_age,
                    proposed=advisory
                )

        if self.latch_faults and self.fault_latched:
            return Decision(
                mode="STOP",
                scale=0.0,
                reason=f"FAULT_LATCHED ({self.latch_reason})",
                info_age=info_age,
                proposed=advisory,
            )

        # Invariant holds: adopt advisory recommendation
        mode = "NOMINAL" if advisory.scale >= 0.95 else "DEGRADED"
        return Decision(
            mode=mode,
            scale=advisory.scale,
            reason=advisory.reason,
            info_age=info_age,
            proposed=advisory
        )


class RoverAI:
    """Unified AI decision layer interface for the on-rover control loop."""
    def __init__(self, period: float = 0.1, comm_timeout: float = 0.5):
        self.period = period
        self.comm_timeout = comm_timeout
        self.monitor = CommMonitor(comm_timeout=comm_timeout)
        self.advisory = AdvisoryAgent()
        self.guard = SafetyGuard(comm_timeout=comm_timeout)

    def on_packet(self, seq: Optional[int], rx_time: float) -> bool:
        """Pass packet arrival to monitor for sequencing and age tracking."""
        return self.monitor.on_packet(seq, rx_time)

    def step(self, now: float, volt: Optional[float] = None,
             tilt: Optional[float] = None, lidar_gap: Optional[float] = None,
             min_lidar_gap: float = 0.25) -> Decision:
        """
        Executes one decision step:
          1. Calculate info-age
          2. Classify comms band
          3. Generate advisory recommendation
          4. Run deterministic SafetyGuard check
        """
        info_age = self.monitor.get_info_age(now)
        band = self.monitor.classify_band(info_age)
        advice = self.advisory.advise(comm_band=band, info_age=info_age, volt=volt)
        decision = self.guard.evaluate(
            info_age=info_age,
            advisory=advice,
            volt=volt,
            tilt=tilt,
            lidar_gap=lidar_gap,
            lidar_stop_gap=min_lidar_gap
        )
        return decision
