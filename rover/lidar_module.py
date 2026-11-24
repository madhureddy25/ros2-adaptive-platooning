#!/usr/bin/env python3
"""
lidar_module.py  --  Standalone STL-19P / LD19 LiDAR Driver & Forward Gap Safety Monitor.

Key Design Principles:
  1. Zero dependency on base_ctrl.py (completely bypasses Waveshare version mismatches).
  2. Direct serial protocol parsing (0x54 header, 47-byte frames @ 230400 baud).
  3. Raw coordinate calibration:
       - Robot Forward Heading: 90.4° (Raw sensor coordinates)
       - Forward Safety Cone: 90.4° +/- 15.0° (75.4° to 105.4°)
       - Chassis Self-Mask: 230.0° to 314.0° (< 0.15m)
  4. Robust multi-threading: background reader thread with thread-safe atomic getters.
  5. Fallback auto-detection across /dev/ttyACM*, /dev/ttyUSB*, /dev/ttyCH*.
"""

import sys
import glob
import time
import math
import struct
import threading
from typing import List, Tuple, Optional

try:
    import serial
except ImportError:
    print("[ERROR] pyserial is required. Run: pip install pyserial")
    sys.exit(1)


# Calibrated Raw STL-19P Mounting Constants (No artificial +180 offset)
LIDAR_FORWARD_RAW_DEG = 90.4            # Normal to front bumper
LIDAR_CONE_HALF_ANGLE = 15.0            # +/- 15.0 deg forward cone (75.4° .. 105.4°)
CHASSIS_MASK_RANGE_RAW = (230.0, 314.0) # Self-chassis blind sector (< 0.15m)
MIN_VALID_RANGE_M = 0.08               # Ignore points closer than 8cm (lens flare / internal reflection)
MAX_VALID_RANGE_M = 12.0               # STL-19P max reliable indoor range


def find_lidar_port() -> str:
    """Finds active STL-19P LiDAR serial port."""
    candidates = (
        sorted(glob.glob("/dev/ttyACM*")) +
        sorted(glob.glob("/dev/ttyCH*")) +
        sorted(glob.glob("/dev/ttyUSB*"))
    )
    for port in candidates:
        try:
            s = serial.Serial(port, 230400, timeout=0.3)
            sample = s.read(150)
            s.close()
            if 0x54 in sample:
                return port
        except Exception:
            pass
    return candidates[0] if candidates else "/dev/ttyACM0"


class LidarModule:
    """
    Standalone background reader for STL-19P LiDAR.
    Continuously acquires frames, reconstructs 360-degree scans,
    and provides atomic forward-gap and sector-radar measurements.
    """

    def __init__(self, port: Optional[str] = None, baud: int = 230400):
        self.port = port or find_lidar_port()
        self.baud = baud
        self.ser: Optional[serial.Serial] = None
        self._running = False
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None

        # Live state
        self.last_scan_time = 0.0
        self.forward_gap_m: Optional[float] = None
        self.total_frames = 0
        self.latest_scan_points: List[Tuple[float, float, int]] = []  # (angle_deg, dist_m, intensity)

    def start(self) -> bool:
        """Opens serial port and starts background reading thread."""
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=1.0)
            self.ser.reset_input_buffer()
        except Exception as e:
            print(f"[LidarModule ERROR] Cannot open {self.port}: {e}")
            return False

        self._running = True
        self._thread = threading.Thread(target=self._reader_loop, daemon=True, name="LidarReader")
        self._thread.start()
        return True

    def stop(self):
        """Stops background thread and closes serial port."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def _reader_loop(self):
        """Background thread continuous packet decoding."""
        scan_points = []
        last_start_angle = 0.0

        while self._running and self.ser and self.ser.is_open:
            try:
                b = self.ser.read(1)
                if b == b'\x54':
                    rest = self.ser.read(46)
                    if len(rest) != 46:
                        continue

                    frame = b + rest
                    start_angle = (frame[5] << 8 | frame[4]) * 0.01
                    end_angle = (frame[43] << 8 | frame[42]) * 0.01
                    self.total_frames += 1

                    step = (end_angle - start_angle) / 11.0 if end_angle > start_angle else 0.83333

                    for i in range(12):
                        offset = 6 + i * 3
                        dist_mm = frame[offset + 1] << 8 | frame[offset]
                        intensity = frame[offset + 2]
                        dist_m = dist_mm / 1000.0
                        ang = (start_angle + i * step) % 360.0

                        if dist_m > 0:
                            scan_points.append((ang, dist_m, intensity))

                    # Revolution completed when start_angle wraps around
                    if last_start_angle > start_angle and len(scan_points) > 100:
                        self._process_completed_revolution(scan_points)
                        scan_points = []
                    last_start_angle = start_angle
                else:
                    self.ser.flushInput()

            except Exception:
                time.sleep(0.01)

    def _process_completed_revolution(self, points: List[Tuple[float, float, int]]):
        """Computes forward gap and filters self-chassis returns."""
        min_fwd = None

        for ang, dist_m, intensity in points:
            # Self-chassis mask (< 0.15m within blind range)
            if CHASSIS_MASK_RANGE_RAW[0] <= ang <= CHASSIS_MASK_RANGE_RAW[1] and dist_m < 0.15:
                continue

            # Forward cone
            ang_diff = abs((ang - LIDAR_FORWARD_RAW_DEG + 180.0) % 360.0 - 180.0)
            if ang_diff <= LIDAR_CONE_HALF_ANGLE and dist_m >= MIN_VALID_RANGE_M:
                if min_fwd is None or dist_m < min_fwd:
                    min_fwd = dist_m

        with self._lock:
            self.forward_gap_m = min_fwd
            self.latest_scan_points = points
            self.last_scan_time = time.monotonic()

    def get_forward_gap_info(self, max_staleness: float = 0.5) -> dict:
        """
        Returns research-grade telemetry dictionary for SafetyGuard:
          {
              "gap_m": float or None,
              "valid": bool,       # True if an obstacle is detected in forward cone
              "stale": bool,       # True if driver communication timed out (> max_staleness)
              "scan_age": float,   # Seconds since last scan completion
              "frames": int        # Total raw frames decoded
          }
        """
        with self._lock:
            now = time.monotonic()
            scan_age = (now - self.last_scan_time) if self.last_scan_time > 0 else float("inf")
            is_stale = scan_age > max_staleness
            gap = self.forward_gap_m if not is_stale else None
            is_valid = (gap is not None) and (not is_stale)

            return {
                "gap_m": gap,
                "valid": is_valid,
                "stale": is_stale,
                "scan_age": round(scan_age, 3),
                "frames": self.total_frames
            }

    def get_forward_gap(self, max_staleness: float = 0.5) -> Optional[float]:
        """Returns the most recent forward distance in meters, or None if stale/clear."""
        info = self.get_forward_gap_info(max_staleness=max_staleness)
        return info["gap_m"]

    def get_points(self) -> List[Tuple[float, float, int]]:
        """Returns the latest 360 scan points."""
        with self._lock:
            return list(self.latest_scan_points)


if __name__ == "__main__":
    print("=" * 65)
    print("  PLATOON-X Standalone LiDAR Module Diagnostic")
    print("=" * 65)
    port = find_lidar_port()
    print(f"Detected LiDAR port: {port}")

    driver = LidarModule(port)
    if not driver.start():
        print("[FAIL] Could not start LiDAR module.")
        sys.exit(1)

    print("[SUCCESS] Reader thread started. Streaming forward gap for 5s...")
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < 5.0:
            gap = driver.get_forward_gap()
            gap_str = f"{gap:.3f} m" if gap is not None else "CLEAR (>1.5m / No Return)"
            print(f"  Frames: {driver.total_frames:04d} | Forward Gap (90.4° +/- 15°): {gap_str}")
            time.sleep(0.5)
    finally:
        driver.stop()
        print("Driver stopped cleanly.")
