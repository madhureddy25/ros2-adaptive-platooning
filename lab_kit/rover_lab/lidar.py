"""
lidar.py - forward (and rear) gap from the LD19 / STL-19P LiDAR.

Two back-ends with one interface, read() -> LidarReading:
  LD19      built-in driver: 230400 baud, 47-byte packets (0x54 0x2C, 12 points, CRC-8 poly 0x4D), one scan per
            rotation (~10 Hz). Gap = robust low distance in the cone 90.4 deg +- 15 deg (P3 values): median of the 5
            closest valid points (one stray return cannot move it; 'min' and 'median' are options).
  LabLidar  adapter to the lab's validated LidarModule (P3): start(), get_forward_gap_info(max_staleness) ->
            dict with gap_m / valid / stale. Use it with  --lidar lab  and  lab_lidar_module / lab_lidar_path  in
            rover_calib.json if you want the exact P3 estimator.

The reading is the SENSOR distance; the node turns it into the clear (bumper) gap with the T4b calibration
(gap_clear = (sensor - offset) / scale).
"""
from __future__ import annotations

import glob
import importlib
import math
import statistics
import sys
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple


@dataclass
class LidarReading:
    gap: Optional[float]          # m, sensor distance in the forward cone (None if no valid return)
    valid: bool
    age: float                    # s since the scan was completed
    stamp: float                  # monotonic time of the scan (changes with every new scan)
    n: int = 0                    # points in the cone
    rear_gap: Optional[float] = None
    hz: float = 0.0


# ----------------------------------------------------------------------------------------------- LD19 protocol
def _crc_table(poly: int = 0x4D) -> List[int]:
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return t


CRC_TABLE = _crc_table()
PKT_LEN = 47


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c = CRC_TABLE[(c ^ b) & 0xFF]
    return c


def decode_packet(pkt: bytes) -> Tuple[float, float, List[Tuple[float, float, int]]]:
    """-> (start angle deg, end angle deg, [(angle deg, distance m, intensity)] x 12)."""
    start = int.from_bytes(pkt[4:6], "little") / 100.0
    end = int.from_bytes(pkt[42:44], "little") / 100.0
    step = ((end - start) % 360.0) / 11.0
    pts = []
    for k in range(12):
        off = 6 + 3 * k
        d = int.from_bytes(pkt[off:off + 2], "little") / 1000.0
        pts.append(((start + step * k) % 360.0, d, pkt[off + 2]))
    return start, end, pts


def encode_packet(start_deg: float, end_deg: float, dists_m: Sequence[float], intens: Sequence[int] = (),
                  speed: int = 3600, ts: int = 0) -> bytes:
    """Inverse of decode_packet (tests and simulation)."""
    b = bytearray([0x54, 0x2C])
    b += int(speed).to_bytes(2, "little") + int(round(start_deg * 100) % 36000).to_bytes(2, "little")
    for k in range(12):
        b += int(round(dists_m[k] * 1000)).to_bytes(2, "little") + bytes([int(intens[k]) if intens else 200])
    b += int(round(end_deg * 100) % 36000).to_bytes(2, "little") + int(ts % 65536).to_bytes(2, "little")
    b.append(crc8(bytes(b)))
    return bytes(b)


class LD19Parser:
    """Stream bytes in, complete scans out (a scan ends when the start angle wraps)."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad_crc = 0
        self.packets = 0
        self._scan: List[Tuple[float, float, int]] = []
        self._last_start: Optional[float] = None

    def feed(self, data: bytes) -> List[List[Tuple[float, float, int]]]:
        self.buf += data
        scans = []
        while True:
            i = self.buf.find(b"\x54\x2c")
            if i < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if i:
                del self.buf[:i]
            if len(self.buf) < PKT_LEN:
                break
            pkt = bytes(self.buf[:PKT_LEN])
            if crc8(pkt[:46]) != pkt[46]:
                self.bad_crc += 1
                del self.buf[:1]
                continue
            del self.buf[:PKT_LEN]
            self.packets += 1
            start, _, pts = decode_packet(pkt)
            if self._last_start is not None and start < self._last_start and self._scan:
                scans.append(self._scan)
                self._scan = []
            self._last_start = start
            self._scan.extend(pts)
        return scans


def _angdiff(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def cone_gap(points, center: float, half: float, min_range: float = 0.05, max_range: float = 8.0,
             min_intensity: int = 0, estimator: str = "low5median") -> Tuple[Optional[float], int]:
    sel = sorted(d for a, d, i in points
                 if _angdiff(a, center) <= half and min_range <= d <= max_range and i >= min_intensity)
    if len(sel) < 3:
        return None, len(sel)
    if estimator == "min":
        return sel[0], len(sel)
    if estimator == "median":
        return statistics.median(sel), len(sel)
    return statistics.median(sel[:5]), len(sel)


# ----------------------------------------------------------------------------------------------- LD19 driver
def detect_port(candidates: Optional[Sequence[str]] = None, baud: int = 230400, exclude: Sequence[str] = ()):
    import serial
    cands = list(candidates or (sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))))
    for p in cands:
        if p in exclude:
            continue
        try:
            s = serial.Serial(p, baud, timeout=0.1)
            t0 = time.monotonic()
            ps = LD19Parser()
            while time.monotonic() - t0 < 0.6:
                ps.feed(s.read(512))
                if ps.packets >= 2:
                    s.close()
                    return p
            s.close()
        except Exception:
            continue
    return None


class LD19:
    def __init__(self, hw) -> None:
        self.hw = hw
        self.port = hw.lidar_port or ""
        self._ser = None
        self._run = False
        self._th = None
        self._lock = threading.Lock()
        self._reading = LidarReading(None, False, math.inf, 0.0)
        self._scan_times: List[float] = []
        self.parser = LD19Parser()
        self.recorder = None                   # rawlog.RawRecorder while a run is logged: every full scan

    def start(self, wait_s: float = 2.0) -> bool:
        import serial
        if not self.port:
            self.port = detect_port(baud=self.hw.lidar_baud, exclude=(self.hw.esp32_port,)) or ""
            if not self.port:
                raise RuntimeError("LD19 not found on /dev/ttyUSB* or /dev/ttyACM* - set lidar_port in "
                                   "rover_calib.json, or use --lidar lab")
        self._ser = serial.Serial(self.port, self.hw.lidar_baud, timeout=0.05)
        self._run = True
        self._th = threading.Thread(target=self._loop, name="ld19", daemon=True)
        self._th.start()
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_s:
            if self._reading.stamp:
                return True
            time.sleep(0.05)
        return False

    def _loop(self) -> None:
        h = self.hw
        while self._run:
            try:
                data = self._ser.read(512)
            except Exception:
                time.sleep(0.05)
                continue
            for scan in self.parser.feed(data):
                self._on_scan(scan, time.monotonic())

    def _on_scan(self, scan, now: float) -> None:
        h = self.hw
        g, n = cone_gap(scan, h.fwd_center_deg, h.fwd_half_deg, h.min_range_m, h.max_range_m,
                        h.min_intensity, h.gap_estimator)
        rg, _ = cone_gap(scan, h.rear_center_deg, h.rear_half_deg, h.min_range_m, h.max_range_m,
                         h.min_intensity, h.gap_estimator)
        self._scan_times = (self._scan_times + [now])[-20:]
        ts = self._scan_times
        hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 2 and ts[-1] > ts[0] else 0.0
        with self._lock:
            self._reading = LidarReading(g, g is not None, 0.0, now, n, rg, hz)
        rec = self.recorder
        if rec is not None:
            rec.write({"tm": round(now, 4), "tw": round(time.time(), 4), "gap": g, "rear": rg, "n": n,
                       "pts": [[round(a, 2), int(round(d * 1000)), i] for a, d, i in scan]})

    def read(self) -> LidarReading:
        with self._lock:
            r = self._reading
        age = time.monotonic() - r.stamp if r.stamp else math.inf
        return LidarReading(r.gap, r.valid, age, r.stamp, r.n, r.rear_gap, r.hz)

    def stop(self) -> None:
        self._run = False
        if self._th is not None:
            self._th.join(timeout=0.5)
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass


class LabLidar:
    """Adapter to the P3-validated LidarModule. Only the documented API is used:
    LidarModule().start(), .stop(), .get_forward_gap_info(max_staleness=0.5) -> {gap_m, valid, stale, ...}."""

    def __init__(self, hw, max_staleness: float = 0.5) -> None:
        if hw.lab_lidar_path and hw.lab_lidar_path not in sys.path:
            sys.path.insert(0, hw.lab_lidar_path)
        if not hw.lab_lidar_module:
            raise RuntimeError("set lab_lidar_module (and lab_lidar_path) in rover_calib.json for --lidar lab")
        mod = importlib.import_module(hw.lab_lidar_module)
        self.m = getattr(mod, hw.lab_lidar_class)()
        self.max_staleness = max_staleness
        self._last = None
        self._stamp = 0.0
        self._t_scan: Optional[float] = None      # completion time of the current revolution (from 'scan_age')

    def start(self, wait_s: float = 2.0) -> bool:
        ok = self.m.start()
        time.sleep(min(1.0, wait_s))
        return bool(ok) if ok is not None else True

    def read(self) -> LidarReading:
        info = self.m.get_forward_gap_info(max_staleness=self.max_staleness)
        now = time.monotonic()
        if not isinstance(info, dict):
            return LidarReading(None, False, math.inf, self._stamp)
        g = info.get("gap_m")
        ok = bool(info.get("valid", False)) and not bool(info.get("stale", True)) and g is not None
        try:
            g = float(g) if g is not None else None
            ok = ok and math.isfinite(g) and g > 0
        except (TypeError, ValueError):
            g, ok = None, False
        ts = info.get("timestamp", info.get("ts", info.get("t")))
        sa = info.get("scan_age")                 # P3 LidarModule: s since its last completed revolution
        if ts is None and isinstance(sa, (int, float)) and not isinstance(sa, bool) and math.isfinite(sa):
            # One process, one monotonic clock: now - scan_age is the revolution's completion time. It moves by
            # ~0.1 s per revolution (10 Hz) and by < 2 ms between reads of the same one (scan_age is rounded to
            # 1 ms), so a new revolution counts as new even when its gap repeats to the millimetre (2026-12-01:
            # before, a repeated gap looked like no new scan - the preflight rate check and the follower's range
            # tracker both saw too few scans with a stationary target).
            t_scan = now - float(sa)
            if self._t_scan is None or abs(t_scan - self._t_scan) > 0.02:
                self._t_scan = t_scan
            key = ("scan", self._t_scan)
        else:
            key = ts if ts is not None else g
        if key != self._last:
            self._last, self._stamp = key, now
        age = info.get("age_s", info.get("age", sa))
        try:
            age = float(age)
        except (TypeError, ValueError):
            age = 0.0 if ok else (now - self._stamp if self._stamp else math.inf)
        if info.get("stale", False):
            age = max(age, self.max_staleness + 0.01)
        return LidarReading(g if ok else None, ok, age, self._stamp, int(info.get("n_points", 0) or 0))

    def stop(self) -> None:
        try:
            self.m.stop()
        except Exception:
            pass


class NoLidar:
    """For bench tests with --lidar none (never valid: a follower or a moving leader will STOP)."""

    def start(self, wait_s: float = 0.0) -> bool:
        return True

    def read(self) -> LidarReading:
        return LidarReading(None, False, math.inf, 0.0)

    def stop(self) -> None:
        pass


def make_lidar(hw):
    if hw.lidar_backend == "ld19":
        return LD19(hw)
    if hw.lidar_backend == "lab":
        return LabLidar(hw)
    if hw.lidar_backend == "none":
        return NoLidar()
    raise ValueError(f"lidar_backend must be ld19 / lab / none, not {hw.lidar_backend!r}")
