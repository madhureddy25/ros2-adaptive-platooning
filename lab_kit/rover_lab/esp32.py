"""
esp32.py - UART link to the Waveshare ESP32 sub-controller (same protocol as P3 / P4).

    in : JSON lines {"T":1001, "L":.., "R":.., "odl":.., "odr":.., "gz":.., "ax":.., "ay":.., "az":.., "v":..}
    out: {"T":11, "L":pwm_l, "R":pwm_r}   (PWM -255..255; the platoon never commands reverse except auto-return)

A dedicated RX thread keeps only the newest T:1001 packet and its arrival time (monotonic), so the 10 Hz loop never
blocks on serial reads (P4 ESP32Link). Writes are synchronous with a 0.25 s write timeout and a lock, so the E-stop
thread and the control loop can both write. The ESP32 firmware's own ~3 s motor watchdog (P3.4) stays underneath.
"""
from __future__ import annotations

import collections
import json
import math
import threading
import time
from typing import Any, Dict, Optional, Tuple


def finite(x: Any) -> bool:
    try:
        return x is not None and not isinstance(x, bool) and math.isfinite(float(x))
    except (TypeError, ValueError):
        return False


def battery_voltage(tel: Optional[Dict[str, Any]]) -> Optional[float]:
    """Battery voltage in volts from a T:1001 packet ('v' in volts, or centivolts on some firmware)."""
    if not isinstance(tel, dict):
        return None
    for k in ("v", "V", "voltage", "vbat", "bat", "battery"):
        if k in tel and finite(tel[k]):
            v = float(tel[k])
            if v > 50.0:
                v /= 100.0
            return v if 0.5 < v < 30.0 else None
    return None


def tilt_deg(tel: Optional[Dict[str, Any]]) -> Optional[float]:
    """Tilt from vertical (deg) from the accelerometer (any unit: only the ratio is used)."""
    if not isinstance(tel, dict) or not all(finite(tel.get(k)) for k in ("ax", "ay", "az")):
        return None
    ax, ay, az = float(tel["ax"]), float(tel["ay"]), float(tel["az"])
    if ax == ay == az == 0.0:
        return None
    return math.degrees(math.atan2(math.hypot(ax, ay), abs(az)))


def ticks(tel: Optional[Dict[str, Any]]) -> Optional[Tuple[float, float]]:
    if not isinstance(tel, dict) or not (finite(tel.get("odl")) and finite(tel.get("odr"))):
        return None
    return float(tel["odl"]), float(tel["odr"])


class ESP32Link:
    def __init__(self, port: str = "/dev/ttyAMA0", baud: int = 115200, init_cmds=(), write_timeout: float = 0.25):
        self.port, self.baud = port, baud
        self.init_cmds = list(init_cmds or [])
        self.write_timeout = write_timeout
        self._ser = None
        self._rlock = threading.Lock()
        self._wlock = threading.Lock()
        self._latest: Optional[dict] = None
        self._t_latest: Optional[float] = None
        self._times = collections.deque(maxlen=200)
        self._run = False
        self._th: Optional[threading.Thread] = None
        self.stats = dict(lines=0, t1001=0, bad=0, rx_err=0, tx=0, tx_err=0)
        self.recorder = None                   # rawlog.RawRecorder while a run is logged: every rx / tx line

    # ------------------------------------------------------------------ lifecycle
    def start(self, wait_s: float = 2.0) -> bool:
        import serial            # pyserial; imported here so the module loads without it (simulation)
        self._ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=self.write_timeout)
        try:
            self._ser.reset_input_buffer()
        except Exception:
            pass
        self._run = True
        self._th = threading.Thread(target=self._rx_loop, name="esp32-rx", daemon=True)
        self._th.start()
        for c in self.init_cmds:
            self.send(c)
            time.sleep(0.05)
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_s and self._latest is None:
            time.sleep(0.05)
        return self._latest is not None

    def close(self) -> None:
        try:
            self.stop()
        finally:
            self._run = False
            if self._th is not None:
                self._th.join(timeout=0.5)
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass

    # ------------------------------------------------------------------ RX
    def _rx_loop(self) -> None:
        buf = b""
        while self._run:
            try:
                chunk = self._ser.read(256)
            except Exception:
                self.stats["rx_err"] += 1
                time.sleep(0.05)
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._handle(line)
            if len(buf) > 8192:
                buf = b""

    def _handle(self, line: bytes) -> None:
        line = line.strip()
        if not line:
            return
        self.stats["lines"] += 1
        try:
            d = json.loads(line.decode("utf-8", "ignore"))
        except Exception:
            self.stats["bad"] += 1
            return
        now = time.monotonic()
        rec = self.recorder
        if rec is not None and isinstance(d, dict):
            rec.write({"tm": round(now, 4), "tw": round(time.time(), 4), "dir": "rx", "d": d})
        if isinstance(d, dict) and d.get("T") == 1001:
            with self._rlock:
                self._latest, self._t_latest = d, now
            self._times.append(now)
            self.stats["t1001"] += 1

    def latest(self) -> Tuple[Optional[dict], float]:
        """(newest T:1001 packet, its age in s by the monotonic clock); (None, inf) before the first packet."""
        with self._rlock:
            d, t = self._latest, self._t_latest
        return (dict(d) if d is not None else None), (time.monotonic() - t if t is not None else math.inf)

    def rate_hz(self, window: float = 2.0) -> float:
        now = time.monotonic()
        ts = [t for t in list(self._times) if now - t <= window]
        return (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 2 and ts[-1] > ts[0] else 0.0

    # ------------------------------------------------------------------ TX
    def send(self, cmd: dict) -> bool:
        if self._ser is None:
            return False
        data = (json.dumps(cmd, separators=(",", ":")) + "\n").encode()
        with self._wlock:
            try:
                self._ser.write(data)
                self._ser.flush()
                self.stats["tx"] += 1
                rec = self.recorder
                if rec is not None:
                    rec.write({"tm": round(time.monotonic(), 4), "tw": round(time.time(), 4), "dir": "tx", "d": cmd})
                return True
            except Exception:
                self.stats["tx_err"] += 1
                return False

    def drive(self, pwm_l: int, pwm_r: int) -> bool:
        l = int(max(-255, min(255, round(pwm_l))))
        r = int(max(-255, min(255, round(pwm_r))))
        return self.send({"T": 11, "L": l, "R": r})

    def stop(self, repeats: int = 3) -> None:
        for _ in range(repeats):
            self.drive(0, 0)
            time.sleep(0.01)
