"""
clock.py - one time base for the information age (age = receiver time - sender timestamp).

Modes (chosen at start, written to the run's meta file and to every log row as clock_offset_ms):
  wall     time.time(); used when chrony reports the Pi synchronised within 3 ms (plan C3), and always on R1,
           which is the reference
  ping     software sync to R1 without touching the system clock: 30 request/response exchanges with R1's
           time server (UDP 5007), the exchange with the shortest round trip gives the offset (NTP method);
           re-measured every 15 s. Typical accuracy on the lab Wi-Fi: about half the shortest round trip (1-3 ms)
  arrival  no sync available: each packet is stamped with its local arrival time. The age then contains the
           injected delay but not the network delay - the review's 'receive_age' problem, so a run in this mode
           is marked age_source=arrival and should not be used for T3 / T5 / T6 numbers.
Loop timing always uses time.monotonic().
"""
from __future__ import annotations

import json
import socket
import subprocess
import threading
import time
from typing import Optional, Tuple


def chrony_status(timeout: float = 1.5) -> dict:
    """{'ok': synchronised, 'offset_ms', 'leap', 'ref', 'stratum'} from `chronyc -c tracking`."""
    try:
        out = subprocess.run(["chronyc", "-c", "tracking"], capture_output=True, text=True, timeout=timeout).stdout
        f = out.strip().split(",")
        if len(f) < 14:
            return dict(ok=False, error="unexpected chronyc output", raw=out[:200])
        offset_ms = float(f[4]) * 1000.0
        leap = f[13].strip()
        return dict(ok=(leap == "Normal"), offset_ms=offset_ms, leap=leap, ref=f[1], stratum=int(f[2]))
    except FileNotFoundError:
        return dict(ok=False, error="chronyc not installed")
    except Exception as e:                       # pragma: no cover
        return dict(ok=False, error=repr(e))


class TimeServer:
    """Runs on R1 during every run: answers TREQ with its receive / send wall times."""

    def __init__(self, port: int, bind_ip: str = "0.0.0.0") -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, port))
        self.sock.settimeout(0.2)
        self.served = 0
        self._run = True
        self._th = threading.Thread(target=self._loop, name="time-server", daemon=True)
        self._th.start()

    def _loop(self) -> None:
        while self._run:
            try:
                data, addr = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            t1 = time.time()
            try:
                d = json.loads(data.decode())
            except Exception:
                continue
            if d.get("type") == "TREQ":
                d.update(type="TRESP", t1=t1, t2=time.time())
                try:
                    self.sock.sendto(json.dumps(d).encode(), addr)
                    self.served += 1
                except OSError:
                    pass

    def close(self) -> None:
        self._run = False
        try:
            self.sock.close()
        except OSError:
            pass


def ping_offset(server: Tuple[str, int], n: int = 30, timeout: float = 0.15) -> Optional[dict]:
    """Offset of the server's clock relative to ours (s) from the exchange with the shortest round trip."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(timeout)
    best = None
    ok = 0
    try:
        for i in range(n):
            if i >= 3 and ok == 0:
                break                                   # server not up: give up quickly, the caller retries
            t0 = time.time()
            try:
                s.sendto(json.dumps(dict(type="TREQ", t0=t0, i=i)).encode(), server)
                data, _ = s.recvfrom(512)
            except (socket.timeout, OSError):
                continue
            t3 = time.time()
            d = json.loads(data.decode())
            if d.get("type") != "TRESP" or d.get("i") != i:
                continue
            ok += 1
            delay = (t3 - t0) - (d["t2"] - d["t1"])
            off = ((d["t1"] - t0) + (d["t2"] - t3)) / 2.0
            if best is None or delay < best[0]:
                best = (delay, off)
            time.sleep(0.01)
    finally:
        s.close()
    if best is None:
        return None
    return dict(offset_s=best[1], rtt_min_ms=1000 * best[0], replies=ok)


class Clock:
    def __init__(self, mode: str = "wall", server: Optional[Tuple[str, int]] = None, chrony: Optional[dict] = None,
                 resync_s: float = 15.0) -> None:
        self.mode = mode
        self.server = server
        self.chrony = chrony or {}
        self.offset = 0.0
        self.uncert_ms = abs(self.chrony.get("offset_ms", 0.0)) if mode == "wall" else 0.0
        self.history = []
        self._run = False
        self._th = None
        if mode == "ping":
            self._sync()
            self._run = True
            self._resync_s = resync_s
            self._th = threading.Thread(target=self._loop, name="clock-resync", daemon=True)
            self._th.start()

    def _sync(self) -> bool:
        r = ping_offset(self.server)
        if r is None:
            return False
        self.offset = r["offset_s"]
        self.uncert_ms = r["rtt_min_ms"] / 2.0
        self.history.append(dict(t=time.time(), **r))
        return True

    def _loop(self) -> None:
        t = time.monotonic()
        while self._run:
            time.sleep(0.5)
            if time.monotonic() - t >= self._resync_s:
                t = time.monotonic()
                self._sync()

    def now(self) -> float:
        return time.time() + self.offset

    def offset_ms_for_log(self) -> float:
        return round(self.uncert_ms if self.mode != "wall" else abs(self.chrony.get("offset_ms", 0.0)), 3)

    def info(self) -> dict:
        return dict(mode=self.mode, age_source=("arrival" if self.mode == "arrival" else "synchronised"),
                    offset_s=self.offset, uncert_ms=self.uncert_ms, chrony=self.chrony, server=self.server,
                    syncs=self.history[-5:])

    def close(self) -> None:
        self._run = False


def choose_clock(requested: str, is_reference: bool, server: Optional[Tuple[str, int]], log=print,
                 retries: int = 15) -> Clock:
    """auto: the reference (R1 / solo) -> wall; chrony synchronised within 3 ms -> wall; R1's time server answering
    (retried for ~15 s, R1 may start later) -> ping; else arrival (warned)."""
    ch = chrony_status()
    if requested == "wall" or (requested == "auto" and is_reference):
        return Clock("wall", chrony=ch)
    if requested == "auto" and ch.get("ok") and abs(ch.get("offset_ms", 99.0)) < 3.0:
        return Clock("wall", chrony=ch)
    if requested in ("auto", "ping") and server is not None:
        for k in range(max(1, retries)):
            c = Clock("ping", server=server, chrony=ch)
            if c.history:
                return c
            c.close()
            if k == 0:
                log(f"waiting for R1's time server {server[0]}:{server[1]} ...")
            time.sleep(1.0)
        if requested == "ping":
            raise RuntimeError(f"no answer from the time server {server}")
    if requested in ("auto", "arrival"):
        log("WARNING: no clock synchronisation (chrony not synced, R1 time server not answering): "
            "information age = time since local arrival; injected delays are still counted, network delay is not. "
            "Do not use this run for T3 / T5 / T6 numbers.")
        return Clock("arrival", chrony=ch)
    raise ValueError(f"clock mode {requested!r}")
