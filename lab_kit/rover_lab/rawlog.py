"""
rawlog.py - raw sensor recording for every run, next to the 10 Hz RunLogger CSV.

    <run_id>_<R>_esp32.jsonl.gz   every JSON line from / to the ESP32: {"tm", "tw", "dir": "rx"|"tx", "d": {...}}
                                  (T:1001 telemetry at its full rate: wheel ticks, gyro, accelerometer, battery, ...;
                                  every motor command sent)
    <run_id>_<R>_lidar.jsonl.gz   every full LD19 scan: {"tm", "tw", "gap", "rear", "n", "pts": [[deg, mm, intensity]]}

tm = time.monotonic() (same clock as the control loop), tw = time.time() (wall clock, aligns rovers and video).
The file is gzip with a sync flush about once per second, so a crashed or killed run still leaves a readable file
(read_records() tolerates a missing gzip trailer). Recording must never stop the rover: any I/O error disables the
recorder and is counted, it is never raised into the sensor threads.
"""
from __future__ import annotations

import datetime
import json
import os
import shutil
import threading
import time
import zlib
from typing import Any, Dict, List

DEFAULT_FLUSH_S = 1.0
GZIP_LEVEL = 3                      # fast enough for a Pi sensor thread, ~4x smaller than plain JSON
PREV_DIR = "_prev"


class RawRecorder:
    """Thread-safe gzip JSON-lines writer. write() never raises."""

    def __init__(self, path: str, flush_s: float = DEFAULT_FLUSH_S) -> None:
        self.path = path
        self.flush_s = flush_s
        self.n = 0
        self.errors = 0
        self.last_error = ""
        self._lock = threading.Lock()
        self._t_flush = time.monotonic()
        self._fh = None
        self._raw = None
        try:
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            self._raw = open(path, "wb")
            import gzip
            self._fh = gzip.GzipFile(fileobj=self._raw, mode="wb", compresslevel=GZIP_LEVEL)
        except (OSError, ValueError) as e:
            self._fail(e)

    @property
    def enabled(self) -> bool:
        return self._fh is not None

    def _fail(self, e: Exception) -> None:
        self.errors += 1
        self.last_error = repr(e)
        self._fh = None

    def write(self, rec: Dict[str, Any]) -> None:
        if self._fh is None:
            return
        try:
            line = (json.dumps(rec, separators=(",", ":"), default=str) + "\n").encode()
        except (TypeError, ValueError) as e:
            self.errors += 1
            self.last_error = repr(e)
            return
        with self._lock:
            if self._fh is None:
                return
            try:
                self._fh.write(line)
                self.n += 1
                now = time.monotonic()
                if now - self._t_flush >= self.flush_s:
                    self._fh.flush(zlib.Z_SYNC_FLUSH)
                    self._raw.flush()
                    self._t_flush = now
            except (OSError, ValueError) as e:
                self._fail(e)

    def close(self) -> None:
        with self._lock:
            fh, self._fh = self._fh, None
            try:
                if fh is not None:
                    fh.close()
                if self._raw is not None:
                    self._raw.close()
            except (OSError, ValueError) as e:
                self.errors += 1
                self.last_error = repr(e)

    def info(self) -> dict:
        return dict(file=os.path.basename(self.path), records=self.n, errors=self.errors,
                    last_error=self.last_error or None)


def read_records(path: str) -> List[dict]:
    """All complete records of a raw file - also of one still being written or cut off by a crash."""
    d = zlib.decompressobj(16 + zlib.MAX_WBITS)
    with open(path, "rb") as fh:
        data = d.decompress(fh.read())
    out = []
    for line in data.split(b"\n"):
        if not line:
            continue
        try:
            out.append(json.loads(line))
        except ValueError:
            break                                      # the cut-off last line of a crashed run
    return out


def archive_previous(log_dir: str, prefix: str) -> List[str]:
    """Move files of an earlier attempt (<prefix>.xxx / <prefix>_xxx) to <log_dir>/_prev/<prefix>_<time>/ so a
    repeated run id never overwrites data. Returns the new paths."""
    if not os.path.isdir(log_dir):
        return []
    old = [f for f in os.listdir(log_dir) if os.path.isfile(os.path.join(log_dir, f))
           and (f.startswith(prefix + "_") or f.startswith(prefix + "."))]
    return archive_files(log_dir, old, prefix)


def archive_files(log_dir: str, names: List[str], label: str) -> List[str]:
    """Move the given files of log_dir to <log_dir>/_prev/<label>_<time>/. Returns the new paths."""
    if not names:
        return []
    old = names
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    dest = os.path.join(log_dir, PREV_DIR, f"{label}_{stamp}")
    os.makedirs(dest, exist_ok=True)
    moved = []
    for f in old:
        target = os.path.join(dest, f)
        shutil.move(os.path.join(log_dir, f), target)
        moved.append(target)
    return moved


def open_run_recorders(log_dir: str, base: str, sources: Dict[str, Any]) -> Dict[str, RawRecorder]:
    """Attach a RawRecorder to every source object that has a 'recorder' attribute (real ESP32 / LD19 drivers)."""
    recs: Dict[str, RawRecorder] = {}
    for kind, obj in sources.items():
        if obj is not None and hasattr(obj, "recorder"):
            rec = RawRecorder(os.path.join(log_dir, f"{base}_{kind}.jsonl.gz"))
            obj.recorder = rec
            recs[kind] = rec
    return recs


def close_run_recorders(recs: Dict[str, RawRecorder], sources: Dict[str, Any]) -> Dict[str, dict]:
    for kind, obj in sources.items():
        if kind in recs and obj is not None and getattr(obj, "recorder", None) is recs[kind]:
            obj.recorder = None
    out = {}
    for kind, rec in recs.items():
        rec.close()
        out[kind] = rec.info()
    return out


def record_stamp() -> Dict[str, float]:
    return {"tm": round(time.monotonic(), 4), "tw": round(time.time(), 4)}
