"""
video_timeline.py - one merged 10 Hz timeline of a run (R1, R2, R3 side by side) to read against the video.

    python laptop/video_timeline.py p9nl_consensus_deg_s1
    python laptop/video_timeline.py p9nl_consensus_deg_s1 --video-at-move 12.40

Anchor = the moment R1 starts to move (first R1 sample with v > V_MOVE). In the video, find the frame where R1's
wheels first turn and note its time (e.g. 12.40 s); with --video-at-move the timeline gets a `video_s` column, so
every row says what the rovers were doing at that video time.

Output: lab_results/timeline_<run>.csv and a short EVENTS list printed (start, mode switches, CAUTION / STOP, done),
each with its time after R1's start and (if given) its video time.
All rows use the common clock of the logs (every rover's `t` is on R1's clock).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import datetime
import os
from typing import Optional

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
V_MOVE = 0.02
ROVERS = ("R1", "R2", "R3")
FIELDS = ("v", "a_des", "lidar_gap", "mode", "h", "pred_age", "pwm_l", "pwm_r", "safety_state", "safety_reason",
          "phase", "v_target", "battery_v", "x")


def load(path: str) -> list[dict]:
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def num(s: str) -> Optional[float]:
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def nearest(rows: list[dict], ts: list[float], t: float, max_dt: float = 0.06) -> Optional[dict]:
    j = bisect.bisect_left(ts, t)
    best = min((k for k in (j - 1, j) if 0 <= k < len(ts)), key=lambda k: abs(ts[k] - t), default=None)
    return rows[best] if best is not None and abs(ts[best] - t) <= max_dt else None


def events(logs: dict[str, list[dict]], t_move: float) -> list[tuple[float, str, str]]:
    out = []
    for r, rows in logs.items():
        prev: dict = {}
        moving = False
        for x in rows:
            t = float(x["t"]) - t_move
            v = num(x["v"]) or 0.0
            if not moving and v > V_MOVE:
                out.append((t, r, f"starts moving (v {v:.3f} m/s)"))
                moving = True
            for key in ("mode", "safety_state", "phase", "band"):
                if prev and x.get(key) != prev.get(key) and x.get(key):
                    out.append((t, r, f"{key}: {prev.get(key) or '-'} -> {x.get(key)}  {x.get('safety_reason', '')}"))
            prev = x
    return sorted(out)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("run_id")
    ap.add_argument("--video-at-move", type=float, default=None,
                    help="video time (s) of the frame where R1 starts moving")
    ap.add_argument("--logs", default=os.path.join(KIT, "lab_logs"))
    a = ap.parse_args()
    logs = {r: load(os.path.join(a.logs, f"{a.run_id}_{r}.csv")) for r in ROVERS
            if os.path.exists(os.path.join(a.logs, f"{a.run_id}_{r}.csv"))}
    if "R1" not in logs:
        raise SystemExit(f"no R1 log for {a.run_id} in {a.logs}")
    ts = {r: [float(x["t"]) for x in rows] for r, rows in logs.items()}
    t_move = next((float(x["t"]) for x in logs["R1"] if (num(x["v"]) or 0) > V_MOVE), ts["R1"][0])
    off = a.video_at_move

    out_path = os.path.join(KIT, "lab_results", f"timeline_{a.run_id}.csv")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    cols = ["clock", "t_from_R1_move_s"] + (["video_s"] if off is not None else []) + \
           [f"{r}_{f}" for r in logs for f in FIELDS]
    with open(out_path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for x1 in logs["R1"]:
            t = float(x1["t"])
            rel = t - t_move
            row = [datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-4], f"{rel:.2f}"]
            if off is not None:
                row.append(f"{off + rel:.2f}")
            for r in logs:
                x = x1 if r == "R1" else nearest(logs[r], ts[r], t)
                row += [(x.get(f, "") if x else "") for f in FIELDS]
            w.writerow(row)
    print(f"R1 starts moving at {datetime.datetime.fromtimestamp(t_move).strftime('%H:%M:%S.%f')[:-3]} "
          f"(log clock) = t 0.00" + (f" = video {off:.2f} s" if off is not None else ""))
    print("\nEVENTS (s after R1 starts moving" + (", video time" if off is not None else "") + "):")
    for t, r, text in events(logs, t_move):
        vid = f"  video {off + t:7.2f}" if off is not None else ""
        print(f"  {t:7.2f}{vid}  {r}  {text}")
    print(f"\ntimeline -> {out_path}")


if __name__ == "__main__":
    main()
