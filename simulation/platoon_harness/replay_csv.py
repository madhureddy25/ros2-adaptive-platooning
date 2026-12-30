"""Replay a real Phase-1 telemetry CSV through the harness (ADDITIVE, read-only).

This does NOT edit or re-run your chrono scripts. It reads a telemetry CSV that one of
your chrono_* runs already produced and feeds frames to the harness *only at mode-change
events* (NORMAL<->DEGRADED<->BLACKOUT) or when the center gap crosses the floor — i.e.
event-triggered, off the control loop, exactly as designed.

CSV columns expected (chrono6/chrono8 style):
    t, v1, v2, v3, gap12, gap23, gaperr2, gaperr3, h2, h3, infoage1_ms, infoage2_ms

Usage:
    python -m platoon_harness.replay_csv chrono6_adaptive_dc_100ms_10hz_5pct.csv
    python -m platoon_harness.replay_csv <file.csv> --every-mode-change
"""
from __future__ import annotations

import csv
import sys
from typing import Dict, List, Optional

from .config import HarnessConfig, DEFAULT_CONFIG
from .runtime import HarnessRuntime
from .schemas import CommMetrics, VehicleState


def _f(row: Dict[str, str], key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def _row_to_states(row: Dict[str, str]) -> List[VehicleState]:
    """Reconstruct a 3-vehicle platoon from velocities + inter-vehicle gaps.
    Leader (v1) at x=0; v2 at -gap12; v3 at -gap12-gap23."""
    v1, v2, v3 = _f(row, "v1"), _f(row, "v2"), _f(row, "v3")
    g12, g23 = _f(row, "gap12"), _f(row, "gap23")
    x1 = 0.0
    x2 = x1 - g12
    x3 = x2 - g23
    return [
        VehicleState(1, "leader", x1, v1, 0.0, prev_x=x1),
        VehicleState(2, "follower", x2, v2, 0.0, prev_x=x2),
        VehicleState(3, "follower", x3, v3, 0.0, prev_x=x3),
    ]


def _row_to_comm(row: Dict[str, str], cfg: HarnessConfig) -> CommMetrics:
    aoi_ms = max(_f(row, "infoage1_ms"), _f(row, "infoage2_ms"))
    return CommMetrics(delay_ms=aoi_ms, loss=0.0, aoi_s=aoi_ms / 1000.0)


def replay(csv_path: str, config: HarnessConfig = DEFAULT_CONFIG,
           every_mode_change: bool = True, run_id: Optional[str] = None) -> Dict:
    run_id = run_id or f"REPLAY::{csv_path}"
    rt = HarnessRuntime(config, run_id=run_id)
    print(f"[replay] {csv_path}")
    print(f"[replay] authority={rt.authority_name}  RAG={'on' if rt._knowledge.kb_available else 'off (fallback)'}")

    last_mode: Optional[str] = None
    fired = 0
    with open(csv_path, newline="", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            t = _f(row, "t")
            states = _row_to_states(row)
            comm = _row_to_comm(row, config)
            mode = config.mode_from_aoi(comm.aoi_s)
            gap = min(_f(row, "gap12", 1e9), _f(row, "gap23", 1e9))
            spacing_err = max(abs(_f(row, "gaperr2")), abs(_f(row, "gaperr3")))

            trigger = (mode != last_mode) or (gap <= config.vehicle_length_m)
            if trigger:
                rec = rt.handle_incident(
                    t=t, states=states, comm=comm, spacing_error_m=spacing_err,
                    active_controller="cacc")
                applied = rec.action_applied or "(advisory-only)"
                print(f"  t={t:7.2f} | {last_mode or 'START'}->{mode:<8} | gap={gap:5.2f} "
                      f"| proposed={rec.model_proposal['recommended_action']:<20} | applied={applied}")
                fired += 1
            last_mode = mode

    summ = rt.audit.summary()
    print(f"[replay] events handled={fired}  {summ}")
    return summ


def main(argv: List[str]) -> int:
    if not argv:
        print(__doc__)
        return 2
    path = argv[0]
    replay(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
