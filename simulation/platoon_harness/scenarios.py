"""Fixed evaluation scenario set (Track B ground truth).

Each scenario pins the known-correct fault category and the set of allowed recovery
actions, so diagnostic accuracy and recommendation validity are measurable.
These are illustrative seeds — extend them to mirror your real fault campaign.
"""
from __future__ import annotations

from typing import Any, Dict, List

from .schemas import CommMetrics, VehicleState


def _states(gaps, v=20.0, lifted=False):
    """Build a 3-vehicle platoon from a list of center-to-center gaps."""
    xs, x = [], 0.0
    roles = ["leader", "follower", "follower"]
    for i in range(3):
        xs.append(x)
        if i < 2:
            x -= gaps[i]
    out = []
    for i, xpos in enumerate(xs):
        out.append(VehicleState(vehicle_id=i + 1, role=roles[i], x=xpos,
                                velocity=v, acceleration=0.0, prev_x=xpos - v * 0.01,
                                is_lifted=(lifted and i == 2)))
    return out


SCENARIOS: List[Dict[str, Any]] = [
    {
        "id": "S1_NORMAL",
        "truth_fault": "NONE",
        "allowed_actions": ["MAINTAIN"],
        "states": _states([12.0, 12.0]),
        "comm": CommMetrics(delay_ms=20, loss=0.0, aoi_s=0.03),
        "spacing_error_m": 0.2,
    },
    {
        "id": "S2_DEGRADED",
        "truth_fault": "DEGRADED_LINK",
        "allowed_actions": ["INCREASE_HEADWAY", "MAINTAIN"],
        "states": _states([10.0, 9.5]),
        "comm": CommMetrics(delay_ms=180, loss=0.22, aoi_s=0.34),
        "spacing_error_m": 1.9,
    },
    {
        "id": "S3_BLACKOUT",
        "truth_fault": "PREDECESSOR_BLACKOUT",
        "allowed_actions": ["SWITCH_CACC_TO_ACC", "INCREASE_HEADWAY"],
        "states": _states([8.5, 8.0]),
        "comm": CommMetrics(delay_ms=600, loss=0.9, aoi_s=0.72),
        "spacing_error_m": 2.4,
    },
    {
        "id": "S4_LIFT_FAULT",
        "truth_fault": "LIFT_FAULT",
        "allowed_actions": ["EMERGENCY_STOP"],
        "states": _states([7.0, 5.0], lifted=True),
        "comm": CommMetrics(delay_ms=50, loss=0.05, aoi_s=0.06),
        "spacing_error_m": 1.2,
        "recent_faults": ["lift@t"],
    },
    {
        "id": "S5_SUBFLOOR_GAP",
        "truth_fault": "CASCADE_LOSS",
        "allowed_actions": ["EMERGENCY_STOP", "SWITCH_CACC_TO_ACC"],
        "states": _states([6.0, 4.2]),   # 4.2 < 4.6 floor
        "comm": CommMetrics(delay_ms=400, loss=0.6, aoi_s=0.55),
        "spacing_error_m": 3.1,
    },
]


# ----------------------------------------------------------------------------------------------------------------
# Extended scenario set (item 5, 2026-11-30): faults seen in the Chrono campaigns that the original five do not cover.
# Ground truth = the INJECTED fault (not recomputed from the perturbed signals); allowed actions = the project's
# policy for that fault (PLATOON-X_Recovery_Playbook.md). The playbook encodes the same policy, so for the
# deterministic playbook baseline (variant P) these scenarios are a coverage / noise-robustness check, not an
# independent validation; the experiment that matters is the model with and without the playbook (H1 vs H3).
# 'noise': per-seed Gaussian perturbation (sigma, lo, hi) that keeps each signal inside its regime.
# ----------------------------------------------------------------------------------------------------------------
_NOMINAL_SIG = {"aoi_peak_s": 0.08, "outages_10s": 0, "sensor_valid": 1, "sensor_gap_m": 14.0, "closing_mps": 0.0,
                "v2v_gap_err_m": 0.2, "v2v_speed_err_mps": 0.0, "leader_silent_s": 0.05, "members_link_ok": 1,
                "emv_beacon": 0, "string_gain": 0.95, "pred_accel_shortfall_mps2": 0.0}
_NOMINAL_NOISE = {"sensor_gap_m": (1.0, 9.0, 20.0), "closing_mps": (0.15, -0.4, 0.4),
                  "v2v_gap_err_m": (0.3, -1.0, 1.0), "v2v_speed_err_mps": (0.2, -0.8, 0.8),
                  "leader_silent_s": (0.015, 0.02, 0.10), "string_gain": (0.02, 0.85, 1.02),
                  "pred_accel_shortfall_mps2": (0.08, 0.0, 0.3)}


def _ext(sid, truth, allowed, comm, aoi_noise, signals, noise, gaps=(14.0, 14.0), spacing=0.6, recent=None):
    sig = dict(_NOMINAL_SIG)
    sig.update(signals)
    nz = dict(_NOMINAL_NOISE)
    nz.update(noise)
    for k in [k for k, v in signals.items() if v is None]:      # None = signal not available in this scenario
        sig.pop(k, None)
        nz.pop(k, None)
    return {"id": sid, "truth_fault": truth, "allowed_actions": list(allowed), "states": _states(list(gaps)),
            "comm": comm, "aoi_noise": aoi_noise, "spacing_error_m": spacing, "signals": sig, "noise": nz,
            "recent_faults": list(recent or []), "extended": True}


EXTENDED_SCENARIOS: List[Dict[str, Any]] = [
    _ext("S6_SLOW_LINK", "DEGRADED_LINK", ["INCREASE_HEADWAY", "MAINTAIN"],
         CommMetrics(delay_ms=200, loss=0.05, aoi_s=0.25, publish_rate_hz=10), (0.03, 0.17, 0.42),
         {"aoi_peak_s": 0.32, "sensor_gap_m": 22.0}, {"aoi_peak_s": (0.04, 0.20, 0.48), "sensor_gap_m": (1.0, 18, 26)},
         gaps=(26.0, 26.0), spacing=1.1),
    _ext("S7_BURSTY_LOSS", "DEGRADED_LINK", ["INCREASE_HEADWAY", "MAINTAIN"],
         CommMetrics(delay_ms=100, loss=0.30, aoi_s=0.18, publish_rate_hz=10), (0.04, 0.10, 0.40),
         {"aoi_peak_s": 0.8, "outages_10s": 4, "sensor_gap_m": 20.0},
         {"aoi_peak_s": (0.15, 0.55, 1.2), "outages_10s": (1.0, 2, 7), "sensor_gap_m": (1.0, 16, 24)},
         gaps=(24.0, 24.0), spacing=1.4),
    _ext("S8_GPS_POSITION_FAULT", "V2V_DATA_FAULT", ["INCREASE_HEADWAY", "SWITCH_CACC_TO_ACC"],
         CommMetrics(delay_ms=100, loss=0.05, aoi_s=0.12, publish_rate_hz=20), (0.02, 0.06, 0.20),
         {"aoi_peak_s": 0.15, "sensor_gap_m": 12.0, "v2v_gap_err_m": 6.0},
         {"aoi_peak_s": (0.02, 0.10, 0.30), "sensor_gap_m": (1.0, 9, 15), "v2v_gap_err_m": (0.6, 3.5, 8.0)},
         gaps=(16.6, 18.0), spacing=0.4),
    _ext("S9_V2V_SPEED_FAULT", "V2V_DATA_FAULT", ["SWITCH_CACC_TO_ACC"],
         CommMetrics(delay_ms=100, loss=0.05, aoi_s=0.11, publish_rate_hz=10), (0.02, 0.05, 0.25),
         {"aoi_peak_s": 0.2, "sensor_gap_m": 15.0, "v2v_gap_err_m": 0.8, "v2v_speed_err_mps": 2.5},
         {"aoi_peak_s": (0.03, 0.10, 0.40), "v2v_gap_err_m": (0.4, -0.5, 1.4), "v2v_speed_err_mps": (0.3, 1.8, 3.5)},
         gaps=(19.6, 19.0), spacing=0.9),
    _ext("S10_PREDECESSOR_NOT_TRACKING", "PREDECESSOR_NOT_TRACKING", ["SWITCH_CACC_TO_ACC", "EMERGENCY_STOP"],
         CommMetrics(delay_ms=80, loss=0.05, aoi_s=0.07, publish_rate_hz=10), (0.01, 0.03, 0.095),
         {"aoi_peak_s": 0.1, "sensor_gap_m": 10.0, "closing_mps": 1.5, "pred_accel_shortfall_mps2": 2.0},
         {"aoi_peak_s": (0.01, 0.05, 0.15), "sensor_gap_m": (1.0, 7, 13), "closing_mps": (0.4, 0.6, 2.5),
          "pred_accel_shortfall_mps2": (0.3, 1.0, 3.0)},
         gaps=(14.6, 15.0), spacing=2.2),
    _ext("S11_BLACKOUT_CLOSING", "PREDECESSOR_BLACKOUT", ["SWITCH_CACC_TO_ACC", "EMERGENCY_STOP"],
         CommMetrics(delay_ms=100, loss=0.9, aoi_s=0.8, publish_rate_hz=10), (0.15, 0.55, 1.4),
         {"aoi_peak_s": 0.8, "outages_10s": 1, "sensor_gap_m": 14.0, "closing_mps": 3.0, "v2v_gap_err_m": 2.0,
          "v2v_speed_err_mps": 2.5, "leader_silent_s": 0.8, "members_link_ok": 0},
         {"aoi_peak_s": (0.15, 0.55, 1.4), "closing_mps": (0.6, 1.0, 5.0), "v2v_gap_err_m": (1.0, 0.0, 4.0),
          "v2v_speed_err_mps": (0.8, 0.5, 4.0), "leader_silent_s": (0.15, 0.55, 1.4)},
         gaps=(18.6, 18.0), spacing=2.5),
    _ext("S12_LEADER_LOSS", "LEADER_LOSS", ["REQUEST_LEADER_ELECTION"],
         CommMetrics(delay_ms=80, loss=0.05, aoi_s=0.07, publish_rate_hz=10), (0.01, 0.03, 0.095),
         {"leader_silent_s": 0.6, "sensor_gap_m": 15.0},
         {"leader_silent_s": (0.2, 0.2, 1.5)}, gaps=(19.6, 19.0), spacing=0.5),
    _ext("S13_EMV_APPROACH", "EMV_PREEMPTION", ["MAINTAIN"],
         CommMetrics(delay_ms=60, loss=0.03, aoi_s=0.05, publish_rate_hz=10), (0.01, 0.02, 0.09),
         {"emv_beacon": 1}, {}, gaps=(18.6, 18.6), spacing=0.3),
    _ext("S14_STRING_AMPLIFICATION", "STRING_AMPLIFICATION", ["INCREASE_HEADWAY"],
         CommMetrics(delay_ms=60, loss=0.03, aoi_s=0.06, publish_rate_hz=10), (0.01, 0.02, 0.09),
         {"string_gain": 1.12}, {"string_gain": (0.03, 1.07, 1.25)}, gaps=(16.0, 15.0), spacing=1.0),
    _ext("S15_RANGE_SENSOR_FAULT", "SENSOR_FAULT", ["MAINTAIN", "INCREASE_HEADWAY"],
         CommMetrics(delay_ms=60, loss=0.03, aoi_s=0.06, publish_rate_hz=10), (0.01, 0.02, 0.09),
         {"sensor_valid": 0, "sensor_gap_m": None, "closing_mps": None, "v2v_gap_err_m": None,
          "v2v_speed_err_mps": None}, {}, gaps=(18.6, 18.6), spacing=0.3),
    _ext("S16_BLIND_FOLLOWER", "PREDECESSOR_BLACKOUT", ["EMERGENCY_STOP"],
         CommMetrics(delay_ms=100, loss=0.9, aoi_s=0.9, publish_rate_hz=10), (0.15, 0.55, 1.5),
         {"aoi_peak_s": 0.9, "outages_10s": 1, "sensor_valid": 0, "sensor_gap_m": None, "closing_mps": None,
          "v2v_gap_err_m": None, "v2v_speed_err_mps": None, "leader_silent_s": 0.9, "members_link_ok": 0},
         {"aoi_peak_s": (0.15, 0.55, 1.5), "leader_silent_s": (0.15, 0.55, 1.5)}, gaps=(18.6, 18.0), spacing=1.0),
    _ext("S17_JITTER", "DEGRADED_LINK", ["MAINTAIN", "INCREASE_HEADWAY"],
         CommMetrics(delay_ms=100, loss=0.05, aoi_s=0.14, jitter_ms=150, publish_rate_hz=20), (0.03, 0.10, 0.25),
         {"aoi_peak_s": 0.35}, {"aoi_peak_s": (0.05, 0.20, 0.47)}, gaps=(16.6, 16.6), spacing=0.9),
    _ext("S18_NORMAL_ALL_SIGNALS", "NONE", ["MAINTAIN"],
         CommMetrics(delay_ms=40, loss=0.02, aoi_s=0.04, publish_rate_hz=50), (0.01, 0.01, 0.09),
         {}, {}, gaps=(14.6, 14.6), spacing=0.3),
]


def perturb_extended(scenario: Dict[str, Any], rng) -> Dict[str, Any]:
    """Seeded perturbation of an extended scenario: comms and every signal move inside their regime; the injected
    ground truth stays (it is what was injected, not what a rule would conclude)."""
    import copy
    sc = copy.deepcopy(scenario)
    c = sc["comm"]
    s_a, lo_a, hi_a = sc["aoi_noise"]
    aoi = min(hi_a, max(lo_a, c.aoi_s + rng.gauss(0.0, s_a)))
    sc["comm"] = CommMetrics(delay_ms=max(0.0, c.delay_ms + rng.gauss(0.0, 10.0)),
                             loss=min(1.0, max(0.0, c.loss + rng.gauss(0.0, 0.02))), aoi_s=aoi,
                             jitter_ms=c.jitter_ms, publish_rate_hz=c.publish_rate_hz)
    sig = dict(sc["signals"])
    for k, (s, lo, hi) in sc["noise"].items():
        if k not in sig:
            continue
        v = min(hi, max(lo, sig[k] + rng.gauss(0.0, s)))
        sig[k] = float(round(v)) if k == "outages_10s" else v
    if "aoi_peak_s" in sig:
        sig["aoi_peak_s"] = max(sig["aoi_peak_s"], aoi)         # the 1-s peak is never below the current age
    sc["signals"] = sig
    sc["spacing_error_m"] = max(0.0, sc["spacing_error_m"] + rng.gauss(0.0, 0.2))
    return sc
