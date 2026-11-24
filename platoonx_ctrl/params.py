"""
params.py - Parameter sets.

SIM_HMMWV  : exactly the values validated on the PyChrono HMMWV twin (thesis results).
ROVER      : STARTING values for the UGV rovers (P4 scale: ~0.2-0.3 m/s, 1.0 m target gap).
             The time-based values (information-age thresholds, time gaps, switching times)
             carry over unchanged; the distance / speed / acceleration values are scaled to the
             rovers and MUST be confirmed on the bench (wheels clear -> one follower -> three rovers).

Why ROVER d0 = 0.90 m and h0 = 0.5 s: at the P4 cruise speed (~0.2 m/s) the CACC target gap is
0.90 + 0.5 * 0.2 = 1.00 m, the same 1.00 m target P4 already validated. With the adaptive gap at
its maximum (1.2 s) the target opens to ~1.14 m.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .link_envelope import CRITICAL, NORMAL, WARNING, EnvelopeConfig, EstimatorConfig


@dataclass
class PlatoonParams:
    # spacing policy (clear-gap frame -> vehicle_length 0)
    d0: float = 4.0
    vehicle_length: float = 4.6
    cruise_speed: float = 20.0
    a_min: float = -4.0
    a_max: float = 3.0
    # CACC gains
    k_p: float = 0.4
    k_d: float = 0.7
    k_ff: float = 1.0
    # adaptive time gap
    h0: float = 0.5
    hmax: float = 1.2
    s0: float = 0.10
    kgain: float = 7.0
    peak_thresh: float = 0.25
    hdot_max: float = 0.20
    ia_ema_tau: float = 1.0
    # range-sensor fallback
    fb_on: float = 0.50
    fb_off: float = 0.25
    fb_hold: float = 0.50
    fb_blend: float = 0.50
    acc_h0: float = 0.90
    acc_kp: float = 0.45
    acc_kd: float = 0.9
    acc_a_min: float = -4.0
    acc_a_max: float = 2.5
    acc_lost_grace: float = 0.6
    acc_lost_decel: float = -1.0
    tracker_alpha: float = 0.6
    tracker_beta: float = 0.2
    # leader speed loop
    kp_v_leader: float = 1.0
    # link estimator + envelope
    estimator: EstimatorConfig = field(default_factory=EstimatorConfig)
    envelope: EnvelopeConfig = field(default_factory=EnvelopeConfig)
    # which layers are on (thesis configuration: adaptive + delay comp + envelope + ACC fallback)
    use_adaptive_gap: bool = True
    use_envelope: bool = True
    use_fallback: bool = True


SIM_HMMWV = PlatoonParams()

ROVER = PlatoonParams(
    d0=0.90, vehicle_length=0.0, cruise_speed=0.22,
    a_min=-0.60, a_max=0.30,
    acc_a_min=-0.60, acc_a_max=0.25, acc_lost_decel=-0.15,
    kp_v_leader=1.0,
    envelope=EnvelopeConfig(
        v_cap_frac={NORMAL: 1.00, WARNING: 1.00, CRITICAL: 0.75},
        a_max={NORMAL: 0.30, WARNING: 0.15, CRITICAL: 0.08},
        k_v=0.5, vcap_rate=0.05, follower_headroom=0.05, recover_frac=0.80,
        s0_ff=0.10, tau_ff=0.30),
)
