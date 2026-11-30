"""
strategies.py - The six pluggable follower controllers (port of strategies_ext.py + strategy_adapter.py
+ the event-triggered broadcast rule of chrono_multistrategy.py).

Common interface (same as the simulation):
    a_des = controller.compute(ego, pmsg, lmsg, now, h)
        ego  : EgoState (.x, .v, .a)
        pmsg : predecessor V2VMessage or None (RAW - the strategies delay-compensate internally)
        lmsg : leader V2VMessage or None
        now  : current time (s), same clock as the messages' sim_time
        h    : current time gap from the adaptive layer (s)

Strategies:  baseline | event | dmpc | consensus | ftc | marl   (+ sscacc, 2026-11-30: see sscacc.py)
    baseline  frozen CACC law on delay-compensated messages (what the 6-controller benchmark used)
    event     same control law as baseline; its difference is WHEN a vehicle broadcasts -> EventTrigger
    dmpc      receding-horizon grid-search MPC with delay compensation
    consensus second-order consensus with leader pinning and adaptive coupling
    ftc       CACC + adaptive actuator-effectiveness estimate (needs a measured acceleration)
    marl      CACC whose time gap is chosen per info-age band by the learned table (marl_policy.json)
    sscacc    string-stable CACC (simulation 'sscacc_u2' with SSCACCConfig.rover(); no delay compensation)

Rover changes (laws unchanged):
  * the actuator clamp is a parameter (simulation: [-4, +3] m/s^2 for the HMMWV);
  * the simulation's fixed 2 ms step is replaced by the real loop dt where a law integrates.
"""
from __future__ import annotations

import json
import os
from typing import Dict, Optional

from .cacc import CACCController
from .messages import EgoState, V2VMessage, compensate

STRATEGIES = ["baseline", "event", "dmpc", "consensus", "ftc", "marl"]
STRATEGIES_V3 = STRATEGIES + ["sscacc"]          # sscacc added 2026-11-30 (STRATEGIES unchanged for the old tests)


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


# ------------------------------------------------------------------ baseline / event
class BaselineCACC:
    """Frozen CACC law on delay-compensated predecessor and leader messages."""

    def __init__(self, d0: float, L: float, a_min: float, a_max: float, k_p: float = 0.4,
                 k_d: float = 0.7, k_ff: float = 1.0, compensate_msgs: bool = True) -> None:
        self.c = CACCController(time_gap=0.5, standstill_distance=d0, vehicle_length=L, k_p=k_p,
                                k_d=k_d, k_ff=k_ff, max_accel=a_max, min_accel=a_min)
        self.compensate_msgs = compensate_msgs

    def compute(self, ego: EgoState, pmsg, lmsg, now: float, h: float, dt: float = 0.1) -> float:
        self.c.time_gap = h
        if self.compensate_msgs:
            pmsg, lmsg = compensate(pmsg, now), compensate(lmsg, now)
        return float(self.c.compute(ego, pmsg, lmsg if lmsg is not None else pmsg).desired_acceleration)


class EventTrigger:
    """Event-triggered BROADCAST rule (sender side). Transmit if speed moved > eps_v, or
    acceleration moved > eps_a, or max_silence has passed since the last transmission.
    Simulation values: eps_v 0.15 m/s, eps_a 0.20 m/s^2, max_silence 0.50 s (HMMWV scale).
    On rovers keep max_silence well below the V2V timeout of the safety layer."""

    def __init__(self, eps_v: float = 0.15, eps_a: float = 0.20, max_silence: float = 0.50) -> None:
        self.eps_v, self.eps_a, self.max_silence = eps_v, eps_a, max_silence
        self._v = None
        self._a = None
        self._t = -1e9
        self.n_tx = 0
        self.n_opp = 0

    def should_send(self, v: float, a: float, now: float) -> bool:
        self.n_opp += 1
        if self._v is not None and not (abs(v - self._v) > self.eps_v or abs(a - self._a) > self.eps_a
                                        or (now - self._t) >= self.max_silence):
            return False
        self._v, self._a, self._t = v, a, now
        self.n_tx += 1
        return True


# ------------------------------------------------------------------ Strategy 1: DMPC
class DMPCController:
    """Receding-horizon MPC over a constant input per horizon (fine grid search, solver-free).
    Cost J = sum_k [q_e (gap_k - d_des_k)^2 + q_dv (v_p_k - v_k)^2] + r u^2 ; first action applied."""

    def __init__(self, d0, L, a_min, a_max, N=8, dt_mpc=0.15, q_e=1.0, q_dv=0.30, r=0.05,
                 ngrid=61, control_dt=0.05, compensate_msgs=True):
        self.d0, self.L = d0, L
        self.N, self.dt = int(N), float(dt_mpc)
        self.umin, self.umax = float(a_min), float(a_max)
        self.q_e, self.q_dv, self.r = float(q_e), float(q_dv), float(r)
        self.ngrid = int(ngrid)
        self.control_dt = float(control_dt)
        self.compensate_msgs = bool(compensate_msgs)
        self._t_last = None
        self._u_hold = 0.0
        self._grid = [self.umin + (self.umax - self.umin) * i / (self.ngrid - 1) for i in range(self.ngrid)]

    def reset(self):
        self._t_last, self._u_hold = None, 0.0

    def _rollout_cost(self, u, x0, v0, xp0, vp0, ap0, h):
        x, v, xp, vp, J = x0, v0, xp0, vp0, 0.0
        for _ in range(self.N):
            v = max(0.0, v + u * self.dt)
            x = x + v * self.dt + 0.5 * u * self.dt * self.dt
            vp = max(0.0, vp + ap0 * self.dt)
            xp = xp + vp * self.dt + 0.5 * ap0 * self.dt * self.dt
            e = (xp - x - self.L) - (self.d0 + h * v)
            dv = vp - v
            J += self.q_e * e * e + self.q_dv * dv * dv
        return J + self.r * u * u

    def compute(self, ego, pmsg, lmsg, now, h, dt=0.1):
        if self._t_last is not None and now - self._t_last < self.control_dt - 1e-9:
            return self._u_hold                       # hold between control ticks
        self._t_last = now
        if pmsg is None:
            self._u_hold = 0.0
            return 0.0
        p = compensate(pmsg, now) if self.compensate_msgs else pmsg
        best_u, best_J = 0.0, float("inf")
        for u in self._grid:
            J = self._rollout_cost(u, ego.x, ego.v, p.x, p.velocity, p.acceleration, h)
            if J < best_J:
                best_J, best_u = J, u
        self._u_hold = _clamp(best_u, self.umin, self.umax)
        return self._u_hold


# ------------------------------------------------------------------ Strategy 2: consensus
class ConsensusController:
    """a = c (k_pos e_pos + k_vp e_vp + g_pin k_vl e_vl),  c_dot = -leak (c-1) + gamma (e_pos^2 + e_vp^2)."""

    def __init__(self, d0, L, a_min, a_max, k_pos=0.40, k_vp=0.70, g_pin=1.0, k_vl=0.45,
                 gamma=0.03, leak=0.5, c_max=2.5, compensate_msgs=True):
        self.d0, self.L = d0, L
        self.a_min, self.a_max = a_min, a_max
        self.k_pos, self.k_vp, self.g_pin, self.k_vl = k_pos, k_vp, g_pin, k_vl
        self.gamma, self.leak, self.c_max = gamma, leak, c_max
        self.compensate_msgs = compensate_msgs
        self.c = 1.0

    def reset(self):
        self.c = 1.0

    def compute(self, ego, pmsg, lmsg, now, h, dt=0.1):
        if pmsg is None:
            return 0.0
        p = compensate(pmsg, now) if self.compensate_msgs else pmsg
        l = compensate(lmsg, now) if (self.compensate_msgs and lmsg is not None) else lmsg
        v = ego.v
        e_pos = (p.x - ego.x - self.L) - (self.d0 + h * v)
        e_vp = p.velocity - v
        e_vl = (l.velocity - v) if l is not None else 0.0
        energy = e_pos * e_pos + e_vp * e_vp
        self.c += dt * (-self.leak * (self.c - 1.0) + self.gamma * energy)
        self.c = min(self.c_max, max(1.0, self.c))
        a = self.c * (self.k_pos * e_pos + self.k_vp * e_vp + self.g_pin * self.k_vl * e_vl)
        return _clamp(a, self.a_min, self.a_max)


# ------------------------------------------------------------------ Strategy 4: FTC
class FTCController:
    """Nominal CACC with an adaptive actuator-effectiveness estimate rho_hat (a_achieved = rho a_cmd).
    NOTE: beta and leak were tuned per 2 ms simulation step. At 10 Hz the per-step update is 50x
    less frequent, so start with beta ~0.3 and leak ~0.05 on the rovers and retune."""

    def __init__(self, d0, L, a_min, a_max, k_p=0.40, k_d=0.70, k_ff=1.0, beta=0.05, leak=0.002,
                 rho_min=0.35, cmd_thresh=0.30, compensate_msgs=True):
        self.d0, self.L = d0, L
        self.a_min, self.a_max = a_min, a_max
        self.k_p, self.k_d, self.k_ff = k_p, k_d, k_ff
        self.beta, self.leak, self.rho_min, self.cmd_thresh = beta, leak, rho_min, cmd_thresh
        self.compensate_msgs = compensate_msgs
        self.rho_hat = 1.0
        self.last_out = 0.0

    def reset(self):
        self.rho_hat, self.last_out = 1.0, 0.0

    def compute(self, ego, pmsg, lmsg, now, h, dt=0.1):
        meas = ego.a
        if abs(self.last_out) > self.cmd_thresh and meas == meas:
            inst = min(1.2, max(0.2, meas / self.last_out))
            self.rho_hat += self.beta * (inst - self.rho_hat)
        self.rho_hat += self.leak * (1.0 - self.rho_hat)
        self.rho_hat = min(1.0, max(self.rho_min, self.rho_hat))
        if pmsg is None:
            self.last_out = 0.0
            return 0.0
        p = compensate(pmsg, now) if self.compensate_msgs else pmsg
        l = compensate(lmsg, now) if (self.compensate_msgs and lmsg is not None) else lmsg
        v = ego.v
        e = (p.x - ego.x - self.L) - (self.d0 + h * v)
        dv = p.velocity - v
        a_lead = l.acceleration if l is not None else 0.0
        nominal = self.k_p * e + self.k_d * dv + self.k_ff * a_lead
        out = _clamp(nominal / max(self.rho_hat, self.rho_min), self.a_min, self.a_max)
        self.last_out = out
        return out


# ------------------------------------------------------------------ Strategy 5: MARL table
def info_age_band(ia: float) -> str:
    if ia < 0.12:
        return "good"
    if ia < 0.25:
        return "degraded"
    return "poor"


HEURISTIC_POLICY = {"good": 0.5, "degraded": 0.8, "poor": 1.2}


def load_policy(path: str) -> Optional[Dict[str, float]]:
    try:
        with open(path) as fh:
            d = json.load(fh)
        return {k: float(v) for k, v in d.items() if k in ("good", "degraded", "poor")}
    except Exception:
        return None


class MARLPolicyController:
    """CACC whose time gap comes from the learned band->h table. An externally commanded gap larger
    than the policy's maximum (e.g. a join manoeuvre) still overrides the policy.
    The shipped marl_policy.json was trained on the HMMWV twin; retrain for the rovers."""

    def __init__(self, d0, L, a_min, a_max, policy=None, k_p=0.40, k_d=0.70, k_ff=1.0, compensate_msgs=True):
        self.d0, self.L = d0, L
        self.a_min, self.a_max = a_min, a_max
        self.policy = dict(policy) if policy else dict(HEURISTIC_POLICY)
        self.trained = policy is not None
        self.k_p, self.k_d, self.k_ff = k_p, k_d, k_ff
        self.compensate_msgs = compensate_msgs

    def compute(self, ego, pmsg, lmsg, now, h, dt=0.1):
        if pmsg is None:
            return 0.0
        ia = max(0.0, now - pmsg.sim_time)
        h_pol = self.policy.get(info_age_band(ia), 0.8)
        h_max_policy = max(self.policy.values()) if self.policy else 1.2
        h_use = h if (h is not None and h > h_max_policy + 1e-9) else h_pol
        p = compensate(pmsg, now) if self.compensate_msgs else pmsg
        l = compensate(lmsg, now) if (self.compensate_msgs and lmsg is not None) else lmsg
        v = ego.v
        e = (p.x - ego.x - self.L) - (self.d0 + h_use * v)
        dv = p.velocity - v
        a_lead = l.acceleration if l is not None else 0.0
        return _clamp(self.k_p * e + self.k_d * dv + self.k_ff * a_lead, self.a_min, self.a_max)


# ------------------------------------------------------------------ factory
def make(strategy: str, d0: float, L: float, a_min: float, a_max: float,
         policy_file: Optional[str] = None, **kw):
    s = (strategy or "baseline").lower()
    if s in ("baseline", "event"):
        return BaselineCACC(d0, L, a_min, a_max, **kw)
    if s == "dmpc":
        return DMPCController(d0, L, a_min, a_max, **kw)
    if s == "consensus":
        return ConsensusController(d0, L, a_min, a_max, **kw)
    if s == "ftc":
        return FTCController(d0, L, a_min, a_max, **kw)
    if s == "sscacc":
        from .sscacc import SSCACC, SSCACCConfig
        cfg = kw.pop("ss_cfg", None) or SSCACCConfig.sim(a_min=a_min, a_max=a_max)
        return SSCACC(d0, L, cfg)
    if s == "marl":
        if policy_file is None:
            policy_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "marl_policy.json")
        return MARLPolicyController(d0, L, a_min, a_max, policy=load_policy(policy_file), **kw)
    raise ValueError(f"unknown strategy {strategy!r}; choose from {STRATEGIES_V3}")
