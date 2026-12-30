#!/usr/bin/env python3
"""
strategies_ext.py  --  ADDITIVE controller library for PLATOON-X.

These are the NEW control strategies (Strategies 1-5 from the backbone .md) implemented
as small, self-contained controllers that plug into the SAME per-follower interface the
frozen CACC uses:

    a_des = controller.compute(ego, pmsg, lmsg, t, h)

    ego  : object with .x  (m), .vx (m/s), .acceleration (m/s^2)   (a VehicleState)
    pmsg : predecessor V2V message (has .x, .velocity, .acceleration, .sim_time) or None
    lmsg : leader V2V message (same shape) or None
    t    : current sim time (s)
    h    : current time-gap (s)  -- the harness supplies this (fixed H0 or adaptive h(t))

NOTHING here imports or modifies src/ or chrono_six_adaptive.py. The frozen modules keep
safety authority: the harness still clamps a_des to [-4, +3] and does the collision check,
and M4/M5 (topology/lift-fault) remain deterministic and above these controllers.

Design notes / honesty:
  * DMPC here is a receding-horizon optimiser over a CONSTANT input per horizon (a fine grid
    search), solver-free and pure-Python so it is reproducible and easy to verify. It is a
    faithful DMPC in structure (predict predecessor -> roll ego forward -> minimise a quadratic
    horizon cost -> apply first action -> re-solve). It can later be upgraded to a full
    input-SEQUENCE QP; the interface stays the same.
  * Delay compensation is done on the predecessor/leader message the harness passes in
    (extrapolate the stale packet forward by its information age) -- same idea as the frozen
    adaptive+dc mode, now used INSIDE the optimiser's prediction.
"""

CLAMP_LO, CLAMP_HI = -4.0, 3.0          # same actuator bounds as the frozen pipeline


def _clamp(x, lo=CLAMP_LO, hi=CLAMP_HI):
    return lo if x < lo else (hi if x > hi else x)


def compensate_msg(m, t):
    """Extrapolate a stale V2V message forward to 'now' (delay compensation).
    Returns a lightweight object with .x/.velocity/.acceleration/.sim_time set to 'now'.
    Pure-python; does not depend on the frozen V2VMessage class."""
    if m is None:
        return None
    ia = max(0.0, t - m.sim_time)
    x = m.x + m.velocity * ia + 0.5 * m.acceleration * ia * ia
    v = m.velocity + m.acceleration * ia

    class _M:  # tiny stand-in; the controllers only read these 4 fields
        pass
    o = _M()
    o.x = x
    o.velocity = v
    o.acceleration = m.acceleration
    o.sim_time = t
    return o


# =====================================================================================
# STRATEGY 1 -- Distributed MPC + delay compensation
# =====================================================================================
class DMPCController:
    """Longitudinal receding-horizon controller for one follower.

    Model per horizon step (dt_mpc):
        v_{k+1} = max(0, v_k + u*dt)          # ego, constant candidate accel u
        x_{k+1} = x_k + v_k*dt + 0.5*u*dt^2
    Predecessor rolled forward from its (delay-compensated) reported state with its
    reported (assumed-constant) acceleration.

    Cost:  J = sum_k [ q_e*(gap_k - d_des_k)^2 + q_dv*(v_p_k - v_k)^2 ] + r*u^2
        gap_k   = x_p_k - x_k - L
        d_des_k = d0 + h*v_k
    Optimal first action applied; re-solved every `control_every` sim steps (held between).
    """

    def __init__(self, d0, L, N=8, dt_mpc=0.15, umin=CLAMP_LO, umax=CLAMP_HI,
                 q_e=1.0, q_dv=0.30, r=0.05, ngrid=61, control_dt=0.05, sim_step=2e-3,
                 compensate=True):
        self.d0 = d0
        self.L = L
        self.N = int(N)
        self.dt = float(dt_mpc)
        self.umin = float(umin)
        self.umax = float(umax)
        self.q_e = float(q_e)
        self.q_dv = float(q_dv)
        self.r = float(r)
        self.ngrid = int(ngrid)
        self.compensate = bool(compensate)
        self.control_every = max(1, int(round(control_dt / sim_step)))
        self._k = 0
        self._u_hold = 0.0
        # precompute candidate accelerations
        self._grid = [umin + (umax - umin) * i / (ngrid - 1) for i in range(ngrid)]

    def reset(self):
        self._k = 0
        self._u_hold = 0.0

    def _rollout_cost(self, u, x0, v0, xp0, vp0, ap0, h):
        x, v = x0, v0
        xp, vp = xp0, vp0
        J = 0.0
        for _ in range(self.N):
            # advance ego (constant u)
            v = max(0.0, v + u * self.dt)
            x = x + v * self.dt + 0.5 * u * self.dt * self.dt
            # advance predecessor (constant reported accel)
            vp = max(0.0, vp + ap0 * self.dt)
            xp = xp + vp * self.dt + 0.5 * ap0 * self.dt * self.dt
            gap = xp - x - self.L
            d_des = self.d0 + h * v
            e = gap - d_des
            dv = vp - v
            J += self.q_e * e * e + self.q_dv * dv * dv
        J += self.r * u * u
        return J

    def compute(self, ego, pmsg, lmsg, t, h):
        # hold the previous solution between control ticks
        if self._k % self.control_every != 0:
            self._k += 1
            return self._u_hold
        self._k += 1

        if pmsg is None:
            self._u_hold = 0.0
            return 0.0
        p = compensate_msg(pmsg, t) if self.compensate else pmsg

        x0, v0 = ego.x, ego.vx
        xp0, vp0, ap0 = p.x, p.velocity, p.acceleration

        best_u, best_J = 0.0, float("inf")
        for u in self._grid:
            J = self._rollout_cost(u, x0, v0, xp0, vp0, ap0, h)
            if J < best_J:
                best_J, best_u = J, u
        self._u_hold = _clamp(best_u, self.umin, self.umax)
        return self._u_hold


# =====================================================================================
# STRATEGY 2 -- Adaptive consensus / pinning
# =====================================================================================
class ConsensusController:
    """Second-order consensus with pinning-to-leader and an ADAPTIVE coupling gain, for
    one follower. Delay-aware (uses delay-compensated neighbour/leader packets).

    Errors (predecessor = neighbour, leader = pin):
        e_pos = (x_pred - x_ego - L) - (d0 + h*v_ego)     # spacing disagreement
        e_vp  = v_pred  - v_ego                            # neighbour velocity disagreement
        e_vl  = v_lead  - v_ego                            # leader (pin) velocity disagreement

    Adaptive coupling (grows with local disagreement energy, with a leak so it stays bounded):
        c_dot = -leak*(c - 1) + gamma*(e_pos^2 + e_vp^2),   c in [1, c_max]

    Control:
        a = c*(k_pos*e_pos + k_vp*e_vp) + g_pin*k_vl*e_vl
    """

    def __init__(self, d0, L, k_pos=0.40, k_vp=0.70, g_pin=1.0, k_vl=0.45,
                 gamma=0.03, leak=0.5, c_max=2.5, sim_step=2e-3, compensate=True):
        self.d0 = d0
        self.L = L
        self.k_pos = float(k_pos)
        self.k_vp = float(k_vp)
        self.g_pin = float(g_pin)
        self.k_vl = float(k_vl)
        self.gamma = float(gamma)
        self.leak = float(leak)
        self.c_max = float(c_max)
        self.dt = float(sim_step)
        self.compensate = bool(compensate)
        self.c = 1.0                       # adaptive coupling state

    def reset(self):
        self.c = 1.0

    def compute(self, ego, pmsg, lmsg, t, h):
        if pmsg is None:
            return 0.0
        p = compensate_msg(pmsg, t) if self.compensate else pmsg
        l = compensate_msg(lmsg, t) if (self.compensate and lmsg is not None) else lmsg

        v = ego.vx
        e_pos = (p.x - ego.x - self.L) - (self.d0 + h * v)
        e_vp = p.velocity - v
        e_vl = (l.velocity - v) if l is not None else 0.0

        # adaptive coupling update (leaky integrator, bounded)
        energy = e_pos * e_pos + e_vp * e_vp
        self.c += self.dt * (-self.leak * (self.c - 1.0) + self.gamma * energy)
        if self.c < 1.0:
            self.c = 1.0
        elif self.c > self.c_max:
            self.c = self.c_max

        # leader-speed pin is inside the coupling too, so a follower far below cruise (large e_vl,
        # large c) accelerates strongly back to the platoon speed (fixes slow rejoin catch-up)
        a = self.c * (self.k_pos * e_pos + self.k_vp * e_vp + self.g_pin * self.k_vl * e_vl)
        return _clamp(a)


# =====================================================================================
# STRATEGY 4 -- Fault-tolerant adaptive control
# =====================================================================================
class FTCController:
    """Nominal CACC (PD + leader feedforward, delay-compensated) with an ADAPTIVE
    actuator-effectiveness estimate for one follower.

    Fault model (loss of effectiveness on drive authority):  a_achieved = rho * a_cmd, 0<rho<=1.
    The harness injects rho on a chosen vehicle; the controller does NOT know rho and must
    estimate it from what it commanded vs what the vehicle actually achieved:

        inst   = a_measured / a_last_command        (only when |a_last_command| is significant)
        rho_hat <- (1-beta)*rho_hat + beta*inst     (+ slow leak back to 1 so it recovers)
        a_cmd  = nominal / max(rho_hat, rho_min)     (boost the command to overcome the loss)

    Safety: output is clamped to [-4,+3]; the deterministic supervisor (M4) stays authoritative.
    Estimator is a simple ratio-based adaptive law -- the demonstration is that FTC keeps
    tracking under an injected loss-of-effectiveness where uncompensated CACC falls behind.
    """

    def __init__(self, d0, L, k_p=0.40, k_d=0.70, k_ff=1.0,
                 beta=0.05, leak=0.002, rho_min=0.35, cmd_thresh=0.30,
                 sim_step=2e-3, compensate=True):
        self.d0 = d0
        self.L = L
        self.k_p = float(k_p)
        self.k_d = float(k_d)
        self.k_ff = float(k_ff)
        self.beta = float(beta)
        self.leak = float(leak)
        self.rho_min = float(rho_min)
        self.cmd_thresh = float(cmd_thresh)
        self.compensate = bool(compensate)
        self.rho_hat = 1.0
        self.last_out = 0.0

    def reset(self):
        self.rho_hat = 1.0
        self.last_out = 0.0

    def compute(self, ego, pmsg, lmsg, t, h):
        # --- adaptive effectiveness estimate from last command vs achieved accel ---
        meas = ego.acceleration
        if abs(self.last_out) > self.cmd_thresh and meas == meas:   # meas==meas guards NaN
            inst = meas / self.last_out
            if inst < 0.2:
                inst = 0.2
            elif inst > 1.2:
                inst = 1.2
            self.rho_hat += self.beta * (inst - self.rho_hat)
        # slow leak back toward healthy so it recovers when the fault clears
        self.rho_hat += self.leak * (1.0 - self.rho_hat)
        if self.rho_hat < self.rho_min:
            self.rho_hat = self.rho_min
        elif self.rho_hat > 1.0:
            self.rho_hat = 1.0

        # --- nominal CACC law (delay-compensated) ---
        if pmsg is None:
            self.last_out = 0.0
            return 0.0
        p = compensate_msg(pmsg, t) if self.compensate else pmsg
        l = compensate_msg(lmsg, t) if (self.compensate and lmsg is not None) else lmsg
        v = ego.vx
        gap = p.x - ego.x - self.L
        d_des = self.d0 + h * v
        e = gap - d_des
        dv = p.velocity - v
        a_lead = l.acceleration if l is not None else 0.0
        nominal = self.k_p * e + self.k_d * dv + self.k_ff * a_lead

        # --- fault accommodation: boost command to overcome estimated loss ---
        out = nominal / max(self.rho_hat, self.rho_min)
        out = _clamp(out)
        self.last_out = out
        return out


# =====================================================================================
# STRATEGY 5 -- RL / MARL  (Option B: a learned policy TUNES the controller)
# =====================================================================================
#
# HONESTY: this is NOT a from-scratch deep-RL result. It is the safe, defensible design from
# the backbone doc: the deterministic CACC still computes the acceleration; a small LEARNED
# policy only chooses the time-gap h from the communication state (information-age band). The
# followers share one policy (parameter sharing => a minimal multi-agent RL). The policy is a
# lookup table trained OFFLINE by train_marl.py (run in chrono_env) and saved to marl_policy.json.
# If no trained policy is present, we fall back to a labelled heuristic so the code still runs.

import json as _json

# information-age bands (s) -- match the project's GOOD/DEGRADED/POOR comms bands
def info_age_band(ia):
    if ia < 0.12:
        return "good"
    if ia < 0.25:
        return "degraded"
    return "poor"

# untrained fallback policy (h per band): mirrors the hand-designed info-age law
HEURISTIC_POLICY = {"good": 0.5, "degraded": 0.8, "poor": 1.2}


def load_policy(path):
    """Load a trained MARL policy (dict band->h) from JSON, or None if absent/invalid."""
    try:
        with open(path) as fh:
            d = _json.load(fh)
        return {k: float(v) for k, v in d.items() if k in ("good", "degraded", "poor")}
    except Exception:
        return None


class MARLPolicyController:
    """Control law = CACC (PD + leader feedforward, delay-compensated). The time-gap h is chosen
    by the learned policy from the information-age band of the predecessor packet.
        h = policy[ band(info_age) ] ;   a = k_p*e + k_d*dv + k_ff*a_lead  with d_des = d0 + h*v
    """

    def __init__(self, d0, L, policy=None, k_p=0.40, k_d=0.70, k_ff=1.0, compensate=True):
        self.d0 = d0
        self.L = L
        self.policy = dict(policy) if policy else dict(HEURISTIC_POLICY)
        self.trained = policy is not None
        self.k_p = float(k_p)
        self.k_d = float(k_d)
        self.k_ff = float(k_ff)
        self.compensate = bool(compensate)
        self.last_h = None          # time gap actually used last step (read by the metrics only)

    def compute(self, ego, pmsg, lmsg, t, h):
        if pmsg is None:
            return 0.0
        ia = max(0.0, t - pmsg.sim_time)
        h_pol = self.policy.get(info_age_band(ia), 0.8)
        # Honor an EXTERNALLY commanded gap that is larger than the policy's own range
        # (e.g. a join maneuver's gap-opening H_GAPOPEN=1.6 s > learned max 1.2 s). A maneuver /
        # safety gap-opening must override the learned policy; normal comms-driven h (<= policy max)
        # leaves the policy in charge, so the comparison harness is unaffected.
        h_max_policy = max(self.policy.values()) if self.policy else 1.2
        h_use = h if (h is not None and h > h_max_policy + 1e-9) else h_pol
        self.last_h = h_use
        p = compensate_msg(pmsg, t) if self.compensate else pmsg
        l = compensate_msg(lmsg, t) if (self.compensate and lmsg is not None) else lmsg
        v = ego.vx
        gap = p.x - ego.x - self.L
        d_des = self.d0 + h_use * v
        e = gap - d_des
        dv = p.velocity - v
        a_lead = l.acceleration if l is not None else 0.0
        return _clamp(self.k_p * e + self.k_d * dv + self.k_ff * a_lead)

# =====================================================================================
# STRATEGY 5b -- CCP: continuous comms-state time-gap policy (item 4; replaces the 3-band table)
# =====================================================================================
#
# Same honest design as Strategy 5: the deterministic, delay-compensated CACC computes the acceleration; a
# small LEARNED policy only chooses the time gap. What changes is the policy:
#   * input  = four smooth features of the predecessor link that the follower computes from the messages it
#              holds (no extra sensing): age_mean (EMA, tau 1 s, of the information age), age_peak (max age over
#              the last 1 s), age_std (sqrt of the EMA of the squared deviation), arrival_gap (EMA of the time
#              between fresh messages, updated per arrival; grows while the link is silent) -- the same update
#              rules as ccp_twin.features_from_gen, with exact exponential weights so the result does not depend
#              on the step size;
#   * output = a continuous target  h* = h0 + span * sigmoid(b + w . clip((f - mu)/sd, -4, 4)),  w >= 0
#              (monotone: a worse link never gives a smaller gap), followed at <= 0.2 s/s when opening and at
#              <= rate_dn (learned; 0.02 s/s) when closing -- no band edges, no chattering;
#   * trained by CMA-ES in the vectorised twin (train_ccp.py, ccp_twin.py), policy in ccp_policy.json.
# An externally commanded gap LARGER than hmax (1.2 s: e.g. a join manoeuvre's 1.6 s gap opening) overrides the
# policy and the policy then closes from that gap at its own slow rate; the harness's own adaptive law (<= 1.2 s)
# never overrides it (the 3-band controller honoured it, so it silently became the law on bad links).

import math as _math
from collections import deque as _deque

CCP_POLICY_FILE = "ccp_policy.json"


def load_ccp_policy(path):
    """Load ccp_policy.json (written by train_ccp.py) -> dict, or None if absent/invalid."""
    try:
        with open(path) as fh:
            d = _json.load(fh)
        need = ("theta", "norm_mu", "norm_sd", "h0", "hmax", "span", "rate_up", "rate_dn", "feature_tau_s",
                "peak_window_s")
        if not all(k in d for k in need) or d.get("kind", "linear") != "linear" or len(d["theta"]) != 7:
            return None
        return d
    except Exception:
        return None


def _softplus(x):
    return x + _math.log1p(_math.exp(-x)) if x > 0 else _math.log1p(_math.exp(x))


class CCPPolicyController:
    """Control law = CACC (PD + leader feed-forward, delay-compensated), identical to MARLPolicyController;
    the time gap h comes from the continuous comms-state policy (see the block comment above)."""

    def __init__(self, d0, L, policy, k_p=0.40, k_d=0.70, k_ff=1.0, compensate=True):
        self.d0, self.L = d0, L
        self.k_p, self.k_d, self.k_ff = float(k_p), float(k_d), float(k_ff)
        self.compensate = bool(compensate)
        th = [float(v) for v in policy["theta"]]
        self.b = th[0]
        self.w = [_softplus(v) for v in th[1:5]]
        self.mu = [float(v) for v in policy["norm_mu"]]
        self.sd = [float(v) for v in policy["norm_sd"]]
        self.h0, self.hmax = float(policy["h0"]), float(policy["hmax"])
        self.span = float(policy["span"])
        self.rate_up, self.rate_dn = float(policy["rate_up"]), float(policy["rate_dn"])
        self.tau = float(policy["feature_tau_s"])
        self.win = float(policy["peak_window_s"])
        # feature filters (cold start, as a run that launches from standstill)
        self._t = None
        self._m = 0.0               # EMA of the information age
        self._v = 0.0               # EMA of the squared deviation
        self._ia = 0.1              # arrival-gap EMA
        self._last_arr = 0.0        # time of the last fresh message
        self._last_gen = None       # sim_time of the held message (a change = a fresh arrival)
        self._peak = _deque()       # monotone deque of (t, age) for the 1-s running max
        self.h = self.h0            # the policy's own (rate-limited) gap
        self.last_h = None          # time gap actually used last step (read by the metrics only)
        self.last_target = None
        self.last_features = None

    def features(self, t, pmsg):
        """Update the link features with the message held at time t; returns [mean, peak, std, arrival_gap]."""
        dt = 0.0 if self._t is None else max(0.0, t - self._t)
        self._t = t
        age = max(0.0, t - pmsg.sim_time) if pmsg is not None else 0.0
        a = 1.0 - _math.exp(-dt / self.tau) if dt > 0.0 else 0.0
        self._m += a * (age - self._m)
        self._v += a * ((age - self._m) ** 2 - self._v)
        if pmsg is not None and pmsg.sim_time != self._last_gen:      # a fresh message arrived
            gap = t - self._last_arr
            wgt = 1.0 - _math.exp(-gap / self.tau)
            self._ia += wgt * (gap - self._ia)
            self._last_arr = t
            self._last_gen = pmsg.sim_time
        while self._peak and self._peak[-1][1] <= age:
            self._peak.pop()
        self._peak.append((t, age))
        while self._peak and self._peak[0][0] <= t - self.win + 1e-9:
            self._peak.popleft()
        peak = max(self._peak[0][1], age) if self._peak else age
        f = [self._m, peak, _math.sqrt(max(self._v, 0.0)), max(self._ia, t - self._last_arr)]
        self.last_features = f
        return f, dt

    def target(self, f):
        z = self.b
        for fi, mi, si, wi in zip(f, self.mu, self.sd, self.w):
            z += wi * max(-4.0, min(4.0, (fi - mi) / si))
        return self.h0 + self.span / (1.0 + _math.exp(-z))

    def compute(self, ego, pmsg, lmsg, t, h):
        f, dt = self.features(t, pmsg)
        h_star = self.target(f)
        self.last_target = h_star
        self.h += max(-self.rate_dn * dt, min(self.rate_up * dt, h_star - self.h))
        if h is not None and h > self.hmax + 1e-9:     # manoeuvre gap opening above the policy's whole range
            self.h = h                                   # ... then close from it at the policy's own rate
            h_use = h
        else:
            h_use = self.h
        self.last_h = h_use
        if pmsg is None:
            return 0.0
        p = compensate_msg(pmsg, t) if self.compensate else pmsg
        l = compensate_msg(lmsg, t) if (self.compensate and lmsg is not None) else lmsg
        v = ego.vx
        gap = p.x - ego.x - self.L
        d_des = self.d0 + h_use * v
        e = gap - d_des
        dv = p.velocity - v
        a_lead = l.acceleration if l is not None else 0.0
        return _clamp(self.k_p * e + self.k_d * dv + self.k_ff * a_lead)
