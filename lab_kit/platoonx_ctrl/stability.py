"""
stability.py - string-stability numbers the rover tests need, in pure Python (no numpy).

Same formulas and the same frequency grid (1e-3 .. 1e2 rad/s, 40 000 log-spaced points) as the project's
string_stability.py (PLATOON-X_String_Stability.md); tests/test_equivalence_v3.py compares the two.

  h_min_ss(tau_f, mode, tau_p)  smallest time gap with ||Gamma||_inf <= 1 for the string-stable CACC (sscacc.py):
                                mode "a" (measured-acceleration feed-forward) or "u" (commanded acceleration)
  h_min_acc(tau)                smallest ACC time gap with ||Gamma_ACC||_inf <= 1 (range-sensor fallback law)
  tau_max_acc(h)                largest actuator lag for which ACC with time gap h is string stable
                                (h = 1.0 s -> 0.49 s: the rover acceptance check of test T1)
  gamma_acc_peak(tau, h)        ||Gamma_ACC||_inf
Plant model: first-order actuator lag tau (a follows the command with time constant tau), double integrator.
"""
from __future__ import annotations

import math

KP_SS, KD_SS = 0.4, 1.5          # sscacc gains (ss_cacc.py)
ACC_KP, ACC_KD = 0.45, 0.9       # SensorACC gains (acc_fallback.py)
N_GRID, W_LO, W_HI = 40000, -3.0, 2.0
_W = None


def grid():
    global _W
    if _W is None:
        step = (W_HI - W_LO) / (N_GRID - 1)
        _W = [10.0 ** (W_LO + k * step) for k in range(N_GRID)]
    return _W


def h_min_ss(tau_f: float, mode: str = "a", tau_p=None, kp: float = KP_SS, kd: float = KD_SS) -> float:
    """h^2 >= max over w of (R(w) - 1) / w^2 with R = |K + P|^2 / |K + G_i|^2 (see string_stability.h_min_ss)."""
    best = 0.0
    tp = tau_f if tau_p is None else tau_p
    for w in grid():
        s = 1j * w
        K = kp + kd * s
        gi = s * s * (tau_f * s + 1.0)
        num = K + (s * s * (tp * s + 1.0) if mode == "u" else s * s)
        R = abs(num) ** 2 / abs(K + gi) ** 2
        best = max(best, (R - 1.0) / (w * w))
    return math.sqrt(max(0.0, best))


def gamma_acc_peak(tau: float, h: float, kp: float = ACC_KP, kd: float = ACC_KD) -> float:
    """max over the grid of |(kd s + kp) / (tau s^3 + s^2 + (kp h + kd) s + kp)|."""
    pk = 0.0
    for w in grid():
        s = 1j * w
        g = abs((kd * s + kp) / (tau * s ** 3 + s * s + (kp * h + kd) * s + kp))
        if g > pk:
            pk = g
    return pk


def h_min_acc(tau: float, kp: float = ACC_KP, kd: float = ACC_KD) -> float:
    lo, hi = 0.0, 5.0
    if gamma_acc_peak(tau, hi, kp, kd) > 1.0 + 1e-9:
        return math.inf
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if gamma_acc_peak(tau, mid, kp, kd) <= 1.0 + 1e-9:
            hi = mid
        else:
            lo = mid
    return hi


def tau_max_acc(h: float = 1.0, kp: float = ACC_KP, kd: float = ACC_KD, iters: int = 30) -> float:
    """Largest lag tau (s) with ||Gamma_ACC||_inf <= 1 at time gap h (bisection; peak grows with tau)."""
    lo, hi = 0.0, 2.0
    if gamma_acc_peak(hi, h, kp, kd) <= 1.0 + 1e-9:
        return hi
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if gamma_acc_peak(mid, h, kp, kd) <= 1.0 + 1e-9:
            lo = mid
        else:
            hi = mid
    return lo


if __name__ == "__main__":
    for tau in (0.10, 0.25, 0.41):
        print(f"tau {tau:.2f} s: sscacc h_min a {h_min_ss(tau, 'a'):.3f} s, u {h_min_ss(tau, 'u'):.3f} s; "
              f"ACC h_min {h_min_acc(tau):.3f} s")
    print(f"ACC with h = 1.0 s is string stable for actuator lags up to {tau_max_acc(1.0):.3f} s")
