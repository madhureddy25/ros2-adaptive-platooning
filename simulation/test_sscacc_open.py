# -*- coding: utf-8 -*-
"""
test_sscacc_open.py  --  checks R3 (ss_cacc.SSCACC(hdot_open=0.2), the 'sscacc_u2' controller) without Chrono.

  1  default (hdot_open None): a gap request that ramps 0.5 -> 1.2 s at 0.2 s/s is followed at 0.01 s/s (as validated)
  2  hdot_open 0.2: the same ramp is followed at 0.2 s/s (opened within 0.1 s of the request)
  3  hdot_open 0.2: closing is still slow - a ramp 1.2 -> 0.5 s is followed at 0.01 s/s
  4  a manoeuvre STEP (> 0.25 s) is still followed at 0.2 s/s both ways, as before
    python test_sscacc_open.py
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ss_cacc as S       # noqa: E402

PASS = []


def check(name, ok, detail=""):
    PASS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


def run(ctrl, req_of_t, T=80.0, dt=0.01):
    ctrl._track_h(req_of_t(0.0), dt, True)
    hs = []
    t = 0.0
    while t < T:
        t += dt
        hs.append((t, ctrl._track_h(req_of_t(t), dt, False)))
    return hs


def h_at(hs, t):
    return min(hs, key=lambda p: abs(p[0] - t))[1]


def main():
    up = lambda t: 0.5 if t < 5.0 else min(1.2, 0.5 + 0.2 * (t - 5.0))          # the CHRONO-6 law opening
    dn = lambda t: 1.2 if t < 5.0 else max(0.5, 1.2 - 0.2 * (t - 5.0))          # ... and closing
    hs = run(S.SSCACC(4.0, 4.6, step=0.01, mode="u"), up)
    check("1  default: a ramped request 0.5 -> 1.2 s is followed at 0.01 s/s", abs(h_at(hs, 15.0) - 0.6) < 0.01,
          f"(h at 15 s = {h_at(hs, 15.0):.3f} s, request 1.2 s)")
    hs = run(S.SSCACC(4.0, 4.6, step=0.01, mode="u", hdot_open=0.2), up)
    check("2  hdot_open 0.2: the same ramp is followed at 0.2 s/s",
          abs(h_at(hs, 7.0) - 0.9) < 0.01 and abs(h_at(hs, 8.6) - 1.2) < 1e-3,
          f"(h at 7.0 s = {h_at(hs, 7.0):.3f} s (request 0.9), at 8.6 s = {h_at(hs, 8.6):.3f} s)")
    hs = run(S.SSCACC(4.0, 4.6, step=0.01, mode="u", hdot_open=0.2), dn)
    check("3  hdot_open 0.2: closing stays slow (0.01 s/s)", abs(h_at(hs, 15.0) - 1.1) < 0.01,
          f"(h at 15 s = {h_at(hs, 15.0):.3f} s, request 0.5 s)")
    step_up = lambda t: 0.6 if t < 5.0 else 1.6
    step_dn = lambda t: 1.6 if t < 5.0 else 0.6
    a = run(S.SSCACC(4.0, 4.6, step=0.01, mode="u"), step_up)
    b = run(S.SSCACC(4.0, 4.6, step=0.01, mode="u", hdot_open=0.2), step_up)
    c = run(S.SSCACC(4.0, 4.6, step=0.01, mode="u", hdot_open=0.2), step_dn)
    check("4  a manoeuvre step (> 0.25 s) is still followed at 0.2 s/s both ways",
          abs(h_at(a, 7.0) - 1.0) < 0.01 and abs(h_at(b, 7.0) - 1.0) < 0.01 and abs(h_at(c, 7.0) - 1.2) < 0.01,
          f"(h at 7 s: default {h_at(a, 7.0):.3f}, open-fast {h_at(b, 7.0):.3f}, closing step {h_at(c, 7.0):.3f})")
    print(f"\n{sum(PASS)}/{len(PASS)} PASS")
    return 0 if all(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
