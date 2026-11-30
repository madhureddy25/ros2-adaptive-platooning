#!/usr/bin/env python3
"""
strategy_adapter.py  --  ONE place to switch the control strategy inside any scenario.

Every scenario (9B, 9D, 11, A, B, C, 12A, 12B, traffic) builds per-follower controllers and,
each step, asks for a desired acceleration. This adapter gives all 6 strategies the SAME tiny
interface so a scenario can pick one with a --strategy flag:

    cacc = strategy_adapter.build(args.strategy, (2,3), STANDSTILL_DIST, VEHICLE_LENGTH, TIME_GAP, STEP, outdir)
    ...
    a_des = cacc[vid].accel(ego_x, ego_v, ego_a, pmsg, lmsg, t, h)   # h = live adaptive time-gap

    ego_x/ego_v/ego_a : the follower's own position (m), speed (m/s), accel (m/s^2)
    pmsg / lmsg        : predecessor / leader held V2V messages (.x,.velocity,.acceleration,.sim_time) or None
    t                  : sim time (s)
    h                  : current time-gap (the scenario's adaptive-h supervisor still computes this)

Nothing in src/ is modified. baseline delegates to the FROZEN CACCController, so '--strategy baseline'
reproduces each scenario's original behaviour exactly. The deterministic supervisors (M4/M5) and each
scenario's own safety/topology logic stay authoritative -- this only chooses the follower accel.

Note on 'event': event-triggered's distinctive part is WHEN each vehicle broadcasts, which lives in a
scenario's broadcast loop, not in the controller. Here 'event' uses the CACC control law (so the
scenario runs); its communication-savings are measured in chrono_multistrategy.py, which has the
broadcast hook. This keeps the per-scenario switch honest and non-invasive.
"""
import os

import strategies_ext as sx
try:
    from src.cacc_controller import CACCController, PhysicsState
except Exception:  # allow import without pychrono for offline checks
    CACCController = None
    PhysicsState = None

STRATEGIES = ["baseline", "dmpc", "consensus", "event", "ftc", "marl"]
MARL_POLICY_FILE = "marl_policy.json"


class _Ego:
    """Minimal ego object with the fields strategies_ext controllers read."""
    __slots__ = ("x", "vx", "acceleration")
    def __init__(self, x, v, a):
        self.x = x; self.vx = v; self.acceleration = a


class _Cmd:
    """Return shape matching the frozen CACC's ControlCommand (.desired_acceleration)."""
    __slots__ = ("desired_acceleration",)
    def __init__(self, a):
        self.desired_acceleration = a


# Two call styles are supported so this adapter drops into EVERY scenario unchanged:
#   (A) accel(x, v, a, pmsg, lmsg, t, h)                 -- explicit time-gap h  (Scenario A style)
#   (B) ctrl.time_gap = h ; compute(ps, pmsg, lmsg, t)   -- CACC-compatible; scenarios that mutate
#       cacc[vid].time_gap live (9B/9D/11/B/C/12A/12B/traffic) keep working verbatim.

class _BaselineWrap:
    """Frozen CACC (baseline + 'event' control law). Honours time_gap (attribute or explicit h)."""
    def __init__(self, d0, L, tg):
        self.c = CACCController(time_gap=tg, standstill_distance=d0, vehicle_length=L)
        self.time_gap = tg
    def accel(self, x, v, a, pmsg, lmsg, t, h):
        self.c.time_gap = h
        ps = PhysicsState(x=x, y=0.0, heading=0.0, velocity=v, acceleration=a,
                          yaw_rate=0.0, wheel_slip=0.0, is_lifted=False)
        cmd = self.c.compute(ps, pmsg, lmsg if lmsg is not None else pmsg)
        return float(cmd.desired_acceleration)
    def compute(self, ps, pmsg, lmsg, t=0.0):
        self.c.time_gap = self.time_gap
        return self.c.compute(ps, pmsg, lmsg if lmsg is not None else pmsg)


class _SxWrap:
    """Wraps a strategies_ext controller (dmpc/consensus/ftc/marl) behind BOTH interfaces."""
    def __init__(self, ctrl, tg=0.5):
        self.ctrl = ctrl
        self.time_gap = tg
    def accel(self, x, v, a, pmsg, lmsg, t, h):
        return float(self.ctrl.compute(_Ego(x, v, a), pmsg, lmsg, t, h))
    def compute(self, ps, pmsg, lmsg, t=0.0):
        a = self.ctrl.compute(_Ego(ps.x, ps.velocity, ps.acceleration), pmsg, lmsg, t, self.time_gap)
        return _Cmd(a)


def make(strategy, d0, L, tg, step, outdir=None):
    strategy = (strategy or "baseline").lower()
    if strategy in ("baseline", "event"):
        return _BaselineWrap(d0, L, tg)
    if strategy == "dmpc":
        return _SxWrap(sx.DMPCController(d0=d0, L=L, sim_step=step), tg)
    if strategy == "consensus":
        return _SxWrap(sx.ConsensusController(d0=d0, L=L, sim_step=step), tg)
    if strategy == "ftc":
        return _SxWrap(sx.FTCController(d0=d0, L=L, sim_step=step), tg)
    if strategy == "marl":
        pol = None
        if outdir:
            pol = sx.load_policy(os.path.join(outdir, MARL_POLICY_FILE))
        if pol is None:
            print("  [MARL] no trained policy (marl_policy.json) -> UNTRAINED heuristic. "
                  "Train with:  python train_marl.py")
        return _SxWrap(sx.MARLPolicyController(d0=d0, L=L, policy=pol), tg)
    raise ValueError(f"unknown strategy: {strategy}  (choose from {STRATEGIES})")


def build(strategy, vids, d0, L, tg, step, outdir=None):
    """Return {vid: controller} for the followers listed in `vids`."""
    return {v: make(strategy, d0, L, tg, step, outdir) for v in vids}