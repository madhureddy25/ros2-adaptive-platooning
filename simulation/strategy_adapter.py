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
reproduces each scenario's original behaviour exactly. 'sscacc' (ss_cacc.py, added for the string-stability
work) is the provably string-stable CACC; it keeps its own time-gap floor (sa.h_used() reports the h it uses).
'ccp' (item 4) is the same CACC law as 'marl' with the learned CONTINUOUS comms-state time-gap policy
(ccp_policy.json): it chooses its own h and only obeys a commanded h above 1.2 s (manoeuvre gap opening). The deterministic supervisors (M4/M5) and each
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

STRATEGIES = ["baseline", "dmpc", "consensus", "event", "ftc", "marl", "sscacc", "ccp"]
ORIGINAL_STRATEGIES = STRATEGIES[:6]   # the six Phase-1 strategies ('all' in the batch tools)
MARL_POLICY_FILE = "marl_policy.json"
CCP_POLICY_FILE = "ccp_policy.json"    # continuous comms-state time-gap policy (train_ccp.py; item 4)
_HERE = os.path.dirname(os.path.abspath(__file__))
_ss_noted = False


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
    """Wraps a strategies_ext controller (dmpc/consensus/ftc/marl/ccp) behind BOTH interfaces."""
    def __init__(self, ctrl, tg=0.5):
        self.ctrl = ctrl
        self.time_gap = tg
    def accel(self, x, v, a, pmsg, lmsg, t, h):
        return float(self.ctrl.compute(_Ego(x, v, a), pmsg, lmsg, t, h))
    def compute(self, ps, pmsg, lmsg, t=0.0):
        a = self.ctrl.compute(_Ego(ps.x, ps.velocity, ps.acceleration), pmsg, lmsg, t, self.time_gap)
        return _Cmd(a)


def make(strategy, d0, L, tg, step, outdir=None, **ss_kw):
    """ss_kw (sscacc only): mode ('a' measured / 'u' commanded acceleration feed-forward), tau, tau_p,
    h_floor, kp, kd, hdot - see ss_cacc.py. Other strategies ignore them."""
    global _ss_noted
    strategy = (strategy or "baseline").lower()
    if strategy in ("baseline", "event"):
        return _BaselineWrap(d0, L, tg)
    if strategy == "sscacc":
        import ss_cacc
        c = ss_cacc.SSCACC(d0=d0, L=L, step=step, **ss_kw)
        if not _ss_noted and not ss_kw:                # callers with per-vehicle settings print their own table
            print("  " + c.note())
            _ss_noted = True
        return _SxWrap(c, tg)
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
    if strategy == "ccp":
        pol = None
        for d in ([outdir] if outdir else []) + [_HERE]:
            pol = sx.load_ccp_policy(os.path.join(d, CCP_POLICY_FILE))
            if pol is not None:
                break
        if pol is None:
            raise FileNotFoundError("ccp: no valid ccp_policy.json next to strategy_adapter.py - train it with "
                                    "'python train_ccp.py' (the project ships a trained one)")
        return _SxWrap(sx.CCPPolicyController(d0=d0, L=L, policy=pol), tg)
    raise ValueError(f"unknown strategy: {strategy}  (choose from {STRATEGIES})")


def build(strategy, vids, d0, L, tg, step, outdir=None):
    """Return {vid: controller} for the followers listed in `vids`."""
    return {v: make(strategy, d0, L, tg, step, outdir) for v in vids}


def h_used(ctrl, h):
    """The time gap a controller really tracks (sscacc enforces its floor and slews h); else h."""
    inner = getattr(ctrl, "ctrl", None)
    hh = getattr(inner, "last_h", None)
    return float(hh) if hh is not None else h