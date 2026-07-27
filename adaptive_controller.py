"""Communication-aware adaptive controller — CONTRIBUTION C2 (Phase 6).

Wraps the CACC controller and adjusts the spacing policy by the link state
reported by comm_monitor (C1):

  NORMAL   -> tight headway, full CACC feed-forward
  WARNING  -> open the gap, reduce speed, damp feed-forward
  CRITICAL -> large safe gap, rely on the leader-motion predictor (C3)

This finite-state logic is the project's first and most important contribution.
"""
from communication.comm_monitor import LinkState
from robots.controllers.cacc_controller import CACCController


class AdaptiveController:
    # headway (s), speed scale, feed-forward scale per state — TODO: tune vs. tc/netem sweeps
    POLICY = {
        LinkState.NORMAL:   dict(headway_s=0.6, speed_scale=1.0, ff_scale=1.0),
        LinkState.WARNING:  dict(headway_s=1.0, speed_scale=0.8, ff_scale=0.5),
        LinkState.CRITICAL: dict(headway_s=1.6, speed_scale=0.5, ff_scale=0.0),
    }

    def __init__(self):
        self.cacc = CACCController()

    def step(self, link_state, gap_desired, gap_actual, v_lead, a_lead, predicted=False):
        p = self.POLICY[link_state]
        self.cacc.headway_s = p["headway_s"]
        cmd = self.cacc.step(gap_desired * (p["headway_s"] / 0.6), gap_actual,
                             v_lead, a_lead * p["ff_scale"])
        # In CRITICAL, v_lead/a_lead should come from the predictor (C3), not stale V2V.
        return cmd * p["speed_scale"]
