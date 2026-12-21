"""
platoon_controller.py - One object per rover that runs the full PLATOON-X control stack.

Per control cycle, in the same order as the validated simulation (chrono_six_adaptive.py):

  1. information age of the newest predecessor / leader message
  2. link reliability estimator -> band NORMAL / WARNING / CRITICAL, speed cap
  3. adaptive time gap h from the information age            (thesis contribution)
  4. follower law (selectable strategy) on delay-compensated messages,
     leader feed-forward faded with its age (braking kept in full)
  5. CACC -> ACC on the LiDAR when the predecessor age > 0.5 s, blended hand-back
     (params.fallback_version "v3": the refined '+acc3' switching of fallback_v3.py instead - confirm-before-switch,
      V2V/LiDAR cross-check, collision guard, fresh agreement clock, sensor-corrected CACC on position faults)
  6. link-aware envelope (speed governor + band acceleration ceiling, braking never limited)
  7. final clamp -> a_des (m/s^2)

The output is a DESIRED ACCELERATION. It is advisory to the rover's own SafetyGuard /
safe_decision(), which keeps final authority (fault latch, LiDAR stop, battery, E-stop, ...).
Use rover_bridge.py to turn a_des into PWM.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from . import strategies as S
from .acc_fallback import FallbackSwitch, RangeTracker, SensorACC
from .fallback_v3 import FallbackConfig, FallbackV3, predict_gap, shift_x
from .adaptive_gap import AdaptiveTimeGap
from .link_envelope import (LinkAwareEnvelope, LinkReliabilityEstimator, SpeedCap, ff_accel)
from .messages import EgoState, V2VMessage, compensate, info_age, with_acceleration
from .params import PlatoonParams


@dataclass
class FollowerOutput:
    a_des: float          # final desired acceleration (m/s^2)
    a_law: float          # output of the selected strategy before fallback / envelope
    mode: str             # CACC / ACC / BLEND
    h: float              # time gap in force (s)
    band: str             # link band
    v_cap: float          # speed cap (m/s)
    pred_age: float       # predecessor information age (s)
    limited_by: str       # envelope limit: none / speed / accel
    tracked_gap: Optional[float]   # LiDAR tracker gap (m)
    flags: str = ""                # v3 only: "+corr" (CACC on the LiDAR-corrected gap) / "+guard" (guard limited)
    bias: float = 0.0              # v3 only: position bias removed from the predecessor message (m)


class FollowerController:
    def __init__(self, params: PlatoonParams, strategy: str = "baseline", policy_file: Optional[str] = None):
        p = params
        self.p = p
        self.strategy = strategy
        kw = {}
        self._baseline = strategy in ("baseline", "event")
        if self._baseline:
            # as in chrono_six_adaptive: the frozen-CACC path is fed messages that were delay-
            # compensated FIRST and feed-forward-faded SECOND, so compensation is done here
            kw = dict(k_p=p.k_p, k_d=p.k_d, k_ff=p.k_ff, compensate_msgs=False)
        elif strategy == "sscacc":
            kw = dict(ss_cfg=p.ss_cfg)
        elif not p.use_delay_comp:
            kw = dict(compensate_msgs=False)          # dmpc / consensus / ftc / marl compensate internally
        self.law = S.make(strategy, p.d0, p.vehicle_length, p.a_min, p.a_max, policy_file=policy_file, **kw)
        self.gap = AdaptiveTimeGap(p.h0, p.hmax, p.s0, p.kgain, p.peak_thresh, p.hdot_max, p.ia_ema_tau,
                                   adapt=p.use_adaptive_gap)
        self.est = LinkReliabilityEstimator(p.estimator)
        self.cap = SpeedCap(p.cruise_speed, p.envelope)
        self.env = LinkAwareEnvelope(p.envelope)
        self.trk = RangeTracker(p.tracker_alpha, p.tracker_beta)
        self.acc = SensorACC(p.d0, p.acc_kp, p.acc_kd, p.acc_a_min, p.acc_a_max, p.acc_lost_grace, p.acc_lost_decel)
        self.fb = FallbackSwitch(p.fb_on, p.fb_off, p.fb_hold, p.fb_blend)
        self.fb3 = None
        if p.fallback_version == "v3":
            self.fb3 = FallbackV3(SensorACC(p.d0, p.acc_kp, p.acc_kd, p.acc_a_min, p.acc_a_max, p.acc_lost_grace,
                                            p.acc_lost_decel),
                                  p.fallback_cfg or FallbackConfig.sim(), guard=True, a_min=p.a_min)
        elif p.fallback_version != "v1":
            raise ValueError(f"fallback_version must be 'v1' or 'v3', not {p.fallback_version!r}")

    def step(self, now: float, dt: float, ego: EgoState, pred_msg: Optional[V2VMessage],
             lead_msg: Optional[V2VMessage], lidar_gap: Optional[float] = None,
             lidar_valid: bool = False, lidar_new: bool = True,
             force_acc: bool = False) -> FollowerOutput:
        """force_acc=True: a fault supervisor (e.g. lift fault of the predecessor, M4 decision
        SWITCH_CACC_TO_ACC) orders ACC on the LiDAR regardless of the V2V age."""
        p = self.p
        age_p = info_age(pred_msg, now)

        # 2. link band and speed cap (followers grade the link to their predecessor)
        band = self.est.update(age_p, now, dt) if p.use_envelope else "NORMAL"
        v_cap = self.cap.update(band, dt) if p.use_envelope else p.cruise_speed

        # 3. adaptive time gap
        h = self.gap.update(age_p, now, dt)

        # 4. leader feed-forward trust (peak link age), then the selected law
        pmsg, lmsg = pred_msg, lead_msg
        if self.fb3 is not None and self.fb3.corr and pmsg is not None:   # R2: space on the LiDAR-corrected gap
            same = lmsg is not None and lmsg.sender_id == pmsg.sender_id
            pmsg = shift_x(pmsg, -self.fb3.bias)                        # (V2V speed / acceleration ff kept)
            if same:
                lmsg = pmsg
        if self._baseline and p.use_delay_comp:
            pmsg, lmsg = compensate(pmsg, now), compensate(lmsg, now)
        if p.use_envelope and lmsg is not None:
            lmsg = with_acceleration(lmsg, ff_accel(lmsg.acceleration, self.est.ff_age(), p.envelope))
        a_law = float(self.law.compute(ego, pmsg, lmsg, now, h, dt))
        a = a_law

        # 5. LiDAR tracker runs every cycle; CACC -> ACC while V2V is dark
        track = self.trk.update(lidar_gap, lidar_valid, now, lidar_new)
        mode, flags = "CACC", ""
        if self.fb3 is None:
            a_acc = self.acc.command(ego.v, track, max(p.acc_h0, h))
            if p.use_fallback:
                mode = self.fb.update(age_p, now)
                a = self.fb.combine(a, a_acc, now)
        else:
            h_gap = getattr(self.law, "last_h", h) if self.strategy == "sscacc" else h   # the gap the law keeps
            a_acc = self.fb3.sacc.command(ego.v, track, max(self.fb3.cfg.acc_h0, h_gap))
            if p.use_fallback:
                pv = predict_gap(pred_msg, ego.x, ego.v, now, p.vehicle_length)        # raw V2V picture
                a, m3 = self.fb3.step(now, dt, age_p, a, ego.v, track, h_gap, pv)
                mode = m3.split("+")[0]
                flags = m3[len(mode):]
        if force_acc:
            mode, a = "ACC", a_acc

        # 6. link-aware envelope
        why = "none"
        if p.use_envelope:
            a = self.env.apply(a, ego.v, band, v_cap)
            why = self.env.last["limited_by"]

        # 7. final clamp
        if not math.isfinite(a):
            a = p.a_min
        a = max(p.a_min, min(p.a_max, a))
        return FollowerOutput(a, a_law, mode, h, band, v_cap, age_p, why, track[0], flags,
                              self.fb3.bias if (self.fb3 is not None and self.fb3.corr) else 0.0)


class LeaderController:
    """Leader speed loop with the link-aware speed cap. The leader grades the link it hears from its
    first follower; while that link is blacked out the cap is FROZEN (it must not slow down unseen)."""

    def __init__(self, params: PlatoonParams) -> None:
        self.p = params
        self.est = LinkReliabilityEstimator(params.estimator)
        self.cap = SpeedCap(params.cruise_speed, params.envelope)

    def step(self, now: float, dt: float, v: float, v_target: float,
             follower_msg: Optional[V2VMessage] = None) -> float:
        p = self.p
        if p.use_envelope:
            if follower_msg is None and p.leader_wait_first_msg:
                v_target = min(v_target, self.cap.v_cap)       # no follower heard yet: no link to grade (cap held)
            else:
                age = info_age(follower_msg, now)
                band = self.est.update(age, now, dt)
                v_cap = self.cap.update(band, dt, freeze=age > p.estimator.t_blackout)
                v_target = min(v_target, v_cap)
        a = p.kp_v_leader * (v_target - v)
        return max(p.a_min, min(p.a_max, a))
