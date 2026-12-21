"""
road_events.py - road events for the LEADER (Group C; option --road-events rule|scripted, OFF by default). 2026-12-21.

Simulation study M10 (autonomy_layer.py, rule_reasoner.py, chrono_autonomy_scenario.py): a rule-aware leader policy
(stop at a stop sign and dwell 2.0 s, keep a speed zone, stop behind a stopped obstacle when no lane is free) against a
scripted leader that ignores all of them; the same deterministic safety floor guards both. The rovers have no lanes,
so "overtake" is never possible and the rule-aware answer to the box is to stop behind it.

Rover scale (lab floor, tape marks; leader odometry from its start line): stop line at 1.5 m, dwell 2.0 s (study
STOP_DWELL); speed zone 2.0-3.0 m at 0.12 m/s; a real box ahead seen by the leader's LiDAR, rule-aware stop at a clear
gap of 0.75 m, outside the safety layer's 0.65 m caution zone. The scripted leader is the current leader (no demand).

How it acts: braking is a DIRECT deceleration demand, recomputed every cycle, a = -v^2 / (2 * distance left) (a
stop-at-distance feedback law), switched on when it reaches 0.25 m/s^2 and clamped to -0.6 m/s^2; 0 during the dwell is
a speed cap. The zone brakes the COMMANDED speed v_ref (what AccelToPWM makes the wheels track) at 0.10 m/s^2 to the
limit 0.12 m before the zone (feed-forward, early and gentle), then holds the limit with the leader's own speed law on
the measured speed (kp 1.0, at most +0.10 m/s^2 upwards). History
(2026-12-21): first speed caps only - the leader's speed law is P-only, a = 1.0 (v_target - v), so a falling cap lags
by ~a/kp = 0.25 m/s (SIL: line overshoot 9.6 cm, zone entry 0.187 m/s); then measured-speed braking for the zone
too, which was erratic with the tick-quantised, lagging odometry speed (zone entry 0.03-0.07 m/s in one run, 0.154 m/s
in the next). The platoon controllers and the safety layer are unchanged.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

STILL = 0.02          # m/s, "stopped"


@dataclass(frozen=True)
class RoadConfig:
    stop_x: float = 1.5          # m    stop line (leader odometry from its start line)
    dwell: float = 2.0           # s    stopped at the line (study STOP_DWELL)
    zone: Tuple[float, float] = (2.0, 3.0)   # m
    zone_v: float = 0.12         # m/s  zone limit
    obs_gap: float = 0.75        # m    rule-aware stop gap to the box (outside the 0.65 m safety caution)
    a_on: float = 0.25           # m/s^2  a stop (line, box) braking demand starts when the needed deceleration reaches this
    a_max: float = 0.60          # m/s^2  strongest braking demand (the leader's a_min)
    margin: float = 0.02         # m    stop this much before the target point
    a_zone: float = 0.10         # m/s^2  zone: the commanded speed (v_ref) brakes this gently ...
    zone_lead: float = 0.12      # m    ... and is at the limit this much before the zone (wheel lag ~0.35 s)
    a_zone_up: float = 0.10      # m/s^2  in the zone below the limit: back up to it this gently (no overshoot)
    kp_hold: float = 1.0         # 1/s  zone hold on the MEASURED speed = the leader's own speed law (kp_v_leader); its
    #                                   integral action through v_ref removes the speed loop's steady error (SIL: v_ref
    #                                   held at 0.120 gave wheels at ~0.14 m/s with the deliberately mismatched sim motor)
    obs_done: float = 1.0        # s    stopped behind the box this long -> the leader's run is finished


class RoadEvents:
    def __init__(self, policy: str = "off", cfg: Optional[RoadConfig] = None) -> None:
        self.policy, self.cfg = policy, cfg or RoadConfig()
        self.stop_done = False
        self.finished = False
        self.tag = "NOMINAL:keep_lane"
        self.events: List[Tuple[str, dict]] = []
        self.zone_vmax = 0.0
        self._brk: Dict[str, bool] = dict(line=False, zone=False, obs=False)
        self._dwell_since: Optional[float] = None
        self._obs_since: Optional[float] = None
        self._in_zone = False
        self._hist: deque = deque()                     # (t, x) over 0.5 s: zone speed from position

    def _need(self, v: float, v_goal: float, dist: float) -> float:
        """Deceleration (negative) to go from v to v_goal within dist."""
        return (v_goal * v_goal - v * v) / (2.0 * max(dist, 0.005))

    def demand(self, now: float, x: float, v: float, gap: Optional[float], lidar_ok: bool,
               v_ref: Optional[float] = None) -> Optional[Tuple[str, float]]:
        """None or ("a", m/s^2): the strongest acceleration demand (holds are -a_max, so they always win). x: leader
        odometry from the start line; v: measured speed; v_ref: the commanded speed the wheels track (AccelToPWM),
        used for the zone."""
        if self.policy != "rule":
            return None
        c = self.cfg
        self._hist.append((now, x))
        while len(self._hist) > 2 and self._hist[1][0] <= now - 0.5 + 1e-6:
            self._hist.popleft()
        t_a, x_a = self._hist[0]
        v_win = (x - x_a) / (now - t_a) if now - t_a >= 0.4 else None     # speed from position (odometry ticks)
        acc: List[Tuple[float, str]] = []
        # 1 stop line: brake to it, dwell, then release (latched, so it cannot trap the leader again)
        if not self.stop_done:
            d = c.stop_x - c.margin - x
            if self._dwell_since is not None or (abs(v) < STILL and d <= 0.15):
                if self._dwell_since is None:
                    self._dwell_since = now
                    self._brk["line"] = False
                    self.events.append(("ROAD_STOP_LINE", dict(x=round(x, 3), error_m=round(x - c.stop_x, 3))))
                if now - self._dwell_since >= c.dwell - 1e-6:
                    self.stop_done = True
                    self.events.append(("ROAD_STOP_RELEASED", dict(dwell_s=round(now - self._dwell_since, 2))))
                else:
                    acc.append((-c.a_max, "RULE:stop_sign"))          # hold: the strongest demand wins
            else:
                if self._brk["line"] and abs(v) < STILL:
                    self._brk["line"] = False                       # stopped short of the line: approach again
                a = self._need(v, 0.0, d)
                if a <= -c.a_on or self._brk["line"]:
                    self._brk["line"] = True
                    acc.append((max(-c.a_max, a), "RULE:stop_sign"))
        # 2 speed zone, on the commanded speed vc: brake it gently to the limit before the zone, hold it inside
        z0, z1 = c.zone
        vc = v_ref if v_ref is not None else v
        if x <= z1:
            if x < z0 - c.zone_lead:
                if vc > c.zone_v + 0.002:
                    a = self._need(vc, c.zone_v, z0 - c.zone_lead - x)
                    if a <= -c.a_zone or self._brk["zone"]:
                        self._brk["zone"] = True
                        acc.append((max(-c.a_max, a), "RULE:speed_zone"))
                elif self._brk["zone"]:
                    acc.append((max(-c.a_max, min(c.a_zone_up, c.kp_hold * (c.zone_v - v))), "RULE:speed_zone"))
            else:
                acc.append((max(-c.a_max, min(c.a_zone_up, c.kp_hold * (c.zone_v - v))), "RULE:speed_zone"))
            if x >= z0:
                if v_win is not None:
                    self.zone_vmax = max(self.zone_vmax, v_win)
                if not self._in_zone:
                    self._in_zone = True
                    self.events.append(("ROAD_ZONE_ENTER", dict(x=round(x, 3), v=round(v, 3),
                                                                v_win=(round(v_win, 3) if v_win else None))))
        elif self._in_zone:
            self._in_zone = False
            self.events.append(("ROAD_ZONE_EXIT", dict(x=round(x, 3), v_max_win=round(self.zone_vmax, 3))))
        # 3 stopped obstacle (the box) on the LiDAR: stop at obs_gap; no lane to overtake on the rovers
        if lidar_ok and gap is not None and math.isfinite(gap):
            if abs(v) < STILL and gap <= c.obs_gap + 0.10:
                acc.append((-c.a_max, "RULE:obstacle_stop"))        # hold (a cap lost to the zone's +0.1 demand)
                if self._obs_since is None:
                    self._obs_since = now
                if now - self._obs_since >= c.obs_done - 1e-6 and not self.finished:
                    self.finished = True
                    self.events.append(("ROAD_OBSTACLE_STOP", dict(gap_m=round(gap, 3), x=round(x, 3),
                                                                   zone_v_max_win=round(self.zone_vmax, 3))))
            else:
                self._obs_since = None
                if self._brk["obs"] and abs(v) < STILL:
                    self._brk["obs"] = False                        # stopped short of the box: approach again
                a = self._need(v, 0.0, gap - c.obs_gap - c.margin)
                if a <= -c.a_on or self._brk["obs"]:
                    self._brk["obs"] = True
                    acc.append((max(-c.a_max, a), "RULE:obstacle_stop"))
        if acc:
            a, self.tag = min(acc)
            return "a", a
        self.tag = "NOMINAL:keep_lane"
        return None
