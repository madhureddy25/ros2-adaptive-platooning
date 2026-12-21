"""
join.py - rear join / rejoin with admission handshake (Group C scenarios 7 and 2; option --join, OFF by default).

Simulation study: chrono_twelve_a_join.py (CHRONO-12A) - a candidate approaches the platoon from the rear, asks the
leader to join, the leader assesses (capacity, gap, relative speed, link quality from the candidate's info age) and
answers; REQUEST -> ASSESS -> RESPONSE -> CONFIRM -> ACK; the candidate then runs CACC at the admitted time gap
(GOOD link 0.5 s, DEGRADED link 0.8 s, POOR link: deferred, retry later). Rover scale (cruise 0.22 m/s, d0 0.90 m,
CACC gap 1.01 m): request inside 1.6 m with |dv| <= 0.06 m/s (study: 26 m, 4 m/s at 15 m/s), admit if the gap is
>= 0.70 m (study: 8 m), link GOOD <= 0.12 s / DEGRADED <= 0.25 s (as the study). The membership token of the study
is not used (closed lab network).

Link grading (2026-12-21): the candidate reports the MEDIAN info age of its last 10 cycles (1 s); late packets add
0.1 s steps (real rovers, P9NL degraded link: median 0.21 s, p90 0.30 s), and one sample must not decide the band.
At 10 Hz a rover reads age = its loop phase (0-0.1 s, fixed within a run) + ceil(injected delay / 0.1 s) x 0.1 s
(the injector releases at polls) + transport. So the study's 0.18 s acts as 0.2 s -> 0.2-0.3 s, about half POOR (one
SIL run: 0.266 s, deferred 8 times; 0.13 s the same: 0.289 s). The plan's degraded link is 0.05 s -> 0.10-0.20 s:
DEGRADED (h 0.8) unless the phase is < ~0.02 s (GOOD, h 0.5), never POOR.
Messages ride on the V2V state packets as extras, repeated every cycle until answered (robust to packet loss):
  candidate: jq {q, g, dv, a} (request: id, LiDAR gap, v - v_pred, info age) -> jc q (confirm) -> jm q (member)
  leader:    jr {to, q, ok, h, why} (response after 0.15 s assessment) -> ja {to, q} (acknowledge)
Before it is a member the candidate drives ACC on its own LiDAR (the node passes force_acc); safety is unchanged.
"""
from __future__ import annotations

import math
import statistics
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

EPS = 1e-6


@dataclass(frozen=True)
class JoinConfig:
    request_range: float = 1.6     # m    candidate asks when its LiDAR gap to the tail is inside this
    max_dv: float = 0.06           # m/s  |v - v_pred| to ask and to be admitted
    stable: float = 0.3            # s    request conditions held this long
    min_gap: float = 0.70          # m    leader: gap at assessment at least this
    age_good: float = 0.12         # s    candidate's info age <= this -> h_good
    age_degraded: float = 0.25     # s    <= this -> h_degraded; above -> deferred
    h_good: float = 0.5            # s
    h_degraded: float = 0.8        # s
    assess: float = 0.15           # s    leader assessment time (as the study)
    timeout: float = 2.0           # s    candidate waits this long for a response / an ack, then retries
    retry: float = 1.0             # s    after a deferral or a timeout
    max_members: int = 3


class JoinCandidate:
    """The rover that joins at the rear. update() once per cycle; returns (extras to send, event or None)."""

    def __init__(self, me: int, cfg: Optional[JoinConfig] = None) -> None:
        self.me, self.cfg = me, cfg or JoinConfig()
        self.state = "APPROACH"           # APPROACH -> REQUEST -> CONFIRM -> MEMBER
        self.h: Optional[float] = None    # admitted time gap
        self.qid = 0
        self._ok_since: Optional[float] = None
        self._retry_at = -math.inf
        self._t_state = 0.0
        self._t_req = 0.0
        self._req = {}
        self._ages: deque = deque(maxlen=10)          # info age, last 10 cycles (1 s): the link is graded on the median

    @property
    def member(self) -> bool:
        return self.state == "MEMBER"

    def update(self, now: float, gap: Optional[float], lidar_ok: bool, v: float, v_pred: Optional[float],
               pred_age: Optional[float], leader_extra: Optional[dict]) -> Tuple[dict, Optional[Tuple[str, dict]]]:
        c, ev = self.cfg, None
        lx = leader_extra or {}
        dv = (v - v_pred) if v_pred is not None else None
        if pred_age is not None and math.isfinite(pred_age):
            self._ages.append(pred_age)
        age = statistics.median(self._ages) if self._ages else None
        if self.state == "APPROACH":
            cond = (lidar_ok and gap is not None and gap <= c.request_range and dv is not None and abs(dv) <= c.max_dv
                    and age is not None)
            if not cond:
                self._ok_since = None
            else:
                if self._ok_since is None:
                    self._ok_since = now
                if now >= self._retry_at - EPS and now - self._ok_since >= c.stable - EPS:
                    self.qid += 1
                    self.state, self._t_state, self._t_req = "REQUEST", now, now
                    ev = ("JOIN_REQUEST", dict(q=self.qid, gap=round(gap, 3), dv=round(dv, 3), age=round(age, 3)))
        elif self.state == "REQUEST":
            r = lx.get("jr")
            if isinstance(r, dict) and r.get("to") == self.me and r.get("q") == self.qid:
                if r.get("ok"):
                    self.h, self.state, self._t_state = float(r["h"]), "CONFIRM", now
                    ev = ("JOIN_ACCEPTED", dict(q=self.qid, h=self.h, why=r.get("why", "")))
                else:
                    self._back(now)
                    ev = ("JOIN_DEFERRED", dict(q=self.qid, why=r.get("why", "")))
            elif now - self._t_state > c.timeout:
                self._back(now)
                ev = ("JOIN_TIMEOUT", dict(q=self.qid, waiting="response"))
        elif self.state == "CONFIRM":
            a = lx.get("ja")
            if isinstance(a, dict) and a.get("to") == self.me and a.get("q") == self.qid:
                self.state = "MEMBER"
                ev = ("JOIN_ADMITTED", dict(q=self.qid, h=self.h, handshake_s=round(now - self._t_req, 3)))
            elif now - self._t_state > c.timeout:
                self._back(now)
                ev = ("JOIN_TIMEOUT", dict(q=self.qid, waiting="ack"))
        if self.state == "REQUEST":
            self._req = dict(q=self.qid, g=(round(gap, 3) if gap is not None else None),
                             dv=(round(dv, 3) if dv is not None else None), a=(round(age, 3) if age is not None else None))
            return {"jq": self._req}, ev
        if self.state == "CONFIRM":
            return {"jc": self.qid}, ev
        if self.state == "MEMBER":
            return {"jm": self.qid}, ev
        return {}, ev

    def _back(self, now: float) -> None:
        self.state, self.h, self._retry_at = "APPROACH", None, now + self.cfg.retry


class JoinAdmitter:
    """The leader's side. update() once per cycle with {sender id: that rover's latest extras}; returns (extras to
    send, events)."""

    def __init__(self, me: int, platoon_size: int, cfg: Optional[JoinConfig] = None) -> None:
        self.me, self.size, self.cfg = me, platoon_size, cfg or JoinConfig()
        self._seen: Dict[int, Tuple[int, float]] = {}      # candidate -> (request id, first seen)
        self._resp: Dict[int, dict] = {}                   # candidate -> response for that request id
        self._ack: Dict[int, int] = {}                     # candidate -> acknowledged request id
        self._last: Optional[int] = None                   # candidate answered most recently

    def assess(self, jq: dict) -> Tuple[bool, Optional[float], str]:
        c = self.cfg
        g, dv, a = jq.get("g"), jq.get("dv"), jq.get("a")
        why = []                                   # every failed criterion is named (lab logs)
        if self.size > c.max_members:
            why.append(f"capacity {self.size} > {c.max_members}")
        if g is None or g < c.min_gap:
            why.append(f"gap {g} m < {c.min_gap} m")
        if dv is None or abs(dv) > c.max_dv:
            why.append(f"relative speed {dv} m/s")
        if a is None or a > c.age_degraded:
            why.append(f"POOR link (info age {a} s)")
        if why:
            return False, None, "; ".join(why)
        if a <= c.age_good:
            return True, c.h_good, f"GOOD link (info age {a} s)"
        return True, c.h_degraded, f"DEGRADED link (info age {a} s)"

    def update(self, now: float, extras_by_sender: Dict[int, Optional[dict]]) -> Tuple[dict, List[Tuple[str, dict]]]:
        evs: List[Tuple[str, dict]] = []
        for cid, ex in extras_by_sender.items():
            if not ex or cid == self.me:
                continue
            jq, jc = ex.get("jq"), ex.get("jc")
            if isinstance(jq, dict) and jq.get("q") is not None:
                q = jq["q"]
                seen = self._seen.get(cid)
                if seen is None or seen[0] != q:
                    self._seen[cid] = (q, now)
                    self._resp.pop(cid, None)
                    evs.append(("JOIN_REQUEST_RX", dict(cand=f"R{cid + 1}", q=q, gap=jq.get("g"), dv=jq.get("dv"),
                                                        age=jq.get("a"))))
                elif cid not in self._resp and now - seen[1] >= self.cfg.assess - EPS:
                    ok, h, why = self.assess(jq)
                    self._resp[cid] = dict(to=cid, q=q, ok=ok, h=h, why=why)
                    self._last = cid
                    evs.append(("JOIN_RESPONSE", dict(cand=f"R{cid + 1}", q=q, ok=ok, h=h, why=why)))
            if jc is not None and self._resp.get(cid, {}).get("q") == jc and self._resp[cid]["ok"] \
                    and self._ack.get(cid) != jc:
                self._ack[cid] = jc
                self._last = cid
                evs.append(("JOIN_ACK", dict(cand=f"R{cid + 1}", q=jc)))
        out = {}
        if self._last is not None:
            cid = self._last
            if cid in self._resp:
                out["jr"] = self._resp[cid]
            if cid in self._ack:
                out["ja"] = dict(to=cid, q=self._ack[cid])
        return out, evs
