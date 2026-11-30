"""
v2v_link.py - UDP V2V link for the rovers: send own state, receive predecessor + leader, relay the
leader's packet down the chain, reject stale / out-of-order / old-epoch packets, and (optionally)
inject SEEDED communication degradation on the receive side for experiments.

Packet = V2VMessage JSON + "epoch" (topology epoch, for leader election later) + "relay" flag.
The LEADER's packet is forwarded by R2 to R3 WITHOUT changing its timestamp, so R3's information
age for the leader is the true end-to-end age (needed for feed-forward trust and leader-loss).

    link = V2VLink(my_id=1, listen_port=5000, downstream=[("172.17.80.171", 5000)],
                   relay_ids={0}, injector=DisturbanceInjector(seed=1, delay=0.1, loss=0.05))
    link.send_state(V2VMessage(...))
    link.poll(now)                      # call every cycle; non-blocking
    pred = link.latest(0); lead = link.latest(0)

DisturbanceInjector (receiver side, deterministic for a given seed):
    delay (s) + gaussian jitter (s), Bernoulli loss, Gilbert burst loss, rate reduction (keep 1 of N),
    blackout windows [(t_start, duration), ...] relative to the run start. Every decision is logged.
"""
from __future__ import annotations

import json
import random
import socket
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .messages import V2VMessage


class DisturbanceInjector:
    def __init__(self, seed: int = 0, delay: float = 0.0, jitter: float = 0.0, loss: float = 0.0,
                 burst_p_enter: float = 0.0, burst_p_exit: float = 1.0, keep_every: int = 1,
                 blackouts: Sequence[Tuple[float, float]] = (),
                 delay_schedule: Sequence[Tuple[float, float]] = ()) -> None:
        """delay_schedule (2026-11-30, additive; empty = constant `delay` as before): [(t_run, delay), ...],
        delay interpolated linearly between the points and held outside them (stage P7 / Scenario A ramp)."""
        self.rng = random.Random(seed)
        self.seed = seed
        self.delay, self.jitter, self.loss = delay, jitter, loss
        self.burst_p_enter, self.burst_p_exit = burst_p_enter, burst_p_exit
        self.keep_every = max(1, int(keep_every))
        self.blackouts = list(blackouts)
        self.delay_schedule = sorted((float(t), float(d)) for t, d in delay_schedule)
        self._in_burst = False
        self._count: Dict[int, int] = {}
        self._queue: List[Tuple[float, V2VMessage, dict]] = []
        self.log: List[dict] = []

    def profile(self) -> dict:
        d = dict(seed=self.seed, delay=self.delay, jitter=self.jitter, loss=self.loss,
                 burst_p_enter=self.burst_p_enter, burst_p_exit=self.burst_p_exit,
                 keep_every=self.keep_every, blackouts=self.blackouts)
        if self.delay_schedule:
            d["delay_schedule"] = self.delay_schedule
        return d

    def delay_at(self, t_run: float) -> float:
        """Base delay at run time t_run (the constant delay unless a schedule is given)."""
        s = self.delay_schedule
        if not s:
            return self.delay
        if t_run <= s[0][0]:
            return s[0][1]
        for (t0, d0), (t1, d1) in zip(s, s[1:]):
            if t_run <= t1:
                return d0 + (d1 - d0) * (t_run - t0) / (t1 - t0) if t1 > t0 else d1
        return s[-1][1]

    def offer(self, msg: V2VMessage, extra: dict, now: float, t_run: float) -> None:
        """A packet arrived from the network at 'now'. Decide drop / delay."""
        # draw every random number every time so the stream is identical across controllers
        u_loss, u_burst, jit = self.rng.random(), self.rng.random(), self.rng.gauss(0.0, 1.0)
        n = self._count.get(msg.sender_id, 0)
        self._count[msg.sender_id] = n + 1
        reason = None
        if any(t0 <= t_run < t0 + d for t0, d in self.blackouts):
            reason = "blackout"
        elif n % self.keep_every != 0:
            reason = "rate"
        else:
            if self._in_burst:
                self._in_burst = u_burst >= self.burst_p_exit
            else:
                self._in_burst = u_burst < self.burst_p_enter
            if self._in_burst:
                reason = "burst"
            elif u_loss < self.loss:
                reason = "loss"
        if reason:
            self.log.append(dict(t=now, sender=msg.sender_id, seq=msg.sequence_number, drop=reason))
            return
        d = max(0.0, (self.delay_at(t_run) if self.delay_schedule else self.delay) + self.jitter * jit)
        self._queue.append((now + d, msg, extra))
        self.log.append(dict(t=now, sender=msg.sender_id, seq=msg.sequence_number, delay=round(d, 4)))

    def release(self, now: float) -> List[Tuple[V2VMessage, dict]]:
        out = [(m, e) for (t, m, e) in self._queue if t <= now]
        self._queue = [q for q in self._queue if q[0] > now]
        return out


class V2VLink:
    def __init__(self, my_id: int, listen_port: int = 5000,
                 downstream: Iterable[Tuple[str, int]] = (), relay_ids: Iterable[int] = (),
                 epoch: int = 0, injector: Optional[DisturbanceInjector] = None,
                 bind_ip: str = "0.0.0.0") -> None:
        self.my_id = my_id
        self.downstream = list(downstream)
        self.relay_ids = set(relay_ids)
        self.epoch = epoch
        self.injector = injector
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, listen_port))
        self.sock.setblocking(False)
        self._latest: Dict[int, V2VMessage] = {}
        self._rx_time: Dict[int, float] = {}
        self._extra: Dict[int, dict] = {}     # 2026-11-30: extra packet fields of the newest message per sender
        self.stats = dict(rx=0, accepted=0, stale_or_dup=0, old_epoch=0, bad=0, tx=0, tx_err=0)
        self.t_run0: Optional[float] = None

    # -------------------------------------------------- sending
    def _send_raw(self, payload: bytes) -> bool:
        ok = True
        for addr in self.downstream:
            try:
                self.sock.sendto(payload, addr)
                self.stats["tx"] += 1
            except OSError:
                self.stats["tx_err"] += 1
                ok = False
        return ok

    def send_state(self, msg: V2VMessage, extra: Optional[dict] = None) -> bool:
        """extra (2026-11-30, additive): more packet fields, e.g. the rover's platoon state {"st": "RUN"}; they
        never overwrite the message fields and are returned to the receiver by latest_extra()."""
        d = json.loads(msg.to_bytes().decode())
        d.update(epoch=self.epoch, relay=False)
        if extra:
            d.update({k: v for k, v in extra.items() if k not in d})
        return self._send_raw(json.dumps(d).encode())

    # -------------------------------------------------- receiving
    def poll(self, now: float) -> None:
        if self.t_run0 is None:
            self.t_run0 = now
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            self.stats["rx"] += 1
            msg = V2VMessage.from_bytes(data)
            if msg is None:
                self.stats["bad"] += 1
                continue
            try:
                extra = json.loads(data.decode())
            except Exception:
                extra = {}
            extra["_t_arr"] = now        # network arrival time (before any injected delay); see arrival_time()
            if self.injector is not None:
                self.injector.offer(msg, extra, now, now - self.t_run0)
            else:
                self._accept(msg, extra, now)
        if self.injector is not None:
            for msg, extra in self.injector.release(now):
                self._accept(msg, extra, now)

    def _accept(self, msg: V2VMessage, extra: dict, now: float) -> None:
        if int(extra.get("epoch", self.epoch)) < self.epoch:
            self.stats["old_epoch"] += 1
            return
        old = self._latest.get(msg.sender_id)
        if old is not None and msg.sequence_number <= old.sequence_number:
            self.stats["stale_or_dup"] += 1
            return
        self._latest[msg.sender_id] = msg
        self._rx_time[msg.sender_id] = now
        self._extra[msg.sender_id] = extra
        self.stats["accepted"] += 1
        if msg.sender_id in self.relay_ids and self.downstream:
            # forward the leader's packet unchanged (original timestamp kept)
            fwd = dict(extra) if extra else json.loads(msg.to_bytes().decode())
            fwd["relay"] = True
            self._send_raw(json.dumps(fwd).encode())

    def latest(self, sender_id: int) -> Optional[V2VMessage]:
        return self._latest.get(sender_id)

    def receive_age(self, sender_id: int, now: float) -> float:
        t = self._rx_time.get(sender_id)
        return float("inf") if t is None else now - t

    def latest_extra(self, sender_id: int) -> dict:
        """Extra fields of the newest accepted packet of this sender ({} if none)."""
        return self._extra.get(sender_id) or {}

    def arrival_time(self, sender_id: int) -> Optional[float]:
        """When the newest accepted packet of this sender arrived from the network (before an injected delay);
        used as its timestamp when the clocks are not synchronised (age then includes the injected delay but not
        the network delay)."""
        return self.latest_extra(sender_id).get("_t_arr")

    def close(self) -> None:
        self.sock.close()
