#!/usr/bin/env python3
"""
PLATOON-X - V2V channel with PER-PACKET delay jitter  (ADDITIVE; frozen src/v2v_network.py untouched)

The frozen V2VNetwork applies ONE fixed delay to every packet, so it cannot represent jitter
(objective 1). This channel has the same interface (broadcast(msg, now), receive(sender_id, now))
and is used ONLY when a run asks for jitter > 0; with jitter = 0 the harness keeps the frozen model.

Per packet k (sent at time s_k):
    lost_k     ~ Bernoulli(packet_loss_prob)                     (a lost packet never arrives)
    delay_k    = max(0, communication_delay + U(-jitter/2, +jitter/2))
    arrival_k  = s_k + delay_k
Receiver: among packets that have ARRIVED, it keeps the one with the newest generation time.
Because delays differ per packet, packets can arrive OUT OF ORDER; an older packet that arrives after
a newer one is ignored (the receiver never goes back in time). Between arrivals it holds the last
packet (zero-order hold), exactly like the frozen model. 'jitter' is the peak-to-peak spread, so the
MEAN delay is unchanged as long as jitter/2 <= communication_delay.

Two independent seeded random streams (loss, jitter) -> reproducible and paired across controller arms.

burst (added 2026-11-29, default 1.0 = independent losses as before): mean length, in packets, of a loss burst. With
burst > 1 the loss of each sender's packets follows a two-state Gilbert-Elliott chain whose stationary loss rate is
packet_loss_prob (P(bad -> good) = 1/burst), e.g. 30 % loss in bursts of 4 packets ('bursty' campaign).
"""
import random
from collections import defaultdict, deque

try:
    from src.v2v_network import V2VMessage
except Exception:                       # allow offline self-test without the package path
    V2VMessage = None


class JitterV2VNetwork:
    def __init__(self, communication_delay=0.1, packet_loss_prob=0.05, jitter=0.05, seed=None, burst=1.0):
        if communication_delay < 0 or jitter < 0 or not 0 <= packet_loss_prob <= 1:
            raise ValueError("bad channel parameters")
        self.communication_delay = communication_delay
        self.packet_loss_prob = packet_loss_prob
        self.jitter = jitter
        base = 0 if seed is None else int(seed)
        self._rl = random.Random(9_000_000 + base)      # loss stream
        self._rj = random.Random(8_000_000 + base)      # jitter stream
        self._inflight = defaultdict(deque)             # sender -> deque of (arrival_t, msg)
        self._held = {}                                 # sender -> newest delivered msg
        self._seq = defaultdict(int)
        self.packets_sent = 0; self.packets_delivered = 0; self.packets_dropped = 0
        self.packets_out_of_order = 0
        self.burst = max(1.0, float(burst))
        self._bad = defaultdict(bool)                   # Gilbert-Elliott state per sender (burst > 1)

    def broadcast(self, message, now):
        sid = message.sender_id
        seq = self._seq[sid]; self._seq[sid] = seq + 1
        Msg = V2VMessage if V2VMessage is not None else type(message)
        m = Msg(sender_id=sid, sequence_number=seq, sim_time=now, x=message.x,
                velocity=message.velocity, acceleration=message.acceleration)
        self.packets_sent += 1
        if self.burst > 1.0:
            p_bg = 1.0 / self.burst
            q = self.packet_loss_prob
            p_gb = min(1.0, q * p_bg / max(1e-9, 1.0 - q)) if q > 0 else 0.0
            u = self._rl.random()
            self._bad[sid] = (u >= p_bg) if self._bad[sid] else (u < p_gb)
            lost = self._bad[sid]
        else:
            lost = self._rl.random() < self.packet_loss_prob
        d = max(0.0, self.communication_delay + self._rj.uniform(-0.5 * self.jitter, 0.5 * self.jitter))
        if lost:
            self.packets_dropped += 1
            return
        self._inflight[sid].append((now + d, m))

    def receive(self, sender_id, now):
        q = self._inflight.get(sender_id)
        if q:
            keep = deque()
            for arr, m in q:
                if arr <= now:
                    h = self._held.get(sender_id)
                    if h is None or m.sim_time > h.sim_time:
                        self._held[sender_id] = m; self.packets_delivered += 1
                    else:
                        self.packets_out_of_order += 1          # arrived late, older than what we have
                else:
                    keep.append((arr, m))
            self._inflight[sender_id] = keep
        return self._held.get(sender_id)


if __name__ == "__main__":
    import statistics as st

    class _M:
        def __init__(self, sender_id, sequence_number, sim_time, x, velocity, acceleration):
            self.sender_id, self.sequence_number, self.sim_time = sender_id, sequence_number, sim_time
            self.x, self.velocity, self.acceleration = x, velocity, acceleration

    ok = True
    for J in (0.0, 0.10, 0.20):
        net = JitterV2VNetwork(0.10, 0.05, J, seed=1)
        if V2VMessage is None:
            import jitter_channel as jc; jc.V2VMessage = _M
        ages = []; step = 2e-3; t = 0.0
        for k in range(int(60 / step)):
            if k % 50 == 0:                                   # 10 Hz
                net.broadcast(_M(1, 0, t, 0.0, 0.0, 0.0), t)
            m = net.receive(1, t)
            if m is not None and t > 1.0:
                ages.append(t - m.sim_time)
            t += step
        print(f"jitter {J*1000:3.0f} ms: mean age {1000*st.mean(ages):6.1f} ms  max {1000*max(ages):6.1f} ms  "
              f"out-of-order {net.packets_out_of_order}  lost {net.packets_dropped}/{net.packets_sent}")
        ok &= net.packets_dropped > 0 and (J == 0.0 or max(ages) > 0.2)
        if J == 0.0: ok &= net.packets_out_of_order == 0
    net = JitterV2VNetwork(0.10, 0.0, 0.20, seed=3)
    print("SELF-TEST:", "PASS" if ok else "FAIL")
