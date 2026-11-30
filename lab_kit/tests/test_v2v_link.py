#!/usr/bin/env python3
"""test_v2v_link.py - loopback test of the V2V link: R1 -> R2 -> R3 relay with the leader timestamp
preserved, out-of-order / duplicate / old-epoch rejection, and a deterministic disturbance injector.
    python tests/test_v2v_link.py
"""
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import platoonx_ctrl as P

ok = True
def check(name, cond):
    global ok; ok &= bool(cond); print(f"[{'PASS' if cond else 'FAIL'}] {name}")

r1 = P.V2VLink(0, 5101, downstream=[("127.0.0.1", 5102)])
r2 = P.V2VLink(1, 5102, downstream=[("127.0.0.1", 5103)], relay_ids={0})
r3 = P.V2VLink(2, 5103)
t0 = time.monotonic()
for k in range(1, 6):
    now = time.monotonic() - t0
    r1.send_state(P.V2VMessage(0, k, 100.0 + k, 1.0 * k, 0.2, 0.0))   # leader timestamp 100+k
    r2.send_state(P.V2VMessage(1, k, 200.0 + k, 0.5 * k, 0.2, 0.0))
    time.sleep(0.02)
    for l in (r1, r2, r3): l.poll(time.monotonic() - t0)
time.sleep(0.05)
for l in (r1, r2, r3): l.poll(time.monotonic() - t0)
check("R2 receives leader", r2.latest(0) is not None and r2.latest(0).sequence_number == 5)
check("R3 receives relayed leader with ORIGINAL timestamp", r3.latest(0) is not None and r3.latest(0).sim_time == 105.0)
check("R3 receives predecessor R2", r3.latest(1) is not None and r3.latest(1).sequence_number == 5)
# out-of-order / duplicate rejection
r1.send_state(P.V2VMessage(0, 3, 103.0, 3.0, 0.2, 0.0)); time.sleep(0.03); r2.poll(time.monotonic() - t0)
check("old sequence rejected", r2.latest(0).sequence_number == 5 and r2.stats["stale_or_dup"] >= 1)
# old epoch rejection
r2.epoch = 2
r1.send_state(P.V2VMessage(0, 9, 109.0, 9.0, 0.2, 0.0)); time.sleep(0.03); r2.poll(time.monotonic() - t0)
check("old-epoch packet rejected", r2.latest(0).sequence_number == 5 and r2.stats["old_epoch"] >= 1)
for l in (r1, r2, r3): l.close()

# deterministic injector (no sockets): same seed -> identical drop/delay decisions
def run_inj(seed):
    inj = P.DisturbanceInjector(seed=seed, delay=0.1, jitter=0.02, loss=0.1, burst_p_enter=0.02,
                                burst_p_exit=0.3, keep_every=2, blackouts=[(2.0, 1.0)])
    for k in range(60):
        inj.offer(P.V2VMessage(0, k, k * 0.1, 0, 0, 0), {}, k * 0.1, k * 0.1)
    return inj.log
a, b, c = run_inj(4), run_inj(4), run_inj(5)
check("injector deterministic for a seed", a == b and a != c)
drops = [e.get("drop") for e in a if "drop" in e]
check("injector produces rate / loss / blackout drops", {"rate", "blackout"} <= set(drops))
inj = P.DisturbanceInjector(seed=1, delay=0.1)
inj.offer(P.V2VMessage(0, 1, 0.0, 0, 0, 0), {}, 0.0, 0.0)
check("delay respected", inj.release(0.05) == [] and len(inj.release(0.11)) == 1)

# logger
import tempfile
d = tempfile.mkdtemp(); lg = P.RunLogger(os.path.join(d, "run1"), meta={"test": True})
lg.row(t=0.0, rover="R2", mode="CACC", a_des=0.1); lg.close()
check("logger writes csv + meta", os.path.exists(os.path.join(d, "run1.csv")) and os.path.exists(os.path.join(d, "run1_meta.json")))
print("\nV2V LINK:", "ALL PASS" if ok else "SOME FAIL"); sys.exit(0 if ok else 1)
