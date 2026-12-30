# -*- coding: utf-8 -*-
"""
rag_advisor.py  --  ADVISORY-ONLY RAG lookup for scenario decision points (ADDITIVE).

Lets every scenario ground its key decision in retrieved engineering evidence (M3 RAG), the same
way CHRONO-11 does for the lift fault. It is strictly ADVISORY: it retrieves and prints evidence
for context/explanation only and NEVER changes the deterministic decision. The deterministic
M4/M5/behaviour logic remains authoritative (safety invariant: applied = deterministic(proposed)).

Uses rag_fast (prefers the focused store, loads lazily). Fully defensive: if the knowledge base is
unavailable it prints 'evidence OFF' and the scenario continues unaffected. Each distinct event is
queried at most once (so a per-step loop does not re-query every tick).

v2 (2026-11-28):
  * advise(..., why="...")   prints WHY the advisory fired (the deterministic trigger)
  * 0 hits is now explained: the nearest chunk's cosine distance vs the 0.75 relevance threshold
  * prewarm()                loads the store + model in the background in watch mode, so the first
                             advisory does not freeze the 3D window (PLATOONX_RAG_PREWARM=0 to skip)
  * new query strings for the scenarios that had no advisory (6/7, 4B, 12A join, 12B join-mid,
    multi-strategy)
v2.1 (2026-11-28, after the first real --watch run):
  * watch mode runs the knowledge base in a HELPER PROCESS (rag_server.py). A background thread did
    not work: PyChrono holds Python's global interpreter lock while it steps/renders, so the thread
    hardly ran and the EMV evidence never arrived. The helper loads on another core; the advisory
    prints when the answer arrives; at the end of the run we wait (PLATOONX_RAG_WAIT s, default 120)
    for answers still pending. PLATOONX_RAG_SERVER=0 -> old in-process behaviour.
  * remote_kb(): the same helper as a drop-in .query() for the frozen M4 supervisor / DiagnosticCrew
    in 9A/11 --watch (blocking call, so M4 semantics are unchanged).
  * hybrid ranking: 40 candidates, chunks that mention the topic first (select_evidence)
Switches: PLATOONX_RAG_ADVISORY=0 turns all advisories off (also --no-advisory in EMV,
--no-rag in 9A/11, which skip the KB entirely).
"""
from __future__ import annotations
import os
import sys
import json
import time
import atexit
import threading
import subprocess

_HERE = os.path.dirname(os.path.abspath(__file__))

_kb = None
_tried = False
_fired = set()
last = {}          # event -> list of hits (for anything that wants to show them later)


def enabled() -> bool:
    return os.environ.get("PLATOONX_RAG_ADVISORY", "1").strip().lower() not in ("0", "false", "no", "off")


def _get_kb(verbose=True):
    global _kb, _tried
    if not _tried:
        _tried = True
        try:
            import rag_fast
            _kb = rag_fast.load_kb_lazy(prefer_focused=True, verbose=verbose)
        except Exception as e:
            print(f"  [M3 RAG advisory] knowledge base unavailable ({e}); evidence OFF")
            _kb = None
    return _kb


# ----------------------------------------------------------------------------- helper process
_srv = None


def _safe(text):
    """Console-safe text (a redirected Windows console may not encode ligatures like 'fi')."""
    enc = getattr(sys.stdout, "encoding", None) or "utf-8"
    try:
        return str(text).encode(enc, "replace").decode(enc, "replace")
    except Exception:
        return str(text).encode("ascii", "replace").decode("ascii")


class _Server:
    """Talks JSON lines to rag_server.py (separate process: no shared GIL, no torch in this process)."""

    def __init__(self):
        env = dict(os.environ)
        env.setdefault("PYTHONIOENCODING", "utf-8")
        env.setdefault("TQDM_DISABLE", "1")                 # no progress bars over the simulation log
        env.setdefault("HF_HUB_DISABLE_PROGRESS_BARS", "1")
        self.p = subprocess.Popen([sys.executable, "-u", os.path.join(_HERE, "rag_server.py")],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None, cwd=_HERE,
                                  env=env, text=True, encoding="utf-8", errors="replace", bufsize=1)
        self.status = None
        self.ready = threading.Event()
        self.lock = threading.Lock()
        self.pending = {}          # id -> ("print", event, top_k) | ("wait", Event, holder)
        self.nid = 0
        self.t0 = time.time()
        threading.Thread(target=self._reader, daemon=True, name="rag-helper-reader").start()

    def alive(self):
        return self.p.poll() is None

    def _reader(self):
        try:
            for line in self.p.stdout:
                try:
                    msg = json.loads(line)
                except Exception:
                    continue
                if msg.get("type") == "status":
                    self.status = msg
                    self.ready.set()
                    if msg.get("ok"):
                        print(f"  [M3 RAG] knowledge base ready in the helper process: {msg.get('label')} store, "
                              f"{msg.get('count')} chunks ({msg.get('load_s')} s){' [model offline]' if msg.get('offline') else ''}",
                              flush=True)
                    else:
                        print(f"  [M3 RAG] knowledge base unavailable ({msg.get('error')}); evidence OFF", flush=True)
                elif msg.get("type") == "result":
                    with self.lock:
                        job = self.pending.pop(msg.get("id"), None)
                    if job is None:
                        continue
                    if job[0] == "wait":
                        job[2]["msg"] = msg
                        job[1].set()
                    else:
                        st = self.status or {}
                        _report(job[1], job[2], msg.get("hits") or [], msg.get("near") or [],
                                st.get("threshold", 0.75), st.get("label") or "focused", msg.get("error"),
                                late=time.time() - job[3])
        except Exception:
            pass
        finally:
            self.ready.set()
            with self.lock:
                waits = [j for j in self.pending.values() if j[0] == "wait"]
            for j in waits:                                  # never leave a blocking caller hanging
                j[1].set()

    def _send(self, obj):
        self.p.stdin.write(json.dumps(obj) + "\n")
        self.p.stdin.flush()

    def ask(self, event, query, top_k):
        with self.lock:
            self.nid += 1
            rid = self.nid
            self.pending[rid] = ("print", event, top_k, time.time())
        try:
            self._send({"type": "query", "id": rid, "query": query, "k": max(top_k, POOL)})
        except Exception as e:
            with self.lock:
                self.pending.pop(rid, None)
            print(f"  [M3 RAG advisory] {event}: helper process not reachable ({e}); evidence OFF")

    def query_blocking(self, query, top_k, timeout):
        ev, holder = threading.Event(), {}
        with self.lock:
            self.nid += 1
            rid = self.nid
            self.pending[rid] = ("wait", ev, holder)
        try:
            self._send({"type": "query", "id": rid, "query": query, "k": int(top_k)})
        except Exception:
            with self.lock:
                self.pending.pop(rid, None)
            return []
        if not ev.wait(timeout):
            with self.lock:
                self.pending.pop(rid, None)
            print(f"  [M3 RAG] no answer from the helper within {timeout:.0f} s -> no evidence for this query")
            return []
        return (holder.get("msg") or {}).get("hits") or []

    def n_printing(self):
        with self.lock:
            return sum(1 for j in self.pending.values() if j[0] == "print")

    def close(self):
        try:
            self._send({"type": "quit"})
        except Exception:
            pass
        try:
            self.p.wait(timeout=10)
        except Exception:
            try:
                self.p.kill()
            except Exception:
                pass


def _at_exit():
    s = _srv
    if s is None:
        return
    try:
        n = s.n_printing()
        if n and s.alive():
            wait = float(os.environ.get("PLATOONX_RAG_WAIT", "120"))
            print(f"\n  [M3 RAG advisory] waiting up to {wait:.0f} s for {n} advisory answer(s) - the knowledge base "
                  f"is still loading in the helper process (Ctrl+C to skip) ...", flush=True)
            t_end = time.time() + wait
            while time.time() < t_end and s.n_printing() and s.alive():
                time.sleep(0.25)
            if s.n_printing():
                print("  [M3 RAG advisory] gave up waiting; run 'python rag_check.py' to see the evidence offline.")
    except KeyboardInterrupt:
        pass
    finally:
        s.close()


def _start_server():
    global _srv
    if _srv is not None:
        return _srv if _srv.alive() else None
    if os.environ.get("PLATOONX_RAG_SERVER", "1").strip().lower() in ("0", "false", "no", "off"):
        return None
    try:
        import rag_fast                                     # light import: only checks a store exists
        p, why = rag_fast._pick_store(True)
        if p is None:
            print(f"  [M3 RAG] no vector store found ({why}) -> evidence OFF")
            return None
        _srv = _Server()
        atexit.register(_at_exit)
        print(f"  [M3 RAG] loading the knowledge base ({why}) in a helper process - the simulation keeps "
              f"running; advisories print when it is ready", flush=True)
        return _srv
    except Exception as e:
        print(f"  [M3 RAG] helper process failed to start ({e}); using in-process loading")
        _srv = None
        return None


class RemoteKB:
    """Drop-in .query() backed by the helper process (for the frozen M4 supervisor / DiagnosticCrew in
    9A/11 --watch). Blocking, exactly like KnowledgeBase.query; returns [] if the helper fails."""

    def __init__(self, server, timeout=None):
        self._s = server
        self._timeout = float(timeout or os.environ.get("PLATOONX_RAG_TIMEOUT", "180"))

    def query(self, question, top_k=4):
        return self._s.query_blocking(question, top_k, self._timeout)

    def count(self):
        st = self._s.status or {}
        return int(st.get("count") or 1)


def remote_kb():
    """Helper-process KB for watch mode, or None (then keep the in-process LazyKB)."""
    s = _start_server()
    return RemoteKB(s) if s is not None else None


def prewarm():
    """Watch mode: start the knowledge base early - in a helper process (default) or, if that is
    unavailable / PLATOONX_RAG_SERVER=0, in a background thread of this process."""
    if not enabled():
        return False
    if _start_server() is not None:
        return True
    kb = _get_kb()
    try:
        return bool(kb is not None and hasattr(kb, "prewarm") and kb.prewarm())
    except Exception:
        return False


def advise(event: str, query: str, top_k: int = 3, once: bool = True, why: str = ""):
    """Advisory RAG lookup for a scenario decision. Prints the retrieved evidence and returns it.
       ADVISORY ONLY -- it never changes the decision. Returns [] if RAG is unavailable.
       Set PLATOONX_RAG_ADVISORY=0 to disable (e.g. for fast two-window watch_dual viewing)."""
    if not enabled():
        return []
    if once:
        if event in _fired:
            return []
        _fired.add(event)
    if why:
        print(f"  [M3 RAG advisory] {event}: trigger -> {why}")
    s = _srv
    if s is not None and s.alive():
        st = s.status
        if st is not None and not st.get("ok"):
            print(f"  [M3 RAG advisory] {event}: evidence OFF ({st.get('error')})")
            return []
        if st is None:
            print(f"  [M3 RAG advisory] {event}: knowledge base still loading in the helper process -> the "
                  f"evidence prints as soon as it is ready (simulation keeps running)")
        s.ask(event, query, top_k)
        return []
    kb = _get_kb()
    if kb is None:
        print(f"  [M3 RAG advisory] {event}: evidence OFF (no vector store found)")
        return []
    if _still_loading(kb):
        # watch mode: never freeze the 3-D window waiting for the model; print when it is ready
        print(f"  [M3 RAG advisory] {event}: knowledge base still loading in the background -> evidence "
              f"will be printed as soon as it is ready (simulation keeps running)")
        threading.Thread(target=_advise_now, args=(event, query, top_k, kb), daemon=True,
                         name=f"rag-advise-{event}").start()
        return []
    return _advise_now(event, query, top_k, kb)


def _still_loading(kb):
    try:
        return (not kb.ready()) and kb.warming()
    except Exception:
        return False


def _advise_now(event, query, top_k, kb):
    try:
        pool = kb.query(query, top_k=max(top_k, POOL)) or []
    except Exception as e:
        print(f"  [M3 RAG advisory] {event}: query failed ({e})")
        return []
    if not pool and hasattr(kb, "ready") and not kb.ready():
        err = getattr(kb, "load_error", None)
        print(f"  [M3 RAG advisory] {event}: evidence OFF (store/model failed to load{': ' + err if err else ''})")
        return []
    near = kb.nearest(query, 1) if (not pool and hasattr(kb, "nearest")) else []
    return _report(event, top_k, pool, near, getattr(kb, "threshold", 0.75), getattr(kb, "label", "current"))


def _report(event, top_k, pool, near, thr, label, error=None, late=None):
    """Print the advisory (shared by the in-process and helper-process paths). Returns the hits shown."""
    if error:
        print(f"  [M3 RAG advisory] {event}: evidence OFF ({error})")
        return []
    hits = select_evidence(event, pool, top_k)
    last[event] = hits
    tag = f"  [answer arrived {late:.0f} s after the trigger]" if late and late > 1.0 else ""
    if not hits:
        if near:
            d, f, p, _ = near[0]
            print(f"  [M3 RAG advisory] {event}: 0 chunks within the relevance threshold "
                  f"(cosine dist <= {thr:.2f}); closest = {float(d):.3f} ({_safe(f)}, page {p}) -> the "
                  f"{label} store holds no close evidence for this decision{tag}")
        else:
            print(f"  [M3 RAG advisory] {event}: retrieved 0 evidence chunk(s) (nothing within cosine dist {thr:.2f}){tag}")
        return []
    n_on = sum(1 for h in hits if on_topic(event, h.get("text")))
    print(f"  [M3 RAG advisory] {event}: retrieved {len(hits)} evidence chunk(s), {n_on} on-topic "
          f"(from the {len(pool)} closest)  (advisory only -- deterministic decision unchanged){tag}")
    for ev in hits[:top_k]:
        src = ev.get("source_filename", "?")
        pg = ev.get("page", "?")
        sc = ev.get("score")
        scs = f"{sc:.3f}" if isinstance(sc, (int, float)) else "?"
        snip = " ".join((ev.get("text") or "").split())[:90]
        print(_safe(f"       - {src} (page {pg}, dist {scs}): {snip}..."))
    if event in TOPIC_WORDS and n_on == 0:
        print(f"       (note: none of these chunks mentions {', '.join(TOPIC_WORDS[event][:3])} ... -> "
              f"background only, not evidence for this decision; add documents on this topic)")
    sys.stdout.flush()
    return hits


POOL = 40          # candidates fetched before on-topic re-ranking (one query; cheap)


def select_evidence(event, hits, top_k=3):
    """Hybrid ranking: chunks that mention the decision's topic first (each group keeps its distance
    order), then the rest. Keeps generic platoon text from crowding out topic evidence."""
    hits = [h for h in hits if isinstance(h, dict)]
    if event in TOPIC_WORDS:
        on = [h for h in hits if on_topic(event, h.get("text"))]
        hits = on + [h for h in hits if not on_topic(event, h.get("text"))]
    return hits[:top_k]


def reset():
    """Allow re-querying all events (e.g. for a fresh run in the same process)."""
    _fired.clear()
    last.clear()


# Convenience query strings per scenario decision (edit freely).
Q = {
    # -- original set (used by 9B, 9D, A, B, C, 12A/12B traffic, EMV) --
    "election":    "leader re-election and topology reconfiguration in a vehicle platoon after communication loss",
    "rejoin":      "vehicle re-joining a platoon at the tail; merge gap acceptance and re-admission",
    "degradation": "adaptive inter-vehicle spacing and time-gap policy under V2V communication degradation",
    "cascade":     "cascading failures and string stability in vehicle platoons under communication loss",
    "flapping":    "intermittent communication link flapping and platoon stability under churn",
    "join":        "platoon merge and gap-acceptance for a vehicle joining with adjacent-lane traffic",
    "emv":         "emergency vehicle such as an ambulance approaching from behind; vehicles ahead yield, "
                   "change lanes and clear a corridor so it can pass, then return to their lane",
    # -- added 2026-11-28 for scenarios that had no advisory --
    "lidar_fallback":   "V2V communication blackout in a CACC platoon; fallback to onboard radar or LiDAR "
                        "adaptive cruise control (ACC) with a larger time gap",
    "blackout":         "complete loss of V2V communication in a cooperative adaptive cruise control platoon; "
                        "degraded operation and safe spacing",
    "string_stability": "string stability of a vehicle platoon under a leader speed disturbance; "
                        "spacing error amplification along the platoon",
    "join_rear":        "vehicle joining a platoon at the tail; join request, admission check and handshake",
    "join_mid":         "vehicle joining in the middle of a platoon; gap opening by the follower and "
                        "lane-change insertion",
    # -- Phase 2 (curved / real roads, chrono_p2_road.py) --
    "curve":            "vehicle platoon driving through a tight curve; lateral path tracking, curve speed limit "
                        "from lateral acceleration and longitudinal spacing along the road",
    "lane_departure":   "lateral path-tracking error of an automated vehicle in a curve; lane keeping and "
                        "steering control of a vehicle platoon",
}

# words a chunk must contain to count as ON-TOPIC for that decision (lower-case substrings; heuristic)
TOPIC_WORDS = {
    "degradation":      ["delay", "packet loss", "latency", "age of information", "information age",
                         "communication degrad", "time gap", "time-gap", "headway"],
    "cascade":          ["cascad", "string stab", "propagat", "amplif"],
    "flapping":         ["intermittent", "packet loss", "link loss", "dropout", "drop-out", "connectivity",
                         "communication loss", "loss of communication", "unreliable"],
    "election":         ["leader"],
    "rejoin":           ["join", "merg", "re-entry", "reentry"],
    "join":             ["join", "merg", "lane change", "lane-change", "cut-in", "cut in"],
    "join_rear":        ["join", "merg"],
    "join_mid":         ["join", "merg", "insert", "lane change", "lane-change", "cut-in"],
    "string_stability": ["string stab", "string-stab"],
    "lidar_fallback":   ["radar", "lidar", "onboard sensor", "on-board sensor", "fallback", "degrad",
                         "acc mode", "switch to acc", "acc-cacc", "cacc to acc"],
    "blackout":         ["communication loss", "loss of communication", "packet loss", "degrad", "fallback",
                         "unreliable", "dropout", "disconnect"],
    "emv":              ["emergency vehicle", "ambulance", "siren", "emergency medical", "ems vehicle", "emv",
                         "emergency service", "first responder", "corridor clearance", "queue-jump",
                         "queue jump", "fire truck", "police car"],
    "LIFT_FAULT":       ["wheel", "lift", "slip", "spin", "traction", "acc-cacc", "cacc to acc", "switch to acc"],
    "LEADER_DROPOUT":   ["leader"],
    "strategy_baseline":  ["cacc", "cooperative adaptive", "time gap", "headway"],
    "strategy_dmpc":      ["model predictive", "mpc"],
    "strategy_consensus": ["consensus"],
    "strategy_event":     ["event-trigger", "event trigger", "event-based", "event based"],
    "strategy_ftc":       ["fault"],
    "strategy_marl":      ["reinforcement", "multi-agent", "marl"],
    "strategy_sscacc":    ["string stab", "string-stab", "feedforward", "feed-forward", "time gap", "headway"],
    "curve":              ["curv", "lateral", "steer", "path track", "path-track", "lane keep", "lane-keep",
                           "trajectory track", "pure pursuit", "stanley", "yaw"],
    "lane_departure":     ["lateral", "lane keep", "lane-keep", "lane departure", "path track", "path-track",
                           "steer", "trajectory track"],
}


def on_topic(event, text):
    """True if `text` contains a word the decision's topic needs (lexical heuristic)."""
    words = TOPIC_WORDS.get(event)
    t = (text or "").lower()
    return True if not words else any(w in t for w in words)


# multi-strategy comparison: one query per controller family (chrono_multistrategy.STRATEGIES)
Q_STRATEGY = {
    "baseline":  "cooperative adaptive cruise control (CACC) platoon with constant time-gap spacing under "
                 "communication delay and packet loss",
    "dmpc":      "distributed model predictive control (DMPC) for vehicle platoons under communication delay",
    "consensus": "consensus-based cooperative control of vehicle platoons with communication delays",
    "event":     "event-triggered communication and control for vehicle platoons to reduce V2V transmissions",
    "ftc":       "fault-tolerant control of a vehicle platoon with an actuator fault (loss of drive effectiveness)",
    "marl":      "multi-agent reinforcement learning for connected automated vehicle platoon control",
    "sscacc":    "string-stable cooperative adaptive cruise control with predecessor acceleration feed-forward, "
                 "time-gap filter and communication delay",
}


if __name__ == "__main__":
    # offline smoke: no store needed to import; query only runs if a store exists
    print("rag_advisor query strings:")
    for k, v in list(Q.items()) + [("strategy:" + a, b) for a, b in Q_STRATEGY.items()]:
        print(f"  {k:18s} -> {v}")
    print("\nfiring 'degradation' twice (second should be suppressed by once=True):")
    advise("degradation", Q["degradation"], why="self-test")
    advise("degradation", Q["degradation"])
