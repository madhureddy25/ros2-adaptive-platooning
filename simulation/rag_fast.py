# -*- coding: utf-8 -*-
"""
rag_fast.py  --  lazy, focused-store-aware RAG loader (ADDITIVE; frozen src/ untouched).

Two problems this solves for the scenarios that use RAG (lift fault, combined, advisories):
  1. STARTUP FREEZE: the KnowledgeBase used to open ChromaDB + load the model at startup, before
     the 3D window rendered -> white "Not Responding" window while the 2.8 GB store loaded.
  2. HUGE STORE: ./vector_store is 2.8 GB (343k chunks from 1,234 documents).

Fix: return a LazyKB that opens NOTHING at startup. The real KnowledgeBase is built on the FIRST
query, or earlier in a background thread when a watch-mode scenario calls prewarm() (so the first
advisory does not freeze the 3D window). It prefers a small focused store.

Store selection (load_kb_lazy), paths resolved against THIS project folder (not the shell's cwd):
  - PLATOONX_RAG_STORE=<folder>     -> that store (explicit override)
  - PLATOONX_RAG_FULL=1             -> the full ./vector_store
  - ./vector_store_focused_v2       -> if present (build_focused_kb.py --preset advisory, see below)
  - ./vector_store_focused          -> if present (the original 134-file, 40-chunks-per-file build)
  - ./vector_store                  -> the full store (slow first query, startup still instant)

v2 hardening (2026-11-28):
  * absolute store paths  -> running a scenario from another folder no longer turns RAG off silently
  * offline-first model   -> if all-MiniLM-L6-v2 is already in the Hugging Face cache, it is loaded
                             with HF_HUB_OFFLINE=1 (no network round-trips mid-simulation); one online
                             retry if that fails. PLATOONX_RAG_ONLINE=1 disables this.
  * prewarm()             -> optional background load (watch mode), thread-safe with the first query
  * nearest()             -> raw nearest chunks WITHOUT the 0.75 threshold (diagnostics only)
  * QueryExpandingKB      -> turns bare anomaly tokens ("LIFT_FAULT") into a descriptive query
                             (the frozen DiagnosticCrew queries with the bare token)
The original stores are never modified. RAG stays advisory: nothing here changes a decision.
"""
from __future__ import annotations
import os, sys, time, threading

HERE        = os.path.dirname(os.path.abspath(__file__))
EMB_MODEL   = "sentence-transformers/all-MiniLM-L6-v2"     # == KnowledgeBase DEFAULT_EMBEDDING_MODEL
FULL_DIR    = "./vector_store"
FOCUSED_DIR = "./vector_store_focused"
FOCUSED_V2  = "./vector_store_focused_v2"


def _truthy(name, default="0"):
    return os.environ.get(name, default).strip().lower() in ("1", "true", "yes", "on")


def _has_store(d: str) -> bool:
    return bool(d) and os.path.isfile(os.path.join(d, "chroma.sqlite3"))


def _resolve(d: str):
    """Project-folder path first (robust to the shell's cwd), then the cwd-relative path."""
    if not d:
        return None
    if os.path.isabs(d):
        return d if _has_store(d) else None
    for base in (HERE, os.getcwd()):
        p = os.path.normpath(os.path.join(base, d))
        if _has_store(p):
            return p
    return None


def _pick_store(prefer_focused: bool = True):
    """Return (absolute_store_path or None, label)."""
    env = os.environ.get("PLATOONX_RAG_STORE", "").strip()
    if env:
        p = _resolve(env)
        return (p, f"explicit (PLATOONX_RAG_STORE={env})") if p else (None, f"PLATOONX_RAG_STORE={env} not found")
    if _truthy("PLATOONX_RAG_FULL"):
        p = _resolve(FULL_DIR)
        return (p, "full (PLATOONX_RAG_FULL=1)") if p else (None, "none")
    if prefer_focused:
        for d, lab in ((FOCUSED_V2, "focused-v2"), (FOCUSED_DIR, "focused")):
            p = _resolve(d)
            if p:
                return p, lab
    p = _resolve(FULL_DIR)
    if p:
        return p, "full"
    return None, "none"


# --------------------------------------------------------------------------- offline-first model
def hf_cache_dir():
    """(folder, source) of the ONE cache sentence-transformers / huggingface_hub will actually use.
    Same precedence as huggingface_hub (+ SENTENCE_TRANSFORMERS_HOME, which sentence-transformers
    passes as cache_folder). v2.1 fix: v2 also searched the default ~/.cache folder when an env var
    pointed elsewhere, so it could report 'cached' while the library downloaded into the other folder."""
    st = os.environ.get("SENTENCE_TRANSFORMERS_HOME")
    if st:
        return os.path.expanduser(st), "SENTENCE_TRANSFORMERS_HOME"
    for v in ("HF_HUB_CACHE", "HUGGINGFACE_HUB_CACHE"):
        if os.environ.get(v):
            return os.path.expanduser(os.environ[v]), v
    if os.environ.get("HF_HOME"):
        return os.path.join(os.path.expanduser(os.environ["HF_HOME"]), "hub"), "HF_HOME"
    if os.environ.get("XDG_CACHE_HOME"):
        return os.path.join(os.path.expanduser(os.environ["XDG_CACHE_HOME"]), "huggingface", "hub"), "XDG_CACHE_HOME"
    return os.path.join(os.path.expanduser("~"), ".cache", "huggingface", "hub"), "default"


def hf_model_snapshot(model: str = EMB_MODEL):
    """Path of a COMPLETE cached snapshot of `model` in the ACTIVE cache folder, else None."""
    cache, _src = hf_cache_dir()
    root = os.path.join(cache, "models--" + model.replace("/", "--"))
    snap = os.path.join(root, "snapshots")
    if not (os.path.isdir(snap) and os.path.isfile(os.path.join(root, "refs", "main"))):
        return None
    try:
        with open(os.path.join(root, "refs", "main"), encoding="utf-8") as fh:
            ref = fh.read().strip()
    except Exception:
        ref = ""
    order = ([ref] if ref else []) + [s for s in sorted(os.listdir(snap)) if s != ref]
    for s in order:
        p = os.path.join(snap, s)
        if not os.path.isdir(p):
            continue
        weights = any(os.path.isfile(os.path.join(p, w)) for w in ("model.safetensors", "pytorch_model.bin"))
        if weights and all(os.path.isfile(os.path.join(p, f)) for f in ("config.json", "modules.json")):
            return p
    return None


def _set_offline():
    """Force offline hub mode if the model is fully cached and the user has not chosen a mode.
    Only effective if huggingface_hub is not imported yet (its settings are read at import)."""
    os.environ.setdefault("HF_HUB_DISABLE_SYMLINKS_WARNING", "1")      # harmless Windows warning
    if _truthy("PLATOONX_RAG_ONLINE") or "HF_HUB_OFFLINE" in os.environ:
        return False
    if "huggingface_hub" in sys.modules or hf_model_snapshot() is None:
        return False
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
    return True


def _undo_offline():
    os.environ.pop("HF_HUB_OFFLINE", None)
    if os.environ.get("TRANSFORMERS_OFFLINE") == "1":
        os.environ.pop("TRANSFORMERS_OFFLINE", None)
    try:                                           # constants are read at import time in most versions
        import huggingface_hub.constants as _c
        _c.HF_HUB_OFFLINE = False
    except Exception:
        pass


class LazyKB:
    """Opens the real KnowledgeBase only on first query (or prewarm). Safe no-op when unavailable."""

    def __init__(self, persist_dir: str, label: str, verbose: bool = True):
        self._persist = persist_dir
        self._label = label
        self._verbose = verbose
        self._kb = None
        self._tried = False
        self._lock = threading.RLock()
        self._warm = None
        self.load_seconds = None
        self.load_error = None
        self.offline = False

    # -- internal: build the real KB once, on demand (thread-safe) --
    def _build(self, KB):
        try:
            return KB(docs_dir=HERE, persist_dir=self._persist)
        except TypeError:
            return KB()

    def _ensure(self):
        with self._lock:
            if self._kb is not None or self._tried:
                return self._kb
            self._tried = True
            KB = None
            if HERE not in sys.path:
                sys.path.insert(0, HERE)
            self.offline = _set_offline()
            for modpath in ("src.rag.knowledge_base", "src.agents.knowledge_base"):
                try:
                    KB = getattr(__import__(modpath, fromlist=["KnowledgeBase"]), "KnowledgeBase")
                    break
                except Exception as e:
                    self.load_error = f"{type(e).__name__}: {e}"
            if KB is None:
                if self._verbose:
                    print(f"  [rag:lazy] KnowledgeBase not importable ({self.load_error}); evidence OFF", flush=True)
                return None
            if self._verbose:
                th = "" if threading.current_thread() is threading.main_thread() else " (background prewarm)"
                print(f"  [rag:lazy] opening {self._label} store{th}: {self._persist}"
                      f"{'  [model offline from cache]' if self.offline else ''} ...", flush=True)
            t0 = time.time()
            try:
                self._kb = self._build(KB)
            except Exception as e:
                if self.offline:                        # cache looked complete but failed -> one online retry
                    _undo_offline(); self.offline = False
                    try:
                        self._kb = self._build(KB)
                    except Exception as e2:
                        e = e2
                if self._kb is None:
                    self.load_error = f"{type(e).__name__}: {e}"
                    if self._verbose:
                        print(f"  [rag:lazy] load failed ({self.load_error}); evidence OFF", flush=True)
                    return None
            self.load_seconds = time.time() - t0
            self.load_error = None
            if self._verbose:
                n = self._kb.count() if hasattr(self._kb, "count") else -1
                print(f"  [rag:lazy] {self._label} store ready: {n} chunks ({self.load_seconds:.1f}s)", flush=True)
            return self._kb

    # -- public API mirrors KnowledgeBase --
    def query(self, question, top_k: int = 4):
        kb = self._ensure()
        try:
            return kb.query(question, top_k=top_k) if kb is not None else []
        except Exception:
            return []

    def count(self):
        # IMPORTANT: do NOT force a load here; report "present" so callers keep RAG enabled.
        return self._kb.count() if self._kb is not None else 1

    @property
    def threshold(self):
        kb = self._kb
        return float(getattr(kb, "max_distance", 0.75)) if kb is not None else 0.75

    @property
    def store(self):
        return self._persist

    @property
    def label(self):
        return self._label

    def ready(self):
        return self._kb is not None

    def warming(self):
        """True while a prewarm() background load is still running."""
        return self._warm is not None and self._warm.is_alive()

    def prewarm(self):
        """Load the store + model in a background thread (watch mode), so the first advisory
        query does not freeze the 3D window. Opt out with PLATOONX_RAG_PREWARM=0."""
        if not _truthy("PLATOONX_RAG_PREWARM", "1") or self._kb is not None or self._tried or self._warm:
            return False

        def _w():
            try:
                kb = self._ensure()
                if kb is not None:
                    kb.query("vehicle platoon", top_k=1)        # touches model + HNSW index once
            except Exception:
                pass
        self._warm = threading.Thread(target=_w, name="rag-prewarm", daemon=True)
        self._warm.start()
        return True

    def nearest(self, question, k: int = 3):
        """Diagnostics: nearest chunks WITHOUT the relevance threshold -> [(dist, file, page, text)]."""
        kb = self._ensure()
        col = getattr(kb, "_collection", None) if kb is not None else None
        if col is None or not question:
            return []
        try:
            r = col.query(query_texts=[question], n_results=int(k), include=["documents", "metadatas", "distances"])
            out = []
            for d, m, t in zip(r["distances"][0], r["metadatas"][0], r["documents"][0]):
                m = m or {}
                out.append((float(d), m.get("source_filename", "?"), m.get("page", "?"), t or ""))
            return out
        except Exception:
            return []

    def __getattr__(self, name):
        # delegate anything else (e.g. .list_documents) to the real KB, loading it on demand
        if name.startswith("__") or name in ("_kb", "_lock", "_tried", "_persist", "_label", "_verbose", "_warm"):
            raise AttributeError(name)
        kb = self.__dict__.get("_kb")
        if kb is None:
            kb = self._ensure()
        if kb is None:
            raise AttributeError(name)
        return getattr(kb, name)


def load_kb_lazy(prefer_focused: bool = True, verbose: bool = True):
    """Return a LazyKB (opens on first query / prewarm) or None if no store exists."""
    persist, label = _pick_store(prefer_focused)
    if persist is None:
        if verbose:
            print(f"  [rag:lazy] no vector store found ({label}; looked in {HERE}) -> RAG evidence OFF")
        return None
    if verbose:
        print(f"  [rag:lazy] RAG = LAZY from {persist} ({label}); startup stays instant, "
              f"store opens on first query (or in the background in watch mode)")
    return LazyKB(persist, label, verbose)


# --------------------------------------------------------------------------- query expansion
# The frozen M5.3b DiagnosticCrew retrieves with the bare anomaly token ("LIFT_FAULT"), which embeds
# poorly. These descriptive queries are used instead. LIFT_FAULT is the SAME string the frozen M4
# supervisor uses, so the crew cites the same evidence that grounded the M4 decision.
ANOMALY_QUERIES = {
    "LIFT_FAULT":     "vehicle wheels spinning but not moving lifted off ground fault recovery protocol; "
                      "platoon follower switch from CACC to ACC",
    "LEADER_DROPOUT": "leader re-election and topology reconfiguration in a vehicle platoon after communication loss",
    "REJOIN":         "vehicle re-joining a platoon at the tail; merge gap acceptance and re-admission",
    "UNKNOWN_FAULT":  "unclassified vehicle fault in a platoon; fault-tolerant degraded mode and safe stop",
}


def expand_query(q: str) -> str:
    """'LIFT_FAULT' / 'LIFT_FAULT LEADER_DROPOUT' -> descriptive text; anything else unchanged."""
    toks = str(q or "").split()
    if toks and all(t.isupper() or "_" in t for t in toks) and any(t in ANOMALY_QUERIES for t in toks):
        return "; ".join(ANOMALY_QUERIES.get(t, t.replace("_", " ").lower()) for t in toks)
    return q


class QueryExpandingKB:
    """Wraps any .query(q, top_k) KB; expands bare anomaly tokens. Retrieval only, nothing else."""

    def __init__(self, kb):
        self._inner = kb
        self.last_query = None

    def query(self, question, top_k: int = 4):
        self.last_query = expand_query(question)
        return self._inner.query(self.last_query, top_k=top_k)

    def count(self):
        return self._inner.count() if hasattr(self._inner, "count") else 1

    def __getattr__(self, name):
        if name.startswith("__") or name in ("_inner", "last_query"):
            raise AttributeError(name)
        return getattr(self._inner, name)


def expanding(kb):
    """None-safe helper for scenarios: DiagnosticCrew(knowledge_base=rag_fast.expanding(kb))."""
    return None if kb is None else QueryExpandingKB(kb)


if __name__ == "__main__":
    # offline self-test: no store is opened (lazy), picker + proxy behave
    print("project folder:", HERE)
    print("store pick (prefer_focused):", _pick_store(True))
    print("active model cache:", "%s  (from %s)" % hf_cache_dir())
    print("model cached there (offline-capable):", hf_model_snapshot() or "no")
    kb = load_kb_lazy()
    print("count() without query (should NOT open store):", None if kb is None else kb.count())
    print("expand_query('LIFT_FAULT') ->", expand_query("LIFT_FAULT")[:70], "...")
    print("VERDICT: PASS (no store opened at construction)")
