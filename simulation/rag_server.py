# -*- coding: utf-8 -*-
"""
rag_server.py  --  the M3 knowledge base in its OWN process, for --watch runs (ADDITIVE; src/ frozen).

Why: PyChrono keeps Python's global interpreter lock while it steps and renders, so a background
THREAD that imports torch / sentence-transformers and opens the store barely runs during a watch-mode
simulation (in the EMV run the evidence never arrived before the scenario ended). A separate process
loads in parallel on another CPU core, keeps torch out of the simulation process, and the 3-D window
never waits for it.

Started automatically by rag_advisor.prewarm() / rag_advisor.remote_kb(); not meant to be run by hand.
Protocol: one JSON object per line.
  parent -> server   {"type":"query","id":N,"query":"...","k":40}        |  {"type":"quit"}
  server -> parent   {"type":"status","ok":true,"label":...,"count":...,"load_s":...,"threshold":0.75,...}
                     {"type":"result","id":N,"hits":[{text,score,source_filename,relative_path,page,chunk_index}],
                      "near":[[dist,file,page,text]]}
Read-only use of the store (the same KnowledgeBase.query the scenarios use in-process).
"""
import os, sys, json, time

HERE = os.path.dirname(os.path.abspath(__file__))


def _num(v):
    try:
        return float(v)
    except Exception:
        return v


def _plain(h):
    return {"text": h.get("text"), "score": _num(h.get("score")),
            "source_filename": h.get("source_filename"), "relative_path": h.get("relative_path"),
            "page": h.get("page") if isinstance(h.get("page"), (int, float, str, type(None))) else str(h.get("page")),
            "chunk_index": h.get("chunk_index")}


def main():
    try:                                    # Ctrl+C in the console is for the simulation; this helper ends
        import signal                       # when the simulation closes its stdin
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    except Exception:
        pass
    proto = sys.stdout                      # protocol channel; everything else goes to the console (stderr)
    sys.stdout = sys.stderr
    if HERE not in sys.path:
        sys.path.insert(0, HERE)

    def send(obj):
        proto.write(json.dumps(obj) + "\n")
        proto.flush()

    t0 = time.time()
    kb = real = None
    err = None
    try:
        import rag_fast
        kb = rag_fast.load_kb_lazy(prefer_focused=True, verbose=False)
        real = kb._ensure() if kb is not None else None
        if kb is None:
            err = "no vector store found"
        elif real is None:
            err = kb.load_error or "store/model failed to load"
    except Exception as e:
        err = f"{type(e).__name__}: {e}"
    send({"type": "status", "ok": real is not None, "error": err,
          "label": getattr(kb, "label", None), "store": getattr(kb, "store", None),
          "count": (real.count() if real is not None and hasattr(real, "count") else 0),
          "load_s": round(time.time() - t0, 1), "offline": bool(getattr(kb, "offline", False)),
          "threshold": float(getattr(kb, "threshold", 0.75)) if kb is not None else 0.75})

    for line in sys.stdin:
        try:
            req = json.loads(line)
        except Exception:
            continue
        typ = req.get("type")
        if typ == "quit":
            break
        if typ != "query":
            continue
        q = req.get("query") or ""
        out = {"type": "result", "id": req.get("id"), "hits": [], "near": []}
        if real is not None:
            try:
                hits = kb.query(q, top_k=int(req.get("k", 40))) or []
                out["hits"] = [_plain(h) for h in hits if isinstance(h, dict)]
                if not out["hits"]:
                    out["near"] = [[_num(d), f, p, t] for d, f, p, t in kb.nearest(q, 1)]
            except Exception as e:
                out["error"] = f"{type(e).__name__}: {e}"
        else:
            out["error"] = err
        send(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
