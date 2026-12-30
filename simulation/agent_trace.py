#!/usr/bin/env python3
"""
agent_trace.py  --  non-invasive tracing for the PLATOON-X agents.

Does two things, both WITHOUT modifying any frozen src/ file:

1) LangSmith / CrewAI cloud tracing (opt-in, key-driven).
   On import (which must happen BEFORE `from src.agents.crew import ...`), if a
   LangSmith/LangChain API key is present in the environment or .env, it turns on
   LANGCHAIN_TRACING_V2 / LANGSMITH_TRACING / CREWAI_TRACING_ENABLED so the frozen
   CrewAI/LangGraph agents get traced to your LangSmith project. It NEVER contains or
   prints the key -- you set LANGSMITH_API_KEY yourself (env var or .env).

2) Local audit trace (always on, no key, reproducible).
   start(name, outdir) wraps the agent entry points at runtime and records every
   meaningful agent decision to  <name>_agent_trace.jsonl  and a self-contained
   <name>_agent_trace.html . Wrapped calls:
       src.agents.supervisor.PlatoonSupervisor.run        (M4 fault supervisor)
       src.agents.topology.TopologySupervisor.evaluate    (M5 leader election)
       src.agents.crew.DiagnosticCrew.run                 (M5.3b advisory)
       topology_rejoin.RejoinSupervisor.evaluate          (rejoin extension)
   High-frequency NOMINAL calls are collapsed (logged once + on every state change);
   the advisory (rare) is always logged. Everything is wrapped in try/except so tracing
   can never break a simulation run.

Usage in a scenario script:
   import agent_trace                      # FIRST project import (before src.agents.crew)
   ...
   def main():
       ...
       agent_trace.start("CHRONO-11", outdir)
       ...run...
       agent_trace.finish()
"""
import os, sys, json, time, html

# ------------------------------------------------------------------ LangSmith / CrewAI
def _enable_cloud_tracing():
    try:
        try:
            from dotenv import load_dotenv; load_dotenv()      # pick up keys from .env
        except Exception:
            pass
        key = os.environ.get("LANGSMITH_API_KEY") or os.environ.get("LANGCHAIN_API_KEY")
        if key:
            os.environ.setdefault("LANGCHAIN_TRACING_V2", "true")
            os.environ.setdefault("LANGSMITH_TRACING", "true")
            os.environ.setdefault("LANGCHAIN_PROJECT", os.environ.get("LANGCHAIN_PROJECT", "platoon-x"))
            os.environ.setdefault("CREWAI_TRACING_ENABLED", "true")
            # mirror across the two env-var families LangChain/LangSmith accept
            os.environ.setdefault("LANGSMITH_API_KEY", key)
            os.environ.setdefault("LANGCHAIN_API_KEY", key)
            print(f"[agent_trace] LangSmith tracing ON  (project '{os.environ.get('LANGCHAIN_PROJECT')}')")
        else:
            print("[agent_trace] LangSmith key not found -> cloud tracing OFF (local trace still on). "
                  "Set LANGSMITH_API_KEY in your .env to enable it.")
    except Exception as e:
        print(f"[agent_trace] cloud-tracing setup skipped: {e}")

_enable_cloud_tracing()   # runs on import, before crewai/langchain are imported downstream

# ------------------------------------------------------------------ local audit trace
_STATE = {"name": None, "outdir": None, "fh": None, "events": [], "n": 0, "last_sig": {}, "installed": False}

def _summ(obj, _d=0):
    """JSON-safe, bounded summary of any agent input/output (dataclasses included)."""
    try:
        from dataclasses import is_dataclass, asdict
        if is_dataclass(obj) and not isinstance(obj, type):
            return {k: _summ(v, _d+1) for k, v in asdict(obj).items()}
    except Exception:
        pass
    if obj is None or isinstance(obj, (str, int, float, bool)):
        return obj
    if isinstance(obj, (list, tuple)):
        return [_summ(x, _d+1) for x in list(obj)[:25]]
    if isinstance(obj, dict):
        return {str(k): _summ(v, _d+1) for k, v in list(obj.items())[:40]}
    if _d < 2 and hasattr(obj, "__dict__"):
        try:
            return {k: _summ(v, _d+1) for k, v in vars(obj).items() if not k.startswith("_")}
        except Exception:
            pass
    return str(obj)[:600]

def _sig(out):
    """Signature used to collapse repeated NOMINAL calls into state-changes only."""
    try:
        s = out.get("status") if isinstance(out, dict) else None
        an = out.get("anomaly") if isinstance(out, dict) else None
        at = an.get("type") if isinstance(an, dict) else None
        acts = out.get("actions") or out.get("role_changes")
        nl = out.get("new_leader_id")
        return json.dumps([s, at, nl, _summ(acts)], sort_keys=True, default=str)
    except Exception:
        return str(time.time())   # never collapse if we cannot sign it

def _log(agent, method, inputs, output, always=False):
    st = _STATE
    if st["name"] is None:
        return
    try:
        label = f"{agent}.{method}"
        if not always:
            sig = _sig(output)
            if st["last_sig"].get(label) == sig:
                return                      # unchanged -> skip (collapses NOMINAL spam)
            st["last_sig"][label] = sig
        st["n"] += 1
        rec = {"i": st["n"], "wall": round(time.time(), 3), "agent": agent,
               "method": method, "inputs": inputs, "output": output}
        st["events"].append(rec)
        if st["fh"]:
            st["fh"].write(json.dumps(rec, default=str) + "\n"); st["fh"].flush()
    except Exception:
        pass

def _wrap(cls, method, agent, always=False):
    try:
        if cls is None or not hasattr(cls, method):
            return
        orig = getattr(cls, method)
        if getattr(orig, "_platoon_traced", False):
            return
        def wrapper(self, *a, **k):
            out = orig(self, *a, **k)
            _log(agent, method, {"args": _summ(a), "kwargs": _summ(k)}, _summ(out), always=always)
            return out
        wrapper._platoon_traced = True
        setattr(cls, method, wrapper)
    except Exception as e:
        print(f"[agent_trace] could not wrap {agent}.{method}: {e}")

def _install():
    if _STATE["installed"]:
        return
    # each import guarded: a scenario may not use every agent
    try:
        from src.agents.supervisor import PlatoonSupervisor
        _wrap(PlatoonSupervisor, "run", "M4_PlatoonSupervisor", always=False)
    except Exception: pass
    try:
        from src.agents.topology import TopologySupervisor
        _wrap(TopologySupervisor, "evaluate", "M5_TopologySupervisor", always=False)
    except Exception: pass
    try:
        from src.agents.crew import DiagnosticCrew
        _wrap(DiagnosticCrew, "run", "M5_3b_DiagnosticCrew", always=True)   # rare + always meaningful
    except Exception: pass
    try:
        from topology_rejoin import RejoinSupervisor
        _wrap(RejoinSupervisor, "evaluate", "RejoinSupervisor", always=False)
    except Exception: pass
    _STATE["installed"] = True

def start(name, outdir=None):
    """Begin a trace for a scenario. Call once, after imports, inside main()."""
    try:
        _STATE["name"] = name
        _STATE["outdir"] = outdir or os.getcwd()
        _STATE["events"] = []; _STATE["n"] = 0; _STATE["last_sig"] = {}
        path = os.path.join(_STATE["outdir"], f"{name}_agent_trace.jsonl")
        _STATE["fh"] = open(path, "w", encoding="utf-8")
        _install()
        cloud = "ON" if (os.environ.get("LANGCHAIN_TRACING_V2") == "true") else "OFF"
        print(f"[agent_trace] tracing '{name}' -> {os.path.basename(path)}  (LangSmith: {cloud})")
    except Exception as e:
        print(f"[agent_trace] start failed (continuing without trace): {e}")

def finish():
    """Close the trace and write a self-contained HTML summary."""
    st = _STATE
    if st["name"] is None:
        return
    try:
        if st["fh"]:
            st["fh"].close(); st["fh"] = None
        rows = []
        for e in st["events"]:
            out = json.dumps(e["output"], indent=1, default=str)
            inp = json.dumps(e["inputs"], indent=1, default=str)
            rows.append(
                "<tr><td>{i}</td><td>{ag}</td><td>{m}</td>"
                "<td><pre>{inp}</pre></td><td><pre>{out}</pre></td></tr>".format(
                    i=e["i"], ag=html.escape(e["agent"]), m=html.escape(e["method"]),
                    inp=html.escape(inp[:1500]), out=html.escape(out[:2500])))
        doc = (
            "<!doctype html><meta charset='utf-8'><title>{n} agent trace</title>"
            "<style>body{{font:13px system-ui;margin:24px;color:#1a2b4a}}"
            "h1{{font-size:20px}} table{{border-collapse:collapse;width:100%}}"
            "td,th{{border:1px solid #c8d2e0;padding:6px;vertical-align:top;text-align:left}}"
            "th{{background:#1a2b4a;color:#fff}} pre{{margin:0;white-space:pre-wrap;"
            "font:11px ui-monospace,Consolas,monospace;max-width:520px}}"
            "tr:nth-child(even){{background:#eef2f8}}</style>"
            "<h1>{n} — agent decision trace</h1>"
            "<p>{c} logged agent decisions (frozen M4/M5/M5.3b + rejoin). "
            "Nominal states collapsed to state-changes; advisory always logged. "
            "LangSmith cloud tracing: {ls}.</p>"
            "<table><tr><th>#</th><th>agent</th><th>method</th><th>inputs</th>"
            "<th>output</th></tr>{rows}</table>"
        ).format(n=html.escape(st["name"]), c=len(st["events"]),
                 ls=("ON" if os.environ.get("LANGCHAIN_TRACING_V2")=="true" else "OFF"),
                 rows="".join(rows))
        hp = os.path.join(st["outdir"], f"{st['name']}_agent_trace.html")
        with open(hp, "w", encoding="utf-8") as f:
            f.write(doc)
        print(f"[agent_trace] wrote {len(st['events'])} events -> "
              f"{st['name']}_agent_trace.jsonl + .html")
    except Exception as e:
        print(f"[agent_trace] finish failed: {e}")
    finally:
        st["name"] = None