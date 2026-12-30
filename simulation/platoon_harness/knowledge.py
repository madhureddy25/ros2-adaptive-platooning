"""Knowledge / memory layer — wraps the project's M3 RAG (ChromaDB KnowledgeBase).

Three tiers:
  - working context  : the current IncidentContext (held by the runtime, not here)
  - session state    : per-run event log (held by audit.py)
  - long-term memory : fault-signature playbooks retrieved from ChromaDB (here)

Memory updates are CONTROLLED: incidents are appended only through append_incident()
after a run, never by the model mid-loop. This is experience-informed reasoning,
not self-modifying adaptation.
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional

from .config import HarnessConfig, DEFAULT_CONFIG


class KnowledgeRetriever:
    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG, knowledge_base: Any = None):
        self._cfg = config
        self._kb = knowledge_base
        self._incidents: List[Dict[str, Any]] = []   # session fault history
        self._kb_ready = knowledge_base is not None

    # ---- long-term (ChromaDB) ----
    def _ensure_kb(self) -> None:
        if self._kb is not None:
            return
        # Prefer the project's fast loader (uses the prebuilt vector_store_focused),
        # exactly like rag_advisor.py. Fall back to a direct KnowledgeBase, then to None.
        try:
            import rag_fast  # type: ignore
            self._kb = rag_fast.load_kb_lazy(prefer_focused=True, verbose=False)
            self._kb_ready = self._kb is not None
            if self._kb_ready:
                return
        except Exception:
            pass
        try:
            from src.rag.knowledge_base import KnowledgeBase  # type: ignore
            self._kb = KnowledgeBase()
            self._kb_ready = True
        except Exception:
            self._kb = None
            self._kb_ready = False

    def retrieve_playbook(self, mode: str, fault_hint: str = "", ctx: Any = None) -> List[Dict[str, Any]]:
        """Return relevant recovery-knowledge chunks for the current mode/fault.
        retrieval='playbook' (item 5): the recovery-playbook entries whose signatures match the incident.
        retrieval='playbook_v2': the same entries in the v2 presentation (playbook.retrieve_v2, variant H4)."""
        if self._cfg.retrieval in ("playbook", "playbook_v2"):
            if ctx is None:
                return []
            from . import playbook as PB
            fn = PB.retrieve_v2 if self._cfg.retrieval == "playbook_v2" else PB.retrieve
            return fn(ctx, k=self._cfg.rag_top_k, config=self._cfg)
        self._ensure_kb()
        if not self._kb_ready:
            return []
        query = f"recovery procedure for {fault_hint or mode} communication condition in platooning"
        try:
            return self._kb.query(query, top_k=self._cfg.rag_top_k)  # type: ignore
        except Exception:
            return []

    # ---- session fault history ----
    def read_fault_history(self, k: Optional[int] = None) -> List[Dict[str, Any]]:
        k = k or self._cfg.fault_history_k
        return self._incidents[-k:]

    def append_incident(self, incident: Dict[str, Any]) -> None:
        """Controlled write path — called by the runtime AFTER a decision/outcome."""
        self._incidents.append(incident)

    @property
    def kb_available(self) -> bool:
        self._ensure_kb()
        return self._kb_ready
