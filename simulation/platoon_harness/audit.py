"""Observability — one JSONL record per decision (the reproducibility trail)."""
from __future__ import annotations

import json
import os
from typing import Any, Dict, List

from .config import HarnessConfig, DEFAULT_CONFIG
from .schemas import AuditRecord


class AuditLogger:
    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG, run_id: str = "run"):
        self._cfg = config
        self._run_id = run_id
        self._records: List[AuditRecord] = []
        os.makedirs(config.audit_dir, exist_ok=True)
        self._path = os.path.join(config.audit_dir, config.audit_file)

    @property
    def path(self) -> str:
        return self._path

    def log(self, record: AuditRecord) -> None:
        self._records.append(record)
        with open(self._path, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(record.to_dict(), ensure_ascii=False) + "\n")

    @property
    def records(self) -> List[AuditRecord]:
        return list(self._records)

    def summary(self) -> Dict[str, Any]:
        n = len(self._records)
        applied = sum(1 for r in self._records if r.action_applied)
        rejected = sum(1 for r in self._records if not r.validator_result.get("ok", False))
        return {"decisions": n, "actions_applied": applied,
                "validator_rejections": rejected, "log": self._path}
