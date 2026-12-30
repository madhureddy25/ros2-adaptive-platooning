"""
Local Vector RAG Knowledge Base for engineering documents.

Dependencies (install once):
    pip install chromadb sentence-transformers pypdf python-docx

Note: First setup downloads the embedding model once (needs internet);
all subsequent operations run fully offline.

Provides a persistent, offline knowledge base using ChromaDB and
sentence-transformers. Only .pdf, .txt, .md, .docx files are ingested.
This module ONLY retrieves evidence; it never generates or summarizes answers.
"""
from __future__ import annotations

import os
import logging
logging.getLogger("pypdf").setLevel(logging.ERROR)  # silence noisy PDF warnings

import hashlib
import re
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

try:
    import chromadb
    from chromadb.config import Settings
    from chromadb.utils import embedding_functions
except ImportError:
    chromadb = None  # type: ignore

try:
    from sentence_transformers import SentenceTransformer
except ImportError:
    SentenceTransformer = None  # type: ignore

try:
    import pypdf
except ImportError:
    pypdf = None  # type: ignore

try:
    import docx
except ImportError:
    docx = None  # type: ignore


# Default constants (configurable via constructor)
DEFAULT_DOCS_DIR = os.environ.get("PLATOONX_RAG_DOCS", "./rag_docs")
DEFAULT_PERSIST_DIR = "./vector_store"
DEFAULT_EMBEDDING_MODEL = "sentence-transformers/all-MiniLM-L6-v2"
DEFAULT_COLLECTION_NAME = "platoon_knowledge"
DEFAULT_CHUNK_SIZE = 800
DEFAULT_CHUNK_OVERLAP = 150
DEFAULT_MAX_DISTANCE = 0.75  # cosine distance threshold (lower = more similar)
SUPPORTED_EXTENSIONS = {".pdf", ".txt", ".md", ".docx"}

# Batch sizes to stay under ChromaDB/SQLite limits
_GET_BATCH = 200      # max ids per collection.get(ids=...) call
_META_PAGE = 1000     # page size for reading metadata on startup
_ADD_BATCH = 5000     # max ids per collection.add() call (Chroma caps ~5461)


class KnowledgeBase:
    """Local vector knowledge base for retrieving engineering document chunks.

    Public API: ingest(), query(), count(), list_documents(), stats().
    ChromaDB internals are private and must not be accessed by other modules.
    """

    def __init__(
        self,
        docs_dir=DEFAULT_DOCS_DIR,
        persist_dir=DEFAULT_PERSIST_DIR,
        embedding_model=DEFAULT_EMBEDDING_MODEL,
        collection_name=DEFAULT_COLLECTION_NAME,
        chunk_size=DEFAULT_CHUNK_SIZE,
        chunk_overlap=DEFAULT_CHUNK_OVERLAP,
        max_distance=DEFAULT_MAX_DISTANCE,
        include_folders=None,   # None = whole corpus; or e.g. ["standards", "papers_phd"]
    ) -> None:
        if chromadb is None:
            raise ImportError("chromadb is required. Install with: pip install chromadb")
        if SentenceTransformer is None:
            raise ImportError(
                "sentence-transformers is required. "
                "Install with: pip install sentence-transformers"
            )

        self.docs_dir = Path(docs_dir).resolve()
        self.persist_dir = Path(persist_dir).resolve()
        self.embedding_model_name = embedding_model
        self.collection_name = collection_name
        self.chunk_size = int(chunk_size)
        self.chunk_overlap = int(chunk_overlap)
        self.max_distance = float(max_distance)
        # Optional subset of top-level folders to ingest (None = everything)
        self.include_folders = (
            None if include_folders is None else [str(f).strip() for f in include_folders]
        )

        if not self.docs_dir.exists():
            raise FileNotFoundError(f"Docs directory not found: {self.docs_dir}")

        self.persist_dir.mkdir(parents=True, exist_ok=True)

        # ---- Private ChromaDB internals (not part of the public API) ----
        self._chroma_client = chromadb.PersistentClient(
            path=str(self.persist_dir),
            settings=Settings(anonymized_telemetry=False),
        )
        self._embedding_function = embedding_functions.SentenceTransformerEmbeddingFunction(
            model_name=self.embedding_model_name
        )
        self._collection = self._chroma_client.get_or_create_collection(
            name=self.collection_name,
            embedding_function=self._embedding_function,
            metadata={"hnsw:space": "cosine"},  # cosine similarity
        )

        # Per-document hashes / mtimes for incremental updates (loaded from store)
        self._doc_hashes: Dict[str, str] = {}
        self._doc_mtimes: Dict[str, float] = {}
        self._load_document_metadata()

    # ------------------------------------------------------------------ #
    # Public API
    # ------------------------------------------------------------------ #
    def ingest(self, force_rebuild: bool = False) -> int:
        """Ingest/update documents; returns number of chunks newly indexed.

        Lifecycle per run:
          NEW       -> index
          CHANGED   -> delete old chunks + re-index (SHA-256 authoritative)
          UNCHANGED -> skip
          DELETED   -> remove stale chunks (scoped to the folders being ingested)
        """
        if force_rebuild:
            try:
                self._chroma_client.delete_collection(self.collection_name)
            except Exception:
                pass
            self._collection = self._chroma_client.get_or_create_collection(
                name=self.collection_name,
                embedding_function=self._embedding_function,
                metadata={"hnsw:space": "cosine"},
            )
            self._doc_hashes.clear()
            self._doc_mtimes.clear()

        files = self._discover_files()
        current_rel_paths = {str(p.relative_to(self.docs_dir)) for p in files}

        # DELETED: remove chunks for documents that no longer exist on disk.
        # Scope the check to only the folders being ingested this run, so a subset
        # ingest (include_folders=[...]) never wipes documents from other folders.
        scope = set(self._doc_hashes)
        if self.include_folders is not None:
            def _top(rel: str) -> str:
                parts = Path(rel).parts
                return parts[0] if len(parts) > 1 else ""
            scope = {r for r in scope if _top(r) in self.include_folders}
        stale_paths = scope - current_rel_paths
        for rel_path in stale_paths:
            self._delete_document_chunks(rel_path)
            self._doc_hashes.pop(rel_path, None)
            self._doc_mtimes.pop(rel_path, None)
        if stale_paths:
            print(f"  Removed {len(stale_paths)} deleted document(s) from the store.")

        if not files:
            print(f"Warning: No supported documents found in {self.docs_dir}")
            return 0

        total_new_chunks = 0
        n = len(files)
        for idx, file_path in enumerate(files, 1):  # already sorted by _discover_files
            rel_path = str(file_path.relative_to(self.docs_dir))
            file_hash = self._file_hash(file_path)
            mtime = file_path.stat().st_mtime

            # SHA-256 is authoritative: skip only if content hash unchanged
            if rel_path in self._doc_hashes and self._doc_hashes[rel_path] == file_hash:
                pass
            else:
                # Changed or new: remove old chunks, then (re)index this document
                if rel_path in self._doc_hashes:
                    self._delete_document_chunks(rel_path)
                total_new_chunks += self._ingest_document(
                    file_path, rel_path, file_hash, mtime
                )
                self._doc_hashes[rel_path] = file_hash
                self._doc_mtimes[rel_path] = mtime

            if idx % 10 == 0 or idx == n:
                print(f"  [{idx}/{n}] chunks so far: {total_new_chunks}")

        return total_new_chunks

    def query(self, question: str, top_k: int = 4) -> List[Dict[str, Any]]:
        """Retrieve relevant chunks. Retrieval only; never generates an answer."""
        if not question or not question.strip():
            return []
        if top_k <= 0:
            return []

        try:
            results = self._collection.query(
                query_texts=[question.strip()],
                n_results=top_k,
                include=["documents", "metadatas", "distances"],
            )
        except Exception as e:
            print(f"Query error: {e}")
            return []

        ids = results.get("ids") or [[]]
        if not ids or not ids[0]:
            return []

        hits: List[Dict[str, Any]] = []
        for i in range(len(ids[0])):
            distance = results["distances"][0][i]
            if distance > self.max_distance:
                continue  # below relevance threshold
            metadata = results["metadatas"][0][i] or {}
            page = metadata.get("page", "")
            if page == "" or page is None:
                page = None
            else:
                try:
                    page = int(page)
                except (ValueError, TypeError):
                    pass  # keep as-is (e.g. a range like "1-3")
            hits.append(
                {
                    "text": results["documents"][0][i],
                    "score": distance,  # cosine distance (lower = more similar)
                    "source_filename": metadata.get("source_filename", ""),
                    "relative_path": metadata.get("relative_path", ""),
                    "page": page,
                    "chunk_index": metadata.get("chunk_index", 0),
                }
            )
        return hits

    def count(self) -> int:
        try:
            return self._collection.count()
        except Exception:
            return 0

    def list_documents(self) -> List[str]:
        return sorted(self._doc_hashes.keys())

    def stats(self) -> Dict[str, Any]:
        return {
            "documents": len(self._doc_hashes),
            "chunks": self.count(),
            "collection": self.collection_name,
            "embedding_model": self.embedding_model_name,
        }

    # ------------------------------------------------------------------ #
    # Private helpers
    # ------------------------------------------------------------------ #
    def _discover_files(self) -> List[Path]:
        """Recursively discover ONLY supported files (case-insensitive), sorted.

        If include_folders is set, only files whose top-level folder (relative to
        docs_dir) is in that list are returned. Root-level files are included only
        when include_folders is None.
        """
        found: List[Path] = []
        for p in self.docs_dir.rglob("*"):
            if not (p.is_file() and p.suffix.lower() in SUPPORTED_EXTENSIONS):
                continue
            if self.include_folders is not None:
                parts = p.relative_to(self.docs_dir).parts
                top = parts[0] if len(parts) > 1 else ""  # "" = root-level file
                if top not in self.include_folders:
                    continue
            found.append(p)
        return sorted(
            set(found), key=lambda p: str(p.relative_to(self.docs_dir)).lower()
        )

    def _normalize_whitespace(self, text: str) -> str:
        if not text:
            return ""
        text = re.sub(r"\s+", " ", text, flags=re.UNICODE)
        return text.strip()

    def _file_hash(self, file_path: Path) -> str:
        h = hashlib.sha256()
        with open(file_path, "rb") as f:
            for chunk in iter(lambda: f.read(4096), b""):
                h.update(chunk)
        return h.hexdigest()

    def _read_pdf(self, file_path: Path) -> List[Tuple[str, int]]:
        """Return list of (normalized_text, page_number) preserving page provenance."""
        if pypdf is None:
            print(f"Warning: pypdf not installed, skipping PDF {file_path}")
            return []
        pages: List[Tuple[str, int]] = []
        try:
            with open(file_path, "rb") as f:
                reader = pypdf.PdfReader(f)
                for i, page in enumerate(reader.pages, start=1):
                    text = self._normalize_whitespace(page.extract_text() or "")
                    if text:
                        pages.append((text, i))
        except Exception as e:
            print(f"Error reading PDF {file_path}: {e}")
        return pages

    def _read_docx(self, file_path: Path) -> str:
        if docx is None:
            print(f"Warning: python-docx not installed, skipping DOCX {file_path}")
            return ""
        try:
            document = docx.Document(str(file_path))
            return self._normalize_whitespace(
                "\n".join(p.text for p in document.paragraphs)
            )
        except Exception as e:
            print(f"Error reading DOCX {file_path}: {e}")
            return ""

    def _read_text(self, file_path: Path) -> str:
        try:
            with open(file_path, "r", encoding="utf-8", errors="replace") as f:
                return self._normalize_whitespace(f.read())
        except Exception as e:
            print(f"Error reading text file {file_path}: {e}")
            return ""

    def _chunk_text(self, text: str) -> List[str]:
        if not text:
            return []
        chunks: List[str] = []
        step = max(1, self.chunk_size - self.chunk_overlap)
        start = 0
        while start < len(text):
            chunk = text[start:start + self.chunk_size].strip()
            if chunk:
                chunks.append(chunk)
            start += step
        return chunks

    def _ingest_document(
        self, file_path: Path, rel_path: str, file_hash: str, mtime: float
    ) -> int:
        ext = file_path.suffix.lower()
        all_chunks: List[Tuple[str, Optional[int]]] = []  # (text, page)

        if ext == ".pdf":
            for text, page_num in self._read_pdf(file_path):
                for chunk in self._chunk_text(text):
                    all_chunks.append((chunk, page_num))
        elif ext == ".docx":
            for chunk in self._chunk_text(self._read_docx(file_path)):
                all_chunks.append((chunk, None))
        elif ext in {".txt", ".md"}:
            for chunk in self._chunk_text(self._read_text(file_path)):
                all_chunks.append((chunk, None))
        else:
            return 0

        if not all_chunks:
            return 0

        try:
            folder = str(file_path.parent.relative_to(self.docs_dir))
        except ValueError:
            folder = ""
        last_modified_iso = datetime.fromtimestamp(mtime).isoformat()
        ingest_iso = datetime.now().isoformat()

        ids: List[str] = []
        documents: List[str] = []
        metadatas: List[Dict[str, Any]] = []
        for i, (chunk, page) in enumerate(all_chunks):
            ids.append(f"{rel_path}::{i}")
            documents.append(chunk)
            metadatas.append(
                {
                    "source_filename": file_path.name,
                    "relative_path": rel_path,
                    "absolute_path": str(file_path.resolve()),
                    "folder": folder,
                    "file_type": ext[1:],
                    "document_title": file_path.stem,
                    "chunk_index": i,
                    "page": "" if page is None else str(page),
                    "ingestion_timestamp": ingest_iso,
                    "document_hash": file_hash,
                    "last_modified": last_modified_iso,
                }
            )

        # Duplicate-ID handling: add only ids not already present.
        # Batched to stay under ChromaDB/SQLite's variable limit on big documents.
        existing: set = set()
        for b in range(0, len(ids), _GET_BATCH):
            try:
                existing.update(self._collection.get(ids=ids[b:b + _GET_BATCH]).get("ids", []))
            except Exception:
                pass
        keep = [
            (cid, doc, meta)
            for cid, doc, meta in zip(ids, documents, metadatas)
            if cid not in existing
        ]
        if not keep:
            return 0

        add_ids = [k[0] for k in keep]
        add_docs = [k[1] for k in keep]
        add_metas = [k[2] for k in keep]

        # Insert in batches below Chroma's max add size (large docs can exceed it).
        added = 0
        try:
            for start in range(0, len(add_ids), _ADD_BATCH):
                end = start + _ADD_BATCH
                self._collection.add(
                    ids=add_ids[start:end],
                    documents=add_docs[start:end],
                    metadatas=add_metas[start:end],
                )
                added += len(add_ids[start:end])
        except Exception as e:
            print(f"Error adding chunks to ChromaDB for {rel_path}: {e}")
        return added

    def _delete_document_chunks(self, rel_path: str) -> None:
        try:
            self._collection.delete(where={"relative_path": rel_path})
        except Exception as e:
            print(f"Error deleting chunks for {rel_path}: {e}")

    def _load_document_metadata(self) -> None:
        """Rebuild per-document hash/mtime cache from existing chunk metadata.

        Paged with limit/offset so we never exceed ChromaDB/SQLite variable limits
        on large corpora.
        """
        offset = 0
        while True:
            try:
                results = self._collection.get(
                    include=["metadatas"], limit=_META_PAGE, offset=offset
                )
            except Exception as e:
                print(f"Warning: Could not load document metadata: {e}")
                return
            metadatas = results.get("metadatas") or []
            if not metadatas:
                break
            for meta in metadatas:
                if not meta:
                    continue
                rel_path = meta.get("relative_path")
                if not rel_path:
                    continue
                self._doc_hashes[rel_path] = meta.get("document_hash", "")
                last_mod = meta.get("last_modified", "")
                try:
                    self._doc_mtimes[rel_path] = datetime.fromisoformat(last_mod).timestamp()
                except (ValueError, TypeError):
                    self._doc_mtimes[rel_path] = 0.0
            if len(metadatas) < _META_PAGE:
                break
            offset += _META_PAGE


if __name__ == "__main__":
    print("=== Knowledge Base Self-Test ===")
    print("Install first:  pip install chromadb sentence-transformers pypdf python-docx\n")
    try:
        kb = KnowledgeBase()
        print("KnowledgeBase initialized:")
        print(f"  Docs dir   : {kb.docs_dir}")
        print(f"  Persist dir: {kb.persist_dir}")
        print(f"  Collection : {kb.collection_name}\n")

        all_files = [p for p in kb.docs_dir.rglob("*") if p.is_file()]
        supported_files = kb._discover_files()
        total_files = len(all_files)
        supported_count = len(supported_files)
        print("File discovery:")
        print(f"  Total files under docs dir : {total_files}")
        print(f"  Supported files            : {supported_count}")
        print(f"  Skipped (unsupported)      : {total_files - supported_count}\n")

        if supported_count == 0:
            print("No supported documents found. Add .pdf/.txt/.md/.docx files and re-run.")
        else:
            print("First ingest...")
            added = kb.ingest(force_rebuild=False)
            print(f"  New chunks added: {added}")
            print(f"  Total chunks    : {kb.count()}")
            print(f"  Documents       : {len(kb.list_documents())}\n")

            print("Stats:")
            for k, v in kb.stats().items():
                print(f"  {k}: {v}")
            print()

            test_queries = [
                "wheels spinning but vehicle not moving (lift fault)",
                "encoder fault detection",
                "CACC string stability",
                "platoon leader failure recovery",
                "V2V communication packet loss handling",
                "AMR emergency stop / recovery protocol",
            ]
            for question in test_queries:
                print(f'Query: "{question}"')
                results = kb.query(question, top_k=2)
                if not results:
                    print("  No results above relevance threshold.")
                for j, hit in enumerate(results, start=1):
                    snippet = hit["text"][:100].replace("\n", " ")
                    page_info = f"page {hit['page']}" if hit["page"] is not None else "no-page"
                    print(
                        f"  {j}. {hit['source_filename']} ({page_info}, "
                        f"chunk {hit['chunk_index']}) dist={hit['score']:.4f}: {snippet}..."
                    )
                print()

            print("Query safety checks:")
            print(f'  query("")            -> {kb.query("")}  (expected [])')
            print(f'  query("x", top_k=0)  -> {kb.query("x", top_k=0)}  (expected [])\n')

            print("Second ingest (idempotency / incremental check)...")
            added2 = kb.ingest(force_rebuild=False)
            print(f"  New chunks added: {added2} (expected 0)")
            print("  Incremental change detection uses SHA-256 (authoritative) + mtime;")
            print("  unchanged documents are not re-embedded.")
    except Exception as e:
        print(f"Self-test failed: {e}")
        import traceback
        traceback.print_exc()