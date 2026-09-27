"""Service-owned upload index. Journal paths never come from HTTP requests."""
from __future__ import annotations
import json
from contextlib import contextmanager
import os
from pathlib import Path
import re
import sqlite3
import threading
import time

TERMINAL = {"complete", "no_artifacts"}
SCHEMA = "fastsim-result-upload/1"

class UploadRegistry:
    def __init__(self, path: Path, limit: int = 0):
        self.path = path
        self.limit = max(0, limit)
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        with self._db() as db:
            db.execute("CREATE TABLE IF NOT EXISTS uploads (id TEXT PRIMARY KEY, journal TEXT NOT NULL, generation INTEGER NOT NULL, created REAL NOT NULL, terminal TEXT)")
        os.chmod(path, 0o600)

    @contextmanager
    def _db(self):
        db = sqlite3.connect(self.path, timeout=5)
        try:
            with db:
                yield db
        finally:
            db.close()

    def register(self, directory: Path, generation: int):
        session = json.loads((directory / "session.json").read_text())
        identity = session["run_id"]
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", identity):
            raise ValueError("Invalid upload job identity")
        with self._db() as db:
            row = db.execute("SELECT journal,generation FROM uploads WHERE id=?", (identity,)).fetchone()
            if row is not None and row != (str(directory.resolve()), generation):
                raise ValueError("Upload job already belongs to another generation")
            db.execute("INSERT OR IGNORE INTO uploads VALUES (?,?,?,?,NULL)", (identity, str(directory.resolve()), generation, time.time()))

    def get(self, identity: str):
        # No path composition with identity. Lookup is scoped to this service index.
        with self._db() as db:
            row = db.execute("SELECT journal,generation,created,terminal FROM uploads WHERE id=?", (identity,)).fetchone()
        if row is None:
            raise KeyError(identity)
        directory, generation, created, terminal = row
        if terminal:
            return json.loads(terminal)
        directory = Path(directory)
        try:
            session = json.loads((directory / "session.json").read_text())
            if session["run_id"] != identity:
                raise ValueError("identity mismatch")
            try:
                status = json.loads((directory / "status.json").read_text())
            except FileNotFoundError:
                status = {"state": "pending"}
            state = status.get("state", "pending")
            if state not in {"pending", "watching", "retrying", "authorization_required", "complete", "no_artifacts"}:
                state = "failed"
            files = [{k: item[k] for k in ("path", "state", "sha256", "size", "transfer_seconds", "attempts") if k in item} for item in status.get("files", [])]
            result = dict(schema=SCHEMA, upload_job_id=identity, data_job_id=identity, run_id=identity,
                          simulation_run_id=session.get("simulation_run_id"), generation=generation,
                          closed=(directory / "closed").exists(), cleanup=status.get("cleanup", {"state": "pending" if session.get("cleanup_policy") == "after_commit" else "retained"}), state=state, result_library=session["library_id"], write_prefix=session["write_prefix"], files=files,
                          error=("upload_authorization_required" if state == "authorization_required" else "upload_retrying" if state == "retrying" else "upload_failed" if state == "failed" else None),
                          retryable=state in {"pending", "watching", "retrying"},
                          created_at=created, updated_at=status.get("updated_at", created),
                          finished_at=status.get("updated_at") if state in TERMINAL else None)
        except (OSError, ValueError, KeyError, TypeError):
            result = dict(schema=SCHEMA, upload_job_id=identity, data_job_id=identity, run_id=identity,
                          simulation_run_id=None, generation=generation, closed=True, state="failed", files=[],
                          error="upload_journal_unavailable", retryable=False, created_at=created,
                          updated_at=created, finished_at=None, result_library=None, write_prefix=None)
        if result["state"] in TERMINAL and result.get("cleanup", {}).get("state") not in {"pending", "retrying"}:
            with self._db() as db:
                db.execute("UPDATE uploads SET terminal=? WHERE id=?", (json.dumps(result), identity))
        return result

    def backlog(self):
        with self._db() as db:
            ids = [r[0] for r in db.execute("SELECT id FROM uploads WHERE terminal IS NULL")]
        pending = [self.get(i) for i in ids]
        active = [v for v in pending if not v.get("closed", True) and v["state"] not in TERMINAL]
        pending = [v for v in pending if v.get("closed", True) and (v["state"] not in TERMINAL or v.get("cleanup", {}).get("state") in {"pending", "retrying"})]
        return {"limit": self.limit, "pending_count": len(pending), "active_count": len(active), "cleanup_pending_count": sum(v["state"] in TERMINAL for v in pending), "available": self.limit == 0 or len(pending) < self.limit,
                "jobs": [{k: v[k] for k in ("upload_job_id", "simulation_run_id", "generation", "state", "error")} for v in pending]}

    def recover(self):
        # Only this service's nonterminal rows, never enumerate the shared cache.
        from fastsim_assets_client.outputs import _spawn_worker
        with self._db() as db:
            rows = list(db.execute("SELECT id,journal FROM uploads WHERE terminal IS NULL"))
        for identity, directory in rows:
            document = self.get(identity)
            if document["state"] in TERMINAL and document.get("cleanup", {}).get("state") not in {"pending", "retrying"}:
                continue
            try:
                _spawn_worker(Path(directory))
            except Exception:
                # Journal remains visible; credentials never enter public diagnostics.
                pass

    def start_recovery(self):
        threading.Thread(target=self.recover, name="result-upload-recovery", daemon=True).start()

    def capability(self):
        return {"schema": SCHEMA, "detached": True, "durable": True, "capacity": self.limit,
                "status_url": "/api/v1/result-uploads/{job_id}"}
