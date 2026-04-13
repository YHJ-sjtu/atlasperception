import json
import os
import time
from pathlib import Path
from typing import Any, Dict, Optional


class DataManager:
    """Lightweight data/session manager shared by sensing nodes.

    - Creates root/<name>/<session_prefix_YYYYmmdd_HHMMSS>/
    - session.json records node, start_time
    - events.ndjson can log events (published msgs, saved files, errors)
    """

    def __init__(self, root: Path, name: str, session_prefix: str = "sess"):
        self.root = Path(root).expanduser().resolve()
        self.name = name
        ts = time.strftime("%Y%m%d_%H%M%S")
        self.session_dir = self.root / name / f"{session_prefix}_{ts}"
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self._events = self.session_dir / "events.ndjson"
        self._session_meta = self.session_dir / "session.json"
        self._write_session_meta()

    def _write_session_meta(self):
        meta = {
            "name": self.name,
            "start_time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "session_dir": str(self.session_dir),
        }
        self._session_meta.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    def child(self, name: str) -> Path:
        path = self.session_dir / name
        path.mkdir(parents=True, exist_ok=True)
        return path

    def new_file(self, stem: str, suffix: str) -> Path:
        ts = time.strftime("%Y%m%d_%H%M%S")
        return self.session_dir / f"{stem}_{ts}{suffix}"

    def env_with_output(self) -> Dict[str, str]:
        env = os.environ.copy()
        env["NIR_OUTPUT_DIR"] = str(self.session_dir)
        return env

    def log_event(self, event_type: str, payload: Optional[Dict[str, Any]] = None):
        entry = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "event": event_type,
            "data": payload or {},
        }
        with self._events.open("a", encoding="utf-8") as f:
            f.write(json.dumps(entry, ensure_ascii=False) + "\n")

    def latest(self, pattern: str) -> Optional[Path]:
        matches = list(self.session_dir.glob(pattern))
        if not matches:
            return None
        return max(matches, key=lambda p: p.stat().st_mtime)
