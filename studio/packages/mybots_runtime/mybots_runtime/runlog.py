# Provenance: OR (mybots-vehicle-runtime) @ e9efba96dacd3c4855065a6f8cf630f05957a7b7 : runtime/runlog/runlog.py
#   (reuse with rewrite: events.jsonl / manifest.json / summary.json layout; manifest now carries pins, estimates_in_use
#   and the SHA-256 of every resolved layer)
"""Run logs: runs/<id>/{manifest.json, events.jsonl, summary.json}. Pure Python (no Isaac imports)."""
from __future__ import annotations

import datetime
import hashlib
import json
import os
import subprocess
from pathlib import Path
from typing import Optional

REPO_ROOT = Path(__file__).resolve().parents[3]


def repo_state(path: Path = REPO_ROOT) -> dict:
    """manifest.studio: the Studio's commit and whether its tree has local changes. Git folders: from git, as before.
    A package (tools/package/build_package.py; mybots_runtime.pins.is_package): the commit from the build's list
    studio/data/package_checksums.json ("studio": {"commit", "version"}; the version equals mybots_runtime.__version__,
    recorded as manifest.runtime_version, which the build checks) and dirty False, the same fields; git is never asked
    there, so a computer without git works and a package inside another git working tree does not record that tree
    (owner, message 2 item 15: "In the package, version and commit come from the list")."""
    from mybots_runtime.pins import is_package, read_package_list
    if is_package(path):
        doc, _problem = read_package_list(path)          # a missing or damaged list is refused by the pin check
        studio = (doc or {}).get("studio")
        return {"commit": studio.get("commit") if isinstance(studio, dict) else None, "dirty": False}
    g = lambda *a: subprocess.run(["git", "-C", str(path), *a], capture_output=True, text=True).stdout.strip()
    return {"commit": g("rev-parse", "HEAD") or None, "dirty": bool(g("status", "--porcelain"))}


class RunLog:
    def __init__(self, run_dir: Path):
        self.dir = Path(run_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self._events = open(self.dir / "events.jsonl", "w")
        self.manifest: dict = {}

    def write_manifest(self, **fields):
        self.manifest.update(fields)
        self.manifest.setdefault("created_utc", datetime.datetime.now(datetime.timezone.utc).isoformat())
        (self.dir / "manifest.json").write_text(json.dumps(self.manifest, indent=1, default=str) + "\n")

    def event(self, row: dict):
        # fixed key order + repr-stable floats -> byte-identical files for identical runs (determinism test)
        self._events.write(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n")
        if os.environ.get("MYBOTS_FLUSH_INDEX", "1") != "0":
            # v0.1.1: flushed per line (to the OS, no fsync) like the index and pose files: 8 KiB block buffering held
            # events back ~4.6 s at RTF 0.137 in the ROS 2 live test (bursts; rectify dropped ~70 % of frames)
            self._events.flush()

    def close(self, summary: Optional[dict] = None):
        self._events.close()
        if summary is not None:
            (self.dir / "summary.json").write_text(json.dumps(summary, indent=1, default=str) + "\n")

    def events_sha256(self) -> str:
        return hashlib.sha256((self.dir / "events.jsonl").read_bytes()).hexdigest()


def new_run_dir(root: Path, scenario: str) -> Path:
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S%f")
    return Path(root) / f"{stamp}_{scenario}"
