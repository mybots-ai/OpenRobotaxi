"""Offline cache of the NVIDIA Isaac sensor assets (DESIGN.md §5.4; owner decision 2026-11-23). Pure.

Every NVIDIA sensor asset the Studio and the runtime use (camera and lidar profile USDs and their dependencies;
v0.2.0 has no radar and no ultrasonic: user decision 2026-12-22, so none of their assets is fetched) lives in the repository's workspace (git-ignored, never redistributed):
    <repo>/workspace/cache/isaac-assets/<isaac-version>/Isaac/Sensors/...
with `cache_manifest.json` = {asset path: {source_url, size, sha256, fetched_utc, profile}}. Isaac's asset root points
at that folder in every launch (config/kit_isolation.args), so launches use ONLY the cache and make no outbound
connection. tools/cache_sensor_assets.py fills it - the one, explicit download step.

`require(asset)` verifies a cached file against the manifest and raises MissingAsset with instructions otherwise:
a missing asset is a clear error, never a silent download. MYBOTS_ASSET_CACHE overrides the base folder.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
FILL = "/opt/IsaacSim/python.sh tools/cache_sensor_assets.py (the one, explicit download step)"


class MissingAsset(RuntimeError):
    pass


def cache_types() -> tuple:
    """Sensor types whose NVIDIA assets the download step may fetch: the usable types of this version (camera,
    lidar). Radar and ultrasonic are not in v0.2.0 (user decision 2026-12-22: not selectable by the command line, no
    sample data), so the step has no option for them and never fetches their assets. Reads the registry's STATE, not
    the internal switch: the internal Acoustic entry has no asset of this kind."""
    from mybots_runtime.rig import sensor_types
    return tuple(t for t in sensor_types.TYPES if sensor_types.state(t) == sensor_types.ON)


def cacheable_profiles(table: dict, type_: str = "all", only=None) -> list:
    """Profiles of a profile-table document (data/sensor_profiles/isaac-<ver>.json) that tools/cache_sensor_assets.py
    fetches: those of cache_types() only, narrowed by `type_` ("all" or one of cache_types()) and by the names in
    `only`. The radar entry the table file still holds is never returned. Pure."""
    types = cache_types()
    if type_ != "all" and type_ not in types:
        raise ValueError(f"--type {type_}: not a sensor type of this version (choices: all, {', '.join(types)})")
    rows = table["profiles"] if isinstance(table["profiles"], list) else list(table["profiles"].values())
    return [p for p in rows if p.get("type") in types and (type_ == "all" or p.get("type") == type_)
            and (not only or p["name"] in only)]


def main_checkout(repo: Path = REPO) -> Path:
    """The main checkout of this repository: `repo` itself, or - in a git worktree, where `.git` is a file
    "gitdir: <main>/.git/worktrees/<name>" - the main checkout that owns it."""
    g = repo / ".git"
    if g.is_file():
        line = g.read_text().strip()
        if line.startswith("gitdir:"):
            gd = Path(line.split(":", 1)[1].strip())
            if gd.parent.name == "worktrees" and gd.parent.parent.name == ".git":
                return gd.parent.parent.parent
    return repo


def default_cache_base(repo: Path = REPO) -> Path:
    """<repo>/workspace/cache/isaac-assets; from a git worktree without its own cache, the main checkout's (tooling fix
    2026-11-26: tests pass from any worktree). MYBOTS_ASSET_CACHE overrides both."""
    own = repo / "workspace" / "cache" / "isaac-assets"
    if own.is_dir():
        return own
    return main_checkout(repo) / "workspace" / "cache" / "isaac-assets"


def cache_root(isaac_version: str) -> Path:
    base = os.environ.get("MYBOTS_ASSET_CACHE") or str(default_cache_base())
    return Path(base) / isaac_version


def manifest(isaac_version: str) -> dict:
    p = cache_root(isaac_version) / "cache_manifest.json"
    try:
        return json.loads(p.read_text())
    except (OSError, ValueError):
        return {"assets": {}}


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def resolve(asset: str, isaac_version: str, remote_root=None) -> dict:
    """{'asset', 'path' (cached file or None), 'resolved': 'cache' | 'missing', 'sha256', 'problem'}. `remote_root` is
    ignored: there is no remote fallback (owner decision 2026-11-23)."""
    rel = asset.lstrip("/")
    m = manifest(isaac_version)["assets"].get("/" + rel)
    p = cache_root(isaac_version) / rel
    if m and p.is_file():
        h = sha256(p)
        if h == m["sha256"]:
            return dict(asset="/" + rel, path=str(p), resolved="cache", sha256=h, problem=None)
        problem = f"cached file hash {h[:12]} differs from the cache manifest {m['sha256'][:12]}"
    elif m:
        problem = "listed in the cache manifest but the file is missing"
    else:
        problem = "not in the offline sensor-asset cache"
    return dict(asset="/" + rel, path=None, resolved="missing", sha256=None, problem=problem)


def require(asset: str, isaac_version: str, what: str = "") -> dict:
    r = resolve(asset, isaac_version)
    if r["resolved"] != "cache":
        raise MissingAsset(f"{what + ': ' if what else ''}NVIDIA sensor asset {r['asset']} {r['problem']} "
                           f"({cache_root(isaac_version)}). Fill the cache first: {FILL}. Launches never download.")
    return r
