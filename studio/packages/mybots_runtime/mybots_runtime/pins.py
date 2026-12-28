"""Pinned inputs: resolve the campus/vehicle release checkouts from data/compatibility.json and check them.

Required checks (every run, every Studio start): the loaded folder is exactly the pinned tag + commit, has no local
changes, and every resolved USD layer/asset lies inside a pinned checkout (or an explicitly allowed run dir).
``pxr`` is imported lazily (system ``usd-core`` offline, Isaac's own ``pxr`` inside Isaac after SimulationApp starts).

Same model as the campus repo's ``tools/vehicle_release.py`` (consume by tag, never from a working tree).

Two setups (audit item 15, owner 2026-12-25: "When the package is built, make a list of all car and campus files it
uses, with SHA-256. At start, the app checks the files against this list. If the list is missing, or a file is missing
or different, the app refuses, as strictly as today, and names the file. In our git folders, today's check stays.
Recordings keep the same fields. In the package, version and commit come from the list."; message 3 Q14: the refusal
also tells the user to copy the named file again from the download):

- git folders (this repository is a git checkout or worktree): the release checkouts <releases_dir>/<name>@<tag> are
  checked with git (commit, tag, no local changes), as before;
- a package (tools/package/build_package.py: <package>/studio = this folder, holding the generated list and no .git of
  this repository (a git repository the user makes of it does not count, is_package), <package>/campus,
  <package>/vehicle): every file of campus/ and vehicle/ is checked against the list studio/data/package_checksums.json
  that the build wrote (SHA-256 of each file, the tag and the commit of each release). A missing list, a missing or
  changed file is refused by name. An extra file is refused exactly as git refuses an untracked file in a release
  checkout ("git status" lists it, so the checkout "has local changes"): unless the release's own ignore rules at its
  tag (the pattern lines of its .gitignore files, written into the list by the build) ignore it. The check results
  keep the fields of the git setup (folder, commit, tag, branch, dirty), with tag and commit from the list.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_COMPAT = REPO_ROOT / "data" / "compatibility.json"
LEGACY = REPO_ROOT / "data" / "internal" / "legacy_vehicles.json"      # internal: vehicles that left the product; absent in a delivery
# A package (tools/package/build_package.py): <package>/studio (holds the list), <package>/campus, <package>/vehicle.
PACKAGE_LIST = "data/package_checksums.json"
PACKAGE_SCHEMA = "mybots.package_checksums/1"
PACKAGE_DIRS = {"environment": "campus", "vehicle": "vehicle"}
COPY_AGAIN = "copy this file again from the download"


class VehicleNotInstalled(RuntimeError):
    """A rig or recording names a vehicle that is not on this computer. It is never replaced by another vehicle."""

    def __init__(self, tag):
        self.tag = tag
        super().__init__(f"it was made for vehicle {tag}, which is not installed" if tag else "it does not say which vehicle it was made for")


@dataclass
class Pin:
    key: str                  # "environment" | "vehicle"
    name: str
    tag: str
    commit: str
    entry: str
    checkout: Path
    extra: dict = field(default_factory=dict)

    @property
    def entry_path(self) -> Path:
        return self.checkout / self.entry

    @property
    def data_dir(self) -> Path:
        """The vehicle's package data folder (the one that holds its dynamics.json): one release can hold several vehicles."""
        return (self.checkout / self.extra["dynamics"]).parent

    @property
    def display_name(self) -> str:
        return self.extra.get("display_name") or self.name

    @property
    def candidate(self) -> bool:
        """An exact, untagged commit in a read-only worktree (testing only; docs/RELEASING.md)."""
        return bool(self.extra.get("candidate"))

    def path(self, rel: Optional[str]) -> Optional[Path]:
        return self.checkout / rel if rel else None


@dataclass
class CheckResult:
    ok: bool
    problems: List[str]
    loaded: dict


class Pins:
    def __init__(self, doc: dict, base: Path, vehicle_tag: Optional[str] = None):
        """vehicle_tag: the vehicle a rig or recording names; None: the product's vehicle. Found under "vehicle", "other_vehicles" (testing) or in
        data/internal/legacy_vehicles.json. An unknown tag raises VehicleNotInstalled: another vehicle is never used in its place."""
        self.doc = doc
        self.isaac_version = doc.get("isaac_sim", "")
        self.base = Path(base)
        self.package = is_package(self.base)                 # a package: campus/ and vehicle/ next to this folder
        rd = None
        if not self.package:
            rd = (self.base / doc.get("releases_dir", "../releases")).resolve()
            if not rd.is_dir():                              # a git worktree elsewhere: the main checkout's releases folder
                from mybots_runtime.asset_cache import main_checkout
                rd = (main_checkout(self.base) / doc.get("releases_dir", "../releases")).resolve()
        self.pins: Dict[str, Pin] = {}
        for key in ("environment", "vehicle"):
            d = doc[key]
            if key == "vehicle":
                if vehicle_tag is not None:                  # a package holds only the product's vehicle
                    known = [doc["vehicle"]] if self.package else [*self.vehicle_entries(doc), *legacy_vehicles()]
                    d = next((v for v in known if v["tag"] == vehicle_tag), None)
                    if d is None:
                        raise VehicleNotInstalled(vehicle_tag)
            if self.package:
                checkout = (self.base.parent / PACKAGE_DIRS[key]).resolve()
            else:
                checkout = (rd / d["checkout"]).resolve() if d.get("checkout") else rd / f"{d['name']}@{d['tag']}"
            self.pins[key] = Pin(key=key, name=d["name"], tag=d["tag"], commit=d["commit"], entry=d["entry"],
                                 checkout=checkout, extra={k: v for k, v in d.items() if k not in ("name", "tag", "commit", "entry")})

    @classmethod
    def load(cls, path=DEFAULT_COMPAT, vehicle_tag: Optional[str] = None) -> "Pins":
        path = Path(path)
        return cls(json.loads(path.read_text()), path.resolve().parents[1], vehicle_tag)

    @classmethod
    def for_rig(cls, rig, path=DEFAULT_COMPAT) -> "Pins":
        """The pins with the vehicle the rig was made for (rig.vehicle.tag). Raises VehicleNotInstalled if the rig names none or an unknown one."""
        return cls.load(path, (rig.vehicle or {}).get("tag") or "")

    @classmethod
    def installed(cls, tag, path=DEFAULT_COMPAT) -> bool:
        """Can the car of a rig or recording be shown: its vehicle is known and its release folder is there."""
        try:
            return cls.load(path, tag or "").vehicle.entry_path.is_file()
        except VehicleNotInstalled:
            return False

    @staticmethod
    def vehicle_entries(doc: dict) -> List[dict]:
        return [doc["vehicle"], *doc.get("other_vehicles", [])]

    @property
    def environment(self) -> Pin:
        return self.pins["environment"]

    @property
    def vehicle(self) -> Pin:
        return self.pins["vehicle"]

    # ------------------------------------------------------------------ checks
    def check(self, key: str) -> CheckResult:
        if self.package:
            return self._check_package(key)
        pin = self.pins[key]
        loaded = git_state(pin.checkout)
        problems = []
        if loaded.get("error"):
            problems.append(f"{key}: {loaded['error']} ({pin.checkout})")
        else:
            if loaded["commit"] != pin.commit:
                problems.append(f"{key}: checkout commit {str(loaded['commit'])[:12]} != pinned {pin.commit[:12]} ({pin.tag})")
            if pin.candidate:
                if loaded.get("branch"):
                    problems.append(f"{key}: candidate checkout is on branch {loaded['branch']}, must be a detached commit")
            elif loaded["tag"] != pin.tag:
                problems.append(f"{key}: checkout is {'tag ' + loaded['tag'] if loaded['tag'] else 'not on a release tag'}, "
                                f"pinned {pin.tag}")
            if loaded["dirty"]:
                problems.append(f"{key}: checkout has local changes")
            if not pin.entry_path.is_file():
                problems.append(f"{key}: entry {pin.entry} missing in the checkout")
            for k, rel in pin.extra.items():                   # studio_entry, physics_entry, routes, dynamics, ...
                if isinstance(rel, str) and not k.startswith("_") and k not in ("repo", "checkout", "display_name", "start_rig") and not (pin.checkout / rel).exists():
                    problems.append(f"{key}: {k} {rel} missing in the checkout")
        return CheckResult(ok=not problems, problems=problems, loaded=loaded)

    def _check_package(self, key: str) -> CheckResult:
        """A package: every file of the release folder against the generated list (PACKAGE_LIST), by name and SHA-256;
        no file missing, changed or extra; the entry and every named file of the pin listed; tag and commit as pinned.
        Each refusal names the file and tells the user to copy it again from the download."""
        pin, folder = self.pins[key], PACKAGE_DIRS[key]
        doc, problem = read_package_list(self.base)
        if problem:
            return CheckResult(ok=False, problems=[f"{key}: {problem}"], loaded={"error": problem})
        lst = doc["pins"][key]
        files: Dict[str, str] = lst["files"]
        problems, changed = [], []
        if lst.get("tag") != pin.tag or lst.get("commit") != pin.commit:
            problems.append(f"{key}: studio/{PACKAGE_LIST} lists {lst.get('tag')} ({str(lst.get('commit'))[:12]}), "
                            f"studio/data/compatibility.json pins {pin.tag} ({pin.commit[:12]}): copy both files again "
                            f"from the download")
        root = pin.checkout
        if not root.is_dir():
            changed.append(f"{key}: the folder {folder}/ is missing next to studio/: copy it again from the download")
        else:
            for rel in sorted(files):
                p = root / rel
                if not p.is_file() or p.is_symlink():
                    changed.append(f"{key}: {folder}/{rel} is missing: {COPY_AGAIN}")
                elif _sha256_cached(p) != files[rel]:
                    changed.append(f"{key}: {folder}/{rel} is not the file of the download (SHA-256 differs): {COPY_AGAIN}")
            ignore = GitIgnore(lst.get("ignore_files") or {})
            changed += [f"{key}: {folder}/{rel} is not part of the download: delete it" for rel in _package_files(root)
                        if rel not in files and not ignore.ignored(rel)]
        problems += changed
        named = [("entry", pin.entry)] + [(k, rel) for k, rel in pin.extra.items() if isinstance(rel, str)
                                          and not k.startswith("_") and k not in ("repo", "checkout", "display_name", "start_rig")]
        problems += [f"{key}: {k} {rel} is not in studio/{PACKAGE_LIST}: copy that file again from the download"
                     for k, rel in named if rel not in files]
        loaded = {"folder": str(root), "commit": lst.get("commit"), "tag": lst.get("tag"), "branch": None,
                  "dirty": bool(changed)}
        return CheckResult(ok=not problems, problems=problems, loaded=loaded)

    def check_all(self, isaac_version: Optional[str] = None) -> CheckResult:
        problems, loaded = [], {}
        for key in self.pins:
            r = self.check(key)
            problems += r.problems
            loaded[key] = r.loaded
        if isaac_version is not None and isaac_version != self.isaac_version:
            problems.append(f"isaac: running {isaac_version}, pinned {self.isaac_version}")
        return CheckResult(ok=not problems, problems=problems, loaded=loaded)

    def roots(self) -> List[Path]:
        return [p.checkout.resolve() for p in self.pins.values()]


def is_package(base) -> bool:
    """A package made by tools/package/build_package.py: this studio folder holds the generated list, or it has no .git
    and stands next to the package's campus/ or vehicle/ folder (so a lost list is refused by name, not taken for a git
    setup). The list decides also when the user made the studio folder a git repository of their own (git init to track
    their rigs, or a worktree; review F5, lead round 4a): the build writes the list, git never holds it. A git checkout
    or worktree without the list is never a package: it keeps the git check."""
    base = Path(base)
    if (base / PACKAGE_LIST).is_file():
        return True
    if (base / ".git").exists():
        return False
    return any((base.parent / d).is_dir() for d in PACKAGE_DIRS.values())


def read_package_list(base) -> tuple:
    """(list, None), or (None, why it cannot be used, naming the file)."""
    p, name = Path(base) / PACKAGE_LIST, f"studio/{PACKAGE_LIST}"
    if not p.is_file():
        return None, f"{name} is missing: {COPY_AGAIN}"
    try:
        doc = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        return None, f"{name} cannot be read ({e.__class__.__name__}): {COPY_AGAIN}"
    pins = doc.get("pins") if isinstance(doc, dict) else None
    good = isinstance(pins, dict) and doc.get("schema") == PACKAGE_SCHEMA and all(
        isinstance(pins.get(k), dict) and pins[k].get("folder") == d and isinstance(pins[k].get("files"), dict)
        and all(isinstance(r, str) and isinstance(h, str) for r, h in pins[k]["files"].items())
        and isinstance(pins[k].get("ignore_files", {}), dict)
        and all(isinstance(r, str) and isinstance(x, str) for r, x in pins[k].get("ignore_files", {}).items())
        for k, d in PACKAGE_DIRS.items())
    if not good:
        return None, f"{name} is not a package list of this Studio: {COPY_AGAIN}"
    return doc, None


class GitIgnore:
    """git's ignore rules (gitignore(5)) of one release: {path of a .gitignore file in the release: its text}.
    ignored(rel) answers as git status in a release checkout does for an untracked file rel ("/"-separated, relative to
    the release folder): a file below an ignored folder is ignored (git does not look inside); otherwise the last
    matching pattern decides, patterns of deeper .gitignore files after those of higher ones; "!" re-includes."""

    def __init__(self, files: Dict[str, str]):
        self.rules = []                                   # (folder of the .gitignore, negate, folders only, regex)
        for path in sorted(files, key=lambda p: (p.count("/"), p)):
            base = path.rsplit("/", 1)[0] if "/" in path else ""
            for line in files[path].splitlines():
                r = _gitignore_rule(line)
                if r:
                    self.rules.append((base, *r))

    def _matches(self, rel: str, is_dir: bool) -> bool:
        hit = False
        for base, negate, dir_only, rx in self.rules:
            if base and not rel.startswith(base + "/"):
                continue
            if dir_only and not is_dir:
                continue
            if rx.fullmatch(rel[len(base) + 1:] if base else rel):
                hit = not negate
        return hit

    def ignored(self, rel: str) -> bool:
        parts = rel.split("/")
        return any(self._matches("/".join(parts[:i]), True) for i in range(1, len(parts))) or self._matches(rel, False)


def _gitignore_rule(line: str):
    """One line of a .gitignore file -> (negate, folders only, regex for the path relative to the file's folder), or
    None for a blank line or a comment."""
    while line.endswith(" ") and not line.endswith("\\ "):            # trailing spaces count only when escaped
        line = line[:-1]
    if not line or line.startswith("#"):
        return None
    negate = line.startswith("!")
    line = line[1:] if negate else line
    dir_only = line.endswith("/")
    line = line.rstrip("/") if dir_only else line
    if not line:
        return None
    anchored = "/" in line                                # a slash at the start or in the middle: from the folder only
    rx = _glob_regex(line.lstrip("/"))
    return negate, dir_only, re.compile(rx if anchored else "(?:.*/)?" + rx, re.S)


def _glob_regex(pat: str) -> str:
    """A gitignore glob as a regex: "*" and "?" never match "/", "[...]" a class ("!" or "^" negates), "\\" escapes;
    "**/" zero or more folders, a trailing "/**" everything inside, other "**" as "*"."""
    out, i, n = [], 0, len(pat)
    while i < n:
        c = pat[i]
        if c == "\\" and i + 1 < n:
            out.append(re.escape(pat[i + 1]))
            i += 2
        elif c == "*":
            j = i
            while j < n and pat[j] == "*":
                j += 1
            if j - i >= 2 and (i == 0 or pat[i - 1] == "/") and (j == n or pat[j] == "/"):
                out.append(".*" if j == n else "(?:.*/)?")
                j += 0 if j == n else 1
            else:
                out.append("[^/]*")
            i = j
        elif c == "?":
            out.append("[^/]")
            i += 1
        elif c == "[":
            j = i + 1
            j += 1 if j < n and pat[j] in "!^" else 0
            j += 1 if j < n and pat[j] == "]" else 0
            while j < n and pat[j] != "]":
                j += 1
            if j >= n:
                out.append(re.escape(c))
                i += 1
                continue
            body, negate = pat[i + 1:j], pat[i + 1:i + 2] in ("!", "^")
            body = body[1:] if negate else body
            cls, k = [], 0
            while k < len(body):
                if body[k] == "\\" and k + 1 < len(body):
                    cls.append(re.escape(body[k + 1]))
                    k += 2
                    continue
                cls.append("\\" + body[k] if body[k] in "\\[]^" else body[k])
                k += 1
            out.append("[" + ("^/" if negate else "") + "".join(cls) + "]")
            i = j + 1
        else:
            out.append(re.escape(c))
            i += 1
    return "".join(out)


def _package_files(root: Path) -> List[str]:
    """Every file and link below a package folder (relative, "/"-separated), hidden ones included."""
    out = []
    for dirpath, dirnames, filenames in os.walk(root):
        rel = Path(dirpath).relative_to(root)
        out += [(rel / f).as_posix() for f in filenames]
        out += [(rel / d).as_posix() for d in dirnames if (Path(dirpath) / d).is_symlink()]
    return sorted(out)


_HASHES: Dict[tuple, str] = {}


def _sha256_cached(p: Path) -> str:
    """SHA-256 of a package file, computed again whenever its size, time or inode changes (as git's own index)."""
    st = p.stat()
    key = (str(p), st.st_size, st.st_mtime_ns, st.st_ino)
    if key not in _HASHES:
        _HASHES[key] = sha256_file(p)
    return _HASHES[key]


def legacy_vehicles() -> List[dict]:
    return json.loads(LEGACY.read_text())["vehicles"] if LEGACY.is_file() else []


def git_state(folder: Path) -> dict:
    folder = Path(folder)
    if not folder.is_dir():
        return {"error": "release checkout missing"}

    def g(*a):
        r = subprocess.run(["git", "-C", str(folder), *a], capture_output=True, text=True, timeout=20)
        return r.stdout.strip()
    top = g("rev-parse", "--show-toplevel")
    if not top or Path(top).resolve() != folder.resolve():
        return {"error": "not the top of a git checkout"}
    return {"folder": str(folder), "commit": g("rev-parse", "HEAD") or None,
            "tag": g("describe", "--tags", "--exact-match") or None, "branch": g("branch", "--show-current") or None, "dirty": bool(g("status", "--porcelain"))}


# ---------------------------------------------------------------------- layer hashing
def sha256_file(path: Path, chunk: int = 1 << 20) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(chunk), b""):
            h.update(b)
    return h.hexdigest()


def resolved_dependencies(root_layer: str) -> dict:
    """All layers and assets a root layer resolves to (pxr ``UsdUtils.ComputeAllDependencies``)."""
    from pxr import Sdf, UsdUtils  # lazy
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(root_layer)))
    files = sorted({os.path.realpath(l.realPath) for l in layers if l.realPath} | {os.path.realpath(a) for a in assets})
    return {"files": files, "unresolved": sorted(str(u) for u in unresolved)}


def hash_dependencies(root_layer: str, roots: Iterable[Path], allowed_extra: Iterable[Path] = ()) -> dict:
    """SHA-256 of every resolved layer/asset, paths relative to their pinned root, plus leak detection.

    Returns ``{"files": [{"root": <name>, "path": <rel>, "sha256": ...}], "unresolved": [...], "outside_pins": [...]}``.
    """
    deps = resolved_dependencies(root_layer)
    roots = [Path(r).resolve() for r in roots]
    extras = [Path(r).resolve() for r in allowed_extra]
    out, outside = [], []
    for f in deps["files"]:
        p = Path(f)
        owner = next((r for r in roots + extras if _is_within(p, r)), None)
        if owner is None:
            outside.append(f)
            continue
        out.append({"root": owner.name, "path": str(p.relative_to(owner)), "sha256": sha256_file(p)})
    return {"files": out, "unresolved": deps["unresolved"], "outside_pins": outside}


def _is_within(p: Path, root: Path) -> bool:
    try:
        p.relative_to(root)
        return True
    except ValueError:
        return False
