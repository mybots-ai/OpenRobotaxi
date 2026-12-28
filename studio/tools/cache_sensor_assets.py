"""Fill the offline NVIDIA sensor-asset cache (DESIGN.md §5.4; owner decision 2026-11-23). THE one, explicit download step:
every other launch reads only the cache (Isaac's asset root points at it) and makes no outbound connection.

    /opt/IsaacSim/python.sh tools/cache_sensor_assets.py [--type all|camera|lidar] [--only NAME ...]
        [--seed-from DIR]          copy files already present in another cache (verified by SHA-256) instead of fetching

v0.2.0 has cameras and lidar only (user decision 2026-12-22): there is no radar or ultrasonic choice, and "all" means
camera and lidar; the selection is mybots_runtime.asset_cache.cacheable_profiles.
For every profile of the profile table (data/sensor_profiles/isaac-<ver>.json) of the selected types, resolves the
profile USD and all its dependencies (sublayers, references, payloads, textures: UsdUtils.ComputeAllDependencies) from
the official Isaac asset root (the URL recorded in the profile table - explicit, never Isaac's configured root, which
points at the cache) and copies them into mybots_runtime.asset_cache.cache_root (<repo>/workspace/cache/isaac-assets/
<ver>, git-ignored), keeping the asset-root layout so relative references resolve offline. Writes cache_manifest.json
(asset path -> source URL, size, SHA-256, fetch time, profile). Nothing is committed or redistributed.
"""
import argparse
import hashlib
import json
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "packages/mybots_runtime"))
from mybots_runtime import asset_cache  # noqa: E402  (pure; before Kit starts, so a refused option starts nothing)

ap = argparse.ArgumentParser()
ap.add_argument("--type", default="all", choices=["all", *asset_cache.cache_types()])
ap.add_argument("--only", nargs="*")
ap.add_argument("--seed-from", default=None)
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

from pathlib import Path as _KP; import sys as _KS  # kit isolation (owner rule 2026-11-23)
_KR = next(p for p in _KP(__file__).resolve().parents if (p / "config" / "kit_isolation.args").exists())
_KS.path.insert(0, str(_KR / "packages" / "mybots_runtime"))
from mybots_runtime.kit_isolation import isolated as _kit_isolated  # noqa: E402
app = SimulationApp(_kit_isolated({"headless": True}, "tools"))
import omni.client  # noqa: E402
from pxr import UsdUtils  # noqa: E402

table = json.loads((ROOT / "data/sensor_profiles/isaac-6.1.0.json").read_text())
ver = table["isaac_version"]
remote = table["asset_root"].rstrip("/")                  # explicit: the official root the profile table was built from
cache = asset_cache.cache_root(ver)
cache.mkdir(parents=True, exist_ok=True)
man_p = cache / "cache_manifest.json"
man = json.loads(man_p.read_text()) if man_p.exists() else {"assets": {}}
man.update(isaac_version=ver, remote_root=remote, note="NVIDIA Isaac Sim assets, cached locally for offline use; not redistributed")
seed = {}
if args.seed_from:
    sm = Path(args.seed_from) / "cache_manifest.json"
    seed = json.loads(sm.read_text())["assets"] if sm.exists() else {}
profiles = asset_cache.cacheable_profiles(table, args.type, args.only)     # camera and lidar only
assets = sorted({p["asset"] for p in profiles if p.get("asset")})
by_asset = {}
for p in profiles:
    by_asset.setdefault(p.get("asset"), []).append(p["name"])
done, failed, local, fetched, seeded, kept = 0, [], set(), 0, 0, 0
inside = set()
for a in assets:
    url = remote + a
    layers, deps, unresolved = UsdUtils.ComputeAllDependencies(url)
    files = [l.identifier for l in layers] + list(deps)
    for f in files:
        if f.startswith("/opt/IsaacSim/") or f.startswith(str(Path(sys.executable).resolve().parents[2])):
            local.add(f)                                    # Kit's own core MDL materials: part of the local install
            continue
        if not f.startswith(remote):
            failed.append((a, f, "outside the asset root"))
            continue
        if ".usdz[" in f:                                   # a file inside a USDZ package: cached with the package
            inside.add(f[len(remote):])
            continue
        rel = f[len(remote):]
        dst = cache / rel.lstrip("/")
        have = man["assets"].get(rel)
        if have and dst.is_file() and asset_cache.sha256(dst) == have["sha256"]:
            kept += 1
            continue
        s = seed.get(rel)
        src = Path(args.seed_from) / rel.lstrip("/") if s else None
        if s and src.is_file() and asset_cache.sha256(src) == s["sha256"]:
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            man["assets"][rel] = dict(s, profile=", ".join(by_asset.get(a, [])[:3]))
            seeded += 1
            continue
        res, _ver, content = omni.client.read_file(f)
        if res != omni.client.Result.OK:
            failed.append((a, f, str(res)))
            continue
        data = memoryview(content).tobytes()
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(data)
        man["assets"][rel] = dict(source_url=f, size=len(data), sha256=hashlib.sha256(data).hexdigest(),
                                  fetched_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                                  profile=", ".join(by_asset.get(a, [])[:3]))
        fetched += 1
    if unresolved:
        failed += [(a, u, "unresolved") for u in unresolved]
    done += 1
    if done % 20 == 0:
        print(f"[cache] {done}/{len(assets)} profile assets", flush=True)
man["local_install_dependencies"] = sorted(local)
man["inside_usdz_packages"] = sorted(inside)
man["profiles_covered"] = sorted({n for p in profiles for n in [p["name"]]})
man_p.write_text(json.dumps(man, indent=1) + "\n")
size = sum(v["size"] for v in man["assets"].values())
print(f"[cache] {done} profile assets ({len(profiles)} profiles), {len(man['assets'])} files, {size / 1e6:.0f} MB in {cache}; "
      f"fetched {fetched}, seeded {seeded}, already cached {kept}; {len(local)} local-install dependencies; "
      f"problems: {len(failed)}", flush=True)
for f in failed[:30]:
    print("[cache] problem:", f, flush=True)
app.close()
