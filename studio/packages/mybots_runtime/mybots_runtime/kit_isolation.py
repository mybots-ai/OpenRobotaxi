"""Isolation + no-upload arguments for every Kit / Isaac launch (owner rule 2026-11-23). Pure; no Kit imports.

    from mybots_runtime.kit_isolation import kit_args, isolated
    app = SimulationApp(isolated({"headless": True}, profile="runtime"))       # python.sh scripts
    kit ... $(python3 -m mybots_runtime.kit_isolation studio)                 # shell launches (one arg per line)
    python3 -m mybots_runtime.kit_isolation check-args ARGS...               # shell launches: refuse the caller's
                                                                             #   clashing Kit arguments (exit 2)
    python3 -m mybots_runtime.kit_isolation env-clear                        # shell launches: environment variables
                                                                             #   to clear (one per line, then "--")

The arguments come from config/kit_isolation.args (the single source; tests/unit/test_kit_isolation.py checks it and
that every launch site uses this module). Each profile gets its own portable root under workspace/kit_user/<profile>
with a privacy.toml that withholds every consent. Isaac's asset root is the offline sensor-asset cache (asset_root()).

Kit keeps the last value of a setting, and SimulationApp puts its program's own command line after extra_args: a Kit
argument of the caller that could change an isolation setting is refused (isolation_clashes), in extra_args and on the
command line, and shell launches put the isolation arguments last. Environment variables that could switch an upload
or the isolation back on, or whose effect is not known, are cleared before Kit starts (env_to_clear; owner message 5).
"""
from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import List

REPO = Path(__file__).resolve().parents[3]
ARGS_FILE = REPO / "config" / "kit_isolation.args"
PRIVACY = "[privacy]\nperformance = false\npersonalization = false\nusage = false\nextraDiagnosticDataOptIn = \"\"\n"


def kit_root(profile: str) -> Path:
    base = os.environ.get("MYBOTS_KIT_USER_ROOT") or str(REPO / "workspace" / "kit_user")
    return Path(base) / profile


def asset_root() -> Path:
    """Isaac's asset root for every launch: the offline sensor-asset cache of the pinned Isaac version."""
    import json
    from mybots_runtime.asset_cache import cache_root
    ver = json.loads((REPO / "data" / "compatibility.json").read_text())["isaac_sim"]
    return cache_root(ver)


def _args_lines() -> List[str]:
    return [ln.strip() for ln in ARGS_FILE.read_text().splitlines() if ln.strip() and not ln.strip().startswith("#")]


def kit_args(profile: str = "runtime") -> List[str]:
    root = kit_root(profile)
    root.mkdir(parents=True, exist_ok=True)
    (root / "privacy.toml").write_text(PRIVACY)
    return [ln.replace("${KIT_ROOT}", str(root)).replace("${ASSET_ROOT}", str(asset_root())) for ln in _args_lines()]


def cache_state(profile: str) -> dict:
    """How warm the isolated Kit cache of a profile is (shader / texture caches are rebuilt in a fresh portable root:
    the first launches are slower). Recorded in run manifests so RTF tables can say warm or cold."""
    c = kit_root(profile) / "cache"
    n, size = 0, 0
    if c.is_dir():
        for p in c.rglob("*"):
            if p.is_file():
                n += 1
                try:
                    size += p.stat().st_size
                except OSError:
                    pass
    marker = kit_root(profile) / "warmed_up.json"
    return dict(profile=profile, files=n, size_mb=round(size / 1e6, 1), warm_up_done=marker.is_file(),
                warmed_utc=(__import__("json").loads(marker.read_text()).get("utc") if marker.is_file() else None))


# The settings groups of the no-upload arguments: an extra argument under one of them is refused, whatever its key.
UPLOAD_GROUPS = ("/crashreporter/", "/telemetry/", "/privacy/", "/structuredLog/")
# Kit reads a setting from an argument in each of these spellings (the two Kit spellings are refused like --/ ones).
SETTING_PREFIXES = ("--/", "--carb/", "--set/")
# Kit options that read settings from a file of the caller's (the file could set any upload setting), or that publish
# to, update from or download from an extension registry (registryEnabled=false is an isolation setting).
FILE_AND_REGISTRY_OPTIONS = ("--merge-config", "-m", "--config-path", "--publish", "--unpublish", "--publish-overwrite",
                             "--update-exts", "--list-registry-exts", "--ext-precache-mode")
# Kit options that take the next argument as their value: left open at the end of the caller's arguments, one would
# take the first isolation argument after them (shell launches) as its value.
VALUE_OPTIONS = ("--exec", "-e", "--enable", "--ext-folder", "--ext-path", "--merge-config", "-m", "--config-path",
                 "--config-format", "--portable-root", "--publish", "--unpublish")


def _setting_path(arg: str):
    """The settings path an argument sets, read so that it matches every spelling Kit could take for the same path
    (blanks and empty parts dropped, lower case); None for an argument that sets no setting."""
    for p in SETTING_PREFIXES:
        if arg.startswith(p):
            parts = (s.strip().lower() for s in arg[len(p):].split("=", 1)[0].split("/"))
            return "/" + "/".join(s for s in parts if s)
    return None


def isolation_clashes(extra_args, isolation_args, short_options: bool = True) -> List[str]:
    """The extra Kit arguments that could change an isolation setting (Kit keeps the last value of a setting): one that
    sets, in any spelling, a setting the isolation arguments set, a setting under the crash-report, telemetry, privacy
    or structured-log settings, or a settings group above one of them (a value there replaces or merges into the whole
    group); a portable root of its own; a settings file of its own; an extension-registry action. short_options=False
    leaves out -m (a program's own command line, e.g. pytest -m, is checked too)."""
    protected = {k for k in map(_setting_path, isolation_args) if k}
    groups = {g.rstrip("/").lower() for g in UPLOAD_GROUPS}
    options = {a for a in isolation_args if a.startswith("--") and not a.startswith(SETTING_PREFIXES)} | {"--portable"}
    options |= {o for o in FILE_AND_REGISTRY_OPTIONS if short_options or o.startswith("--")}
    out = []
    for a in map(str, extra_args):
        path = _setting_path(a)
        if path is not None:
            covered = protected | groups
            if path in covered or any(path.startswith(g + "/") for g in groups) \
                    or any(k.startswith(path.rstrip("/") + "/") for k in covered):
                out.append(a)
        elif a.split("=", 1)[0] in options:
            out.append(a)
    return out


def open_value(args):
    """The last argument if it still waits for its value (a setting without "=", or an option that takes a value)."""
    last = str(args[-1]) if args else ""
    return last if (last.startswith(SETTING_PREFIXES) and "=" not in last) or last in VALUE_OPTIONS else None


def _refusal(clash) -> str:
    return ("Kit arguments that would change the no-upload and isolation settings (config/kit_isolation.args) are "
            "refused: " + " ".join(clash))


# Environment variables (owner message 5): Kit reads settings from OMNI_KIT_<path> and OMNI_APPNAME_<path>; the crash
# reporter, structured log, telemetry and OpenTelemetry plugins read OMNI_CRASHREPORTER_*, OMNI_CONFIG_PATH,
# OMNI_TELEMETRY_*, OMNI_OTEL_* and OTEL_* (exporters and endpoints); CI_*, TEAMCITY_*, BUILD_URL, GITLAB_CI,
# WORKFLOW_NAME and ETM_ACTIVE mark a build machine (privacy defaults, crash-report metadata), and so do NVM_TASK_ID and
# BUILD_NUMBER, which Kit's app plugin reads in the same internal-session check (review of writer E, STATUS-7; effect not
# known, closed because closing them cannot change a run); CARB_APP_NAME changes the
# application name Kit looks its settings up by; the file client reads OMNICLIENT_*; KIT_VERSION and OV_FARM_VERSION
# are read by Kit, effect not known. All of them are cleared before Kit starts (none is set for the app's own runs).
# Kept: the two Kit needs to start in some setups (accepting the licence, running as root) and the two that can only
# switch data off.
ENV_KEEP = ("OMNI_KIT_ACCEPT_EULA", "OMNI_KIT_ALLOW_ROOT", "OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA", "OTEL_SDK_DISABLED")
ENV_CLEAR_PREFIXES = ("OMNI_", "OMNICLIENT_", "OTEL_", "CI_", "TEAMCITY_")
ENV_CLEAR_NAMES = ("CARB_APP_NAME", "KIT_VERSION", "OV_FARM_VERSION", "BUILD_URL", "GITLAB_CI", "WORKFLOW_NAME",
                   "ETM_ACTIVE", "NVM_TASK_ID", "BUILD_NUMBER")


def env_to_clear(environ, direct_kit: bool = False) -> List[str]:
    """The names in `environ` to clear before Kit starts. direct_kit: the Kit program is started directly (run_studio.sh),
    so CARB_APP_PATH (where Kit takes its own files from) is cleared too; python.sh sets it itself."""
    return sorted(n for n in environ if n not in ENV_KEEP and (n.startswith(ENV_CLEAR_PREFIXES) or n in ENV_CLEAR_NAMES
                                                               or (direct_kit and n == "CARB_APP_PATH")))


def clear_kit_env(environ=None, direct_kit: bool = False) -> List[str]:
    """Clears env_to_clear() from `environ` (default: this process, before its SimulationApp starts) and says so on
    stderr, names only. Returns the cleared names."""
    environ = os.environ if environ is None else environ
    names = env_to_clear(environ, direct_kit)
    for n in names:
        environ.pop(n, None)
    _say_cleared(names)
    return names


def _say_cleared(names) -> None:
    if names:
        print("Cleared environment variables that could change Kit's no-upload settings: " + " ".join(names),
              file=sys.stderr, flush=True)


def isolated(config: dict, profile: str = "runtime") -> dict:
    """A SimulationApp config with the isolation arguments prepended to its extra_args. An extra argument, or an
    argument on this program's own command line (SimulationApp passes it to Kit after the others), that would change
    an isolation setting (isolation_clashes) is refused with ValueError naming it, before anything starts; an extra
    argument left waiting for its value too. Clears the environment variables of env_to_clear()."""
    cfg = dict(config)
    iso, extra = kit_args(profile), list(cfg.get("extra_args") or [])
    clash = isolation_clashes(extra, iso) + isolation_clashes(getattr(sys, "argv", [])[1:], iso, short_options=False)
    clash += [a for a in [open_value(extra)] if a and a not in clash]
    if clash:
        raise ValueError(_refusal(clash))
    clear_kit_env()
    cfg["extra_args"] = iso + extra
    return cfg


def main(argv) -> int:
    if argv[:1] == ["check-args"]:                           # shell launches: the caller's Kit arguments, as given
        clash = isolation_clashes(argv[1:], _args_lines())
        clash += [a for a in [open_value(argv[1:])] if a and a not in clash]
        if clash:
            print(_refusal(clash), file=sys.stderr)
            return 2
        return 0
    if argv[:1] == ["env-clear"]:                            # shell launches that start the Kit program directly
        names = env_to_clear(os.environ, direct_kit=True)
        _say_cleared(names)
        print("\n".join(names + ["--"]))
        return 0
    print("\n".join(kit_args(argv[0] if argv else "runtime")))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
