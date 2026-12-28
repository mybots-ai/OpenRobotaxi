#!/bin/bash
# OpenRobotaxi app, formerly "MyBots Studio" (DESIGN §5.3): Isaac Sim 6.1's Kit with our app + extension from this checkout. No system-wide install.
#   ./run_studio.sh                       interactive (DISPLAY must be set)
#   ./run_studio.sh --exec <script.py>    UI test / screenshot scripts (tests/studio/)
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
ISAAC="${ISAAC_PATH:-/opt/IsaacSim}"
mkdir -p "$HERE/workspace/logs"
export MYBOTS_STUDIO_REPO="$HERE"
# No outward transmission + an isolated Kit user config (owner rule 2026-11-23): config/kit_isolation.args
# Kit keeps the last value of a setting, so the isolation arguments come last; an argument given here that they could
# not cover (e.g. an upload setting they do not set, a settings file, a portable root, a value left open) is refused.
PYTHONPATH="$HERE/packages/mybots_runtime" python3 -m mybots_runtime.kit_isolation check-args "$@"
mapfile -t KIT_ISOLATION < <(PYTHONPATH="$HERE/packages/mybots_runtime" python3 -m mybots_runtime.kit_isolation studio)
[ "${#KIT_ISOLATION[@]}" -gt 5 ] || { echo "kit isolation arguments missing" >&2; exit 1; }
# Environment variables that could switch an upload or the isolation back on (owner message 5) are cleared for Kit.
mapfile -t KIT_ENV < <(PYTHONPATH="$HERE/packages/mybots_runtime" python3 -m mybots_runtime.kit_isolation env-clear)
[ "${#KIT_ENV[@]}" -gt 0 ] && [ "${KIT_ENV[${#KIT_ENV[@]}-1]}" = "--" ] || { echo "kit environment check missing" >&2; exit 1; }
KIT_ENV_UNSET=()
for n in "${KIT_ENV[@]:0:${#KIT_ENV[@]}-1}"; do KIT_ENV_UNSET+=(-u "$n"); done
# External watchdog supervisor (2026-11-24): a hang that holds the GIL -> exit 75 + watchdog.json, never a silent freeze
exec env "${KIT_ENV_UNSET[@]}" PYTHONPATH="$HERE/packages/mybots_runtime" python3 -m mybots_runtime.supervise \
    --dir "$HERE/workspace/logs/watchdog" --heartbeat "$HERE/workspace/logs/watchdog_heartbeat.json" \
    --kit-log "$HERE/workspace/logs/studio-kit.log" -- \
    "$ISAAC/kit/kit" "$HERE/packages/mybots_studio/apps/mybots.studio.app.kit" \
    --ext-folder "$HERE/packages/mybots_studio/exts" \
    --/log/file="$HERE/workspace/logs/studio-kit.log" --/log/enabled=true \
    "$@" "${KIT_ISOLATION[@]}"
