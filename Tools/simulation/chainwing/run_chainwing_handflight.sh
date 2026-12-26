#!/usr/bin/env bash
set -euo pipefail
# Xin2 GUI handflight. Only C0 connects to the requested ground station.
# shellcheck source=scripts/workspace-env.sh
source "$(dirname -- "$0")/scripts/workspace-env.sh"
if [[ "${1:-}" == "--status" ]]; then
    shift
    exec python3 "$WS_ROOT/tools/sim_switch.py" status "$@"
fi
exec bash "$WS_ROOT/scripts/launch.sh" "$@"
