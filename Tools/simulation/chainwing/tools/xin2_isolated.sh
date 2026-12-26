#!/usr/bin/env bash
# Optional pilot for the simulated boards. Never fall back to the host network.
set -euo pipefail
cd "$(dirname -- "$0")/.."
# shellcheck source=scripts/workspace-env.sh
source scripts/workspace-env.sh
if [[ $# == 0 || $1 == --help || $1 == -h ]]; then
    exec python3 tools/accept_xin2.py --help
fi
# With a private HOME, preserve only the Python site used by this installation.
export PYTHONUSERBASE
PYTHONUSERBASE=$(python3 -m site --user-base)
exec unshare -Urnipfm --mount-proc -- bash -seu -- "$@" <<'FIXTURE'
    mount --make-rprivate /
    mount -t tmpfs -o size=256M tmpfs /tmp
    ip link set lo up
    ip route add 224.0.0.0/4 dev lo
    export HOME=/tmp/home
    mkdir -p "$HOME"
    # Use the real workspace lock so simultaneous runs cannot collide.
    exec python3 -u tools/accept_xin2.py "$@" </dev/null
FIXTURE
