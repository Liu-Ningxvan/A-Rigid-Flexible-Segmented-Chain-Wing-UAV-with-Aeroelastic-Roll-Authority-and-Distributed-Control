#!/usr/bin/env bash
# Reproduce the five-board 2 kg ground fixture in MODE 2 (6 ms distributed CAN FD). No arm command or external link.
set -euo pipefail
cd "$(dirname -- "$0")/.."
export RSLS_AERO_PROFILE=new-rear-wing XIN2_ACCEPT_MODE=2 RSLS_SITL_TEST_GCS=1
export RSLS_SIM_AIR_TRUTH=1
# Later options override the display and speed defaults. GCS stays on loopback.
exec ./run_chainwing_handflight.sh --isolated-test --headless --no-dashboard \
    --qgc-ip 127.0.0.1 --speed 1 "$@"
