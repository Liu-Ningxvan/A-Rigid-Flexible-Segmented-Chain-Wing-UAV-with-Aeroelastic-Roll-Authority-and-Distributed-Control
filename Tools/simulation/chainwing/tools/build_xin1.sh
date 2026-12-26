#!/usr/bin/env bash
set -euo pipefail
# Historical filename retained for existing callers. Builds Xin2 only.
# shellcheck source=scripts/workspace-env.sh
source "$(dirname -- "$0")/../scripts/workspace-env.sh"
if (( $# > 1 )) || [[ ! ${1-8} =~ ^[1-9][0-9]*$ ]]; then
    echo "Usage: $0 [positive-job-count]" >&2
    exit 2
fi
z="$WS_ROOT"
# Never update submodules as a side effect of a local build.
export GIT_SUBMODULES_ARE_EVIL=1
src="$PX4_ROOT"
jobs=${1:-8}
for file in src/modules/rsls_dualrate_ctrl/core/FlightLogic.cpp \
            src/modules/mavlink/mavlink/pymavlink/tools/mavgen.py \
            Tools/simulation/gz/worlds/default.sdf; do
    if [[ ! -f "$src/$file" ]]; then
        echo "Missing $src/$file. Restore the missing tracked file from this checkout." >&2
        exit 2
    fi
done
python3 -c 'import em, kconfiglib, pymavlink, gz.transport13, gz.msgs10.contacts_pb2'
export CCACHE_DIR="${CCACHE_DIR:-$z/build-cache}"
export TMPDIR="${TMPDIR:-$z/build-tmp}"
mkdir -p "$CCACHE_DIR" "$TMPDIR"
# The local build view uses pinned Micro-CDR and optical-flow sources for ALL.
python3 "$z/tools/configure_px4.py" --config px4_sitl_default -B "$z/build-sitl"
cmake --build "$z/build-sitl" --parallel "$jobs"
cmake -S "$z/gazebo" -B "$z/build-gazebo" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$z/build-gazebo" --parallel "$jobs"
ctest --test-dir "$z/build-gazebo" --output-on-failure
bash "$z/tests/xin2_m2/check.sh"
