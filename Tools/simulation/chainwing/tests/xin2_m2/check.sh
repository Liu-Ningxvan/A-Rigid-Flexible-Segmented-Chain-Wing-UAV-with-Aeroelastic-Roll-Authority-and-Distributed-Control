#!/usr/bin/env bash
# Regenerate all six MODE 1 & MODE 2 MATLAB parity statistics without launching a simulation.
set -euo pipefail
cd "$(dirname "$0")/../.."
source scripts/workspace-env.sh
m="$PX4_ROOT/src/modules/rsls_dualrate_ctrl"
[[ -f "$m/core/FlightLogic.cpp" ]] || { echo "Missing embedded Chainwing PX4 sources" >&2; exit 2; }
# Discard a CMake cache that points to a previous workspace location.
options=()
cache=build-control/CMakeCache.txt
if [[ -f "$cache" ]] && ! grep -Fxq "CMAKE_HOME_DIRECTORY:INTERNAL=$m" "$cache"; then
    options+=(--fresh)
fi
(cd tests/xin2_m2/data && sha256sum -c SHA256SUMS)
cmake "${options[@]}" -S "$m" -B build-control -DBUILD_TESTING=ON
cmake --build build-control -j 4
ctest --test-dir build-control --output-on-failure
"${CXX:-g++}" -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror -ffp-contract=off -I"$m/core" tests/xin2_m2/parity.cpp build-control/librsls_core.a -o build-control/parity
build-control/parity
build-control/parity dual
python3 tests/xin2_m2/verify.py
