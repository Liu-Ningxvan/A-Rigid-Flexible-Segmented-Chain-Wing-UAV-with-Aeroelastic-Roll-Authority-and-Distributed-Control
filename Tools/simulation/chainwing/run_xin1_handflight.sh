#!/usr/bin/env bash
# Compatibility entry point for existing Xin2 handflight shortcuts.
set -euo pipefail
exec "$(dirname -- "$0")/run_chainwing_handflight.sh" "$@"
