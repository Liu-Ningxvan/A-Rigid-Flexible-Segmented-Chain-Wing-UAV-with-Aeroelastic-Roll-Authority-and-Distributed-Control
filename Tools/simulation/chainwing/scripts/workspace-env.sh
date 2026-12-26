#!/usr/bin/env bash
# Resolve the workspace from the installed script so it also works after relocation.
WS_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
PX4_ROOT=$(cd -- "$WS_ROOT/../../.." && pwd)
export WS_ROOT PX4_ROOT
# Use the active Python environment. Gazebo bindings come from Ubuntu packages.
# No archived Python tree, user-specific path or precompiled wheel is required.
export PYTHONDONTWRITEBYTECODE=1
