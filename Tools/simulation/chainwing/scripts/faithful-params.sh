#!/usr/bin/env bash
# Shared Xin2 parameter defaults for both slow-loop architectures.
export RSLS_AERO_PROFILE="${RSLS_AERO_PROFILE:-new-rear-wing}"
export PX4_PARAM_RSLS_ARCH_MODE="${PX4_PARAM_RSLS_ARCH_MODE:-2}"
case "$PX4_PARAM_RSLS_ARCH_MODE" in
    1|2) ;;
    *)
        echo "Invalid RSLS_ARCH_MODE=$PX4_PARAM_RSLS_ARCH_MODE, using MODE 2" >&2
        export PX4_PARAM_RSLS_ARCH_MODE=2
        ;;
esac
export PX4_PARAM_RSLS_V_NOM_NEW="${PX4_PARAM_RSLS_V_NOM_NEW:-15}"
export PX4_PARAM_RSLS_Q_MIN_NEW="${PX4_PARAM_RSLS_Q_MIN_NEW:-0.35}"
export PX4_PARAM_RSLS_Q_MAX_NEW="${PX4_PARAM_RSLS_Q_MAX_NEW:-1.85}"
export PX4_PARAM_RSLS_LIFT_V_LO="${PX4_PARAM_RSLS_LIFT_V_LO:-15}"
export PX4_PARAM_RSLS_LIFT_V_HI="${PX4_PARAM_RSLS_LIFT_V_HI:-24.5}"
export PX4_PARAM_RSLS_TO_ROT_MS="${PX4_PARAM_RSLS_TO_ROT_MS:-14}"
export PX4_PARAM_RSLS_TO_ACT_MS="${PX4_PARAM_RSLS_TO_ACT_MS:-14.8}"
export PX4_PARAM_RSLS_TO_GND_MS="${PX4_PARAM_RSLS_TO_GND_MS:-13.5}"
# Standalone parameter-file default only. launch.sh sets the guarded
# session cap first, so sourcing this file cannot raise it to full travel.
export PX4_PARAM_RSLS_THR_CMD_MAX="${PX4_PARAM_RSLS_THR_CMD_MAX:-1.0}"
