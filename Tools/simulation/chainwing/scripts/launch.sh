#!/usr/bin/env bash
set -euo pipefail

# Xin2 five-board SITL. The historical xin0 asset paths, RSLS_XIN1_BUS
# and truth filenames are shared by both modes and by existing log readers.
usage() {
    cat <<'HELP'
Usage: run_chainwing_handflight.sh [--mode 1|2] [--gui|--headless]
    [--speed factor] [--qgc-ip IPv4] [--dashboard|--no-dashboard]
    [--air-spawn] [--run-dir new-directory] [--isolated-test]
    [--no-air-truth] [--baro-bias-m n] [--pitot-freeze-mps n] [--fault-at-s n]
    run_chainwing_handflight.sh --status [--run directory]
MODE 2 is the default. The isolated mode wrappers bind C0 to loopback test ports.
--air-spawn prepares a deferred Gazebo seed. It does not arm or release the model.
HELP
}
headless=0
speed=0.5
work=
dashboard=1
air_spawn=0
qgc_ip=
while (($#)); do
    case "$1" in
        --headless) headless=1; shift ;;
        --gui) headless=0; shift ;;
        --dashboard) dashboard=1; shift ;;
        --mode)
            [[ ${2:-} =~ ^[12]$ ]] || { echo "Use --mode 1 or --mode 2" >&2; exit 2; }
            if [[ -n ${XIN2_ACCEPT_MODE:-} && $XIN2_ACCEPT_MODE != "$2" ]]; then
                echo "Conflicting modes. Use the matching wrapper or the handflight entry." >&2
                exit 2
            fi
            export PX4_PARAM_RSLS_ARCH_MODE="$2"
            shift 2 ;;
        --air-spawn) air_spawn=deferred; shift ;;
        --isolated-test) export RSLS_SITL_TEST_GCS=1; shift ;;
        --no-air-truth) export RSLS_SIM_AIR_TRUTH=0; shift ;;
        --baro-bias-m) export RSLS_SIM_BARO_BIAS_M="${2:?missing air pressure altitude offset}"; shift 2 ;;
        --pitot-freeze-mps) export RSLS_SIM_PITOT_FREEZE_M_S="${2:?missing pitot freeze speed}"; shift 2 ;;
        --fault-at-s) export RSLS_SIM_FAULT_AT_S="${2:?missing fault start second}"; shift 2 ;;
        --speed) speed="${2:?missing speed}"; shift 2 ;;
        --no-dashboard) dashboard=0; shift ;;
        --qgc-ip) qgc_ip="${2:?missing QGC address}"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        --run-dir) work="${2:?missing run directory}"; shift 2 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

entry=$(cd -- "$(dirname -- "$0")" && pwd)
assets=$(dirname -- "$entry")/assets
# shellcheck source=scripts/workspace-env.sh
source "$entry/workspace-env.sh"
workspace="$WS_ROOT"
export RSLS_PROPULSION_CONFIG="${RSLS_PROPULSION_CONFIG:-$WS_ROOT/plant/generated/propulsion_6s.json}"
# Preserve the runway fixture's 20% stick-travel guard across the session,
# including an air seed. The dedicated test value takes priority over
# inherited PX4_PARAM_* defaults. RSLS_THR_MAX limits motor duty separately.
export PX4_PARAM_RSLS_THR_CMD_MAX="${XIN0_TEST_THR_CAP:-0.20}"
if [[ -n ${XIN2_ACCEPT_MODE:-} ]]; then
    [[ ${RSLS_SITL_TEST_GCS:-0} == 1 && $XIN2_ACCEPT_MODE =~ ^[12]$ ]] ||
        { echo "Isolated fixtures require MODE 1 or 2" >&2; exit 2; }
    export PX4_PARAM_RSLS_ARCH_MODE="$XIN2_ACCEPT_MODE"
fi
# shellcheck source=scripts/faithful-params.sh
source "$entry/faithful-params.sh"
if [[ "$RSLS_AERO_PROFILE" != new-rear-wing ]]; then
    echo "Xin2 requires RSLS_AERO_PROFILE=new-rear-wing" >&2
    exit 2
fi
python3 - "$speed" <<'CHECK_FAULTS'
import math
import os
import sys
try:
    speed = float(sys.argv[1])
except ValueError:
    speed = 0.
if not math.isfinite(speed) or speed <= 0:
    raise SystemExit("speed must be a positive finite number")
for name, low, high in (
    ("PX4_PARAM_RSLS_THR_CMD_MAX", 0., 1.),
    ("RSLS_SIM_BARO_BIAS_M", -100., 100.),
    ("RSLS_SIM_PITOT_FREEZE_M_S", 0., 100.),
    ("RSLS_SIM_FAULT_AT_S", 0., 86400.),
):
    if name in os.environ:
        try:
            value = float(os.environ[name])
        except ValueError:
            raise SystemExit(f"Invalid {name}") from None
        if not math.isfinite(value) or not low <= value <= high:
            raise SystemExit(f"Invalid {name}")
CHECK_FAULTS
export XIN0_PAYLOAD_KG=2 XIN0_RUNTIME="$workspace"
scripts="$WS_ROOT/external_deps/scripts"
pxbuild="$workspace/build-sitl"
pxbin="$pxbuild/bin/px4"
world="$assets/worlds/xin0_payload_$XIN0_PAYLOAD_KG.sdf"
plugin="$XIN0_RUNTIME/build-gazebo"
[[ -x "$pxbin" && -d "$pxbuild/etc" && -f "$plugin/libXin0LegacyGround.so" ]] ||
    { echo 'SITL build or frozen aerodynamic plugin missing' >&2; exit 2; }
[[ -f "$world" && -d "$assets/models/xin0_legacy_payload_$XIN0_PAYLOAD_KG" ]] ||
    { echo 'Isolated ground takeoff assets missing' >&2; exit 2; }
pxbin=$(realpath -- "$pxbin")
pxbuild=$(realpath -- "$pxbuild")
export PATH="$pxbuild/bin:$PATH"
exec 9>"$workspace/handflight.lock"
flock -n 9 || { echo 'A Chainwing flight session is already running' >&2; exit 2; }
# Inspect argv, independent of the username, installation prefix and spaces.
python3 "$workspace/tools/sitl_session.py" check-free
gateway=$(ip -4 route show default | awk '$2=="via" {print $3; exit}')
if [[ "${RSLS_SITL_TEST_GCS:-0}" == 1 ]]; then
    qgc_ip="${qgc_ip:-127.0.0.1}"
    [[ $qgc_ip == 127.0.0.1 ]] || { echo "Test GCS must use 127.0.0.1" >&2; exit 2; }
else
    qgc_ip="${qgc_ip:-${gateway:-127.0.0.1}}"
fi
python3 -c 'import ipaddress,sys; ipaddress.IPv4Address(sys.argv[1])' "$qgc_ip"
wsl_ip=$(ip -4 route get "$qgc_ip" | awk '{for(i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}')
if [[ -z "$work" ]]; then
    mkdir -p "$workspace/runs"
    work=$(mktemp -d "$workspace/runs/handflight.XXXXXX")
else
    mkdir -- "$work"
fi
work=$(realpath -- "$work")
cp -a "$pxbuild/etc" "$work/etc"
export RSLS_XIN1_BUS="$work/xin1-samples.bin"
(umask 077; truncate -s 16384 "$RSLS_XIN1_BUS")
export XIN0_GROUND_TRUTH="$work/xin0_truth.csv"

export GZ_IP=127.0.0.1
GZ_PARTITION="ground-$(basename "$work")-$$"
export GZ_PARTITION
export GZ_SIM_SYSTEM_PLUGIN_PATH="$plugin"
export GZ_SIM_RESOURCE_PATH="$assets/models"
export RSLS_CAN_GROUP="${RSLS_CAN_GROUP:-239.0.0.1}"
export RSLS_CAN1_RX_PORT="${RSLS_CAN1_RX_PORT:-19501}" RSLS_CAN1_TX_PORT="${RSLS_CAN1_TX_PORT:-19401}"
export RSLS_CAN2_RX_PORT="${RSLS_CAN2_RX_PORT:-19502}" RSLS_CAN2_TX_PORT="${RSLS_CAN2_TX_PORT:-19402}"
export PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=chainwing_ground_takeoff PX4_SYS_AUTOSTART=40099 PX4_SIMULATOR=gz
export PX4_SIM_SPEED_FACTOR="$speed" CHAINWING_AIR_SPAWN="$air_spawn"
export RSLS_SITL_GCS_ISOLATION=1 RSLS_SITL_PHASE_SYNC=1
# [Chainwing Xin2] 与 40099 实板一致，不在仿真放宽滚转故障门限。
export PX4_PARAM_FD_FAIL_R=60 PX4_PARAM_FD_FAIL_R_TTRI=0.3
# CAN routing 0 mirrors both lanes. It is independent of RSLS_ARCH_MODE.
if [[ -n "${XIN2_ACCEPT_MODE:-}" ]]; then
    export PX4_PARAM_RSLS_CAN_MODE=0
    export PX4_PARAM_RSLS_V_NOM_NEW=15 PX4_PARAM_RSLS_Q_MIN_NEW=0.35 PX4_PARAM_RSLS_Q_MAX_NEW=1.85
    export PX4_PARAM_RSLS_LIFT_V_LO=15 PX4_PARAM_RSLS_LIFT_V_HI=24.5
    export PX4_PARAM_RSLS_TO_ROT_MS=14 PX4_PARAM_RSLS_TO_ACT_MS=14.8
    # Keep runway sensing independent. Use the loaded firmware's Hold defaults.
    export PX4_PARAM_RSLS_TO_GND_MS=13.5
    export PX4_PARAM_RSLS_USE_AIRSLT="${RSLS_SIM_AIR_TRUTH:-1}"
fi
export PX4_PARAM_RSLS_THR_MAX=1.0 PX4_PARAM_RSLS_WD_GLIDE=0.045 PX4_PARAM_RSLS_WD_HOLD_S=4.0

export PX4_PARAM_RSLS_WD_W_ROLL=0
export RSLS_QGC_IP="$qgc_ip" RSLS_MANUAL_TLM_PORT=19851
export PX4_PARAM_COM_DISARM_PRFLT=-1 PX4_PARAM_COM_DISARM_LAND=-1
export PX4_PARAM_SENS_EN_ARSPDSIM=0 PX4_PARAM_SENS_EN_MAGSIM=0
export PX4_PARAM_SDLOG_MODE=2
export PX4_PARAM_COM_RC_IN_MODE=1

pids=()
recorder_pid=
scrape_pid=
warning_pid=
stop_groups() {
    local pid attempt pending
    for pid; do
        kill -TERM -- "-$pid" 2>/dev/null || kill -TERM -- "$pid" 2>/dev/null || true
    done

    # A stuck Gazebo process must not prevent the recorder from flushing.
    for ((attempt=0; attempt<40; ++attempt)); do
        pending=0
        for pid; do
            if kill -0 -- "-$pid" 2>/dev/null || kill -0 "$pid" 2>/dev/null; then
                pending=1
                break
            fi
        done
        (( pending )) || break
        sleep .1
    done
    for pid; do
        if kill -0 -- "-$pid" 2>/dev/null || kill -0 "$pid" 2>/dev/null; then
            echo "Force-stopping unresponsive run process $pid" >&2
            kill -KILL -- "-$pid" 2>/dev/null || kill -KILL -- "$pid" 2>/dev/null || true
        fi
        wait "$pid" 2>/dev/null || true
    done
}
cleanup() {
    trap - EXIT
    trap '' INT TERM
    if [[ -n "$warning_pid" ]]; then stop_groups "$warning_pid"; fi
    stop_groups "${pids[@]}"
    if [[ -n "$recorder_pid" ]]; then stop_groups "$recorder_pid"; fi
    if [[ -n "$scrape_pid" ]]; then stop_groups "$scrape_pid"; fi
    python3 "$workspace/tools/sitl_session.py" cleanup-sockets "$work" || echo "Socket cleanup failed" >&2
    rm -f -- "$work/can.sock"
    touch "$work/stopped"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

python3 - "$world" "$work/world.sdf" "$speed" "$qgc_ip" "$wsl_ip" "$pxbin" <<'PY'
from hashlib import file_digest
from pathlib import Path
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
source, target, speed, qgc, wsl, binary = sys.argv[1:]
speed = float(speed)
if not (math.isfinite(speed) and speed > 0):
    raise SystemExit("speed must be a positive finite number")
data = ET.parse(source)
data.find('./world/physics/real_time_factor').text = str(speed)
if data.find('./world').get('name') != 'chainwing_ground_takeoff':
    raise SystemExit('The selected simulation world is not the isolated ground takeoff world')
work = Path(target).parent
spawn_air = os.environ['CHAINWING_AIR_SPAWN'] == 'deferred'
air_seed_pitch_deg = None
if spawn_air:
    # Translating the model to altitude cannot be accompanied by an unmeasured
    # rotation: EKF2 has already aligned on the runway and uses gyro increments.
    payload = f"xin0_legacy_payload_{os.environ['XIN0_PAYLOAD_KG']}"
    aircraft = next(node for node in data.findall('./world/include')
                    if node.findtext('uri') == f'model://{payload}')
    _, _, _, roll, pitch, yaw = map(float, aircraft.findtext('pose').split())
    if abs(roll) > 1e-6 or not math.isclose(yaw, math.pi / 2, abs_tol=1e-6):
        raise SystemExit('Air-start fixture requires the runway roll and heading used by the seed plugin')
    model = ET.parse(Path(source).parent.parent / 'models' / payload / 'model.sdf')
    seed_plugin = model.find("./model/plugin[@name='xin0::LegacyGround']")
    seed_plugin.find('air_pitch').text = repr(-pitch)
    seed_plugin.find('air_speed').text = '15'
    test_height = os.environ.get('CHAINWING_TEST_AIR_HEIGHT_M')
    if test_height is not None:
        value = float(test_height)
        if not (2. <= value <= 100.):
            raise SystemExit('Invalid air-start fixture height')
        seed_plugin.find('air_height').text = repr(value)
    air_seed_pitch_deg = math.degrees(-pitch)
    run_model = work / 'air_seed_model.sdf'
    model.write(run_model, encoding='utf-8', xml_declaration=True)
    aircraft.find('uri').text = run_model.resolve().as_uri()
data.write(target, encoding='utf-8', xml_declaration=True)
rc = work/'etc/init.d-posix/px4-rc.mavlink'
text = rc.read_text()
old = 'else\n\tmavlink start -x -u $udp_gcs_port_local -r 4000000 -f\nfi'
if text.count(old) != 1:
    raise SystemExit('Original GCS startup layout changed')
isolate_test_gcs = os.environ.get('RSLS_SITL_TEST_GCS') == '1'
gcs_local, gcs_remote = (18670, 14650) if isolate_test_gcs else (18570, 14550)
if isolate_test_gcs:
    local_ports = 'udp_gcs_port_local=$((18570+px4_instance))'
    if text.count(local_ports) != 1:
        raise SystemExit('Original GCS startup port layout changed')
    text = text.replace(local_ports, local_ports + '\n'
                        'if [ "$px4_instance" = "0" ]; then\n'
                        '    udp_gcs_port_local=18670\n'
                        'fi', 1)
text = text.replace(old, 'else\n\tmavlink start -x -u $udp_gcs_port_local -r 4000000 -f'
                    f' -t "$RSLS_QGC_IP" -o {gcs_remote}\nfi', 1)
rc.write_text(text)
# The default EKF timestamp poll is slower than the 6 ms publisher in this world.
# In the isolated verification fixture wake the logger on the gyro, independent of the estimator.
if isolate_test_gcs and os.getenv('XIN2_ACCEPT_MODE') == '2':
    start_path = work/'etc/init.d-posix/rcS'
    start_text = start_path.read_text()
    before = 'set LOGGER_ARGS "-p ekf2_timestamps"'
    if start_text.count(before) != 1:
        raise SystemExit('Unexpected SITL logger startup layout')
    start_path.write_text(start_text.replace(before, 'set LOGGER_ARGS "-p vehicle_angular_velocity"', 1))
with (work/'etc/init.d-posix/rcS').open('a') as file:
    # [Chainwing Xin2] 纯固件验收省略全五板遥测助手，手飞默认照常启用只读遥测。
    if not (isolate_test_gcs and os.getenv('XIN2_NATIVE_ONLY') == '1'):
        file.write('\nrsls_manual_tools start "$px4_instance" "$RSLS_MANUAL_TLM_PORT"\n')
    file.write('if [ "$px4_instance" = "0" ]; then\n'
               '    commander mode stabilized\n'
               'fi\n')

def digest(path):
    with open(path, 'rb') as stream:
        return file_digest(stream, 'sha256').hexdigest()

session = dict(spawn='air' if spawn_air else 'ground', speed=speed, qgc=qgc, wsl=wsl,
               air_seed_pitch_deg=air_seed_pitch_deg,
               runway_height_m=float(data.findtext('./world/include/pose').split()[2]),
               gz_partition=os.environ['GZ_PARTITION'],
               telemetry_port=int(os.environ['RSLS_MANUAL_TLM_PORT']), locked_airdrop=False,
               ground_world_sha256=digest(source), ground_source_world=source, binary=binary,
               binary_sha256=digest(binary), integral_gate=[1, 0, 0, 0, 0],
               ekf2_att_lock=[3, 7, 7, 7, 7])
if isolate_test_gcs:
    session['test_gcs_ports'] = [gcs_local, gcs_remote]
else:
    session['qgc_ports'] = [gcs_local, gcs_remote]
session.update(airframe='xin2', aero=os.environ['RSLS_AERO_PROFILE'],
               arch_mode=int(os.environ['PX4_PARAM_RSLS_ARCH_MODE']),
               params={k[10:]:v for k,v in os.environ.items() if k.startswith('PX4_PARAM_RSLS_')})
session['sensor_faults'] = {k: os.environ[k] for k in (
    'RSLS_SIM_AIR_TRUTH', 'RSLS_SIM_BARO_BIAS_M', 'RSLS_SIM_PITOT_FREEZE_M_S', 'RSLS_SIM_FAULT_AT_S')
    if k in os.environ}
session['physical_step_ms'] = 1000. * float(data.findtext('./world/physics/max_step_size'))
session['gazebo_plugin_sha256'] = digest(Path(os.environ['XIN0_RUNTIME']) / 'build-gazebo/libXin0LegacyGround.so')
session['payload_kg'] = int(os.environ['XIN0_PAYLOAD_KG'])
session['throttle_cmd_max'] = float(os.environ['PX4_PARAM_RSLS_THR_CMD_MAX'])
(work/'session.json').write_text(json.dumps(session, indent=2))
PY
printf 'GZ_IP=%s\nGZ_PARTITION=%s\n' "$GZ_IP" "$GZ_PARTITION" >"$work/gz.env"
printf '%s\n' "$$" >"$work/launcher.pid"
echo "Xin2 MODE $PX4_PARAM_RSLS_ARCH_MODE run directory $work"
if [[ "${RSLS_SITL_TEST_GCS:-0}" == 1 ]]; then
    echo "C0 test MAVLink $wsl_ip:18670 → $qgc_ip:14650"
else
    echo "C0 MAVLink $wsl_ip:18570 → QGC $qgc_ip:14550"
fi

setsid python3 "$scripts/record_stage5_envelope.py" "$work/envelope.csv" "$work/envelope.ready" \
    >"$work/envelope.log" 2>&1 9>&- &
recorder_pid=$!
for i in $(seq 1 50); do
    if [[ -f "$work/envelope.ready" ]]; then break; fi
    kill -0 "$recorder_pid"
    if [[ "$i" == 50 ]]; then echo 'Envelope recorder failed to subscribe' >&2; exit 1; fi
    sleep .1
done

setsid python3 "$scripts/can_fault_injector.py" --socket "$work/can.sock" \
    --input "$RSLS_CAN1_TX_PORT" "$RSLS_CAN2_TX_PORT" --output "$RSLS_CAN1_RX_PORT" "$RSLS_CAN2_RX_PORT" \
    serve >"$work/can.log" 2>&1 9>&- &
pids+=("$!")
setsid python3 "$entry/record_contacts_xin0.py" "$work/scrapes.csv" "$work/scrapes.ready" \
    --wheel-output "$work/wheel_contacts.csv" \
    >"$work/scrapes.log" 2>&1 9>&- &
scrape_pid=$!
setsid gz sim --seed 1204 -v 3 -s -r "$work/world.sdf" >"$work/gazebo.log" 2>&1 9>&- &
pids+=("$!")
for i in $(seq 1 50); do
    if [[ -S "$work/can.sock" && -f "$work/scrapes.ready" ]] && gz topic -l | grep -Fx '/chainwing/envelope_status' >/dev/null; then break; fi
    kill -0 "${pids[0]}" "${pids[1]}" "$scrape_pid"
    if [[ "$i" == 50 ]]; then echo 'Ground world, scrape recorder, or CAN transport failed to start' >&2; exit 1; fi
    sleep .2
done
if (( !headless )); then
    # WSLg provides X11. Ogre needs a native window for the Gazebo GUI.
    if [[ -n ${WSL_DISTRO_NAME:-} && -n ${DISPLAY:-} && -z ${QT_QPA_PLATFORM:-} ]]; then
        export QT_QPA_PLATFORM=xcb
    fi
    setsid gz sim -g >"$work/gui.log" 2>&1 9>&- &
    gui_pid=$!
    pids+=("$gui_pid")
fi

unset PX4_PARAM_EKF2_GRAV_GND PX4_PARAM_EKF2_HGT_ATT_BLK
roles=(c0 f1 f2 r1 r2)
for b in 0 1 2 3 4; do
    board="$work/board$b"
    mkdir -p "$board"
    ln -s "$work/etc" "$board/etc"
    px_environment=(env
        PX4_GZ_MODEL_NAME="chainwing_${roles[$b]}" PX4_PARAM_RSLS_BOARD_ID="$b"
        PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_HGT_REF=0 PX4_PARAM_COM_ARM_WO_GPS=1
        PX4_PARAM_EKF2_ATT_LOCK="$((b == 0 ? 3 : 7))"
    )
    if ((b == 0)); then
        px_environment+=(
            PX4_PARAM_COM_RC_IN_MODE=1 PX4_PARAM_SYS_HAS_GPS=1 PX4_PARAM_EKF2_BARO_CTRL=1
            PX4_PARAM_EKF2_ARSP_THR=8 PX4_PARAM_EKF2_FUSE_BETA=1 PX4_PARAM_ASPD_PRIMARY=1
            PX4_PARAM_ASPD_FALLBACK_GW=0 PX4_PARAM_EKF2_MAG_TYPE=6
            PX4_PARAM_EKF2_EV_CTRL=0 PX4_PARAM_RSLS_INT_GATE_EN=1
            PX4_PARAM_RSLS_CAL_CH="${XIN0_CAL_CHANNEL:-6}"
        )
    else
        px_environment+=(
            PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_SYS_HAS_NUM_ASPD=0 PX4_PARAM_EKF2_BARO_CTRL=0
            PX4_PARAM_EKF2_MAG_TYPE=5 PX4_PARAM_SYS_HAS_MAG=0 PX4_PARAM_SYS_HAS_BARO=0
            PX4_PARAM_RSLS_INT_GATE_EN=0
        )
    fi
    setsid "${px_environment[@]}" "$pxbin" -d -i "$b" -w "$board" >"$board/px4.log" 2>&1 9>&- &
    pids+=("$!")
done
printf '%s\n' "${pids[@]}" "$recorder_pid" "$scrape_pid" >"$work/children.pids"
for i in $(seq 1 160); do
    done_count=0
    for b in 0 1 2 3 4; do
        if grep -q 'Startup script returned successfully' "$work/board$b/px4.log"; then ((++done_count)); fi
    done
    if (( done_count == 5 )); then break; fi
    for pid in "${pids[@]}" "$recorder_pid" "$scrape_pid"; do kill -0 "$pid"; done
    if [[ "$i" == 160 ]]; then echo 'Five PX4 instances failed to start' >&2; exit 1; fi
    sleep .25
done
if ((!headless)); then
    # Scope the camera calls to this run's Gazebo partition.
    timeout 3s gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \
        --timeout 2000 --req 'data: "chainwing_5seg"' >>"$work/camera.log" 2>&1 || true
    timeout 3s gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean \
        --timeout 2000 --req 'x: -6 y: -1 z: 2.4' >>"$work/camera.log" 2>&1 || true
fi
if [[ -n "${RSLS_HAND_FLY_WARN:-}" ]]; then
    setsid python3 -u "$RSLS_HAND_FLY_WARN" "$work/xin0_truth.csv" "$work/flight-warnings.log" 9>&- &
    warning_pid=$!
fi
python3 "$workspace/tools/sitl_session.py" check-boards "$work" "$PX4_PARAM_RSLS_ARCH_MODE"
# The GUI or a recorder may have exited during camera and board setup.
for pid in "${pids[@]}" "$recorder_pid" "$scrape_pid"; do
    if ! kill -0 "$pid" 2>/dev/null; then
        if [[ "$pid" == "${gui_pid:-}" ]]; then
            echo "Gazebo GUI stopped. Check $work/gui.log or use --headless." >&2
        else
            echo "SITL child $pid exited before readiness. Check logs in $work." >&2
        fi
        exit 1
    fi
done
touch "$work/ready"
echo "Five PX4 SITL instances ready"
if [[ "${RSLS_SITL_TEST_GCS:-0}" != 1 ]]; then
    python3 "$workspace/tools/sim_switch.py" status --run "$work" || true
fi
if ((dashboard)) && [[ -t 0 && -t 1 ]]; then
    python3 "$scripts/flight_test_dashboard.py" --run-dir "$work"
else
    wait -n "${pids[@]}" "$recorder_pid" "$scrape_pid"
fi

