#!/usr/bin/env python3
"""Use a verified Xin2 SITL run's C0 loopback endpoint for calibration or mode switching."""
from argparse import ArgumentParser
from pathlib import Path
import socket
import subprocess
import time

from pymavlink.dialects.v20 import common as mav
from sitl_session import read_session, board_mode

ROOT=Path(__file__).resolve().parents[1]


def simulation_time(trace):
    with trace.open("rb") as stream:
        length = stream.seek(0, 2)
        stream.seek(max(0, length - 8192))
        rows = stream.read().split(b"\n")
    for row in reversed(rows[1:-1]):
        try:
            return float(row.split(b",", 1)[0])
        except ValueError:
            continue
    raise RuntimeError(f"No complete Gazebo time sample in {trace}")


def send_zero_switch(tx, run):
    trace = run / "xin0_truth.csv"
    channels = [65535] * 8
    def send(pwm):
        channels[5] = pwm
        tx.rc_channels_override_send(1, 1, *channels)

    try:
        for pwm, seconds in ((1000, .25), (1900, 3.25), (1000, .50)):
            sim = simulation_time(trace)
            end = sim + seconds
            last_progress = time.monotonic()
            while sim < end:
                send(pwm)
                time.sleep(.026)
                current = simulation_time(trace)
                if current > sim:
                    sim = current
                    last_progress = time.monotonic()
                elif (run / "stopped").exists() or time.monotonic() - last_progress > 12.:
                    raise RuntimeError("Gazebo time stopped before the CH6 pulse completed")
    finally:
        send(1000)


PHASES = {0: "Disabled", 1: "GroundRoll", 2: "RotateClimb", 3: "Active", 4: "Hold"}


def topic_value(topic, field):
    listener = ROOT/"build-sitl/bin/px4-listener"
    result = subprocess.run([str(listener), "--instance", "0", topic, "-n", "1"],
                            capture_output=True, text=True, timeout=2.5, check=True)
    for line in result.stdout.splitlines():
        key, separator, value = line.strip().partition(":")
        if separator and key == field:
            return int(value.strip().split()[0], 0)
    raise RuntimeError(f"{topic}.{field} currently unavailable")


def show_status():
    values = []
    for topic, field in (("rsls_can_status", "heartbeat_mask"),
                         ("rsls_zero_cal_status", "applied_mask"),
                         ("rsls_integral_gate_status", "takeoff_phase")):
        try:
            values.append(topic_value(topic, field))
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
            values.append(None)
    mask, calibration, phase = values
    can = f"{mask} ({(mask & 31).bit_count()}/5)" if mask is not None else "等待数据"
    zero = f"{(calibration & 31).bit_count()}/5" if calibration is not None else "等待数据"
    phase_name = PHASES.get(phase, "等待数据")
    print(f"五板 CAN 掩码 {can} | 已应用零位 {zero} | 起飞门控 {phase_name}")


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("command",choices=("zero","manual","stabilized","disarm","status"))
    parser.add_argument("--run",type=Path,help="live Xin2 SITL run directory")
    args=parser.parse_args()
    run=args.run
    if run is None:
        candidates = []
        for marker in (ROOT / "runs").glob("*/ready"):
            try:
                read_session(marker.parent)
            except (ValueError, KeyError, OSError, RuntimeError):
                continue
            candidates.append(marker.parent)
        if len(candidates)!=1: parser.error("expected one running Xin2 simulation")
        run=candidates[0]
    run=run.resolve()
    try:
        data = read_session(run)
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        parser.error(str(exc))
    if args.command == "status":
        print("Xin2 | C0 F1 F2 R1 R2 | MODE", *(board_mode(b) for b in range(5)))
        show_status()
        return
    port=(data.get("test_gcs_ports") or data["qgc_ports"])[0]
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.connect(("127.0.0.1",port))
        class Datagram:
            def write(self,payload):
                return sock.send(payload)
        tx=mav.MAVLink(Datagram(),srcSystem=252,srcComponent=190)
        if args.command=="zero":
            send_zero_switch(tx, run)
            print("CH6 零位脉冲已结束。")
            show_status()
        elif args.command=="disarm":
            tx.command_long_send(1,1,mav.MAV_CMD_COMPONENT_ARM_DISARM,0,0,0,0,0,0,0,0)
        else:
            mode=7 if args.command=="stabilized" else 1
            tx.command_long_send(1,1,mav.MAV_CMD_DO_SET_MODE,0,mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                 mode,0,0,0,0,0)


if __name__=="__main__":
    main()
