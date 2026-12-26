#!/usr/bin/env python3
"""Short, disarmed five-board Gazebo/PX4 ground check. No RC or arm commands."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time

from sitl_session import BOARDS, ROOT, board_mode, instances, px4, read_session


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def wait_until(predicate, proc, timeout=60):
    end = time.monotonic() + timeout
    while not predicate():
        require(proc.poll() is None, f"launcher exited ({proc.returncode})")
        require(time.monotonic() < end, "timeout waiting for SITL")
        time.sleep(.2)


def read_topic(board, topic):
    text = px4(board, "listener", topic, "-n", "1")
    return dict(re.findall(r"^\s+(\w+):\s+(\S+)", text, re.MULTILINE))


def verify_live(run, mode):
    session = read_session(run)
    require(session["arch_mode"] == mode, "wrong session architecture")
    require(session.get("test_gcs_ports") == [18670, 14650] and session["qgc"] == "127.0.0.1",
            "unexpected test link")
    require(session["throttle_cmd_max"] == .20, "session guard mismatch")
    modes, masks = [], []
    for i in BOARDS:
        modes.append(board_mode(i))
        require(int(px4(i, "param", "show", "-q", "RSLS_ARCH_MODE")) == mode, "parameter mismatch")
        cap = float(px4(i, "param", "show", "-q", "RSLS_THR_CMD_MAX"))
        require(abs(cap - .20) < 1.e-6, "loaded throttle guard mismatch")
        status = read_topic(i, "rsls_can_status")
        require(int(status["board_id"]) == i, "wrong board ID")
        masks.append(int(status["heartbeat_mask"]))
        require(read_topic(i, "actuator_armed")["armed"] in ("0", "False"), "unexpected arming")
    require(modes == [mode] * 5 and masks == [31] * 5, f"modes={modes}, masks={masks}")
    print(subprocess.check_output([str(ROOT / "run_chainwing_handflight.sh"),
          "--status", "--run", str(run)], text=True, timeout=15).strip())
    return dict(mode=mode, boards=modes, heartbeat=masks, throttle_cap=.20,
                spawn=session["spawn"], speed=session["speed"], disarmed=True)


def verify_truth(run, seconds):
    with (run / "xin0_truth.csv").open() as stream:
        reader = csv.reader(stream)
        header = next(reader)
        rows = list(reader)
    require(len(rows) >= 2 and all(len(r) == len(header) for r in rows), "incomplete truth CSV")
    require(all(math.isfinite(float(v)) for r in rows for v in r), "non-finite truth")
    t = [float(row[header.index("time_s")]) for row in rows]
    require(all(x < y for x, y in zip(t, t[1:])) and t[-1] >= seconds, "truth time did not advance")
    require(any(int(row[header.index("input_mask")]) == 31 for row in rows), "missing actuator topics")
    return dict(truth_rows=len(rows), truth_columns=len(header), sim_s=t[-1])


def verify_switches(run, proc, initial):
    """Exercise only this temporary simulation, with Commander disarmed."""
    invalid = (0, -1, 257, 3)
    changes = []
    for raw in (1, 0, 1, -1, 1, 257, 1, 3, 1, 2, initial):
        require(read_session(run).get("test_gcs_ports") == [18670, 14650], "unexpected session")
        for board in BOARDS:
            require(read_topic(board, "actuator_armed")["armed"] in ("0", "False"), "unexpected arming")
            px4(board, "param", "set", "RSLS_ARCH_MODE", str(raw))
        expected = 1 if raw == 1 else 2
        wait_until(lambda: all(board_mode(i) == expected for i in BOARDS), proc, 15)
        changes.append([raw, expected])
    for board in BOARDS:
        log = (run / f"board{board}/px4.log").read_text(errors="replace")
        for raw in invalid:
            require(f"RSLS_ARCH_MODE={raw} invalid" in log, f"missing warning, board {board}, value {raw}")
    return dict(transitions=changes, verified_warnings=len(invalid) * len(BOARDS))


def smoke(mode, seconds, speed, air_spawn=False, check_switches=False, save_dir=None):
    with tempfile.TemporaryDirectory(prefix="chainwing-xin2-", dir="/tmp") as temp:
        run = Path(temp) / "run"
        cmd = [str(ROOT / f"scripts/run_xin2_mode{mode}.sh"), "--run-dir", str(run), "--speed", str(speed)]
        if air_spawn:
            cmd.append("--air-spawn")
        env = dict(os.environ)
        for key in ("XIN0_TEST_THR_CAP", "XIN2_ACCEPT_TRACE", "RSLS_SIM_OFFLINE_BUS", "RSLS_HAND_FLY_WARN"):
            env.pop(key, None)
        log = Path(temp) / "launcher.log"
        try:
            with log.open("w") as out:
                proc = subprocess.Popen(cmd, cwd=ROOT, stdin=subprocess.DEVNULL,
                                        stdout=out, stderr=subprocess.STDOUT, env=env,
                                        start_new_session=True)
                try:
                    wait_until(lambda: (run / "ready").is_file(), proc, 90)
                    trace = run / "xin0_truth.csv"

                    def long_enough():
                        if not trace.exists():
                            return False
                        with trace.open("rb") as stream:
                            stream.seek(max(0, trace.stat().st_size - 8192))
                            lines = stream.read().split(b"\n")
                        return len(lines) > 2 and float(lines[-2].split(b",")[0]) >= seconds

                    wait_until(long_enough, proc, max(90, 20 * seconds / min(speed, 1.)))
                    result = verify_live(run, mode)
                    if check_switches:
                        result.update(verify_switches(run, proc, mode))
                        verify_live(run, mode)
                    require(result["speed"] == speed and result["spawn"] == ("air" if air_spawn else "ground"),
                            "launcher arguments not propagated")
                finally:
                    proc.terminate()
                    proc.wait(timeout=35)
            require((run / "stopped").is_file(), "launcher cleanup incomplete")
            require(not any(instances()), "PX4 processes remain")
            children = (run / "children.pids").read_text().split()
            require(not any(Path("/proc", pid).exists() for pid in children), "SITL child remains")
            result.update(verify_truth(run, seconds))
            result["children_left"] = 0
            if save_dir:
                # Copy only completed evidence. Keep live sockets and PX4 instances on Linux.
                save_dir.mkdir(parents=True, exist_ok=True)
                dest = Path(tempfile.mkdtemp(prefix=f"mode{mode}-", dir=save_dir))
                for path in [log, run / "xin0_truth.csv", run / "session.json", run / "gazebo.log",
                             *(run / f"board{i}/px4.log" for i in BOARDS)]:
                    if path.is_file():
                        name = path.name if path.name != "px4.log" else path.parent.name + "-px4.log"
                        shutil.copyfile(path, dest / name)
                (dest / "result.json").write_text(json.dumps(result, indent=2) + "\n")
                print("Saved smoke evidence to", dest)
            return result
        except BaseException:
            for file in [log, run / "board0/px4.log", run / "gazebo.log", run / "can.log",
                         run / "scrapes.log", run / "envelope.log"]:
                if file.is_file():
                    print(file.name, file.read_text(errors="replace")[-1800:], file=sys.stderr)
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", type=int, choices=(1, 2), help="default: run both, MODE 2 first")
    parser.add_argument("--seconds", type=float, default=3, help="minimum Gazebo simulation time")
    parser.add_argument("--speed", type=float, default=1.)
    parser.add_argument("--air-spawn", action="store_true", help="prepare a deferred seed, never release it")
    parser.add_argument("--check-switches", action="store_true",
                        help="exercise mode transitions and verify invalid-value warnings on disarmed SITL")
    parser.add_argument("--save-dir", type=Path, default=os.environ.get("CHAINWING_SMOKE_RESULTS"),
                        help="optional directory for per-run truth CSV, session data and logs")
    args = parser.parse_args()
    if not (1 <= args.seconds <= 60 and .1 <= args.speed <= 5):
        parser.error("use 1..60 simulation seconds and 0.1..5 speed")
    for mode in [args.mode] if args.mode else [2, 1]:
        print(json.dumps(smoke(mode, args.seconds, args.speed, args.air_spawn, args.check_switches,
                               args.save_dir)), flush=True)


if __name__ == "__main__":
    main()
