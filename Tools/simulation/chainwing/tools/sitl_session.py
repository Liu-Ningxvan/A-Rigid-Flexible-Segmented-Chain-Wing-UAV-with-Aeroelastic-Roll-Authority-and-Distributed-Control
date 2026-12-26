"""Verify local five-board Xin2 SITL processes without relying on a home directory."""
import argparse
import json
import os
import stat
from pathlib import Path
import re
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
BIN = ROOT / "build-sitl/bin"
BOARDS = range(5)


def instances():
    """Yield server processes only. PX4 client command symlinks are not servers."""
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            args = [s.decode(errors="surrogateescape") for s in
                    (proc / "cmdline").read_bytes().split(b"\0") if s]
            if not args or Path(args[0]).name != "px4":
                continue
            board = int(args[args.index("-i") + 1]) if "-i" in args else 0
            if board in BOARDS:
                yield board, proc, args
        except (OSError, ValueError, IndexError):
            continue


def socket_ids():
    sockets = {}
    for i in BOARDS:
        path = Path("/tmp") / f"px4-sock-{i}"
        try:
            entry = path.lstat()
            if stat.S_ISSOCK(entry.st_mode) and entry.st_uid == os.getuid():
                sockets[str(i)] = [entry.st_dev, entry.st_ino, entry.st_ctime_ns]
        except FileNotFoundError:
            continue
    return sockets


def cleanup_sockets(run):
    # PX4 may leave Unix socket names after SIGTERM. Never touch a live
    # server or a path that has been reused since we verified the children.
    record = run / "px4-sockets.json"
    if not record.is_file() or any(instances()):
        return
    owned = json.loads(record.read_text())
    active = Path("/proc/net/unix").read_text().split()
    for board, identity in socket_ids().items():
        path = Path("/tmp") / f"px4-sock-{board}"
        if identity == owned.get(board) and str(path) not in active:
            path.unlink(missing_ok=True)


def read_session(run, ready=True):
    """Refuse stale metadata, wrong binaries, or sessions without our five child processes."""
    # [Chainwing Xin2] 与启动器 realpath 对齐，工作目录可链接至内存盘，仍核对 PID、可执行文件和五个板目录。
    run = run.resolve(strict=True)
    if (ready and not (run / "ready").is_file()) or (run / "stopped").exists():
        raise RuntimeError("Expected a live Xin2 SITL session")
    data = json.loads((run / "session.json").read_text())
    binary = (BIN / "px4").resolve()
    if (data.get("airframe") != "xin2" or data.get("aero") != "new-rear-wing" or
            data.get("arch_mode") not in (1, 2) or Path(data["binary"]).resolve() != binary):
        raise RuntimeError("Session does not match this Xin2 SITL build")
    ports = data.get("test_gcs_ports") or data.get("qgc_ports")
    if ports not in ([18670, 14650], [18570, 14550]):
        raise RuntimeError("Unexpected C0 SITL port pair")
    children = set((run / "children.pids").read_text().split())
    found = set()
    for board, proc, args in instances():
        if proc.name not in children or "-w" not in args:
            continue
        directory = Path(args[args.index("-w") + 1])
        if directory == run / f"board{board}" and (proc / "exe").resolve() == binary:
            found.add(board)
    if found != set(BOARDS):
        raise RuntimeError(f"Expected five PX4 children in {run}, found boards {sorted(found)}")
    return data


def px4(board, command, *args):
    if board not in BOARDS:
        raise ValueError("Invalid board")
    return subprocess.check_output(
        [str(BIN / f"px4-{command}"), "--instance", str(board), *args],
        text=True, stderr=subprocess.STDOUT, timeout=3).strip()


def board_mode(board):
    status = px4(board, "rsls_dualrate_ctrl", "status")
    match = re.search(r"board (\d+) \| MODE (\d+) \| gyro callbacks (\d+) \| CAN I/O (\w+)", status)
    if not match or int(match[1]) != board or not int(match[3]) or match[4] != "ready":
        raise RuntimeError(f"Board {board} not ready: {status}")
    return int(match[2])


def check_boards(run, mode):
    read_session(run, ready=False)
    (run / "px4-sockets.json").write_text(json.dumps(socket_ids()))
    deadline = time.monotonic() + 18
    while True:
        try:
            modes = [board_mode(i) for i in BOARDS]
            if modes != [mode] * 5:
                raise RuntimeError(f"Expected MODE {mode}, observed {modes}")
            print("Live RSLS modes [C0, F1, F2, R1, R2]", modes)
            return
        except (RuntimeError, subprocess.SubprocessError):
            if time.monotonic() >= deadline:
                raise
            time.sleep(.25)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("check-free")
    cleanup = commands.add_parser("cleanup-sockets")
    cleanup.add_argument("run", type=Path)
    boards = commands.add_parser("check-boards")
    boards.add_argument("run", type=Path)
    boards.add_argument("mode", type=int, choices=(1, 2))
    args = parser.parse_args()
    if args.action == "cleanup-sockets":
        cleanup_sockets(args.run)
    elif args.action == "check-free":
        busy = sorted({board for board, _, _ in instances()})
        if busy:
            raise SystemExit(f"Already running PX4 instances: {busy}")
    else:
        try:
            check_boards(args.run.resolve(), args.mode)
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
            raise SystemExit(str(error)) from None


if __name__ == "__main__":
    main()
