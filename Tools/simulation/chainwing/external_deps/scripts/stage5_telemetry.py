"""Xin2 local SITL telemetry and CAN test controls."""
import json
from pathlib import Path
import socket
import time

from can_fault_injector import multicast

BOARDS = ('C0', 'F1', 'F2', 'R1', 'R2')
MODES = ('DISABLED', 'MANUAL', 'ACRO-Local', 'RESERVED', 'STABILIZED')
WATCHDOG = ('NORMAL', 'FAILSAFE', 'RECOVERY')
FIELDS = (
    'board sim_us armed_us ready armed output_armed mode nav_state mask can1_lost can2_lost '
    'miss_streak miss_total wd attitude_ok alpha s_aero s_thr yaw_raw yaw_common clips input_valid '
    'roll pitch yaw throttle motor0 motor1 servo0 servo1 position_ok input_source airspeed '
    'seq clean_ticks rx_drops local_lock'
).split()
INTEGERS = frozenset((
    'board sim_us armed_us ready armed output_armed mode nav_state mask can1_lost can2_lost '
    'miss_streak miss_total wd attitude_ok clips input_valid position_ok input_source '
    'seq clean_ticks rx_drops local_lock'
).split())


class Telemetry:
    def __init__(self, run):
        self.run = Path(run).resolve()
        self.info = json.loads((self.run / 'session.json').read_text())
        self.socket = multicast('239.0.0.42', self.info['telemetry_port'])
        self.boards = {}
        self.heard = {}

    def sample(self):
        for _ in range(256):
            try:
                data = self.socket.recv(512).decode('ascii').split()
            except BlockingIOError:
                break
            except UnicodeError:
                continue
            if not data or data[0] != 'RSLS5' or len(data) != len(FIELDS) + 1:
                continue
            try:
                row = {name: (int(token) if name in INTEGERS else float(token))
                       for name, token in zip(FIELDS, data[1:])}
            except ValueError:
                continue
            board = row['board']
            if 0 <= board < len(BOARDS):
                self.boards[board] = row
                self.heard[board] = time.monotonic()
        return self.boards

    def fresh(self, board, limit=1.):
        return board in self.heard and time.monotonic() - self.heard[board] <= limit

    def command(self, action):
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
            conn.settimeout(.4)
            conn.connect(str(self.run / 'can.sock'))
            conn.sendall(action.encode('ascii'))
            result = json.load(conn.makefile())
        if 'error' in result:
            raise RuntimeError(result['error'])
        return result

    def close(self):
        self.socket.close()

