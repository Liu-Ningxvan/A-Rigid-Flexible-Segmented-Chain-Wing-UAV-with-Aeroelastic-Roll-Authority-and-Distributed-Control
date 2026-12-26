#!/usr/bin/env python3
"""RSLS SocketCAN-frame multicast relay. Timed faults use C0 slow sequences."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import selectors
import socket
import struct

LOOPBACK = '127.0.0.1'
COMMANDS = ('status', 'cut_can1', 'drop_2ticks', 'cut_both_perm', 'cut_both_2s', 'restore_all')


class Fault:
    def __init__(self):
        self.mode = 'restore_all'
        self.sequence = None
        self.tick = 0
        self.start_tick = None
        self.restored_tick = None
        self.transmitted = [0, 0]
        self.dropped = [0, 0]

    def control(self, command):
        if command not in COMMANDS:
            return {'error': 'unknown command'}
        if command != 'status':
            if command in ('drop_2ticks', 'cut_both_2s') and self.sequence is None:
                return {'error': 'waiting for the first C0 slow sequence'}
            self.mode = command
            self.start_tick = self.tick + 1 if command in ('drop_2ticks', 'cut_both_2s') else None
            self.restored_tick = None
        return vars(self).copy()

    def frame(self, payload, lane):
        if len(payload) not in (16,72):
            return False
        identifier, = struct.unpack_from('<I', payload)
        if len(payload)==72:
            rec=(identifier>>23)&7
            if identifier>>26!=35 or rec>5 or payload[4]!=(64 if rec<2 else 48) or payload[5:8]!=bytes([1,0,0]):
                return False
            center=rec==0
            sequence=identifier&255
        else:
            if payload[4:8]!=bytes([8,0,0,0]):return False
            center=identifier & 0x9ffffc1f in (0x95500001, 0x95500002)
            sequence=payload[8]
        if center:
            advance = 1 if self.sequence is None else (sequence - self.sequence) % 256
            if 0 < advance < 128:
                self.tick += advance
                self.sequence = sequence
        timed_ticks = {'drop_2ticks': 2, 'cut_both_2s': 334 if os.getenv('PX4_PARAM_RSLS_ARCH_MODE')=='2' else 134}.get(self.mode)
        if timed_ticks is not None and self.tick >= self.start_tick + timed_ticks:
            self.mode = 'restore_all'
            self.restored_tick = self.tick
        cut = (self.mode == 'cut_both_perm' or (lane == 0 and self.mode == 'cut_can1')
               or (timed_ticks is not None and self.mode != 'restore_all' and self.tick >= self.start_tick))
        (self.dropped if cut else self.transmitted)[lane] += 1
        return not cut


def multicast(group, port):
    channel = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        channel.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        channel.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
        channel.bind(('', port))
        channel.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                           socket.inet_aton(group) + socket.inet_aton(LOOPBACK))
        channel.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(LOOPBACK))
        channel.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 0)
        channel.setblocking(False)
    except OSError:
        channel.close()
        raise
    return channel


def relay(args):
    if len(set(args.input + args.output)) != 4:
        raise SystemExit('receive and send ports must be distinct')
    state = Fault()
    with ExitStack() as stack:
        selector = stack.enter_context(selectors.DefaultSelector())
        for lane, port in enumerate(args.input):
            channel = stack.enter_context(multicast(args.group, port))
            selector.register(channel, selectors.EVENT_READ, lane)
        control = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM))
        control.bind(str(args.socket))
        stack.callback(args.socket.unlink, missing_ok=True)
        args.socket.chmod(0o600)
        control.listen()
        selector.register(control, selectors.EVENT_READ)
        print('CAN relay ready', flush=True)
        while True:
            for key, _ in selector.select():
                if key.data is None:
                    conn, _ = control.accept()
                    with conn:
                        conn.settimeout(0.02)
                        try:
                            command = conn.recv(64).decode('ascii', errors='replace').strip()
                            conn.sendall(json.dumps(state.control(command)).encode() + b'\n')
                        except OSError:
                            pass
                    continue
                for _ in range(128):
                    try:
                        payload = key.fileobj.recv(73)
                    except BlockingIOError:
                        break
                    if state.frame(payload, key.data):
                        key.fileobj.sendto(payload, (args.group, args.output[key.data]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', type=Path, required=True)
    parser.add_argument('--group', default=os.environ.get('RSLS_CAN_GROUP', '239.0.0.1'))
    parser.add_argument('--input', type=int, nargs=2, default=[19401, 19402], metavar=('CAN1', 'CAN2'))
    parser.add_argument('--output', type=int, nargs=2, default=[19501, 19502], metavar=('CAN1', 'CAN2'))
    parser.add_argument('action', choices=('serve', *COMMANDS))
    args = parser.parse_args()
    if args.action == 'serve':
        try:
            relay(args)
        except KeyboardInterrupt:
            pass
    else:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as channel:
            channel.settimeout(2)
            channel.connect(str(args.socket))
            channel.sendall(args.action.encode())
            result = json.load(channel.makefile())
        print(json.dumps(result, indent=2))
        if 'error' in result:
            raise SystemExit(1)


if __name__ == '__main__':
    main()
