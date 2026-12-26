#!/usr/bin/env python3
"""Record the two CAN FD mirrors inside the optional, loopback-only SITL namespace."""
import argparse
from contextlib import ExitStack
from pathlib import Path
import re
import select
import struct
import sys
import time

from sitl_session import read_session
from xin2_pilot import require_loopback

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'external_deps/scripts'))
from can_fault_injector import multicast


def record(tag):
    require_loopback()
    run = ROOT / 'runs' / tag
    if read_session(run).get('test_gcs_ports') != [18670, 14650]:
        raise SystemExit('Expected isolated test ports')
    out = ROOT / 'runs' / 'captures' / tag
    with ExitStack() as stack:
        listeners = {stack.enter_context(multicast('239.0.0.1', port)): port
                     for port in (19401, 19402, 19501, 19502)}
        deadline = time.monotonic() + 2000
        with (out / 'fd.bin').open('xb') as log:
            while not (run / 'stopped').exists() and time.monotonic() < deadline:
                for sock in select.select(listeners, [], [], .3)[0]:
                    for _ in range(24):
                        try:
                            raw = sock.recv(73)
                        except BlockingIOError:
                            break
                        if len(raw) == 72:
                            log.write(struct.pack('<QH', time.monotonic_ns(), listeners[sock]) + raw)
            if log.tell() == 0 or not (run / 'stopped').exists():
                raise RuntimeError('No CAN FD data or capture timed out')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tag')
    args = parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', args.tag):
        parser.error('Invalid run tag')
    record(args.tag)
