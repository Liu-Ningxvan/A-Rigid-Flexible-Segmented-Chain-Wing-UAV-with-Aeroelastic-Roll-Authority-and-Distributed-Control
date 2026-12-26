#!/usr/bin/env python3
"""Record every envelope sample from the launcher's isolated Gazebo partition."""
import csv
import math
from pathlib import Path
import signal
import sys
from threading import Event, Lock

from gz.msgs10.double_v_pb2 import Double_V
from gz.transport13 import Node

TOPIC = '/chainwing/envelope_status'
HEADER = (
    'sim_time', 'peak', 'max_bending_nm', 'redline_flag',
    *(f'face_{i:02}' for i in range(1, 17)),
    'max_torque_nm', 'max_beam_angle_rad', 'altitude_m', 'groundspeed_mps',
    'c0_roll_deg', 'c0_pitch_deg', 'c0_yaw_deg', 'sideslip_deg', 'callback_us',
    *(f'act_{i:02}' for i in range(16)),
)


def main(output, ready):
    stop = Event()
    lock = Lock()
    error = None
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())

    with output.open('x', encoding='utf-8', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(HEADER)
        file.flush()

        def receive(message):
            nonlocal error
            with lock:
                if stop.is_set():
                    return
                try:
                    values = message.data
                    if len(values) != len(HEADER) or not all(map(math.isfinite, values)):
                        raise ValueError('Invalid envelope message width or non-finite value')
                    writer.writerow(values)
                except (OSError, ValueError) as exc:
                    error = exc
                    stop.set()

        node = Node()
        if not node.subscribe(Double_V, TOPIC, receive):
            raise RuntimeError(f'Cannot subscribe to {TOPIC}')

        try:
            ready.touch()
            while not stop.wait(.5):
                with lock:
                    file.flush()
        finally:
            stop.set()
            node.unsubscribe(TOPIC)
            with lock:
                file.flush()

        if error is not None:
            raise error


if __name__ == '__main__':
    main(*map(Path, sys.argv[1:]))
