#!/usr/bin/env python3
"""Record contact of guarded panels and optional passive runway wheel witnesses."""

import argparse
from contextlib import ExitStack
import csv
from pathlib import Path
import signal
from threading import Event, Lock

from gz.msgs10.contacts_pb2 import Contacts
from gz.transport13 import Node

# Match the seven instrumented wheels in the shipped Xin2 SDF (15 wheels total).
PANELS = ("c0", "f1", "f2", "r1", "r2")
WHEEL_WITNESSES = tuple((panel, wheel) for panel in PANELS
                        for wheel in (("nose", "left", "right") if panel == "c0" else ("nose",)))


SCRAPE_TOPICS = {f"/chainwing/ground/{panel}/scrape": (panel, "") for panel in PANELS}
WHEEL_TOPICS = {f"/chainwing/ground/{panel}/wheel/{wheel}": (panel, wheel) for panel, wheel in WHEEL_WITNESSES}
FIELDS = ("collision1", "collision2", "max_depth_m")


def main(output, ready, wheel_output=None):
    stop = Event()
    lock = Lock()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())

    with ExitStack() as resources:
        paths = [output]
        if wheel_output is not None:
            paths.append(wheel_output)
        streams = [resources.enter_context(path.open("x", encoding="utf-8", newline="")) for path in paths]
        writers = [csv.writer(stream) for stream in streams]
        writers[0].writerow(("sim_time", "panel", *FIELDS))
        if wheel_output is not None:
            writers[1].writerow(("sim_time", "panel", "wheel", *FIELDS))
        topics = {**SCRAPE_TOPICS, **WHEEL_TOPICS} if wheel_output is not None else SCRAPE_TOPICS
        node = Node()

        def callback(panel, wheel):
            last_bucket = -1

            def receive(message):
                nonlocal last_bucket
                stamp = message.header.stamp
                sim_time = stamp.sec + stamp.nsec * 1e-9
                with lock:
                    if stop.is_set() or not message.contact:
                        return
                    if wheel:
                        # Save up to one positive runway-contact frame per 20 ms
                        # bin and wheel, regardless of the physics update rate.
                        bucket = int(sim_time * 50)
                        if bucket == last_bucket:
                            return
                        runway = [c for c in message.contact
                                  if any("runway::" in name
                                         for name in (c.collision1.name, c.collision2.name))]
                        if not runway:
                            return
                        last_bucket = bucket
                        contact = max(runway, key=lambda item: max(item.depth, default=0))
                        writers[1].writerow((sim_time, panel, wheel, contact.collision1.name,
                                             contact.collision2.name, max(contact.depth, default=0)))
                    else:
                        for contact in message.contact:
                            writers[0].writerow((sim_time, panel, contact.collision1.name,
                                                 contact.collision2.name, max(contact.depth, default=0)))
            return receive

        for topic, witness in topics.items():
            if not node.subscribe(Contacts, topic, callback(*witness)):
                raise RuntimeError(f"Cannot subscribe to {topic}")
        try:
            while not stop.wait(.1):
                if not ready.exists() and set(topics).issubset(node.topic_list()):
                    ready.touch()
                with lock:
                    for stream in streams:
                        stream.flush()
        finally:
            stop.set()
            for topic in topics:
                node.unsubscribe(topic)
            with lock:
                for stream in streams:
                    stream.flush()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scrape_csv", type=Path)
    parser.add_argument("ready", type=Path)
    parser.add_argument("--wheel-output", type=Path)
    args = parser.parse_args()
    main(args.scrape_csv, args.ready, args.wheel_output)
