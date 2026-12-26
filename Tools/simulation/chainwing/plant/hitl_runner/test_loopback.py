"""Five simulated PX4 peers, each bound to its own localhost UDP socket."""
from contextlib import ExitStack
import json
import math
import selectors

import socket
import subprocess
import sys
import time

from pymavlink.dialects.v20 import common as mav

if not __debug__:
    raise SystemExit("HITL loopback requires assertions. Remove -O / PYTHONOPTIMIZE.")


def run(binary):
    with ExitStack() as stack:
        selector = stack.enter_context(selectors.DefaultSelector())
        for first in range(24561, 25000, 5):
            with ExitStack() as sockets:
                peers = []
                try:
                    for b in range(5):
                        peer = sockets.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                        peer.bind(("127.0.0.1", first + 100 + b))
                        peers.append(peer)
                except OSError:
                    continue
                stack.enter_context(sockets.pop_all())
            break
        else:
            raise RuntimeError("no free loopback UDP ports")

        codecs = [mav.MAVLink(None, srcSystem=b + 1, srcComponent=1) for b in range(5)]
        sensor_count, sync_count, battery_count = [0] * 5, [0] * 5, [0] * 5
        for b, peer in enumerate(peers):
            selector.register(peer, selectors.EVENT_READ, b)

        proc = subprocess.Popen([binary, "--loopback", "--port", str(first), "--seconds", "1.2"],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            deadline = time.monotonic() + 8
            while proc.poll() is None and time.monotonic() < deadline:
                for key, _ in selector.select(.05):
                    data, src = key.fileobj.recvfrom(2048)
                    b = key.data
                    codec = codecs[b]
                    msg = codec.parse_char(data)
                    if msg is None:
                        continue
                    if msg.get_type() == "TIMESYNC" and msg.tc1 == 0:
                        reply = codec.timesync_encode(time.monotonic_ns(), msg.ts1)
                        key.fileobj.sendto(reply.pack(codec), src)
                        sync_count[b] += 1
                    elif msg.get_type() == "BATTERY_STATUS":
                        assert msg.get_srcSystem() == b + 1
                        assert list(msg.voltages[:6]) == [3700] * 6
                        battery_count[b] += 1
                    elif msg.get_type() == "HIL_SENSOR":
                        assert msg.fields_updated == (0x1fff if b == 0 else 0x003f)
                        assert math.isfinite(msg.zacc)
                        if b == 0:
                            assert 900. < msg.abs_pressure < 1100.
                            assert 0.0 <= msg.diff_pressure < 10.0
                            if sensor_count[b] == 0:
                                # 15 m/s at the configured density gives about 1.36 hPa.
                                assert 1.2 < msg.diff_pressure < 1.5
                        sensor_count[b] += 1
                        if sensor_count[b] % 2 == 0:
                            flap = -3.186441 / 20.
                            controls = [flap, flap, 0., 0., .35815, .35815] + [0.] * 10
                            mode = mav.MAV_MODE_FLAG_HIL_ENABLED | mav.MAV_MODE_FLAG_SAFETY_ARMED
                            reply = codec.hil_actuator_controls_encode(time.monotonic_ns() // 1000, controls, mode, 0)
                            key.fileobj.sendto(reply.pack(codec), src)
            out, err = proc.communicate(timeout=1)
            assert proc.returncode == 0, err
            result = json.loads(out)
            assert .97 <= result["rtf"] <= 1.03, result
            assert min(sensor_count) >= 380 and min(sync_count) >= 1 and min(battery_count) >= 1
            assert all(row["actuator_rx"] >= 170 and row["rtt_count"] >= 1 and row["corrected_act_age_us"] is not None
                       for row in result["boards"]), result
            print(json.dumps({"runner": result, "verified_rx": sensor_count, "sync_rx": sync_count,
                              "battery_rx": battery_count}))
        finally:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=2)


if __name__ == "__main__":
    run(sys.argv[1])
