"""不连接现场设备。回环节点解析真实 MAVLink 2 帧，并拒收允许列表之外的消息。"""
import contextlib
from concurrent.futures import ThreadPoolExecutor
import io
import json
from pathlib import Path
import re
import socket
import struct
import tempfile
import threading
import unittest

from pymavlink.dialects.v20 import common as mav

import bench_audit_5boards as audit
import bench_link as link
import bench_pwm_checklist as pwm
import verify_hitl_wiring as wiring


class Node(threading.Thread):
    """仅绑定 IPv4 回环；目标端口在测试的生命周期内由调用方独占。"""
    def __init__(self, i, destination, armed=False):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(.03)
        self.destination = destination
        self.armed = armed
        self.board = audit.mock_board(i)
        self.encoder = mav.MAVLink(self, srcSystem=i+1, srcComponent=1)
        self.stop_event = threading.Event()
        self.closed = threading.Event()
        self.seen = []
        self.errors = []

    def write(self, packet):
        self.sock.sendto(packet, self.destination)

    def run(self):
        try:
            while not self.stop_event.is_set():
                self.encoder.heartbeat_send(mav.MAV_TYPE_FIXED_WING, mav.MAV_AUTOPILOT_PX4,
                                            128 if self.armed is True else 0, 0, mav.MAV_STATE_STANDBY)
                try:
                    packet, peer = self.sock.recvfrom(4096)
                except socket.timeout:
                    continue
                if peer != self.destination:
                    continue
                for msg in self.encoder.parse_buffer(packet) or []:
                    self.respond(msg)
        except Exception as exc:
            self.errors.append(repr(exc))
        finally:
            self.sock.close()

    def respond(self, msg):
        m = self.encoder
        raw = self.board
        if msg.get_type() == "COMMAND_LONG":
            if self.armed == "during":
                self.armed = True
            if msg.command != mav.MAV_CMD_REQUEST_MESSAGE or msg.param1 != 148:
                raise ValueError("非只读命令")
            m.autopilot_version_send(16, raw["flight_sw_version"], 0, 0, 0,
                                     bytes.fromhex(raw["flight_custom_version"]), bytes(8),
                                     bytes(8), 0, 0, int(raw["uid"], 16), bytes.fromhex(raw["uid2"]))
        elif msg.get_type() == "PARAM_REQUEST_READ":
            v = raw["params"][msg.param_id]
            is_int = type(v) is int
            if is_int:
                v = struct.unpack("<f", struct.pack("<i", v))[0]
            m.param_value_send(msg.param_id.encode(), v, 6 if is_int else 9, len(raw["params"]), 0)
        elif msg.get_type() == "SERIAL_CONTROL":
            if not msg.count and not msg.flags:
                self.seen.append("close")
                self.closed.set()
                return
            cmd = bytes(msg.data[:msg.count]).decode().strip()
            if cmd not in ("", *link.COMMANDS) or msg.device != 10:
                raise ValueError("非预期 shell 命令")
            key = cmd + ("#2" if cmd in self.seen else "")
            self.seen.append(cmd)
            response = cmd + "\r\n" + raw["nsh"].get(key, "") + "\r\nnsh> "
            data = response.encode()
            for off in range(0, len(data), 47):
                chunk = data[off:off+47]
                m.serial_control_send(10, mav.SERIAL_CONTROL_FLAG_REPLY, 0, 0,
                                      len(chunk), chunk.ljust(70, b"\0"))
        else:
            raise ValueError("未许可的消息 " + msg.get_type())


class Transport(unittest.TestCase):
    def sample(self, count, armed=False):
        with contextlib.ExitStack() as stack:
            ports = []
            for _ in range(count):
                sock = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                sock.bind(("127.0.0.1", 0))
                ports.append(sock.getsockname())
        nodes = [Node(i, peer, armed) for i, peer in enumerate(ports)]
        try:
            for n in nodes:
                n.start()
            with ThreadPoolExecutor(max_workers=count) as pool:
                raw = list(pool.map(lambda a: link.collect(f"udp:127.0.0.1:{a[1]}", 1, .1), ports))
        finally:
            for n in nodes:
                if n.seen:
                    n.closed.wait(1)
                n.stop_event.set()
                n.join(2)
                self.assertFalse(n.is_alive())
                self.assertEqual(n.errors, [])
        return raw, nodes

    def test_five_live_udp_nodes_with_serial_shell(self):
        raw, nodes = self.sample(5)
        result = audit.evaluate(raw)
        self.assertTrue(result["passed"], result)
        for i, node in enumerate(nodes):
            self.assertEqual(raw[i]["params"]["RSLS_BOARD_ID"], i)
            self.assertEqual(raw[i]["params"]["SYS_AUTOSTART"], 40099)
            self.assertAlmostEqual(raw[i]["params"]["RSLS_CAL_P_DEG"], -.1)
            self.assertIn("close", node.seen)
            self.assertEqual(node.seen.count(link.CAN), 2)

    def test_armed_heartbeat_aborts_before_shell(self):
        raw, nodes = self.sample(1, True)
        self.assertIn("解锁", raw[0]["errors"][0])
        self.assertFalse(nodes[0].seen)

    def test_arm_during_param_read_aborts_all_commands(self):
        raw, nodes = self.sample(1, "during")
        self.assertIn("解锁", raw[0]["errors"][0])
        self.assertFalse(nodes[0].seen)

    def test_heartbeat_timeout(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        raw = link.collect(f"udp:127.0.0.1:{port}", .1)
        self.assertIn("HEARTBEAT", raw["errors"][0])
        self.assertTrue(audit.inspect_board(raw)["errors"])

    def test_endpoints(self):
        self.assertEqual(link.endpoint("/dev/ttyACM0:115200"), ("serial", "/dev/ttyACM0", 115200))
        self.assertEqual(link.endpoint("udp:127.0.0.1:14550")[2], 14550)
        for invalid in ("/tmp/log:115200", "udp:localhost:0", "tcp:host:23", "/dev/ttyUSB0:-1"):
            with self.assertRaises(ValueError):
                link.endpoint(invalid)

    def test_command_allowlist(self):
        with self.assertRaises(ValueError):
            link.ReadOnlyLink.shell(None, "param set TEST 1")


class Audit(unittest.TestCase):
    def setUp(self):
        self.boards = [audit.mock_board(i) for i in range(5)]
        self.raw = self.boards[0]
        self.nsh = self.raw["nsh"]

    def bad(self, message):
        result = audit.evaluate(self.boards)
        self.assertFalse(result["passed"])
        self.assertIn(message, str(result))

    def test_good(self):
        r = audit.evaluate(self.boards)
        self.assertTrue(r["passed"])
        self.assertEqual(r["checks"][0]["stacks"]["wq:rate_ctrl"]["margin_pct"], 50)
        self.assertEqual(r["checks"][0]["heap"]["largest"], 131072)
        self.assertEqual(r["checks"][0]["controller"][0]["reasons"], ["Disarmed"])

    def test_duplicate_id(self):
        self.raw["params"]["RSLS_BOARD_ID"] = 2
        self.bad("重复板号")

    def test_firmware_mismatch(self):
        self.nsh["ver git"] = self.nsh["ver git"][:-1] + "9"
        self.bad("固件哈希")

    def test_prefix_mismatch(self):
        self.raw["flight_custom_version"] = "00"*8
        self.bad("AUTOPILOT_VERSION")

    def test_partial_never_signs(self):
        for n in range(1, 5):
            self.assertFalse(audit.evaluate(self.boards[:n])["passed"])
        for invalid in ([], self.boards*2):
            with self.assertRaises(ValueError):
                audit.evaluate(invalid)

    def test_architecture_mismatch(self):
        self.raw["params"]["RSLS_ARCH_MODE"] = 1
        self.bad("架构")

    def test_effective_mode(self):
        self.nsh[link.STATUS] = self.nsh[link.STATUS].replace("MODE 2", "MODE 1")
        self.bad("有效架构")

    def test_uid(self):
        self.raw["uid"] = self.boards[1]["uid"]
        self.bad("UID 重复")

    def test_undersized_stack(self):
        self.nsh["ps"] = self.nsh["ps"].replace("001575 50.0%", "001576 50.0%!")
        self.bad("<50%")

    def test_zero_or_missing_stack(self):
        self.nsh["ps"] = self.nsh["ps"].replace("001024", "000000")
        self.bad("HPWORK")

    def test_missing_evidence(self):
        for cmd in link.COMMANDS:
            with self.subTest(command=cmd):
                previous = self.nsh.pop(cmd)
                self.bad("errors")
                self.nsh[cmd] = previous

    def test_wrong_parameters(self):
        for k, v in (("SYS_AUTOSTART", 40100), ("EKF2_ATT_LOCK", 7), ("PWM_LEVEL_CONT", 0),
                     ("PWM_MAIN_FUNC6", 0), ("PWM_MAIN_TIM0", 50), ("RSLS_CAL_Y_DEG", 200),
                     ("MAV_SYS_ID", 9), ("RSLS_BOARD_ID", -1), ("RSLS_CAN_MODE", 4)):
            with self.subTest(param=k):
                p = self.raw["params"]
                prior, p[k] = p[k], v
                self.bad(k)
                p[k] = prior

    def test_stale_can(self):
        self.nsh[link.CAN+"#2"] = self.nsh[link.CAN]
        self.bad("陈旧")

    def test_heartbeat_lost(self):
        self.nsh[link.CAN] = self.nsh[link.CAN].replace("mask: 31", "mask: 15")
        self.bad("心跳")

    def test_error_increment(self):
        for key in audit.COUNTERS:
            original = self.nsh[link.CAN+"#2"]
            self.nsh[link.CAN+"#2"] = original.replace(key+": 0", key+": 1")
            self.bad("错帧")
            self.nsh[link.CAN+"#2"] = original

    def test_mirrored_lane_required(self):
        self.nsh[link.CAN] = self.nsh[link.CAN].replace("can2_lost: False", "can2_lost: True")
        self.bad("镜像链路")

    def test_standby_lane_idle_and_active_loss(self):
        for raw in self.boards:
            raw["params"]["RSLS_CAN_MODE"] = 1
            for k in (link.CAN, link.CAN+"#2"):
                raw["nsh"][k] = raw["nsh"][k].replace("can2_lost: False", "can2_lost: True")
        self.assertTrue(audit.evaluate(self.boards)["passed"])
        self.nsh[link.CAN] = self.nsh[link.CAN].replace("can1_lost: False", "can1_lost: True")
        self.bad("活动链路")

    def test_can_failover_window(self):
        self.nsh[link.CAN+"#2"] = self.nsh[link.CAN+"#2"].replace("primary_failover: False", "primary_failover: True")
        self.bad("发生 CAN 切换")

    def test_persistent_can_misses(self):
        for k in (link.CAN, link.CAN+"#2"):
            self.nsh[k] = self.nsh[k].replace("miss_count: 0", "miss_count: 5")
        self.bad("连续漏帧")

    def test_historical_errors_without_growth(self):
        for k in (link.CAN, link.CAN+"#2"):
            self.nsh[k] = self.nsh[k].replace("tx_drop_count: 0", "tx_drop_count: 5")
        self.assertTrue(audit.evaluate(self.boards)["passed"])

    def test_no_numeric_rounding_for_ids(self):
        self.raw["params"]["RSLS_BOARD_ID"] = 0.0
        self.bad("INT32")

    def test_latched(self):
        self.nsh[link.STATUS+"#2"] = self.nsh[link.STATUS].replace("latched=0", "latched=1")
        self.bad("锁存")

    def test_invalid_battery(self):
        self.nsh[link.STATUS] = self.nsh[link.STATUS].replace("valid=1", "valid=0")
        self.bad("电池")

    def test_replay_recomputes(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(audit.main(["--mock", "--out", tmp]), 0)
            p = next(Path(tmp).glob("*.json"))
            snap = json.loads(p.read_text())
            snap["boards"][1]["params"]["RSLS_BOARD_ID"] = 0
            p.write_text(json.dumps(snap))
            self.assertEqual(audit.main(["--replay", str(p), "--out", tmp]), 2)
            self.assertEqual(len(list(Path(tmp).glob("*.md"))), 2)


class Scope(unittest.TestCase):
    def setUp(self):
        self.doc = pwm.template(list(range(5)))
        self.doc.update(operator="甲", witness="乙", instrument="示波器 1", date="2026-12-26",
                        props_removed=True, independent_check=True)
        for row in self.doc["channels"]:
            if not row["function"]:
                row["silent"] = True
                continue
            row["reference"].update(DIS=0, MIN=1000, MAX=2000, FAIL=0, REV=False)
            measured = row["measured"]
            measured.update(dict.fromkeys(measured, True))
            measured.update(row["reference"], hz=row["rate"], level_v=5.0)
        self.servo = self.doc["channels"][0]["measured"]

    def test_mapping(self):
        rows = self.doc["channels"]
        self.assertEqual([sum(r["kind"] == kind for r in rows) for kind in ("servo", "motor", "off")], [10, 6, 14])
        for b in range(5):
            ports = pwm.mapping(b)
            self.assertEqual([r["function"] for r in ports], [201, 202, 0, 0, 101, 102 if b == 0 else 0])
            self.assertEqual([r["rate"] for r in ports], [333, 333, 0, 0, 400, 400 if b == 0 else 0])
            self.assertEqual([r["timer"] for r in ports], ["TIM5 CH4", "TIM5 CH3", "TIM5 CH2",
                                                           "TIM5 CH1", "TIM4 CH2", "TIM4 CH3"])
        self.assertEqual(pwm.validate(self.doc, True), [])

    def test_bind_snapshot_board_and_uid(self):
        snap = dict(schema=audit.SCHEMA, source="live", time=link.now(),
                    boards=[audit.mock_board(4), audit.mock_board(0)])
        doc = pwm.from_snapshot(snap)
        self.assertEqual(doc["boards"], [0, 4])
        self.assertEqual(doc["board_uids"]["4"], snap["boards"][0]["uid"])
        self.assertEqual(doc["channels"][-1]["function"], 0)
        with self.assertRaises(ValueError):
            pwm.from_snapshot({**snap, "source": "mock"})
        snap["boards"][1]["uid"] = snap["boards"][0]["uid"]
        with self.assertRaises(ValueError):
            pwm.from_snapshot(snap)

    def test_gpio_from_board_source(self):
        board = Path(__file__).resolve().parents[4] / "boards/cuav/7-nano"
        source = (board/"src/timer_config.cpp").read_text()
        actual = re.findall(r"Timer::Timer(\d+), Timer::Channel(\d+).*?GPIO::Port([A-Z]), GPIO::Pin(\d+)", source)
        self.assertEqual([(f"P{port}{pin}", int(t), int(c)) for t, c, port, pin in actual[:6]], list(pwm.PINS))
        defaults = (board/"init/rc.board_defaults").read_text()
        for name, number in [("TIM0", 333), ("TIM1", 400), ("FUNC1", 201), ("FUNC2", 202),
                             ("FUNC5", 101), ("FUNC6", 0), ("FUNC6", 102)]:
            self.assertIn(f"param set-default PWM_MAIN_{name} {number}", defaults)

    def test_no_stimulation_even_after_confirmation(self):
        for opts in ([], ["--confirm-props-removed"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                pwm.main([*opts, "--stimulate"])

    def test_two_person_record(self):
        with self.assertRaises(ValueError):
            pwm.validate(self.doc, False)
        for key, value in (("props_removed", False), ("independent_check", False), ("witness", "甲")):
            with self.assertRaises(ValueError):
                pwm.validate({**self.doc, key: value}, True)

    def test_scope_limits(self):
        for key, wrong in (("REV", True), ("DIS", 1), ("MIN", 9999), ("FAIL", None), ("MAX", 2010),
                           ("level_v", 3.3), ("hz", 400), ("hz", float("nan")), ("zero_ok", False),
                           ("estop_safe", False), ("direction_ok", False), ("negative_ok", False),
                           ("positive_ok", False), ("poweroff_safe", "no")):
            prior, self.servo[key] = self.servo[key], wrong
            self.assertTrue(pwm.validate(self.doc, True), key)
            self.servo[key] = prior

    def test_silent_and_mapping_tamper(self):
        self.doc["channels"][2]["silent"] = False
        self.assertTrue(pwm.validate(self.doc, True))
        self.doc["channels"][2]["function"] = 201
        with self.assertRaises(ValueError):
            pwm.validate(self.doc, True)

    def test_missing_pin(self):
        self.doc["channels"].pop()
        with self.assertRaises(ValueError):
            pwm.validate(self.doc, True)

    def test_import_and_print(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(pwm.main(["--out", tmp]), 0)
            data = Path(tmp)/"measured.json"
            data.write_text(json.dumps(self.doc))
            args = ["--measurements", str(data), "--out", tmp]
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                pwm.main(args)
            self.assertEqual(pwm.main([*args, "--confirm-props-removed"]), 0)
            self.assertIn("操作员签字", (Path(tmp)/"pwm_review.md").read_text())


class Wiring(unittest.TestCase):
    def confirmed(self, route):
        cfg = wiring.template(route)
        cfg["isolation"] = dict.fromkeys(wiring.ISOLATION, True)
        if route == "B":
            cfg["firmware"] = dict.fromkeys(wiring.NETWORK, True)
        return cfg

    def test_wire_sizes(self):
        self.assertEqual(mav.MAVLink_hil_sensor_message.unpacker.size, 65)
        self.assertEqual(mav.MAVLink_hil_actuator_controls_message.unpacker.size, 81)
        budget = wiring.bandwidth(921600)
        self.assertEqual((budget["sensor_bps"], budget["actuator_bps"]), (256410, 186000))
        self.assertAlmostEqual(wiring.bandwidth(2000000, True)["sensor_pct"], 14.985)

    def test_incomplete_isolation(self):
        for name in wiring.ISOLATION:
            cfg = self.confirmed("A")
            cfg["isolation"][name] = False
            self.assertTrue(wiring.validate(cfg))
        for route in "AB":
            self.assertFalse(wiring.validate(self.confirmed(route)))
            self.assertTrue(wiring.validate(wiring.template(route)))

    def test_collisions(self):
        for key, value in (("device", "/dev/ttyACM1"), ("baud", 115200), ("runner_port", 14562),
                           ("peer_port", 14561), ("sys_hitl", 0), ("sysid", 3)):
            cfg = self.confirmed("A")
            cfg["boards"][0][key] = value
            self.assertTrue(wiring.validate(cfg))
        cfg = self.confirmed("B")
        cfg["host"] = "192.168.10.13"
        self.assertTrue(wiring.validate(cfg))

    def test_ethernet_disabled(self):
        cfg = self.confirmed("B")
        cfg["firmware"]["CONFIG_STM32H7_ETHMAC"] = False
        self.assertTrue(wiring.validate(cfg))

    def test_wrong_ip(self):
        cfg = self.confirmed("B")
        cfg["boards"][4]["ip"] = "192.168.10.16"
        self.assertTrue(wiring.validate(cfg))


if __name__ == "__main__":
    unittest.main()
