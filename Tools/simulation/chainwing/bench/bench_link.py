"""只读 PX4 MAVLink 采集。单端点单飞控，固定 NSH 命令集，禁止任意 shell 输入。"""
import ipaddress
import math
import re
import socket
import struct
import time
from datetime import datetime, timezone

PARAMS = """SYS_AUTOSTART RSLS_BOARD_ID MAV_SYS_ID RSLS_ARCH_MODE RSLS_CAN_MODE
RSLS_THR_MAX RSLS_WD_GLIDE RSLS_GND_PIVOT RSLS_CAL_VALID RSLS_CAL_R_DEG
RSLS_CAL_P_DEG RSLS_CAL_Y_DEG EKF2_ATT_LOCK PWM_MAIN_TIM0 PWM_MAIN_TIM1
PWM_LEVEL_CONT""".split()
PARAMS += [f"PWM_MAIN_FUNC{i}" for i in range(1, 7)]
FLOATS = {"RSLS_THR_MAX", "RSLS_WD_GLIDE", "RSLS_CAL_R_DEG", "RSLS_CAL_P_DEG", "RSLS_CAL_Y_DEG"}
CAN = "listener rsls_can_status"
STATUS = "rsls_dualrate_ctrl status"
COMMANDS = ("ver git", "work_queue status", "ps", "free", STATUS, CAN)
ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
PROMPT = re.compile(r"(?:^|[\r\n])\s*(?:nsh|pxh)>\s*\Z")


def now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def endpoint(value):
    if value.startswith("udp:"):
        _, host, port = value.split(":")
        host = str(ipaddress.IPv4Address(host))
        if 1 <= int(port) <= 65535:
            return "udp", host, int(port)
    path, _, speed = value.rpartition(":")
    if re.fullmatch(r"/dev/(?:tty[\w.-]+|serial/by-id/[\w.:+-]+)|COM[1-9]\d*", path):
        if 9600 <= int(speed) <= 3000000:
            return "serial", path, int(speed)
    raise ValueError("端点应为 /dev/ttyACM0:115200 或 udp:127.0.0.1:14550")


def decode_param(msg):
    # PX4 把 INT32 按原始字节放进浮点字段，不能使用 int(param_value)。
    if msg.param_type == 6:
        return struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
    if msg.param_type == 9:
        return msg.param_value
    raise ValueError(f"不支持的参数类型 {msg.param_type}")


class ReadOnlyLink:
    def __init__(self, address, timeout):
        from pymavlink.dialects.v20 import common as mav
        self.m = mav
        self.encoder = mav.MAVLink(self, srcSystem=254, srcComponent=190)
        self.encoder.robust_parsing = True
        self.target = self.peer = None
        self.timeout = timeout
        self.queue = []
        self.opened = False
        kind, device, rate = endpoint(address)
        self.udp = kind == "udp"
        if self.udp:
            self.stream = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                self.stream.bind((device, rate))
                self.stream.settimeout(0.1)
            except Exception:
                self.stream.close()
                raise
        else:
            import serial
            self.stream = serial.Serial(device, rate, timeout=0.1, write_timeout=1)

    def write(self, data):
        if self.udp:
            self.stream.sendto(data, self.peer)
        else:
            self.stream.write(data)

    def receive(self, kind, end, name=None):
        while time.monotonic() < end:
            if not self.queue:
                if self.udp:
                    try:
                        raw, peer = self.stream.recvfrom(65535)
                    except socket.timeout:
                        continue
                    if self.peer and self.peer != peer:
                        continue
                    self.last_peer = peer
                else:
                    raw = self.stream.read(max(1, min(4096, self.stream.in_waiting)))
                if raw:
                    self.queue.extend(self.encoder.parse_buffer(raw) or [])
                continue
            msg = self.queue.pop(0)
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            if msg.get_type() == "HEARTBEAT" and msg.autopilot == self.m.MAV_AUTOPILOT_PX4:
                if src[1] != self.m.MAV_COMP_ID_AUTOPILOT1 or not 1 <= src[0] <= 255:
                    continue
                if self.target and src != self.target:
                    raise ConnectionAbortedError("同一端点出现多个飞控")
                if msg.base_mode & self.m.MAV_MODE_FLAG_SAFETY_ARMED:
                    raise ConnectionAbortedError("飞控已解锁，停止台架采集")
                self.target = src
                if self.udp:
                    self.peer = self.last_peer
            if self.target != src or msg.get_type() != kind:
                continue
            if name is None or msg.param_id == name:
                return msg
        raise TimeoutError(name or kind)

    def request(self, kind, name=None):
        for attempt in range(2):
            if name:
                self.encoder.param_request_read_send(*self.target, name.encode("ascii"), -1)
            else:
                self.encoder.command_long_send(*self.target, self.m.MAV_CMD_REQUEST_MESSAGE,
                                               attempt, self.m.MAVLINK_MSG_ID_AUTOPILOT_VERSION,
                                               0, 0, 0, 0, 0, 0)
            try:
                return self.receive(kind, time.monotonic() + self.timeout, name)
            except TimeoutError:
                if attempt:
                    raise

    def shell(self, cmd):
        if cmd not in ("", *COMMANDS):
            raise ValueError("不允许的 NSH 命令")
        flags = self.m.SERIAL_CONTROL_FLAG_EXCLUSIVE | self.m.SERIAL_CONTROL_FLAG_RESPOND
        line = (cmd + "\n").encode("ascii")
        self.opened = True
        self.encoder.serial_control_send(self.m.SERIAL_CONTROL_DEV_SHELL, flags, 0, 0,
                                         len(line), line.ljust(70, b"\0"))
        end = time.monotonic() + max(2 * self.timeout, 0.5)
        raw = bytearray()
        while len(raw) < 131072:
            msg = self.receive("SERIAL_CONTROL", end)
            if msg.device != self.m.SERIAL_CONTROL_DEV_SHELL or not msg.flags & self.m.SERIAL_CONTROL_FLAG_REPLY:
                continue
            if msg.count > 70:
                raise ValueError("SERIAL_CONTROL 长度错误")
            raw += bytes(msg.data[:msg.count])
            if PROMPT.search(ANSI.sub("", raw[-160:].decode(errors="replace"))):
                text = raw.decode(errors="replace")
                # nsh_consolemain 启动时可能先发提示符，再回显用于唤醒的空行。
                if cmd and not PROMPT.sub("", ANSI.sub("", text)).strip():
                    raw.clear()
                    continue
                return text
        raise ValueError("NSH 输出过长")

    def close(self):
        try:
            if self.opened:
                self.encoder.serial_control_send(self.m.SERIAL_CONTROL_DEV_SHELL, 0, 0, 0, 0, bytes(70))
        finally:
            self.stream.close()


def collect(address, timeout=4, interval=1):
    raw = dict(endpoint=address, captured=now(), params={}, nsh={}, errors=[])
    link = None
    try:
        link = ReadOnlyLink(address, timeout)
        link.receive("HEARTBEAT", time.monotonic() + timeout)
        raw["system_id"], raw["component_id"] = link.target
        version = link.request("AUTOPILOT_VERSION")
        raw.update(uid=f"{version.uid:016x}", uid2=bytes(version.uid2).hex(),
                   flight_sw_version=version.flight_sw_version,
                   flight_custom_version=bytes(version.flight_custom_version).hex())
        for key in PARAMS:
            try:
                msg = link.request("PARAM_VALUE", key)
                if msg.param_type != (9 if key in FLOATS else 6):
                    raise ValueError(f"{key} 参数类型不符")
                value = decode_param(msg)
                if not math.isfinite(value):
                    raise ValueError(f"{key} 非有限数")
                raw["params"][key] = value
            except (TimeoutError, ValueError) as exc:
                raw["errors"].append(str(exc))
        link.shell("")
        for cmd in COMMANDS:
            raw["nsh"][cmd] = link.shell(cmd)
        time.sleep(interval)
        raw["nsh"][CAN + "#2"] = link.shell(CAN)
        raw["nsh"][STATUS + "#2"] = link.shell(STATUS)
    except (OSError, ValueError, ImportError, EOFError) as exc:
        raw["errors"].append(f"{type(exc).__name__}: {exc}")
    finally:
        if link:
            try:
                link.close()
            except OSError as exc:
                raw["errors"].append(str(exc))
    return raw
