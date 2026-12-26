#!/usr/bin/env python3
"""离线核对 host/Link.hpp 拓扑和人工记录。不会打开端口或改变飞控配置。"""
import argparse
import ipaddress
import json
from pathlib import Path
import re

ISOLATION = ("props_removed", "esc_power_disconnected", "pwm_harness_removed",
             "scope_no_pulses", "emergency_cut_checked", "second_person_checked")
NETWORK = ("CONFIG_BOARD_ETHERNET", "CONFIG_STM32H7_ETHMAC", "CONFIG_SYSTEMCMDS_NETMAN",
           "CONFIG_NETDEV_PHY_IOCTL", "CONFIG_STM32H7_PHY_POLLING", "CONFIG_NET_UDP")


def bandwidth(baud, signed=False, sensor_hz=333, actuator_hz=200):
    """MAVLink 2 满载、8N1、全双工。传感器包含 1 字节 id 扩展。"""
    overhead = 12 + (13 if signed else 0)
    down = (65+overhead)*sensor_hz*10
    up = (81+overhead)*actuator_hz*10
    return {"baud": baud, "sensor_bps": down, "actuator_bps": up,
            "sensor_pct": 100*down/baud, "actuator_pct": 100*up/baud,
            "shared_pct": 100*(down+up)/baud}


def template(route):
    serial = route == "A"
    root = dict(route=route, host="127.0.0.1" if serial else "192.168.10.1",
                signed=False, isolation=dict.fromkeys(ISOLATION, False), boards=[])
    if not serial:
        root["firmware"] = dict.fromkeys(NETWORK, False)
    for i in range(5):
        row = dict(board=i, sysid=i+1, sys_hitl=1, runner_port=14561+i, peer_port=14661+i if serial else 14561+i)
        if serial:
            row.update(device=f"/dev/ttyACM{i}", baud=921600)
        else:
            row.update(ip=f"192.168.10.{11+i}")
        root["boards"].append(row)
    return root


def validate(cfg):
    route = cfg["route"]
    if route not in ("A", "B") or type(cfg["signed"]) is not bool:
        raise ValueError("路线应为 A 或 B，signed 应为布尔值")
    errors = []
    for key in ISOLATION:
        if cfg["isolation"].get(key) is not True:
            errors.append("未确认隔离 " + key)
    if route == "A":
        if cfg["host"] != "127.0.0.1":
            errors.append("串口桥仅限本机回环")
    else:
        host = ipaddress.IPv4Address(cfg["host"])
        subnet = ipaddress.IPv4Network("192.168.10.0/24")
        if host not in subnet or host in (subnet.network_address, subnet.broadcast_address):
            errors.append("主机不是 192.168.10.0/24 可用地址")
        for key in NETWORK:
            if cfg["firmware"].get(key) is not True:
                errors.append("须核实编译产物 " + key)
    rows = cfg["boards"]
    if len(rows) != 5 or {b["board"] for b in rows} != set(range(5)):
        raise ValueError("必须恰好五块不同板 0..4")
    reference = template(route)["boards"]
    resources = {cfg["host"]}
    for row in rows:
        i = row["board"]
        if type(i) is not int:
            raise ValueError("板号须为整数")
        for field in ("sysid", "sys_hitl", "runner_port", "peer_port"):
            if type(row.get(field)) is not int or row[field] != reference[i][field]:
                errors.append(f"B{i} {field} 应为 {reference[i][field]}")
        if route == "A":
            path = row["device"]
            if not re.fullmatch(r"/dev/(?:tty[\w.-]+|serial/by-id/[\w.:+-]+)|COM[1-9]\d*", path):
                errors.append(f"B{i} 串口路径无效")
            ident = str(Path(path).resolve())
            if type(row["baud"]) is not int or row["baud"] not in (921600, 2000000):
                errors.append(f"B{i} 速率仅接受 921600 / 2000000")
        else:
            ident = str(ipaddress.IPv4Address(row["ip"]))
            if ident != reference[i]["ip"]:
                errors.append(f"B{i} 与 Link.hpp 固定地址不符")
        if ident in resources:
            errors.append(f"B{i} 重复设备或 IP {ident}")
        resources.add(ident)
    return errors


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--template", choices="AB")
    mode.add_argument("--check", type=Path)
    mode.add_argument("--bandwidth", action="store_true")
    args = parser.parse_args(argv)
    try:
        if args.template:
            print(json.dumps(template(args.template), indent=2))
        elif args.bandwidth:
            for speed in (921600, 2000000):
                for signed in (False, True):
                    print(json.dumps(dict(signed=signed, **bandwidth(speed, signed))))
        else:
            errors = validate(json.loads(args.check.read_text(encoding="utf-8")))
            if errors:
                print("FAIL", *errors, sep="\n")
                return 2
            print("PASS 静态配置与人工确认字段齐全，尚需实物复核及链路实测")
    except (OSError, ValueError, TypeError, KeyError, AttributeError, RuntimeError) as exc:
        parser.error(str(exc))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
