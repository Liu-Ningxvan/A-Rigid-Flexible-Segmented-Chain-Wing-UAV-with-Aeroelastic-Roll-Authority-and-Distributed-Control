#!/usr/bin/env python3
"""五板只读体检。所有结论从原始采样重算；单板可排查但不能代替整机验收。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re

from bench_link import ANSI, CAN, FLOATS, PARAMS, STATUS, collect, endpoint, now

STACKS = ("wq:rsls_ctrl", "wq:rate_ctrl", "HPWORK")
REASONS = ("HardLock", "Disarmed", "InvalidSensor", "NoIO", "NoMode", "PeerVeto",
           "ZeroPower", "NoGroup", "MotorVeto", "PublicationLost")
COUNTERS = ("rx_transport_error_count", "rx_reassembly_drop_count", "rx_drop_count", "tx_drop_count")
SCHEMA = "chainwing.bench.v1"


def field(pattern, value, convert=str):
    found = re.search(pattern, value, re.I | re.M)
    return convert(found[1]) if found else None


def number(text):
    return int(text, 0) if text.lower().startswith(("0x", "0b")) else int(text)


def parse_stacks(work, ps):
    result = {}
    for name in STACKS:
        tag = rf"(?<![\w:]){re.escape(name)}(?![\w:])"
        for line in (ps + "\n" + work).splitlines():
            if not re.search(tag, line, re.I):
                continue
            match = re.search(r"\b(\d+)\s+(\d+)\s+\d+(?:\.\d+)?\s*%", line)
            if not match:
                match = re.search(r"stack(?:size)?[ =:]+(\d+).*?(?:used|high.water)[ =:]+(\d+)", line, re.I)
            if match:
                size, high = map(int, match.groups())
                result[name] = dict(size=size, high_water=high, remaining=size-high,
                                    margin_pct=(size-high)*100/size if size else None)
                break
    return result


def parse_memory(text):
    # NuttX free 读取 /proc/meminfo，首行为列名，首个数据行是系统堆。
    lines = text.splitlines()
    for i, line in enumerate(lines):
        if re.search(r"total\s+used\s+free\s+largest\b", line, re.I):
            for row in lines[i+1:]:
                m = re.search(r"(?:^|\s)(\d+)\s+(\d+)\s+(\d+)\s+(\d+)(?:\s|$)", row)
                if m:
                    return dict(zip(("total", "used", "free", "largest"), map(int, m.groups())))
    return {}


def parse_ctrl(text):
    out = {}
    for key, pattern in (("board", r"\bboard\s+(\d+)"), ("mode", r"\bMODE\s+(\d+)"),
                         ("drops", r"TX drops\s+(\d+)"), ("callbacks", r"gyro callbacks\s+(\d+)")):
        out[key] = field(pattern, text, int)
    out["io"] = field(r"CAN I/O\s+(\w+)", text)
    for name in ("deny", "battery_valid", "output_seq", "timeouts", "latched"):
        out[name] = field(rf"\b{name}\s*=\s*(0x[\da-f]+|\d+)\b", text, number)
    mask = out["deny"] or 0
    out["reasons"] = [reason for bit, reason in enumerate(REASONS) if mask & (1 << bit)]
    if mask >> len(REASONS):
        out["reasons"].append("unknown bits")
    return out


def parse_can(text):
    fields = ("timestamp", "board_id", "heartbeat_mask", "can_miss_count", "can_ok_count",
              "can1_lost", "can2_lost", "primary_failover", *COUNTERS)
    def scalar(token):
        if token.lower() in ("true", "false"):
            return int(token.lower() == "true")
        return number(token)
    return {key: field(rf"^\s*{key}\s*:\s*(0x[\da-f]+|0b[01]+|\d+|true|false)\b", text, scalar)
            for key in fields}


def inspect_board(raw):
    errors = list(raw.get("errors", []))
    p = raw.get("params", {})
    nsh = {k: ANSI.sub("", v).replace("\r", "") for k, v in raw.get("nsh", {}).items()}
    bid = p.get("RSLS_BOARD_ID")
    valid_id = type(bid) is int and 0 <= bid <= 4
    if not valid_id:
        errors.append("RSLS_BOARD_ID 必须为 0..4")
    missing = [k for k in PARAMS if type(p.get(k)) not in (float, int) or not math.isfinite(p[k])]
    if missing:
        errors.append("缺失或无效参数 " + ", ".join(missing))
    for key in PARAMS:
        if key not in FLOATS and key not in missing and type(p[key]) is not int:
            errors.append(key + " 需要 INT32")
    expected = {"SYS_AUTOSTART": 40099, "PWM_MAIN_TIM0": 333, "PWM_MAIN_TIM1": 400,
                "PWM_LEVEL_CONT": 1, "EKF2_ATT_LOCK": 3 if bid == 0 else 7,
                "MAV_SYS_ID": raw.get("system_id")}
    for i, func in enumerate([201, 202, 0, 0, 101, 102 if bid == 0 else 0], 1):
        expected[f"PWM_MAIN_FUNC{i}"] = func
    for key, value in expected.items():
        if p.get(key) != value:
            errors.append(f"{key}={p.get(key)}，期望 {value}")
    if type(raw.get("system_id")) is not int or not 1 <= raw["system_id"] <= 255:
        errors.append("无有效 MAVLink 系统号")
    for key, allowed in (("RSLS_ARCH_MODE", (1, 2)), ("RSLS_CAN_MODE", (0, 1)),
                         ("RSLS_GND_PIVOT", (0, 1)), ("RSLS_CAL_VALID", (0, 1))):
        if p.get(key) not in allowed:
            errors.append(key + " 超出范围")
    for key, lo, hi in (("RSLS_THR_MAX", 0, 1), ("RSLS_WD_GLIDE", -1, 1),
                        ("RSLS_CAL_R_DEG", -15, 15), ("RSLS_CAL_P_DEG", -15, 15),
                        ("RSLS_CAL_Y_DEG", -180, 180)):
        if key not in missing and not lo <= p[key] <= hi:
            errors.append(key + " 越界")
    uid = raw.get("uid", "")
    if not re.fullmatch(r"[0-9a-fA-F]{16}", uid) or int(uid, 16) in (0, 2**64-1):
        errors.append("无有效硬件 UID")
    custom = raw.get("flight_custom_version", "")
    full = field(r"PX4 git-hash:\s*([0-9a-f]{40})\b", nsh.get("ver git", ""))
    prefix = bytes.fromhex(custom)[3:][::-1].hex() if re.fullmatch("[0-9a-fA-F]{16}", custom) else ""
    if type(raw.get("flight_sw_version")) is not int or not 0 <= raw["flight_sw_version"] <= 0xffffffff:
        errors.append("无有效 flight_sw_version")
    if not full or not prefix or not int(prefix, 16) or not full.lower().startswith(prefix):
        errors.append("ver git 与 AUTOPILOT_VERSION 缺失或不一致")
    work = nsh.get("work_queue status", "")
    stacks = parse_stacks(work, nsh.get("ps", ""))
    for key in STACKS:
        row = stacks.get(key)
        if key.startswith("wq:") and key not in work:
            errors.append(key + " 未在 work_queue status 中运行")
        if not row or not (0 < row["high_water"] <= row["size"]):
            errors.append(key + " 栈证据缺失或无效")
        elif row["remaining"] * 2 < row["size"]:
            errors.append(key + " 剩余栈 <50%")
    memory = parse_memory(nsh.get("free", ""))
    if not memory or not 0 < memory["largest"] <= memory["free"] <= memory["total"]:
        errors.append("free 堆证据缺失或无效")
    ctrl = [parse_ctrl(nsh.get(STATUS + suffix, "")) for suffix in ("", "#2")]
    samples = [parse_can(nsh.get(CAN + suffix, "")) for suffix in ("", "#2")]
    for i, (c, can) in enumerate(zip(ctrl, samples), 1):
        if None in c.values() or None in can.values():
            errors.append(f"采样 {i} 状态或 CAN 证据不完整")
        if c["board"] != bid or can["board_id"] != bid or c["mode"] != p.get("RSLS_ARCH_MODE"):
            errors.append("运行板号或有效架构与参数不符")
        if c["latched"] != 0 or (c["deny"] or 0) & 512:
            errors.append("停发锁存或发布丢失")
        if c["battery_valid"] != 1:
            errors.append("电池状态无效")
        if c["io"] != "ready" or can["heartbeat_mask"] != 31:
            errors.append("CAN 未就绪或心跳掩码非 31")
        if p.get("RSLS_CAN_MODE") == 0:
            if can["can1_lost"] != 0 or can["can2_lost"] != 0 or can["primary_failover"] != 0:
                errors.append("CAN 镜像链路失联或路由异常")
        else:
            # DualCanTransport::routes() 主备模式仅向活动通道发送。
            active = "can2_lost" if can["primary_failover"] else "can1_lost"
            if can["primary_failover"] not in (0, 1) or can[active] != 0:
                errors.append("CAN 活动链路失联")
    if samples[0]["primary_failover"] != samples[1]["primary_failover"]:
        errors.append("采样窗口内发生 CAN 切换，待稳定后复查")
    first, last = samples
    if all(None not in row.values() for row in samples):
        if first["timestamp"] <= 0 or last["timestamp"] <= first["timestamp"]:
            errors.append("CAN 样本陈旧或时间倒退")
        if first["can_miss_count"] and last["can_miss_count"]:
            errors.append("两个采样点均有 CAN 连续漏帧")
        for key in COUNTERS:
            if last[key] != first[key]:
                errors.append("CAN 错帧/计数变化 " + key)
    if ctrl[0]["drops"] != ctrl[1]["drops"] or ctrl[0]["timeouts"] != ctrl[1]["timeouts"]:
        errors.append("控制器 TX drops 或 timeouts 变化")
    warnings = []
    if p.get("RSLS_CAN_MODE") == 1:
        warnings.append("主备模式只验证活动链路，备用线路须独立验证")
        if samples[1]["primary_failover"]:
            warnings.append("已切换到 CAN2，复核 CAN1")
    if p.get("RSLS_CAL_VALID") == 0:
        warnings.append("未校零，须人工核对")
    if any((c.get("deny") or 0) & ~2 for c in ctrl):
        warnings.append("除 Disarmed 外还有拒绝位，逐项复核")
    return dict(board=bid, firmware=full, hash_prefix=prefix, stacks=stacks, heap=memory,
                controller=ctrl, can=samples, errors=list(dict.fromkeys(errors)), warnings=warnings)


def evaluate(boards):
    if not 1 <= len(boards) <= 5:
        raise ValueError("只支持 1–5 块板")
    checks = [inspect_board(raw) for raw in boards]
    errors = []
    ids = [b["board"] for b in checks]
    if len(set(ids)) != len(ids):
        errors.append("重复板号")
    if set(ids) != set(range(5)):
        errors.append("五板集合不完整，必须恰为 0..4")
    for label, values in (
        ("硬件 UID", [r.get("uid", "").lower() for r in boards]),
        ("MAV_SYS_ID", [r["params"].get("MAV_SYS_ID") for r in boards]),
        ("端点", [r.get("endpoint") for r in boards]),
    ):
        if len(set(values)) != len(values):
            errors.append(label + " 重复")
    for label, values in (("固件哈希", [r["firmware"] for r in checks]),
                          ("固件版本", [r.get("flight_custom_version") for r in boards]),
                          ("flight_sw_version", [r.get("flight_sw_version") for r in boards]),
                          ("架构", [r["params"].get("RSLS_ARCH_MODE") for r in boards]),
                          ("CAN 模式", [r["params"].get("RSLS_CAN_MODE") for r in boards]),
                          ("CAN 活动通道", [r["can"][-1]["primary_failover"] for r in checks])):
        if len(set(values)) != 1:
            errors.append(label + " 不一致")
    return dict(passed=not errors and not any(r["errors"] for r in checks), errors=errors, checks=checks)


def mock_board(i):
    """离线夹具与真实采样用同一解析器，禁止把此输出作为实板签收证据。"""
    p = dict(SYS_AUTOSTART=40099, RSLS_BOARD_ID=i, MAV_SYS_ID=i+1, RSLS_ARCH_MODE=2,
             RSLS_CAN_MODE=0, RSLS_THR_MAX=1.0, RSLS_WD_GLIDE=-1.0, RSLS_GND_PIVOT=0,
             RSLS_CAL_VALID=1, RSLS_CAL_R_DEG=0.2, RSLS_CAL_P_DEG=-0.1, RSLS_CAL_Y_DEG=0.0,
             EKF2_ATT_LOCK=3 if i == 0 else 7, PWM_MAIN_TIM0=333, PWM_MAIN_TIM1=400,
             PWM_LEVEL_CONT=1)
    p.update({f"PWM_MAIN_FUNC{k}": f for k, f in enumerate([201, 202, 0, 0, 101, 102 if not i else 0], 1)})
    sha = "0123456789abcdef" * 2 + "01234567"
    status = (f"INFO  [rsls_dualrate_ctrl] board {i} | MODE 2 | gyro callbacks 500 | CAN I/O ready | TX drops 0\n"
              "INFO  [rsls_dualrate_ctrl] deny=0x2 battery_valid=1 output_seq=300 timeouts=0 latched=0\n")
    can = (f"TOPIC: rsls_can_status\n  timestamp: 1200000 (0.001 seconds ago)\n  board_id: {i}\n"
           "  can_miss_count: 0\n  can_ok_count: 800\n  heartbeat_mask: 31\n"
           "  can1_lost: False\n  can2_lost: False\n  primary_failover: False\n" + "".join(f"  {k}: 0\n" for k in COUNTERS))
    nsh = {"ver git": "PX4 git-hash: " + sha,
           "work_queue status": "Work Queue: 12 threads\n  1) wq:rsls_ctrl\n  2) wq:rate_ctrl",
           "ps": ("  PID PRI POLICY TYPE NPX STATE EVENT STACK USED FILLED COMMAND\n"
                  "   12 249 FIFO Kthread --- Waiting Signal 003072 001024 33.3% hpwork\n"
                  "   35 242 FIFO Task    --- Waiting Semaphore 008192 003384 41.3% wq:rsls_ctrl\n"
                  "   36 241 FIFO Task    --- Waiting Semaphore 003150 001575 50.0% wq:rate_ctrl\n"),
           "free": "            total    used    free    largest    nused nfree\n"
                   "Mem:       512000  315392  196608     131072     1072   110",
           STATUS: status, STATUS+"#2": status.replace("seq=300", "seq=402"),
           CAN: can, CAN+"#2": can.replace("1200000", "2200000").replace("800", "904")}
    return dict(endpoint=f"mock:{i}", captured=now(), system_id=i+1, component_id=1, params=p,
                uid=f"{4096+i:016x}", uid2=f"{4096+i:036x}", flight_sw_version=17825791,
                flight_custom_version="0000008967452301", nsh=nsh, errors=[])


def report(doc):
    verdict = "通过" if doc["result"]["passed"] else "未通过"
    lines = ["# 五板实机台架体检报告", "", f"采集方式 **{doc['source']}**　UTC {doc['time']}　硬判据 **{verdict}**",
             "", "只读排查记录。模拟及回放不可签作实板证据。通过仅覆盖列出的诊断项，不构成解锁许可。",
             "", "跨板异常　" + ("、".join(doc["result"]["errors"]) or "无"), ""]
    for raw, b in zip(doc["boards"], doc["result"]["checks"]):
        p, heap = raw["params"], b["heap"]
        lines.extend([f"## 板 {b['board']}　{raw['endpoint']}", "",
                      f"UID `{raw.get('uid')}`　固件 `{b['firmware']}`",
                      "", "| 线程 | 栈 B | 已用高水位 B | 剩余 B | 剩余 % |",
                      "|---|---:|---:|---:|---:|"])
        for name in STACKS:
            row = b["stacks"].get(name)
            if row and row["margin_pct"] is not None:
                lines.append(f"| {name} | {row['size']} | {row['high_water']} | {row['remaining']} | {row['margin_pct']:.2f} |")
            else:
                lines.append(f"| {name} | 缺失 | — | — | — |")
        lines += ["", f"堆总量 / 空闲 / 最大块（B）　{heap.get('total')} / {heap.get('free')} / {heap.get('largest')}",
                  "", "| 参数 | 实读 | 参数 | 实读 |", "|---|---:|---|---:|"]
        for a, k in zip(PARAMS[::2], PARAMS[1::2]):
            lines.append(f"| {a} | {p.get(a)} | {k} | {p.get(k)} |")
        for i, (c, s) in enumerate(zip(b["controller"], b["can"]), 1):
            lines += ["", f"采样 {i}　MODE {c['mode']}，心跳 {s['heartbeat_mask']}，电池有效 {c['battery_valid']}，"
                      f"CAN1/2 丢失 {s['can1_lost']}/{s['can2_lost']}，主备切换 {s['primary_failover']}，"
                      f"输出序号 {c['output_seq']}，超时 {c['timeouts']}，停发锁存 {c['latched']}，拒绝位 {c['deny']}（{', '.join(c['reasons']) or '无'}）。",
                      "", "、".join(f"{key}={s[key]}" for key in COUNTERS)]
        lines += ["", "异常　" + ("、".join(b["errors"]) or "无"), "",
                  "人工复核　" + ("、".join(b["warnings"]) or "无"), ""]
    if doc["source"] == "live" and doc["result"]["passed"]:
        lines += ["操作员 __________　复核员 __________　日期 __________"]
    else:
        lines += ["本记录不可作五板实机通过签收。"]
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--endpoints", nargs="+", help="一板一个 USB/UART 或监听 UDP 端点")
    mode.add_argument("--mock", action="store_true")
    mode.add_argument("--replay", type=Path, help="从本工具的 JSON 原始记录重算")
    parser.add_argument("--timeout", type=float, default=4, help="每项读取超时秒数")
    parser.add_argument("--interval", type=float, default=1, help="CAN 两次采样的间隔秒数")
    parser.add_argument("--out", type=Path, default=Path.home() / "chainwing-bench-reports")
    args = parser.parse_args(argv)
    if not (0.1 <= args.timeout <= 60 and 0.1 <= args.interval <= 60):
        parser.error("timeout 和 interval 必须在 0.1–60 秒之间")
    try:
        if args.mock:
            source, boards = "mock", [mock_board(i) for i in range(5)]
        elif args.replay:
            previous = json.loads(args.replay.read_text(encoding="utf-8"))
            if previous["schema"] != SCHEMA:
                raise ValueError("快照版本不符")
            source, boards = "replay", previous["boards"]
        else:
            source = "live"
            if not 1 <= len(args.endpoints) <= 5 or len(set(map(endpoint, args.endpoints))) != len(args.endpoints):
                parser.error("需要 1–5 个独立且不重复的端点")
            with ThreadPoolExecutor(max_workers=5) as pool:
                boards = list(pool.map(lambda x: collect(x, args.timeout, args.interval), args.endpoints))
        doc = dict(schema=SCHEMA, time=now(), source=source, boards=boards, result=evaluate(boards))
        output = report(doc)
        encoded = json.dumps(doc, ensure_ascii=False, indent=2, allow_nan=False)
        args.out.mkdir(parents=True, exist_ok=True)
        stem = args.out / datetime.now(timezone.utc).strftime("audit_%Y%m%dT%H%M%S_%fZ")
        stem.with_suffix(".json").write_text(encoded + "\n", encoding="utf-8")
        stem.with_suffix(".md").write_text(output, encoding="utf-8")
    except (AttributeError, KeyError, TypeError, ValueError, OSError, OverflowError) as exc:
        parser.error(str(exc))
    print("PASS" if doc["result"]["passed"] else "FAIL", source, stem.with_suffix(".md"))
    return 0 if doc["result"]["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
