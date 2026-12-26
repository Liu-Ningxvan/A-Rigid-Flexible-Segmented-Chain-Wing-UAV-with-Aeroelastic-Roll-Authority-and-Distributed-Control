#!/usr/bin/env python3
"""只读纸质示波器验收表。无通信后端，不发送测试、参数、解锁或电机命令。"""
import argparse
import json
import math
from pathlib import Path
import re

# 对应 boards/cuav/7-nano/src/timer_config.cpp 的 MAIN 1..6。
PINS = (("PI0", 5, 4), ("PH12", 5, 3), ("PH11", 5, 2),
        ("PH10", 5, 1), ("PD13", 4, 2), ("PD14", 4, 3))
PULSES = ("DIS", "MIN", "MAX", "FAIL")
SCHEMA = "chainwing.scope.v1"


def mapping(board):
    if type(board) is not int or board not in range(5):
        raise ValueError("板号须为 0..4")
    functions = [201, 202, 0, 0, 101, 102 if board == 0 else 0]
    rows = []
    for n, ((gpio, timer, ch), func) in enumerate(zip(PINS, functions), 1):
        kind = "servo" if func >= 200 else "motor" if func else "off"
        rows.append(dict(board=board, pin=f"M{n}", gpio=gpio, timer=f"TIM{timer} CH{ch}",
                         function=func, kind=kind, rate=(333 if timer == 5 else 400) if func else 0))
    return rows


def template(boards):
    rows = []
    for board in boards:
        for pin in mapping(board):
            if pin["kind"] == "off":
                rows.append(dict(**pin, silent=None))
                continue
            ref = dict.fromkeys((*PULSES, "REV"))
            measured = dict.fromkeys((*PULSES, "REV", "hz", "level_v", "estop_safe", "poweroff_safe"))
            if pin["kind"] == "servo":
                measured.update(zero_ok=None, positive_ok=None, negative_ok=None, direction_ok=None)
            else:
                measured.update(esc_disconnected=None)
            rows.append(dict(**pin, reference=ref, measured=measured))
    return dict(schema=SCHEMA, boards=boards, PWM_LEVEL_CONT=1, props_removed=False,
                independent_check=False, operator="", witness="", instrument="", date="", channels=rows)


def from_snapshot(snapshot):
    """把实机体检记录中的板号、UID 和测量表绑定，禁止用串口次序代替板号。"""
    if snapshot["schema"] != "chainwing.bench.v1" or snapshot["source"] != "live":
        raise ValueError("绑定设备必须使用 live 原始快照")
    uids = {}
    for raw in snapshot["boards"]:
        board = raw["params"]["RSLS_BOARD_ID"]
        mapping(board)
        uid = raw["uid"].lower()
        if (board in uids or uid in uids.values() or not re.fullmatch("[a-f0-9]{16}", uid)
                or int(uid, 16) in (0, 2**64-1)):
            raise ValueError("板号或 UID 重复、无效")
        uids[board] = uid
    if not uids:
        raise ValueError("快照没有可识别设备")
    doc = template(sorted(uids))
    doc["audit_time"] = snapshot["time"]
    doc["board_uids"] = {str(k): v for k, v in uids.items()}
    return doc


def numeric(v):
    return type(v) in (int, float) and math.isfinite(v)


def validate(doc, confirmed):
    if not confirmed or doc.get("props_removed") is not True or doc.get("independent_check") is not True:
        raise ValueError("录入须传 --confirm-props-removed，且记录中两人确认拆桨与动力隔离")
    if doc.get("schema") != SCHEMA or type(doc.get("PWM_LEVEL_CONT")) is not int or doc["PWM_LEVEL_CONT"] != 1:
        raise ValueError("版本或 PWM_LEVEL_CONT 不符")
    boards = doc["boards"]
    if not isinstance(boards, list) or not boards or sorted(set(boards)) != boards:
        raise ValueError("板号为空、重复或乱序")
    for key in ("operator", "witness", "instrument", "date"):
        if not isinstance(doc.get(key), str) or not doc[key].strip():
            raise ValueError("请填写 " + key)
    if doc["operator"].strip() == doc["witness"].strip():
        raise ValueError("双人复核必须独立")
    canonical = template(boards)["channels"]
    rows = doc["channels"]
    if len(canonical) != len(rows):
        raise ValueError("通道缺失或重复")
    errors = []
    for row, target in zip(rows, canonical):
        for key in ("board", "pin", "function", "gpio", "timer", "kind", "rate"):
            if type(row[key]) != type(target[key]) or row[key] != target[key]:
                raise ValueError(f"板号、顺序或映射被改写 {key}")
        name = f"B{row['board']}/{row['pin']}"
        if row["kind"] == "off":
            if row.get("silent") is not True:
                errors.append(name + " 未确认无脉冲")
            continue
        ref, obs = row["reference"], row["measured"]
        for key in PULSES:
            a, b = ref.get(key), obs.get(key)
            if not all(numeric(x) and 0 <= x < 1e6/row["rate"] for x in (a, b)):
                errors.append(f"{name} {key} 缺失或超出周期")
            elif abs(a-b) > 5 or (a == 0) != (b == 0):
                errors.append(f"{name} {key} 偏差或停脉冲状态不符")
        for values in (ref, obs):
            lo, hi = values.get("MIN"), values.get("MAX")
            if not (numeric(lo) and numeric(hi) and 0 < lo < hi):
                errors.append(name + " MIN/MAX 顺序无效")
        if not all(type(v.get("REV")) is bool for v in (ref, obs)) or ref["REV"] != obs["REV"]:
            errors.append(name + " REV")
        for key, value, tol in (("hz", row["rate"], row["rate"]*0.01), ("level_v", 5, 0.25)):
            if not numeric(obs.get(key)) or abs(obs[key]-value) > tol:
                errors.append(name + " " + key)
        for key in target["measured"]:
            if (key.endswith(("_ok", "_safe")) or key == "esc_disconnected") and obs.get(key) is not True:
                errors.append(name + " " + key)
    if boards != list(range(5)):
        errors.append("仅为分板记录，整机签收要求 0..4 五板")
    return errors


def render(doc, errors=None):
    result = "空表 · 不可签收" if errors is None else "未通过" if errors else "通过"
    lines = ["# 10 舵 6 电机无桨示波器验收记录表", "", f"**{result}**　PWM_LEVEL_CONT=1",
             "", "先拆除全部桨叶、断开 ESC 动力及信号并固定机构。两人复核。电机口仅接示波器。"
             "本表不产生激励，未测项不得填合格。", "",
             f"操作员 {doc['operator'] or '________'}　复核员 {doc['witness'] or '________'}　"
             f"仪器 {doc['instrument'] or '________'}　日期 {doc['date'] or '________'}", "",
             "拆桨确认 □　动力隔离 □　急停验证 □　参考值 / 实测值以 µs 记录，0 表示无脉冲。"]
    for b in doc["boards"]:
        uid = doc.get("board_uids", {}).get(str(b), "________")
        lines += ["", f"## 板 {b}　UID {uid}", "", "| 口 / GPIO | 定时器 | 功能 | Hz 目标/实测 | V | DIS | MIN | MAX | FAIL | REV |",
                  "|---|---|---|---|---|---|---|---|---|---|"]
        details = []
        for row in doc["channels"]:
            if row["board"] != b:
                continue
            pin = row["pin"]
            base = f"| {pin} / {row['gpio']} | {row['timer']} | {row['function']} |"
            def fmt(value):
                return "____" if value is None else str(value)
            if row["kind"] == "off":
                lines.append(base + f" 关闭 | 无脉冲 {fmt(row['silent'])} | — | — | — | — | — |")
                continue
            r, m = row["reference"], row["measured"]
            cells = [f"{fmt(r[k])}/{fmt(m[k])}" for k in (*PULSES, "REV")]
            lines.append(base + f" {row['rate']}/{fmt(m['hz'])} | {fmt(m['level_v'])} | " + " | ".join(cells) + " |")
            checks = [("急停安全", "estop_safe"), ("掉电回位/安全态", "poweroff_safe")]
            if row["kind"] == "servo":
                checks += [("机械零位", "zero_ok"), ("正小行程", "positive_ok"),
                           ("负小行程", "negative_ok"), ("舵向", "direction_ok")]
            else:
                checks.append(("ESC 断开", "esc_disconnected"))
            details.append("- " + pin + "　" + "　".join(f"{k} {fmt(m.get(v))}" for k, v in checks))
        lines += ["", *details]
    if errors:
        lines += ["", "## 待复核项", ""] + ["- " + item for item in errors]
    if errors == []:
        lines += ["", "操作员签字 __________　复核签字 __________"]
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="默认只读，生成空表")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--audit", type=Path, help="按 live 体检 JSON 的板号和 UID 生成空表")
    source.add_argument("--board-id", type=int, choices=range(5), help="默认全部五板")
    parser.add_argument("--measurements", type=Path, help="已填写的 JSON 表")
    parser.add_argument("--out", type=Path, default=Path.home() / "chainwing-bench-reports")
    parser.add_argument("--confirm-props-removed", action="store_true", help="仅供核对已完成的人工记录")
    args = parser.parse_args(argv)
    try:
        if args.measurements:
            if args.dry_run or args.audit or args.board_id is not None:
                parser.error("导入时以记录中的板号为准，不能混用空表选项")
            doc = json.loads(args.measurements.read_text(encoding="utf-8"))
            errors = validate(doc, args.confirm_props_removed)
            stem = "pwm_review"
        else:
            if args.audit:
                doc = from_snapshot(json.loads(args.audit.read_text(encoding="utf-8")))
            else:
                doc = template(list(range(5)) if args.board_id is None else [args.board_id])
            errors = None
            stem = "pwm_template" + ("" if args.board_id is None else f"_B{args.board_id}")
        args.out.mkdir(parents=True, exist_ok=True)
        if errors is None:
            with (args.out / (stem + ".json")).open("x", encoding="utf-8") as fp:
                json.dump(doc, fp, indent=2)
        path = args.out / (stem + ".md")
        with path.open("x", encoding="utf-8") as fp:
            fp.write(render(doc, errors))
        print(path)
        return 2 if errors else 0
    except (OSError, ValueError, TypeError, AttributeError, KeyError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
