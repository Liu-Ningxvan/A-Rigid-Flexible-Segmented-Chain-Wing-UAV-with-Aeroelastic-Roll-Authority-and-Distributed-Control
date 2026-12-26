#!/usr/bin/env python3
"""Chainwing CI 的版本锁视图、全量 Python 编译和项目 Markdown 检查。"""
import argparse
from functools import lru_cache
from pathlib import Path
import py_compile
import re
import shutil
import tempfile
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[4]
TOOLS = ROOT / "Tools/simulation/chainwing"


def source_view(destination):
    """只在一次性副本内还原 PX4 锁中包含的 .github/workflows 原路径。"""
    target = destination.resolve()
    if target == ROOT or ROOT in target.parents or destination.is_symlink():
        raise ValueError("版本锁视图必须在仓库外，且不能是软链接")
    active = ROOT / ".github/workflows"
    archived = ROOT / ".github/upstream-workflows-disabled"
    if {p.name for p in active.iterdir()} != {"chainwing-ci.yml"} or not (active/"chainwing-ci.yml").is_file():
        raise ValueError("发现非预期活动工作流")
    if not archived.is_dir() or archived.is_symlink() or len(list(archived.glob("*.yml"))) != 24:
        raise ValueError("上游工作流归档不完整")
    # 创建全新目录，不使用已有目录，不跟随仓库中的符号链接，也不改动 checkout。
    def ignored(folder, _):
        if Path(folder) == ROOT:
            return {".git", "build"}
        if Path(folder) == ROOT / ".github":
            return {"workflows"}
        return set()
    shutil.copytree(ROOT, target, symlinks=True, ignore=ignored)
    (target / archived.relative_to(ROOT)).rename(target / active.relative_to(ROOT))
    print("PX4 source view: 24 archived workflows restored to their locked paths")


def syntax():
    files = sorted(TOOLS.rglob("*.py"))
    with tempfile.TemporaryDirectory() as folder:
        for i, file in enumerate(files):
            py_compile.compile(str(file), cfile=f"{folder}/{i}.pyc", doraise=True)
    print(f"py_compile: {len(files)} Python files")


def body(file):
    text = file.read_text(encoding="utf-8-sig")
    text = re.sub(r"^ {0,3}(```+|~~~+).*?^ {0,3}\1\s*$", "", text, flags=re.M | re.S)
    return re.sub(r"<!--.*?-->", "", text, flags=re.S)


@lru_cache(maxsize=64)
def anchors(file):
    text = body(file)
    values = set(re.findall(r'<(?:a|span)\s+(?:name|id)=["\']([^"\']+)', text))
    for raw in re.findall(r"^#{1,6}\s+(.+?)\s*#*\s*$", text, re.M):
        slug = re.sub(r"[^\w \-]", "", raw.lower()).replace(" ", "-")
        label = slug
        i = 0
        while label in values:
            i += 1
            label = f"{slug}-{i}"
        values.add(label)
    return values


def links():
    files = [ROOT/"README.md", ROOT/"CHAINWING_MODIFICATIONS.md"]
    for directory in (ROOT/"docs/chainwing", ROOT/"src/modules/rsls_dualrate_ctrl", TOOLS):
        files.extend(p for p in directory.rglob("*.md") if "vendor" not in p.relative_to(ROOT).parts)
    bad = []
    count = 0
    for file in sorted(files):
        text = body(file)
        urls = re.findall(r"\]\(\s*(<[^>\n]+>|(?:[^\s()]|\([^()\s]*\))+)", text)
        urls += re.findall(r"^\s{0,3}\[[^\]\n]+\]:\s*(<[^>\n]+>|\S+)", text, re.M)
        urls += re.findall(r'<(?:a|img)\b[^>]*?\b(?:href|src)=["\']([^"\']+)', text, re.I)
        for url in urls:
            parts = urlsplit(url.strip("<>"))
            if parts.scheme or parts.netloc:
                continue
            path = unquote(parts.path)
            target = (file.parent / path).resolve() if path else file
            frag = unquote(parts.fragment)
            count += 1
            if not target.is_relative_to(ROOT) or not target.exists():
                bad.append(f"{file.relative_to(ROOT)} -> {url}")
            elif frag and target.suffix.lower() == ".md" and frag not in anchors(target):
                bad.append(f"{file.relative_to(ROOT)} -> {url} (anchor)")
    if bad:
        raise SystemExit("\n".join(bad))
    if not count:
        raise SystemExit("没有找到相对内链")
    print(f"Markdown: {len(files)} project documents, {count} local links")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-view", type=Path)
    args = parser.parse_args()
    if args.source_view:
        source_view(args.source_view)
    else:
        syntax()
        links()
