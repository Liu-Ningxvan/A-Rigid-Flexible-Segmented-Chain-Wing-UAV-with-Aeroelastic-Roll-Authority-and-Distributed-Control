#!/usr/bin/env python3
"""Rebuild Git tree IDs from the PX4 root and its vendored sources, offline."""
import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PX = ROOT.parents[2]
LOCK = json.loads((ROOT / 'vendor/px4_sources.json').read_text())
MAIN = '.'
README_DIVIDER = b'<!-- BEGIN UNMODIFIED PX4 README -->\n'
# Only distribution metadata and generated output live outside the firmware tree.
# Each vendor dependency below the tools directory is also verified separately.
EXTRA = {
    '.git', 'build', 'CHAINWING_MODIFICATIONS.md', 'docs/chainwing',
    'Tools/simulation/chainwing', 'src/modules/rsls_dualrate_ctrl/README.md',
    *(s + '/.gitattributes' for s in ('src', 'Tools', 'platforms')),
}


def object_id(kind, data):
    # Standard Git object identifiers, for matching the published tree records.
    return hashlib.sha1(kind + b' %d\0' % len(data) + data).digest()


def inspect_sources():
    repos = LOCK['repos']
    subs = {p: v['sha'] for p, v in repos.items() if p != MAIN}
    subs.update(LOCK['uninitialized'])
    children = {}
    for path, commit in subs.items():
        parent, name = path.rsplit('/', 1)
        children.setdefault(parent, {})[name] = bytes.fromhex(commit)

    # A tree containing only an omitted gitlink has no directory on disk.
    virtual = {}
    for parent in children:
        while not (PX / parent).exists():
            parent, leaf = parent.rsplit('/', 1)
            virtual.setdefault(parent, set()).add(leaf)

    def tree(folder, original=False):
        # Restore nested links in memory only. Check each materialized child separately.
        entries = []
        linked = children.get(folder, {})
        for name, commit in linked.items():
            entries.append((os.fsencode(name), b'160000', commit))
        for name in virtual.get(folder, ()):
            entries.append((os.fsencode(name), b'40000', tree(folder + '/' + name, original)))
        items = os.scandir(PX / folder) if (PX / folder).exists() else ()
        for item in items:
            rel = item.name if folder == MAIN else folder + '/' + item.name
            if rel in EXTRA or item.name == '__pycache__':
                continue
            if item.name in linked:
                if rel in LOCK['uninitialized'] and (not item.is_dir(follow_symlinks=False) or
                                                     any(Path(item.path).iterdir())):
                    raise ValueError('Unexpected contents at ' + rel)
                continue
            name = os.fsencode(item.name)
            if item.is_dir(follow_symlinks=False):
                oid = tree(rel, original)
                if oid is not None:
                    entries.append((name, b'40000', oid))
                continue
            if item.is_symlink():
                mode, data = b'120000', os.fsencode(os.readlink(item.path))
            else:
                mode = b'100755' if item.stat().st_mode & 0o111 else b'100644'
                data = Path(item.path).read_bytes()
                if rel == 'README.md':
                    data = data.partition(README_DIVIDER)[-1] if README_DIVIDER in data else data
                if original and b'[Chainwing Xin2]' in data:
                    data = b''.join(line for line in data.splitlines(keepends=True)
                                    if not line.lstrip().startswith((b'// [Chainwing Xin2]', b'# [Chainwing Xin2]')))
            entries.append((name, mode, object_id(b'blob', data)))
        if not entries:
            return None
        entries.sort(key=lambda row: row[0] + (b'/' if row[1] == b'40000' else b''))
        return object_id(b'tree', b''.join(mode + b' ' + name + b'\0' + oid
                                           for name, mode, oid in entries))

    failures = []
    for path, values in repos.items():
        if not (PX / path).is_dir() or (PX / path).is_symlink():
            failures.append(path + ' (missing or linked directory)')
            continue
        if path == MAIN:
            # Check the delivered bytes first. Then remove only standalone annotation
            # lines and reproduce the unmodified f083c4d tree, including file modes.
            annotated = tree(path)
            if not annotated or annotated.hex() != values['annotated_tree']:
                failures.append('PX4 (annotated)')
        result = tree(path, original=path == MAIN)
        if not result or result.hex() != values['tree']:
            failures.append(path)
    return failures


def verify():
    patch = PX / 'docs/chainwing/px4_v1.16_chainwing.patch'
    if hashlib.sha256(patch.read_bytes()).hexdigest() != LOCK['patch_sha256']:
        raise SystemExit('PX4 review patch differs from the pinned release.')
    failures = inspect_sources()
    if failures:
        raise SystemExit('Source tree mismatch:\n' + '\n'.join(failures))
    print(f"PX4 upstream {LOCK['upstream']} | Xin2 {LOCK['repos'][MAIN]['sha']}")
    print(f"{len(LOCK['repos'])} source trees verified, including all initialized submodules. "
          "Annotated and original PX4 trees and patch SHA-256 match.")


if __name__ == '__main__':
    verify()
