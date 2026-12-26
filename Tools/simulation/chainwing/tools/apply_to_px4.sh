#!/usr/bin/env bash
# No argument verifies the embedded sources. Only patch an explicitly supplied clean checkout.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
root=$(cd -- "$here/../../../.." && pwd -P)
base=6ea3539157ca358c70a515878b77077af7d4611d
patch="$root/docs/chainwing/px4_v1.16_chainwing.patch"
case ${1:-} in
    --help|-h) echo "Usage: $0 [path-to-separate-clean-PX4-v1.16.0-checkout]"; exit 0 ;;
esac
if (( $# > 1 )); then echo "Use --help for usage." >&2; exit 2; fi
python3 "$here/verify_px4_sources.py"
if (( $# == 0 )); then exit 0; fi
target=$(realpath -e -- "$1")
if [[ "$target" == "$root" || "$target" == "$root/"* || ! -e "$target/.git" ]] ||
   [[ $(git -C "$target" rev-parse --show-toplevel) != "$target" ]]; then
    echo "Provide a separate upstream checkout, outside the Chainwing repository." >&2
    exit 2
fi
cd "$target"
if [[ $(git rev-parse HEAD) != "$base" ]]; then
    echo "Expected PX4 v1.16.0 at $base. No files changed." >&2
    exit 1
fi
# [Chainwing Xin2] 校验清单固定的整套变更，不再写死首版文件数。
expected=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["patch_files"])' "$here/../vendor/px4_sources.json")
matches_source() {
    local row file count=0
    while IFS= read -r -d '' row; do
        file=${row##*$'\t'}
        cmp -s -- "$file" "$root/$file" || return 1
        ((count+=1))
    done < <(git apply --numstat -z "$patch")
    [[ $count == "$expected" && $count -gt 0 ]]
}
if git apply --reverse --check "$patch" 2>/dev/null && matches_source; then
    echo "Chainwing Xin2 is already applied. No files changed."
    exit 0
fi
if [[ -n $(git status --porcelain --untracked-files=normal --ignore-submodules=none) ]]; then
    echo "PX4 tree is not clean. No files changed." >&2
    exit 1
fi
git apply --whitespace=error --check "$patch"
git apply --whitespace=error "$patch"
matches_source || { echo "Unexpected applied files." >&2; exit 1; }
echo "Applied Xin2 to $target. For this external checkout only, initialize upstream submodules separately."
