#!/bin/sh
# SPDX-License-Identifier: MIT
# Checks that the files listed in tools/sync/shared_modules.txt are unchanged copies.
#   no argument:        each local copy matches the hash in the list
#   --source <dir>:     also, each listed hash matches the file at the pinned commit
#                       in a platform-fw git checkout <dir>
set -eu
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
LIST="$ROOT/tools/sync/shared_modules.txt"
SOURCE=""
if [ "${1:-}" = "--source" ]; then
    SOURCE="${2:?--source needs a platform-fw checkout}"
fi

commit="$(awk '$1 == "commit" { print $2 }' "$LIST")"
[ -n "$commit" ] || { echo "no commit line in $LIST"; exit 1; }

fail=0
count=0
while read -r hash src dst; do
    case "$hash" in ''|'#'*|source|commit) continue ;; esac
    dst="${dst:-$src}"
    count=$((count + 1))
    if [ ! -f "$ROOT/$dst" ]; then
        echo "MISSING  $dst"; fail=1; continue
    fi
    local_hash="$(sha256sum "$ROOT/$dst" | cut -d' ' -f1)"
    if [ "$local_hash" != "$hash" ]; then
        echo "CHANGED  $dst"; fail=1
    fi
    if [ -n "$SOURCE" ]; then
        src_hash="$(git -C "$SOURCE" show "$commit:$src" | sha256sum | cut -d' ' -f1)"
        if [ "$src_hash" != "$hash" ]; then
            echo "SOURCE   $src differs at $commit"; fail=1
        fi
    fi
done < "$LIST"

[ "$count" -gt 0 ] || { echo "no files listed"; exit 1; }
if [ "$fail" -ne 0 ]; then
    echo "shared modules: FAIL"
    exit 1
fi
echo "shared modules: $count files match platform-fw $commit${SOURCE:+ (source checked)}"
