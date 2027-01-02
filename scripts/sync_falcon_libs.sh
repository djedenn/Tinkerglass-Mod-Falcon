#!/usr/bin/env bash
# Sync the frozen pure-C11 falcon-link library from a falcon-fpv checkout into
# third_party/falcon-link/ and pin the exact upstream commit in FALCON_PIN.txt.
#
#   scripts/sync_falcon_libs.sh <falcon-fpv-checkout>
#   FALCON_SRC=/path/to/falcon-fpv scripts/sync_falcon_libs.sh
#   scripts/sync_falcon_libs.sh --check <falcon-fpv-checkout>
#   FALCON_SRC=/path/to/falcon-fpv scripts/sync_falcon_libs.sh --check
#
# --check compares the four vendored source files byte-for-byte with the upstream checkout and
# exits non-zero on any drift (or if upstream is missing a file). It never writes anything.
# Only source files are copied (no build artifacts). The upstream is read-only:
# nothing under FALCON_SRC is modified.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
MODE="sync"
if [ "${1:-}" = "--check" ]; then
  MODE="check"
  shift
fi
SRC="${1:-${FALCON_SRC:-}}"
DST="$REPO/third_party/falcon-link"
FILES="include/falcon_link.h src/falcon_link.c src/crc16.c src/rs_gf256.c"

if [ -z "$SRC" ]; then
  echo "usage: scripts/sync_falcon_libs.sh [--check] <path-to-falcon-fpv-checkout> (or set FALCON_SRC)" >&2
  exit 2
fi
if [ ! -d "$SRC/libs/falcon-link" ]; then
  echo "sync_falcon_libs: $SRC/libs/falcon-link not found" >&2
  exit 1
fi
if [ "$MODE" = "check" ]; then
  drift=0
  for f in $FILES; do
    if [ ! -f "$SRC/libs/falcon-link/$f" ]; then
      echo "sync_falcon_libs: check: missing upstream file $SRC/libs/falcon-link/$f" >&2
      drift=1
    elif [ ! -f "$DST/$f" ]; then
      echo "sync_falcon_libs: check: missing vendored file $DST/$f" >&2
      drift=1
    elif ! cmp -s "$SRC/libs/falcon-link/$f" "$DST/$f"; then
      echo "sync_falcon_libs: check: DRIFT $f (third_party/falcon-link differs from $SRC/libs/falcon-link)" >&2
      drift=1
    fi
  done
  if [ "$drift" -ne 0 ]; then
    echo "sync_falcon_libs: check FAILED; run scripts/sync_falcon_libs.sh <falcon-fpv-checkout>" >&2
    exit 1
  fi
  echo "sync_falcon_libs: check OK (third_party/falcon-link matches $SRC/libs/falcon-link)"
  exit 0
fi
if [ ! -d "$SRC/.git" ] && ! git -C "$SRC" rev-parse --git-dir >/dev/null 2>&1; then
  echo "sync_falcon_libs: $SRC is not a git checkout; cannot pin a commit" >&2
  exit 1
fi
PIN="$(git -C "$SRC" rev-parse HEAD)"
if [ -z "$PIN" ]; then
  echo "sync_falcon_libs: cannot read HEAD of $SRC" >&2
  exit 1
fi
DIRTY="$(git -C "$SRC" status --porcelain -- libs/falcon-link | head -n 1 || true)"
if [ -n "$DIRTY" ]; then
  echo "sync_falcon_libs: warning: libs/falcon-link has uncommitted changes in $SRC" >&2
fi

mkdir -p "$DST/include" "$DST/src"
for f in $FILES; do
  if [ ! -f "$SRC/libs/falcon-link/$f" ]; then
    echo "sync_falcon_libs: missing $SRC/libs/falcon-link/$f" >&2
    exit 1
  fi
  cp "$SRC/libs/falcon-link/$f" "$DST/$f"
done

{
  echo "upstream_repo: falcon-fpv"
  echo "upstream_commit: $PIN"
  echo "upstream_commit_date: $(git -C "$SRC" log -1 --format=%cI "$PIN")"
  echo "library: libs/falcon-link (falcon-link v2 wire protocol)"
  echo "upstream_license: GPL-2.0 (see the falcon-fpv LICENSE; not vendored here)"
  echo "files:"
  for f in include/falcon_link.h src/falcon_link.c src/crc16.c src/rs_gf256.c; do
    echo "  $f sha256=$(sha256sum "$DST/$f" | cut -d' ' -f1)"
  done
} > "$DST/FALCON_PIN.txt"

echo "synced falcon-link @ $PIN -> $DST"
