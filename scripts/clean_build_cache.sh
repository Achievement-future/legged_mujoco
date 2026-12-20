#!/usr/bin/env bash
# Clean infrastructure build intermediates while keeping the algorithm side cache
# (build/src, build/apps) and the installed third-party libraries.
#
# What it does:
#   1) removes third_party/build (infrastructure dependency build trees: pinocchio/coal/...)
#   2) strips debug sections from third_party/install/lib shared/static libraries to save space
#      (and runs ranlib on static archives after stripping)
#   3) optionally strips debug info from demo binaries and OCS2 build objects if --aggressive
#
# Usage: bash scripts/clean_build_cache.sh [--dry-run] [--aggressive]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DRY_RUN=0
AGGRESSIVE=0
for arg in "$@"; do
  case "$arg" in
    --dry-run) DRY_RUN=1 ;;
    --aggressive) AGGRESSIVE=1 ;;
    *) echo "Unknown argument: $arg" >&2; exit 2 ;;
  esac
done
run() {
  if [ "$DRY_RUN" -eq 1 ]; then echo "[dry-run] $*"; else eval "$@"; fi
}

echo "[clean] removing third_party/build (infrastructure dependency build intermediates)"
run "rm -rf \"$ROOT/third_party/build\""

echo "[clean] stripping debug symbols from third_party/install/lib"
if [ -d "$ROOT/third_party/install/lib" ]; then
  if [ "$DRY_RUN" -eq 1 ]; then
    echo "[dry-run] strip --strip-debug third_party/install/lib/*.so* (regular files)"
    echo "[dry-run] strip --strip-debug --keep-file-symbols? archives then ranlib"
  else
    find "$ROOT/third_party/install/lib" -maxdepth 1 -type f -name "*.so*" -print0 |
      xargs -0 -r strip --strip-debug
    find "$ROOT/third_party/install/lib" -maxdepth 1 -type f -name "*.a" -print0 |
      while IFS= read -r -d '' archive; do
        strip --strip-debug "$archive" || true
        ranlib "$archive"  # strip can invalidate the archive symbol index
      done
  fi
fi

if [ "$AGGRESSIVE" -eq 1 ]; then
  echo "[clean] stripping debug sections from build/third_party/ocs2 objects/libs and examples"
  run "find \"$ROOT/build/third_party/ocs2\" -type f \\( -name '*.o' -o -name '*.so' -o -name '*.so.*' \\) -print0 | xargs -0 -r strip --strip-debug"
  run "find \"$ROOT/build/examples\" -maxdepth 1 -type f -executable -print0 | xargs -0 -r strip --strip-debug || true"
fi

echo "[clean] done. Current sizes:"
du -sh "$ROOT" "$ROOT/build" "$ROOT/third_party" 2>/dev/null || true
