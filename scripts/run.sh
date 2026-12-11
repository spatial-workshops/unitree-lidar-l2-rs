#!/usr/bin/env bash
# Builds (if needed) and launches the viewer.
#
#   scripts/run.sh              # build release, then run
#   scripts/run.sh --no-build   # launch the existing build
#   scripts/run.sh --sim        # also start l2sim (a fake lidar on 127.0.0.1); set the
#                               # sidebar's Lidar IP to 127.0.0.1 and click Connect
#   scripts/run.sh --sim --handheld   # the fake lidar moves along a loop
#
# Logs from both processes go to this terminal (RUST_LOG=debug for more).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD=1
SIM=0
SIM_ARGS=()
for arg in "$@"; do
  case "$arg" in
    --no-build) BUILD=0 ;;
    --sim) SIM=1 ;;
    --handheld) SIM_ARGS+=(--handheld) ;;
    *) echo "usage: $0 [--no-build] [--sim [--handheld]]" >&2; exit 2 ;;
  esac
done

if [[ $BUILD -eq 1 || ! -d "$ROOT/build" ]]; then
  "$ROOT/scripts/build.sh" release
fi

if [[ $SIM -eq 1 ]]; then
  "$ROOT/build/l2sim" "${SIM_ARGS[@]}" &
  SIM_PID=$!
  trap 'kill $SIM_PID 2>/dev/null || true' EXIT
fi

if [[ "$(uname -s)" == "Darwin" ]]; then
  "$ROOT/build/L2Viewer.app/Contents/MacOS/l2-viewer"
else
  "$ROOT/build/l2-viewer"
fi
