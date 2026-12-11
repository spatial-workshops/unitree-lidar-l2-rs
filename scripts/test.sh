#!/usr/bin/env bash
# Runs the workspace tests in release mode (the odometry simulations are slow in debug).
# Extra arguments go to cargo test, e.g. scripts/test.sh -p lidar-kit -- --nocapture
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
exec cargo test --release --workspace "$@"
