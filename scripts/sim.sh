#!/usr/bin/env bash
# Runs l2sim, a fake L2 on this machine (127.0.0.1:6101 → 127.0.0.1:6201). All arguments are
# passed through:
#
#   scripts/sim.sh                  # static sensor in a synthetic room
#   scripts/sim.sh --handheld       # sensor held still for 3 s, then carried around the room
#   scripts/sim.sh --replay F.l2raw # replays a raw recording made with Files › Record Raw Data…
#
# In the viewer, set Lidar IP to 127.0.0.1 and click Connect.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
cargo build --release -q -p l2sim
exec "$ROOT/target/release/l2sim" "$@"
