#!/usr/bin/env bash
# Deletes build outputs (target/ and build/).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
rm -rf "$ROOT/target" "$ROOT/build"
