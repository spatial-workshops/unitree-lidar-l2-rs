#!/usr/bin/env bash
# Builds the viewer (both processes) plus the l2probe and l2sim tools.
#
#   scripts/build.sh            # release build
#   scripts/build.sh debug      # debug build
#
# On macOS this also assembles build/L2Viewer.app (ad-hoc signed). On Linux the binaries are
# copied to build/.
set -euo pipefail

CONFIG="${1:-release}"
case "$CONFIG" in release|debug) ;; *) echo "usage: $0 [release|debug]" >&2; exit 2 ;; esac

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if ! command -v cargo >/dev/null 2>&1; then
  echo "error: 'cargo' not found. Install Rust from https://rustup.rs" >&2
  exit 1
fi

PROFILE_FLAG=()
TARGET_DIR="$ROOT/target/debug"
if [[ "$CONFIG" == release ]]; then
  PROFILE_FLAG=(--release)
  TARGET_DIR="$ROOT/target/release"
fi

echo "==> cargo build $CONFIG"
cargo build "${PROFILE_FLAG[@]}" --workspace --bins

OUT_DIR="$ROOT/build"
mkdir -p "$OUT_DIR"
BINS=(l2-viewer l2-viewer-renderer l2probe l2sim)

if [[ "$(uname -s)" == "Darwin" ]]; then
  APP="$OUT_DIR/L2Viewer.app"
  BUNDLE_ID="${BUNDLE_ID:-org.spatialworkshops.L2Viewer}"
  VERSION="${VERSION:-0.1.0}"
  BUILD_NUMBER="${BUILD_NUMBER:-$(git rev-list --count HEAD 2>/dev/null || echo 1)}"
  echo "==> Assembling $APP"
  rm -rf "$APP"
  mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"
  # The controls window finds the renderer next to itself.
  cp "$TARGET_DIR/l2-viewer" "$TARGET_DIR/l2-viewer-renderer" "$APP/Contents/MacOS/"
  sed -e "s/__BUNDLE_ID__/$BUNDLE_ID/" \
      -e "s/__VERSION__/$VERSION/" \
      -e "s/__BUILD__/$BUILD_NUMBER/" \
      "$ROOT/resources/Info.plist" > "$APP/Contents/Info.plist"
  printf 'APPL????' > "$APP/Contents/PkgInfo"
  echo "==> Code signing (ad-hoc)"
  codesign --force --deep --sign - "$APP"
  cp "$TARGET_DIR/l2probe" "$TARGET_DIR/l2sim" "$OUT_DIR/"
  echo
  echo "Built: $APP"
else
  for b in "${BINS[@]}"; do cp "$TARGET_DIR/$b" "$OUT_DIR/"; done
  echo
  echo "Built: $OUT_DIR/l2-viewer (+ l2-viewer-renderer next to it)"
fi
echo "       $OUT_DIR/l2probe, $OUT_DIR/l2sim"
echo "Run:   scripts/run.sh"
