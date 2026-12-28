#!/usr/bin/env bash
# builds build/SP1.app, SP1_SIGN takes a signing identity and defaults to an ad-hoc signature
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
APP="$ROOT/build/SP1.app"
cd "$ROOT"

swift build -c release --product SP1
BIN="$(swift build -c release --show-bin-path)"
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS"
cp "$BIN/SP1" "$APP/Contents/MacOS/SP1"
cp mac/app/Info.plist "$APP/Contents/Info.plist"

# with spcli inside the app opens a .fnl on its own, without it only its json
if command -v cargo >/dev/null; then
  cargo build --release --manifest-path cli/Cargo.toml
  cp cli/target/release/spcli "$APP/Contents/MacOS/spcli"
  codesign --force --sign "${SP1_SIGN:--}" "$APP/Contents/MacOS/spcli"
else
  echo 'SKIP spcli (install rust to open .fnl files from the app)'
fi
codesign --force --sign "${SP1_SIGN:--}" "$APP"
echo "$APP"
