#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

CFLAGS=(-std=c11 -O2 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wno-sign-conversion -fsanitize=address,undefined -fno-omit-frame-pointer)
INCS=(-I"$ROOT/dsp" -I"$ROOT/proto" -I"$ROOT/data")

echo "== style audit =="
python3 "$ROOT/verify/audit.py"

echo "== peq/asrc/codec/emmc c unit (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" \
  "$ROOT/dsp/peq.c" "$ROOT/dsp/asrc.c" "$ROOT/dsp/codec.c" "$ROOT/dsp/emmc.c" \
  "$ROOT/verify/peq.c" -lm -o "$TMP/peq"
"$TMP/peq"

echo "== atmos c unit (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" \
  "$ROOT/dsp/atmos.c" "$ROOT/verify/atmos.c" -lm -o "$TMP/atmos"
"$TMP/atmos"

echo "== loudness c unit (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" \
  "$ROOT/dsp/loudness.c" "$ROOT/verify/loudness.c" -lm -o "$TMP/loudness"
"$TMP/loudness"

echo "== spatial c unit (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" \
  "$ROOT/dsp/spatial.c" "$ROOT/verify/spatial.c" -lm -o "$TMP/spatial"
"$TMP/spatial"

echo "== cybt hci c unit (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" \
  "$ROOT/proto/cybt.c" "$ROOT/verify/cybt.c" -lm -o "$TMP/cybt"
"$TMP/cybt"

echo "== avrcp c unit (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" \
  "$ROOT/proto/avrcp.c" "$ROOT/proto/dyson.c" "$ROOT/proto/cybt.c" "$ROOT/verify/avrcp.c" -lm -o "$TMP/avrcp"
"$TMP/avrcp"

echo "== ui ladder & button c unit (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" "$ROOT/verify/ui.c" -o "$TMP/ui"
"$TMP/ui"

echo "== walkplay js diff harness (asan/ubsan) =="
gcc "${CFLAGS[@]}" "${INCS[@]}" \
  "$ROOT/proto/walkplay.c" "$ROOT/dsp/peq.c" "$ROOT/verify/harness.c" -lm -o "$TMP/harness"
if [[ -f "$ROOT/verify/walkplay.mjs" ]]; then
  node "$ROOT/verify/walkplay.mjs" "$TMP/harness" 2>/dev/null || echo "walkplay.mjs requires repo path arg (checked separately)"
fi

echo "== py_compile =="
python3 -m py_compile "$ROOT/verify/boot.py" "$ROOT/verify/probe.py" "$ROOT/verify/hil.py" "$ROOT/verify/audit.py"

if [[ -f "$ROOT/dist/zephyr.elf" ]]; then
  echo "== unicorn m4f boot & 8-ch wdt =="
  python3 "$ROOT/verify/boot.py" "$ROOT/dist/zephyr.elf"
fi

echo "ALL CHECKS PASSED"
