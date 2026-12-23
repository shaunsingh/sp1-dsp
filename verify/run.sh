#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# usage: run.sh [zephyr.elf], or set BOOT_ELF
ELF="${1:-${BOOT_ELF:-}}"
if [[ -n $ELF && ! -f $ELF ]]; then
  echo "no such elf: $ELF" >&2
  exit 1
fi
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

CFLAGS=(-std=c11 -O2 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wno-sign-conversion -ffp-contract=off -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
INCS=(-I"$ROOT/dsp" -I"$ROOT/proto")

build() {
  local name=$1
  shift
  "${CC:-clang}" "${CFLAGS[@]}" "${INCS[@]}" "$@" -lm -o "$TMP/$name"
}

unit() {
  build "$@"
  "$TMP/$1"
}

echo "== style audit =="
python3 "$ROOT/verify/audit.py"

echo "== peq/asrc/codec c unit (asan/ubsan) =="
unit peq "$ROOT"/dsp/{peq,loudness,asrc,codec}.c "$ROOT/verify/peq.c"

echo "== atmos c unit (asan/ubsan) =="
unit atmos "$ROOT"/{dsp,verify}/atmos.c
for name in bed stream; do
  unit "$name" "$ROOT"/dsp/{atmos,bed}.c "$ROOT/verify/$name.c"
done

for name in loudness spatial; do
  echo "== $name c unit (asan/ubsan) =="
  unit "$name" "$ROOT"/{dsp,verify}/"$name.c"
done

echo "== cybt hci c unit (asan/ubsan) =="
unit cybt "$ROOT/proto/wiced.c" "$ROOT/verify/cybt.c"
echo "== avrcp c unit (asan/ubsan) =="
unit avrcp "$ROOT"/proto/{avrcp,wiced}.c "$ROOT/verify/avrcp.c"
echo "== ui ladder & button c unit (asan/ubsan) =="
unit ui "$ROOT/verify/ui.c"

echo "== tone and spatial controls (asan/ubsan) =="
unit controls "$ROOT/verify/controls.c" "$ROOT"/dsp/{peq,loudness,spatial}.c
walkplay=("$ROOT/proto/walkplay.c" "$ROOT/dsp/peq.c" "$ROOT/dsp/loudness.c")
unit slots "${walkplay[@]}" "$ROOT/verify/slots.c"
echo "== closed-loop full chain (asan/ubsan) =="
unit chain "$ROOT/verify/chain.c" "$ROOT"/dsp/{peq,asrc,atmos,bed,loudness,spatial}.c
echo "== preset loudness and shape match =="
python3 "$ROOT/verify/match.py"
echo "== bed route isolation =="
python3 "$ROOT/verify/render.py"
echo "== walkplay js diff harness (asan/ubsan) =="
build harness "${walkplay[@]}" "$ROOT/verify/harness.c"
if [[ -n ${DEVICEPEQ:-} ]]; then
  node "$ROOT/verify/walkplay.mjs" "$TMP/harness" "$DEVICEPEQ"
  node "$ROOT/verify/presets.mjs" "$TMP/harness" "$DEVICEPEQ"
else
  echo 'SKIP devicePEQ JS differential (set DEVICEPEQ to walkplayHidHandler.js)'
fi

echo "== py_compile =="
python3 -m py_compile "$ROOT"/verify/{boot,probe,hil,audit,fit,kernels}.py

if [[ -n $ELF ]]; then
  echo "== unicorn m4f boot & 8-ch wdt ($ELF) =="
  python3 "$ROOT/verify/boot.py" "$ELF"
  echo "== unicorn m4f kernels vs c ($ELF) =="
  python3 "$ROOT/verify/kernels.py" "$ELF"
else
  echo 'SKIP firmware boot and kernel checks (pass the zephyr.elf to test or set BOOT_ELF)'
fi

echo "ALL CHECKS PASSED"
