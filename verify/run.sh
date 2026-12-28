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
INCS=(-I"$ROOT/dsp" -I"$ROOT/proto" -I"$TMP")
python3 "$ROOT/verify/presets.py" "$ROOT/sp.fnl" "$TMP/testpresets.h"

build() {
  local name=$1
  shift
  "${CC:-clang}" "${CFLAGS[@]}" "${INCS[@]}" "$@" -lm -o "$TMP/$name"
}

unit() {
  build "$@"
  "$TMP/$1"
}

# bit packing and codec code carries deliberate narrowing
port() {
  local name=$1
  shift
  "${CC:-clang}" -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off -fsanitize=address,undefined \
    -fno-sanitize-recover=all -fno-omit-frame-pointer "${INCS[@]}" -I"$ROOT/verify" \
    -I"$ROOT/third_party/libsbc/include" "$@" -lm -o "$TMP/$name"
}
# the controller image never lives in this tree, pass one to test it
HCD="${SP1_HCD:-}"

echo "== style audit =="
python3 "$ROOT/verify/audit.py"

echo "== peq/asrc/codec c unit (asan/ubsan) =="
unit peq "$ROOT"/dsp/{peq,ahead,loudness,asrc,codec}.c "$ROOT/verify/peq.c"

echo "== tone and mix lookahead c unit (asan/ubsan) =="
unit ahead "$ROOT"/dsp/{peq,ahead,loudness}.c "$ROOT/verify/ahead.c"

echo "== atmos c unit (asan/ubsan) =="
unit atmos "$ROOT"/{dsp,verify}/atmos.c
for name in bed stream; do
  unit "$name" "$ROOT"/dsp/{atmos,bed}.c "$ROOT/verify/$name.c"
done

echo "== cinema level over bt (asan/ubsan) =="
unit cinema "$ROOT"/dsp/{peq,ahead,atmos,bed,loudness,spatial}.c "$ROOT/verify/cinema.c"

for name in loudness spatial; do
  echo "== $name c unit (asan/ubsan) =="
  unit "$name" "$ROOT"/{dsp,verify}/"$name.c"
done
echo "== spatial c unit, firmware build without the 2.0 apple room (asan/ubsan) =="
unit dryspatial -DSP1_SPATIAL_NO_REVERB "$ROOT"/{dsp,verify}/spatial.c

echo "== cybt hci c unit (asan/ubsan) =="
unit cybt "$ROOT/proto/wiced.c" "$ROOT/verify/cybt.c"
echo "== headset search in the bt driver (asan/ubsan) =="
mkdir -p "$TMP"/kernel/zephyr/{sys,drivers,kvss,storage}
touch "$TMP"/kernel/zephyr/{kernel,sys/atomic,sys/ring_buffer,drivers/flash,kvss/nvs,storage/flash_map}.h
unit cybtfind -I"$TMP/kernel" -I"$ROOT/fw/drivers" -I"$ROOT/fw/src" "$ROOT"/proto/{avrcp,wiced}.c "$ROOT/verify/cybtfind.c"
echo "== settings store (asan/ubsan) =="
unit keepbt -I"$TMP/kernel" -I"$ROOT/fw/src" "$ROOT/verify/keepbt.c"
echo "== phone input, its level and the usb swap in the real main loop and audio thread (asan/ubsan) =="
mkdir -p "$TMP"/board/zephyr/{sys,drivers}
touch "$TMP"/board/{cmsis_core,nrfx,zephyr/{kernel,device,toolchain,sys/atomic,drivers/i2s}}.h
unit btinput -I"$TMP/board" -I"$ROOT/fw/drivers" -I"$ROOT/fw/src" "$ROOT"/dsp/{ahead,asrc,atmos,bed,chain,codec,loudness,peq,spatial}.c \
  "$ROOT/proto/wiced.c" "$ROOT/verify/btinput.c"
echo "== light saver and speaker pll on fake registers (asan/ubsan) =="
mkdir -p "$TMP"/chip/zephyr/drivers "$TMP"/chip/{hal,lib}
touch "$TMP"/chip/{nrfx,soc_nrf_common,hal/nrf_gpio,lib/nrfx_coredep,zephyr/{device,init,kernel,toolchain,drivers/{gpio,pwm,i2c}}}.h
port power -Wno-unused-function -Wno-pointer-to-int-cast -I"$TMP/chip" -I"$ROOT/fw/drivers" -I"$ROOT/fw/src" "$ROOT"/dsp/{peq,ahead,loudness,codec}.c "$ROOT/verify/power.c"
"$TMP/power"
echo "== dyson crypto, framing and session (asan/ubsan) =="
unit dysongatt -I"$TMP/board" -I"$ROOT/fw/drivers" -I"$ROOT/fw/src" "$ROOT"/proto/{dysongatt,sha256}.c "$ROOT/verify/dysongatt.c"
echo "== controller roles, volume, codec and control link (asan/ubsan) =="
# the vendor headers and their build flags stay outside this tree
if [[ -n ${BTSDK_ROOT:-} ]]; then
  sdk="$BTSDK_ROOT/20706A2/COMPONENT_20706A2"
  "${CC:-clang}" -std=gnu11 -O2 -w -funsigned-char -fsanitize=address,undefined -fno-sanitize-recover=all \
    -DCYW20706A2 -DCOMPONENT_20706A2 -DCOMPONENT_btstack_v1 -DSPAR_APP_SETUP=spar_app_setup \
    "@$sdk/internal/20706A2/BLD_ROM/A_20703A2/A_20703A2.cflag" -I"$sdk"/include{,/hal,/internal,/stack} \
    -I"$sdk/WICED/common" -I"$BTSDK_ROOT/TARGET_CYBT-353027-EVAL" -I"$ROOT/proto" \
    "$ROOT/verify/mid.c" "$ROOT/cybt/sp1-mid-cfg.c" -o "$TMP/mid"
  "$TMP/mid"
else
  echo 'SKIP controller logic (set BTSDK_ROOT as for cybt/build-direct.sh)'
fi
echo "== avrcp c unit (asan/ubsan) =="
unit avrcp "$ROOT"/proto/{avrcp,wiced}.c "$ROOT/verify/avrcp.c"
echo "== bt media parsers, loader and store c units (asan/ubsan) =="
port latm "$ROOT"/{proto,verify}/latm.c
"$TMP/latm"
port a2dpsbc "$ROOT"/{proto,verify}/a2dpsbc.c "$ROOT"/third_party/libsbc/src/{sbc,bits}.c
"$TMP/a2dpsbc"
for taps in 16 20; do
  port btasrc -DSP1_BTASRC_TAPS=$taps "$ROOT"/{dsp,verify}/btasrc.c
  "$TMP/btasrc"
done
port btstream "$ROOT/dsp/btasrc.c" "$ROOT/verify/btstream.c"
"$TMP/btstream"
bt=("$ROOT"/{verify,fw/src}/btdecode.c "$ROOT/dsp/btasrc.c" "$ROOT/proto/a2dpsbc.c" "$ROOT"/third_party/libsbc/src/{sbc,bits}.c)
port btsbc -DCONFIG_SP1_BT_SINK=1 "${bt[@]}"
"$TMP/btsbc"
# compile helix with strict asan and ubsan so any bounds or shift fault aborts
(cd "$TMP" && "${CC:-clang}" -std=c11 -O2 -w -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -c "$ROOT"/third_party/helix-aac/*.c)
helix=("$ROOT"/third_party/helix-aac/*.c)
helix=("${helix[@]##*/}")
helix=("${helix[@]/#/$TMP/}")
helix=("${helix[@]/%.c/.o}")
port btaac -DCONFIG_SP1_BT_SINK=1 -DCONFIG_SP1_BT_AAC=1 -I"$ROOT/third_party/helix-aac" "${bt[@]}" "$ROOT/proto/latm.c" "${helix[@]}"
"$TMP/btaac" ${SP1_ADTS:-}
port cybtload "$ROOT"/{proto,verify}/cybtload.c "$ROOT/proto/sha256.c"
if [[ -n $HCD ]]; then
  "$TMP/cybtload" "$HCD"
else
  echo 'SKIP cybtload (set SP1_HCD to sp1-mid.hcd)'
fi
build hcd -I"$ROOT/fw/src" "$ROOT"/proto/{cybtload,sha256}.c "$ROOT/fw/src/hcd.c" "$ROOT/verify/hcd.c"
"$TMP/hcd" $HCD
build cybtboot "$ROOT"/proto/{cybtboot,cybtload,sha256}.c "$ROOT/verify/cybtboot.c"
"$TMP/cybtboot" $HCD
if [[ -n $HCD ]]; then
  python3 "$ROOT/verify/verifyhcd.py" --selftest --hcd "$HCD"
else
  echo 'SKIP real controller image (set SP1_HCD to sp1-mid.hcd)'
fi
echo "== ui ladder & button c unit (asan/ubsan) =="
unit ui "$ROOT/verify/ui.c"

echo "== tone and spatial controls (asan/ubsan) =="
unit controls "$ROOT/verify/controls.c" "$ROOT"/dsp/{peq,ahead,loudness,spatial}.c
walkplay=("$ROOT/proto/walkplay.c" "$ROOT"/dsp/{peq,ahead,loudness}.c)
unit slots "${walkplay[@]}" "$ROOT/verify/slots.c"
echo "== closed-loop full chain (asan/ubsan) =="
unit chain "$ROOT/verify/chain.c" "$ROOT"/dsp/{peq,ahead,asrc,atmos,bed,loudness,spatial}.c
echo "== preset loudness and shape match =="
python3 "$ROOT/verify/match.py"
echo "== loudness, spatial and atmos oracles =="
if python3 -c 'import numpy, scipy, hypothesis' 2>/dev/null; then
  python3 "$ROOT/verify/loudness.py"
  python3 "$ROOT/verify/spatial.py"
  python3 "$ROOT/verify/atmos.py"
else
  echo 'SKIP loudness.py, spatial.py and atmos.py (they need numpy, scipy and hypothesis)'
fi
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
python3 -m py_compile "$ROOT"/verify/{boot,probe,hil,audit,fit,kernels,presets}.py

if [[ -n $ELF ]]; then
  echo "== unicorn m4f boot & 8-ch wdt ($ELF) =="
  python3 "$ROOT/verify/boot.py" "$ELF"
  echo "== unicorn m4f kernels vs c ($ELF) =="
  python3 "$ROOT/verify/kernels.py" "$ELF"
else
  echo 'SKIP firmware boot and kernel checks (pass the zephyr.elf to test or set BOOT_ELF)'
fi

echo "ALL CHECKS PASSED"
