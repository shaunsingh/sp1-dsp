#!/bin/sh
# build script for cyw20706a2 volatile ram-boot (direct_load=1) dual-role v2 image
# usage: BTSDK_ROOT=<dir> ./build-direct.sh
set -eu

ROOT="${BTSDK_ROOT:-}"
if [ -z "$ROOT" ]; then
    echo "set BTSDK_ROOT to directory containing 20706A2, TARGET_CYBT-353027-EVAL, and btsdk-tools" >&2
    exit 1
fi

HERE="$(cd "$(dirname "$0")" && pwd)"
PROTO="$(cd "$HERE/../proto" && pwd)"
BASE="$ROOT/20706A2/COMPONENT_20706A2"
BSP="$ROOT/TARGET_CYBT-353027-EVAL"
case "$(uname -s)" in
Darwin) HOST=OSX ;;
*) HOST=Linux64 ;;
esac
TOOLS="$ROOT/btsdk-tools/$HOST"
SCRIPTS="$BASE/make/scripts"
LIBS="$BASE/libraries/prebuilt"
SYM="$BASE/internal/20706A2/wiced_uart/bld/A_20703A2/20703_ram_ext.sym"
CFLAG="$BASE/internal/20706A2/BLD_ROM/A_20703A2/A_20703A2.cflag"
HDF="$BASE/internal/20706A2/ConfigDef20703a2.hdf"
UART_CGS="$BASE/internal/20706A2/wiced_uart/bld/20703A2_wiced_uart.cgs"
BTP="$BSP/CYBT-353027-EVAL-SFLASH.btp"
BSP_CGS="$BSP/CYBT-353027-EVAL.cgs"
OUT="${BUILD_DIR:-$HERE/build}"

CC="${CROSS_COMPILE:-arm-none-eabi-}gcc"
NM="${CROSS_COMPILE:-arm-none-eabi-}nm"
SIZE="${CROSS_COMPILE:-arm-none-eabi-}size"
OBJDUMP="${CROSS_COMPILE:-arm-none-eabi-}objdump"

mkdir -p "$OUT/scriptsfix"

# 1. generate patch library installer (wiced_audio_source.a=5 only -> 125/128)
perl -I "$SCRIPTS" "$SCRIPTS/wiced-gen-lib-installer.pl" \
    "$LIBS/wiced_audio_source.a" \
    "$LIBS/wiced_hal_cpu_clk_lib.a" \
    "$OUT/lib-installer.c"

# fail build if patch count exceeds 125/128
PATCH_ADDED="$(grep -o 'PATCH_ENTRIES_WITH_LIBRARIES ([0-9]*' "$OUT/lib-installer.c" | grep -o '[0-9]*$')"
PATCH_TOTAL=$((120 + PATCH_ADDED))
if [ "$PATCH_TOTAL" -gt 125 ]; then
    echo "error: patch count $PATCH_TOTAL exceeds limit 125/128" >&2
    exit 1
fi
echo "rom patches: $PATCH_TOTAL / 128"

# 2. generate direct-load linker script
rm -f "$OUT/sp1-mid.ld"
bash --norc --noprofile "$SCRIPTS/bt_pre_build.bash" \
    --scripts="$SCRIPTS" \
    --defs="FLASH0_BEGIN_ADDR=0xFF000000 FLASH0_LENGTH=0x00080000 SRAM_BEGIN_ADDR=0x00200000 SRAM_LENGTH=0x00047000 NUM_PATCH_ENTRIES=128" \
    --patch="$SYM" \
    --ld="$OUT/sp1-mid.ld" \
    --direct

CFLAGS="-mcpu=cortex-m3 -mthumb -mlittle-endian -Os -std=gnu11 -funsigned-char -ffunction-sections -fdata-sections -Wall -Wextra -Wno-strict-aliasing -Wno-unused-parameter -Wno-sign-compare"
# every byte of code, data and bss comes off the heap the rom boots on
CFLAGS="$CFLAGS -fno-reorder-blocks -fno-expensive-optimizations -fno-tree-forwprop -mno-unaligned-access"
CFLAGS="$CFLAGS -fno-move-loop-invariants -fno-tree-loop-im -fno-schedule-insns2 -fno-inline-small-functions -fno-tree-tail-merge -fno-tree-loop-optimize"
DEFINES="-DCYW20706A2 -DCOMPONENT_20706A2 -DCOMPONENT_btstack_v1 -DCY_PATCH_ENTRIES_BASE=120 -DSPAR_CRT_SETUP=spar_crt_setup -DSPAR_APP_SETUP=spar_app_setup -DHCI_UART_DEFAULT_BAUD=1000000 -DHCI_UART_MAX_BAUD=1000000 -DSS_LOCATION=0 -DVS_LOCATION=4096 -DDS_LOCATION=16384 ${EXTRA_CFLAGS:-}"
INCS="-I$BASE/include -I$BASE/include/hal -I$BASE/include/internal -I$BASE/include/stack -I$BASE/WICED/common -I$BSP -I$PROTO"

# 3. compile firmware + config + spi stubs + sdk setup
"$CC" $CFLAGS $DEFINES $INCS "@$CFLAG" -c "$HERE/sp1-mid.c" -o "$OUT/sp1-mid.o"
"$CC" $CFLAGS $DEFINES $INCS "@$CFLAG" -c "$HERE/sp1-mid-cfg.c" -o "$OUT/sp1-mid-cfg.o"
"$CC" $CFLAGS $DEFINES $INCS "@$CFLAG" -c "$HERE/sp1-spi-stub.c" -o "$OUT/sp1-spi-stub.o"
"$CC" $CFLAGS $DEFINES $INCS "@$CFLAG" -c "$OUT/lib-installer.c" -o "$OUT/lib-installer.o"
"$CC" $CFLAGS $DEFINES $INCS "@$CFLAG" -c "$BASE/WICED/common/spar_setup.c" -o "$OUT/spar-setup.o"

# these sdk calls are a lone branch into rom that drags in a whole object, bind them to its target
ROMCALLS=""
rom_call() {
    TARGET="$("$OBJDUMP" -dr "$LIBS/$1" | awk -v f="<$2>:" '
        $2 == f { on = 1; next }
        on && NF == 0 { exit }
        on { n++; if (n == 1 && $4 == "b.w") b = 1; if (n == 2 && $2 == "R_ARM_THM_JUMP24") t = $3 }
        END { if (b && n == 2) print t }')"
    if [ -z "$TARGET" ]; then
        echo "error: $2 is not a lone rom branch" >&2
        exit 1
    fi
    ROMCALLS="$ROMCALLS -Wl,--defsym,$2=$TARGET"
}
rom_call wiced_bt_ble_lib.a wiced_bt_ble_get_current_scan_state
for f in flush_channel set_acl_priority_ext; do
    rom_call wiced_bt_l2c_lib.a "wiced_bt_l2cap_$f"
done
for f in bld_command bld_response close msg_req open parse_command parse_response pass_cmd pass_rsp; do
    rom_call wiced_bt_avrc_lib.a "wiced_bt_avrc_$f"
done

# 4. link against rom symbols and prebuilt libraries (zero spi/spiffy/sink libs, zero libc)
"$CC" -mcpu=cortex-m3 -mthumb -mlittle-endian -nostartfiles -nodefaultlibs \
    -Wl,--entry=spar_crt_setup \
    -Wl,--no-warn-mismatch \
    -Wl,--gc-sections \
    -Wl,--just-symbols="$SYM" \
    -Wl,-Map,"$OUT/sp1-mid.map" \
    -T"$OUT/sp1-mid.ld" $ROMCALLS \
    "$OUT/spar-setup.o" "$OUT/lib-installer.o" "$OUT/sp1-mid.o" "$OUT/sp1-mid-cfg.o" "$OUT/sp1-spi-stub.o" \
    -Wl,--start-group \
        "$LIBS/wiced_audio_source.a" \
        "$LIBS/wiced_bt_avdt_lib.a" \
        "$LIBS/wiced_bt_a2d_lib.a" \
        "$LIBS/wiced_bt_avrc_lib.a" \
        "$LIBS/wiced_bt_gatt_lib.a" \
        "$LIBS/wiced_bt_ble_lib.a" \
        "$LIBS/wiced_bt_sdp_lib.a" \
        "$LIBS/wiced_bt_dev_lib.a" \
        "$LIBS/wiced_bt_tx_power_lib.a" \
        "$LIBS/wiced_bt_gap_lib.a" \
        "$LIBS/wiced_bt_l2c_lib.a" \
        "$LIBS/wiced_transport_lib.a" \
        "$LIBS/wiced_hal_gpio_lib.a" \
        "$LIBS/wiced_hal_pspi_lib.a" \
        "$LIBS/wiced_hal_cpu_clk_lib.a" \
        "$LIBS/wiced_timer_lib.a" \
        "$LIBS/wiced_hidd_and_keyscan.a" \
        "$LIBS/wiced_swd_interface.a" \
        "$LIBS/wiced_memory_pre_init_lib.a" \
        "$LIBS/bte_specific_lib.a" \
    -Wl,--end-group \
    -o "$OUT/sp1-mid.elf"

# verify zero undefined symbols and zero libc malloc/stdio
UNDEF="$("$NM" -u "$OUT/sp1-mid.elf" || true)"
if [ -n "$UNDEF" ]; then
    echo "error: undefined symbols in elf:" >&2
    echo "$UNDEF" >&2
    exit 1
fi
FORBID="$("$NM" "$OUT/sp1-mid.elf" | grep -E ' (malloc|calloc|realloc|free|printf|fprintf|sprintf|snprintf|fopen|fwrite|fread|puts|putchar)$' || true)"
if [ -n "$FORBID" ]; then
    echo "error: forbidden libc symbols found:" >&2
    echo "$FORBID" >&2
    exit 1
fi

# 5. patch READELF.pm SHT_NOBITS (.bss) read bug into build dir
python3 - "$SCRIPTS/READELF.pm" "$OUT/scriptsfix/READELF.pm" <<'PY'
import sys
src_path, dst_path = sys.argv[1], sys.argv[2]
s = open(src_path, "r").read()
old = (
    '\t\tseek $ELFFILE, $section->{sh_offset}, 0;\n'
    '\t\tread($ELFFILE, $buffer, $section->{sh_size});\n'
    '\t\t#printf "  read section $index len %x  from %x\\n", length($buffer),  $section->{sh_offset};\n'
    '\t\tdie "section $index read incorrectly\\n" if length($buffer) != $section->{sh_size};\n'
    '\t\t$section->{"data"} = $buffer;'
)
new = '\t\tif ($section->{sh_type} == 8) {\n\t\t\t$section->{"data"} = "";\n\t\t} else {\n' + old + '\n\t\t}'
if old not in s:
    raise SystemExit("READELF.pm SHT_NOBITS pattern not found")
open(dst_path, "w").write(s.replace(old, new, 1))
PY

# 6. convert elf -> cgs -> volatile direct-load .hcd
perl -I "$OUT/scriptsfix" -I "$SCRIPTS" "$SCRIPTS/wiced-gen-cgs.pl" \
    "$OUT/sp1-mid.elf" \
    "DIRECT_LOAD=0x2404F0" \
    "$UART_CGS" \
    "$BSP_CGS" \
    "$HDF" \
    "$OUT/sp1-mid.ld" \
    "$BTP" \
    "spar_crt_setup.entry" \
    "out=$OUT/sp1-mid.cgs" > "$OUT/sp1-mid.report.txt"

cp "$HDF" "$OUT/"
"$TOOLS/CGS/cgs" -D "$OUT" \
    -O "DLConfigTargeting:RAM runtime" \
    -O "DLConfigSSLocation:0x2404F0" \
    -O "DLConfigVSLocation:0" \
    -O "DLConfigVSLength:0" \
    -O "DLWriteVerifyMode:Write" \
    -O "DLSectorEraseMode:Written sectors only" \
    -B "$BTP" \
    -P 0x00010001 \
    -I "$OUT/sp1-mid.hex" \
    -H "$OUT/sp1-mid.hcd" \
    -M "$OUT/sp1-mid.cgs.map" \
    --cgs-files "$OUT/sp1-mid.cgs"

"$SIZE" "$OUT/sp1-mid.elf"
cat "$OUT/sp1-mid.report.txt"
ls -lh "$OUT/sp1-mid.elf" "$OUT/sp1-mid.hcd"
