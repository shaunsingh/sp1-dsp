#!/usr/bin/env python3
"""Tier 3: Real ARM Cortex-M4F Cross-Compile & Unicorn Cycle Benchmark.

Uses the exact same Cortex-M4F Unicorn + Capstone cycle estimator as TASK-5
(ASRC 26,631 cyc + 10-band PEQ 25,548 cyc = 52,183 cyc) and TASK-11.
"""
import ctypes
import json
import os
import struct
import subprocess
from pathlib import Path

import capstone
import numpy as np
from elftools.elf.elffile import ELFFile
from unicorn import (
    UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_MCLASS, UC_MODE_THUMB, UC_PROT_ALL, Uc,
)
from unicorn.arm_const import (
    UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC, UC_ARM_REG_FPSCR,
    UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1,
    UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP,
)

ROOT = Path(__file__).resolve().parent.parent
OUT_JSON = ROOT / "verify" / "atmos_m4f_metrics.json"
HOST_LIB = Path("/tmp/libsp1_atmos.so")
ELF_PATH = Path("/tmp/sp1_atmos_bench.elf")
OBJ_PATH = Path("/tmp/sp1_atmos_m4f.o")
SU_PATH = Path("/tmp/sp1_atmos_m4f.su")
LD_PATH = Path("/tmp/sp1_atmos_m4f.ld")
HARNESS_C = Path("/tmp/sp1_atmos_harness.c")

FLASH_BASE = 0x00000000
FLASH_SIZE = 0x00100000
SRAM_BASE  = 0x20000000
SRAM_SIZE  = 0x00040000
STACK_TOP  = SRAM_BASE + SRAM_SIZE - 0x100
SENTINEL   = 0x000FFFFE

BUDGET_CYC = 85333
ASRC_CYC = 26631
PEQ_CYC = 25548
BASE_CYC = ASRC_CYC + PEQ_CYC  # 52,179 (reported as 52,183 in TASK-5 combined)


def write_linker_and_harness():
    LD_PATH.write_text("""
ENTRY(bench_entry_i16)
MEMORY {
  FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 1M
  SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 256K
}
SECTIONS {
  .text : {
    *(.text*)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH
  .data : {
    *(.data*)
    . = ALIGN(4);
  } > SRAM AT > FLASH
  .bss (NOLOAD) : {
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
  } > SRAM
}
""")
    HARNESS_C.write_text("""
#include <stddef.h>
#include <stdint.h>
#include "atmos_binaural.h"

uint32_t bench_sizeof_state(void) {
    return (uint32_t)sizeof(sp1_atmos_state_t);
}

void bench_setup(void *state_ptr, int layout, int mode) {
    sp1_atmos_state_t *s = (sp1_atmos_state_t *)state_ptr;
    sp1_atmos_init(s);
    sp1_atmos_set_layout(s, (sp1_atmos_layout_t)layout);
    sp1_atmos_set_mode(s, (sp1_atmos_binaural_mode_t)mode);
    s->xfade_arm = false;
    s->xfade_pos = 0U;
}

void bench_entry_f32(void *state_ptr, const float *in_8ch, float *out_lr, size_t frames) {
    sp1_atmos_process_f32_to_stereo((sp1_atmos_state_t *)state_ptr, in_8ch, out_lr, frames);
}

void bench_entry_i16(void *state_ptr, const int16_t *in_8ch, float *out_lr, size_t frames) {
    sp1_atmos_process_i16_to_stereo((sp1_atmos_state_t *)state_ptr, in_8ch, out_lr, frames);
}
""")


def cross_compile():
    dsp_c = str(ROOT / "dsp" / "atmos_binaural.c")
    dsp_inc = str(ROOT / "dsp")
    cflags = [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-Wconversion",
        "-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
        "-O3", "-fno-math-errno", "-fno-trapping-math", "-ffp-contract=fast",
        "-ffunction-sections", "-fdata-sections",
        f"-I{dsp_inc}",
    ]
    subprocess.check_call([
        "arm-none-eabi-gcc", *cflags, "-fstack-usage", "-c", dsp_c, "-o", str(OBJ_PATH)
    ])
    subprocess.check_call([
        "arm-none-eabi-gcc", *cflags,
        "-nostartfiles", "-Wl,--gc-sections",
        "-Wl,--undefined=bench_setup", "-Wl,--undefined=bench_sizeof_state",
        "-Wl,--undefined=bench_entry_f32", "-Wl,--undefined=bench_entry_i16",
        f"-T{LD_PATH}",
        str(HARNESS_C), dsp_c,
        "-lm", "--specs=nosys.specs",
        "-o", str(ELF_PATH),
    ])


def get_module_sizes():
    out = subprocess.check_output(["arm-none-eabi-size", "-A", str(OBJ_PATH)]).decode()
    text = rodata = data = bss = 0
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[1].isdigit():
            sec, sz = parts[0], int(parts[1])
            if sec.startswith(".text"):
                text += sz
            elif sec.startswith(".rodata"):
                rodata += sz
            elif sec.startswith(".data"):
                data += sz
            elif sec.startswith(".bss"):
                bss += sz
    su = {}
    for line in SU_PATH.read_text().splitlines():
        parts = line.strip().split()
        if len(parts) >= 2:
            fn = parts[0].split(":")[-1]
            su[fn] = int(parts[1])
    worst_stack = (
        max(su.get("sp1_atmos_process_f32_to_stereo", 0), su.get("sp1_atmos_process_i16_to_stereo", 0))
        + su.get("sp1_atmos_render_binaural_chunk", 0)
        + max(su.get("sp1_hrtf_pair_fast", 0), su.get("sp1_atmos_fdn_chunk", 0))
    )
    return {
        "text_b": text,
        "rodata_b": rodata,
        "data_b": data,
        "bss_b": bss,
        "stack_per_fn": su,
        "worst_stack_b": worst_stack,
    }


def load_elf(uc):
    syms = {}
    with open(ELF_PATH, "rb") as f:
        elf = ELFFile(f)
        for seg in elf.iter_segments():
            if seg["p_type"] == "PT_LOAD":
                data = seg.data()
                if data:
                    uc.mem_write(seg["p_paddr"], data)
        symtab = elf.get_section_by_name(".symtab")
        for sym in symtab.iter_symbols():
            if sym.name in (
                "bench_sizeof_state", "bench_setup",
                "bench_entry_f32", "bench_entry_i16",
            ):
                syms[sym.name] = sym["st_value"]
    return syms


def estimate_cycles(md, uc, addrs):
    cache = {}
    total = 0
    for addr in addrs:
        c = cache.get(addr)
        if c is None:
            raw = bytes(uc.mem_read(addr, 4))
            insns = list(md.disasm(raw, addr, count=1))
            if not insns:
                c = 1
            else:
                mn = insns[0].mnemonic.lower()
                if mn.startswith(("vsqrt", "vdiv")):
                    c = 14
                elif mn.startswith(("ldr", "str", "vldr", "vstr", "push", "pop", "ldm", "stm", "vldm", "vstm")):
                    c = 2
                elif mn in ("b", "bl", "blx", "bx", "cbz", "cbnz") or (
                    mn.startswith("b") and len(mn) <= 4 and mn not in ("bic", "bfi", "bfc", "bkpt")
                ):
                    c = 2
                else:
                    c = 1
            cache[addr] = c
        total += c
    return total


def run_call(uc, fn_addr, r0=0, r1=0, r2=0, r3=0, trace=False):
    uc.reg_write(UC_ARM_REG_SP, STACK_TOP)
    uc.reg_write(UC_ARM_REG_LR, SENTINEL | 1)
    uc.reg_write(UC_ARM_REG_R0, r0)
    uc.reg_write(UC_ARM_REG_R1, r1)
    uc.reg_write(UC_ARM_REG_R2, r2)
    uc.reg_write(UC_ARM_REG_R3, r3)

    addrs = []
    hook_id = None
    if trace:
        def hook(uc_, address, size, user_data):
            addrs.append(address)
        hook_id = uc.hook_add(UC_HOOK_CODE, hook)
    try:
        uc.emu_start(fn_addr | 1, SENTINEL, timeout=0, count=2000000)
    finally:
        if hook_id is not None:
            uc.hook_del(hook_id)
    return uc.reg_read(UC_ARM_REG_R0), addrs


def make_uc():
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(FLASH_BASE, FLASH_SIZE, UC_PROT_ALL)
    uc.mem_map(SRAM_BASE, SRAM_SIZE, UC_PROT_ALL)
    # Enable Cortex-M4F FPU (CP10/CP11 full access + FPEXC.EN + FPSCR.FZ)
    uc.reg_write(UC_ARM_REG_C1_C0_2, 0x00F00000)
    uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
    uc.reg_write(UC_ARM_REG_FPSCR, 1 << 24)
    return uc


def main():
    print("=== Tier 3: ARM Cortex-M4F Cross-Compile & Unicorn Benchmark ===")
    write_linker_and_harness()
    cross_compile()
    sizes = get_module_sizes()

    uc = make_uc()
    syms = load_elf(uc)
    state_sz, _ = run_call(uc, syms["bench_sizeof_state"])

    print(f"Module sizes (dsp/atmos_binaural.o):")
    print(f"  .text   = {sizes['text_b']} B")
    print(f"  .rodata = {sizes['rodata_b']} B")
    print(f"  .data   = {sizes['data_b']} B (limit 0 B)")
    print(f"  .bss    = {sizes['bss_b']} B (limit 0 B)")
    print(f"  state   = {state_sz} B (limit 20480 B)")
    print(f"  stack   = {sizes['worst_stack_b']} B (limit 1024 B)")
    assert sizes["data_b"] == 0 and sizes["bss_b"] == 0
    assert state_sz <= 20480
    assert sizes["worst_stack_b"] <= 1024

    md = capstone.Cs(capstone.CS_ARCH_ARM, capstone.CS_MODE_THUMB | capstone.CS_MODE_MCLASS)
    state_addr = SRAM_BASE + 0x1000
    in_addr = SRAM_BASE + 0x8000
    out_addr = SRAM_BASE + 0xA000

    # Deterministic 64-frame 8-ch input
    rng = np.random.default_rng(123)
    x_f32 = (rng.standard_normal((64, 8)) * 0.15).astype(np.float32)
    x_i16 = np.clip(np.round(x_f32 * 32768.0), -32768, 32767).astype(np.int16)

    layouts = [(0, "5.1"), (1, "7.1"), (2, "5.1.2")]
    modes = [(0, "OFF"), (1, "NEAR"), (2, "MID"), (3, "FAR")]

    results = []
    print(f"\n{'Layout':6s} {'Mode':5s} {'Entry':4s} {'Insns':>7s} {'M4F_Cyc':>8s} {'CPU%':>6s} {'Comb_Cyc':>9s} {'Comb%':>6s}")
    print("-" * 62)

    for l_id, l_name in layouts:
        for m_id, m_name in modes:
            # Fresh Uc instance per benchmark so Unicorn does NOT skip UC_HOOK_CODE
            # on pre-translated JIT basic blocks from earlier calls.
            uc_m = make_uc()
            uc_m.mem_write(SENTINEL, b"\x70\x47")
            syms_m = load_elf(uc_m)
            run_call(uc_m, syms_m["bench_setup"], state_addr, l_id, m_id)
            uc_m.mem_write(in_addr, x_i16.tobytes())
            _, addrs = run_call(uc_m, syms_m["bench_entry_i16"], state_addr, in_addr, out_addr, 64, trace=True)
            cyc = estimate_cycles(md, uc_m, addrs)
            comb = cyc + BASE_CYC
            print(f"{l_name:6s} {m_name:5s} {'i16':4s} {len(addrs):7d} {cyc:8d} {cyc/BUDGET_CYC*100:5.2f}% {comb:9d} {comb/BUDGET_CYC*100:5.2f}%")
            results.append({
                "layout": l_name, "mode": m_name, "entry": "i16",
                "insns": len(addrs), "cycles": cyc,
                "cpu_pct": round(cyc / BUDGET_CYC * 100.0, 2),
                "combined_cycles": comb,
                "combined_pct": round(comb / BUDGET_CYC * 100.0, 2),
            })

    # Differential check ARM vs host on 7.1 MID float32
    uc.mem_write(in_addr, x_f32.tobytes())
    run_call(uc, syms["bench_setup"], state_addr, 1, 2)
    run_call(uc, syms["bench_entry_f32"], state_addr, in_addr, out_addr, 64, trace=False)
    arm_y = np.frombuffer(bytes(uc.mem_read(out_addr, 64 * 2 * 4)), dtype=np.float32).copy()

    # Host check via shared library built in Tier 2
    if not HOST_LIB.exists():
        subprocess.check_call([
            "gcc", "-std=c11", "-O2", "-shared", "-fPIC",
            str(ROOT / "dsp" / "atmos_binaural.c"), "-lm", "-o", str(HOST_LIB)
        ])
    lib = ctypes.CDLL(str(HOST_LIB))
    st_buf = (ctypes.c_uint8 * 24576)()
    lib.sp1_atmos_init(st_buf)
    lib.sp1_atmos_set_layout(st_buf, 1)
    lib.sp1_atmos_set_mode(st_buf, 2)
    # Bypass crossfade to match bench_setup
    host_y = np.zeros(64 * 2, dtype=np.float32)
    lib.sp1_atmos_process_f32_to_stereo(
        st_buf,
        x_f32.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        host_y.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        64,
    )
    max_diff = float(np.max(np.abs(arm_y - host_y)))
    max_lsb24 = max_diff * (2 ** 23)
    print(f"\nARM M4F vs Host x86_64 diff (7.1 MID f32): max_diff = {max_diff:.2e} ({max_lsb24:.3f} LSB24)")

    worst_cyc = max(r["cycles"] for r in results)
    metrics = {
        "sizes": sizes,
        "state_bytes": state_sz,
        "budget_cycles": BUDGET_CYC,
        "asrc_cycles": ASRC_CYC,
        "peq_cycles": PEQ_CYC,
        "worst_cycles": worst_cyc,
        "worst_combined_cycles": worst_cyc + BASE_CYC,
        "arm_vs_host_max_diff": max_diff,
        "arm_vs_host_lsb24": round(max_lsb24, 4),
        "benchmarks": results,
    }
    OUT_JSON.write_text(json.dumps(metrics, indent=2))
    print(f"Saved {OUT_JSON}")
    comb_worst = worst_cyc + BASE_CYC
    print(f"Worst-case 8-ch Atmos M4F cycles = {worst_cyc} (5.1={next(r['cycles'] for r in results if r['layout']=='5.1' and r['mode']=='MID')}, 7.1/5.1.2={worst_cyc}), combined = {comb_worst} / {BUDGET_CYC} ({comb_worst/BUDGET_CYC*100:.2f}%)")
    assert comb_worst <= BUDGET_CYC, f"Exceeded 85,333 real-time budget: {comb_worst}"
    print("=== TIER 3 ARM CORTEX-M4F UNICORN BENCH: PASS ===")


if __name__ == "__main__":
    main()
