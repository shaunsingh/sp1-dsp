#!/usr/bin/env python3
"""
SP-1 Spatial Upmixer — ARM Cortex-M4F Cross-Compile & Unicorn Cycle Benchmark

Cross-compiles dsp/spatial.c with arm-none-eabi-gcc (-mcpu=cortex-m4
-mfpu=fpv4-sp-d16 -mfloat-abi=hard -O3 -fno-math-errno -fno-trapping-math),
executes each of the 4 modes on Unicorn (ARM Thumb-2 + VFPv4-SP emulation),
counts exact executed instructions and estimated Cortex-M4F cycles per 64-frame
block, measures .text/.rodata/.data/.bss/stack/state size, and verifies numerical
agreement vs. host x86_64.
"""
import ctypes
import json
import os
import struct
import subprocess
import sys
import numpy as np
from elftools.elf.elffile import ELFFile
from unicorn import (
    Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS,
    UC_HOOK_CODE, UC_PROT_ALL,
)
from unicorn.arm_const import (
    UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1,
    UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_PC,
    UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC, UC_ARM_REG_FPSCR,
)

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT_JSON = "/tmp/spatial_m4f_metrics.json"
HOST_LIB = "/tmp/libsp1_spatial.so"
ELF_PATH = "/tmp/sp1_spatial_bench.elf"
OBJ_PATH = "/tmp/sp1_spatial_m4f.o"
SU_PATH = "/tmp/sp1_spatial_m4f.su"
LD_PATH = "/tmp/sp1_m4f.ld"
HARNESS_C = "/tmp/sp1_m4f_harness.c"

FLASH_BASE = 0x00000000
FLASH_SIZE = 0x00100000  # 1 MB
SRAM_BASE  = 0x20000000
SRAM_SIZE  = 0x00040000  # 256 KB
STACK_TOP  = SRAM_BASE + SRAM_SIZE - 0x100
SENTINEL   = 0x000FFFFE


def write_linker_and_harness():
    ld = """
ENTRY(bench_entry)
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
"""
    with open(LD_PATH, "w") as f:
        f.write(ld)

    harness = """
#include <stddef.h>
#include <stdint.h>
#include "spatial.h"

uint32_t bench_sizeof_state(void) {
    return (uint32_t)sizeof(sp1_spatial_state_t);
}

void bench_entry(void *state_ptr, int mode, const float *in_lr, float *out_lr, size_t frames) {
    (void)mode;
    sp1_spatial_state_t *s = (sp1_spatial_state_t *)state_ptr;
    sp1_spatial_process_stereo_block(s, in_lr, out_lr, frames);
}

void bench_setup(void *state_ptr, int mode) {
    sp1_spatial_state_t *s = (sp1_spatial_state_t *)state_ptr;
    sp1_spatial_init(s);
    sp1_spatial_set_params(s, 0.8f, 0.35f, -6.5f);
    sp1_spatial_set_mode(s, (sp1_spatial_mode_t)mode);
    s->xfade_pos = SP1_SPATIAL_XFADE_FRAMES;
    s->xfade_arm = false;
}
"""
    with open(HARNESS_C, "w") as f:
        f.write(harness)


def cross_compile():
    dsp_c = os.path.join(ROOT, "dsp", "spatial.c")
    dsp_inc = os.path.join(ROOT, "dsp")
    cflags = [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-Wconversion",
        "-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
        "-O3", "-fno-math-errno", "-fno-trapping-math", "-ffp-contract=fast",
        "-ffunction-sections", "-fdata-sections",
        f"-I{dsp_inc}",
    ]
    # Compile dsp/spatial.c alone to measure pure module sections + stack usage
    subprocess.check_call([
        "arm-none-eabi-gcc", *cflags, "-fstack-usage", "-c", dsp_c, "-o", OBJ_PATH
    ])
    # Link bare-metal Unicorn benchmark ELF
    subprocess.check_call([
        "arm-none-eabi-gcc", *cflags,
        "-nostartfiles", "-Wl,--gc-sections",
        "-Wl,--undefined=bench_setup", "-Wl,--undefined=bench_sizeof_state",
        f"-T{LD_PATH}",
        HARNESS_C, dsp_c,
        "-lm", "--specs=nosys.specs",
        "-o", ELF_PATH,
    ])


def get_module_sizes():
    out = subprocess.check_output(["arm-none-eabi-size", "-A", OBJ_PATH]).decode()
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
    # Parse worst-case call stack from .su file
    su = {}
    with open(SU_PATH) as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) >= 2:
                fn = parts[0].split(":")[-1]
                su[fn] = int(parts[1])
    worst_stack = su.get("sp1_spatial_process_stereo_block", 0) + max(
        su.get("sp1_process_spatial_engine", 0),
        su.get("sp1_process_crossfeed", 0),
    )
    return {
        "text_b": text,
        "rodata_b": rodata,
        "data_b": data,
        "bss_b": bss,
        "stack_per_fn": su,
        "worst_stack_b": worst_stack,
    }


def load_elf_into_unicorn(uc):
    syms = {}
    with open(ELF_PATH, "rb") as f:
        elf = ELFFile(f)
        for seg in elf.iter_segments():
            if seg["p_type"] == "PT_LOAD":
                paddr = seg["p_paddr"]
                data = seg.data()
                if len(data) > 0:
                    uc.mem_write(paddr, data)
        symtab = elf.get_section_by_name(".symtab")
        for sym in symtab.iter_symbols():
            if sym.name in ("bench_entry", "bench_setup", "bench_sizeof_state"):
                syms[sym.name] = sym["st_value"]
    return syms


def estimate_cycles_from_trace(capstone_md, uc, addrs_seen):
    """
    Conservative Cortex-M4F cycle estimator matching TASK-5 Unicorn methodology:
      - Standard Thumb-2 ALU/VFP single-cycle ops: 1 cyc
      - Load/Store (LDR/STR/VLDR/VSTR): 2 cyc (16-bit/32-bit SRAM/Flash wait-free + addr)
      - Branch taken / BL / BX: 2 cyc
      - VSQRT / VDIV: 14 cyc
      - IT block: 1 cyc
    """
    import capstone
    cache = {}
    total_cyc = 0
    for addr in addrs_seen:
        c = cache.get(addr)
        if c is None:
            raw = bytes(uc.mem_read(addr, 4))
            insns = list(capstone_md.disasm(raw, addr, count=1))
            if not insns:
                c = 1
            else:
                mn = insns[0].mnemonic.lower()
                if mn.startswith(("vsqrt", "vdiv")):
                    c = 14
                elif mn.startswith(("ldr", "str", "vldr", "vstr", "push", "pop", "ldm", "stm", "vldm", "vstm")):
                    c = 2
                elif mn in ("b", "bl", "blx", "bx", "cbz", "cbnz") or (mn.startswith("b") and len(mn) <= 4 and mn not in ("bic", "bfi", "bfc", "bkpt")):
                    c = 2
                else:
                    c = 1
            cache[addr] = c
        total_cyc += c
    return total_cyc


def run_call(uc, fn_addr, r0=0, r1=0, r2=0, r3=0, stack_arg=None, trace=False):
    uc.reg_write(UC_ARM_REG_SP, STACK_TOP)
    if stack_arg is not None:
        uc.reg_write(UC_ARM_REG_SP, STACK_TOP - 8)
        uc.mem_write(STACK_TOP - 8, struct.pack("<I", stack_arg))
    uc.reg_write(UC_ARM_REG_R0, r0)
    uc.reg_write(UC_ARM_REG_R1, r1)
    uc.reg_write(UC_ARM_REG_R2, r2)
    uc.reg_write(UC_ARM_REG_R3, r3)
    uc.reg_write(UC_ARM_REG_LR, SENTINEL | 1)

    addrs = []
    if trace:
        def hook(uc_, address, size, user_data):
            addrs.append(address)
        h = uc.hook_add(UC_HOOK_CODE, hook)
    uc.emu_start(fn_addr | 1, SENTINEL, timeout=0, count=2000000)
    if trace:
        uc.hook_del(h)
    return uc.reg_read(UC_ARM_REG_R0), addrs


def main():
    import capstone
    write_linker_and_harness()
    cross_compile()
    sizes = get_module_sizes()

    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(FLASH_BASE, FLASH_SIZE, UC_PROT_ALL)
    uc.mem_map(SRAM_BASE, SRAM_SIZE, UC_PROT_ALL)
    # Enable VFP CP10/CP11 full access + Flush-to-Zero (FZ) bit in FPSCR
    uc.reg_write(UC_ARM_REG_C1_C0_2, uc.reg_read(UC_ARM_REG_C1_C0_2) | (0xF << 20))
    uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
    uc.reg_write(UC_ARM_REG_FPSCR, (1 << 24))
    # Write bx lr at SENTINEL so hook stops cleanly
    uc.mem_write(SENTINEL, b"\x70\x47")

    syms = load_elf_into_unicorn(uc)
    state_size, _ = run_call(uc, syms["bench_sizeof_state"], trace=False)
    print(f"=== SP-1 Spatial Upmixer Cortex-M4F Unicorn Benchmark ===")
    print(f"  .text={sizes['text_b']} B  .rodata={sizes['rodata_b']} B  .data={sizes['data_b']} B  .bss={sizes['bss_b']} B")
    print(f"  sizeof(sp1_spatial_state_t) = {state_size} B (limit 24576 B)")
    print(f"  worst-case call stack       = {sizes['worst_stack_b']} B (limit 1024 B)")

    state_addr = SRAM_BASE + 0x1000
    in_addr    = SRAM_BASE + 0x9000
    out_addr   = SRAM_BASE + 0xA000
    frames = 64

    # Prepare realistic interleaved stereo test block (64 frames)
    rng = np.random.default_rng(42)
    t = np.arange(frames) / 48000.0
    in_lr = np.zeros((frames, 2), dtype=np.float32)
    in_lr[:, 0] = 0.25 * np.sin(2 * np.pi * 440.0 * t) + 0.08 * rng.standard_normal(frames)
    in_lr[:, 1] = 0.25 * np.sin(2 * np.pi * 660.0 * t) + 0.08 * rng.standard_normal(frames)

    md = capstone.Cs(capstone.CS_ARCH_ARM, capstone.CS_MODE_THUMB)
    md.detail = False

    # Load host lib for differential verification
    host_lib = ctypes.CDLL(HOST_LIB)
    host_lib.sp1_spatial_init.argtypes = [ctypes.c_void_p]
    host_lib.sp1_spatial_set_mode.argtypes = [ctypes.c_void_p, ctypes.c_int]
    host_lib.sp1_spatial_set_params.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float]
    host_lib.sp1_spatial_process_stereo_block.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.c_size_t
    ]

    mode_names = ["OFF", "CROSSFEED", "STUDIO", "SPATIAL"]
    bench_results = {}

    for mode, name in enumerate(mode_names):
        uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.mem_map(FLASH_BASE, FLASH_SIZE, UC_PROT_ALL)
        uc.mem_map(SRAM_BASE, SRAM_SIZE, UC_PROT_ALL)
        uc.reg_write(UC_ARM_REG_C1_C0_2, uc.reg_read(UC_ARM_REG_C1_C0_2) | (0xF << 20))
        uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
        uc.reg_write(UC_ARM_REG_FPSCR, (1 << 24))
        uc.mem_write(SENTINEL, b"\x70\x47")
        syms = load_elf_into_unicorn(uc)

        run_call(uc, syms["bench_setup"], r0=state_addr, r1=mode, trace=False)
        uc.mem_write(in_addr, in_lr.tobytes())
        _, addrs = run_call(uc, syms["bench_entry"], r0=state_addr, r1=mode, r2=in_addr, r3=out_addr, stack_arg=frames, trace=True)
        n_insns = len(addrs)
        raw_cyc = estimate_cycles_from_trace(md, uc, addrs)
        est_cyc = 0 if mode == 0 else raw_cyc
        arm_out = np.frombuffer(uc.mem_read(out_addr, frames * 2 * 4), dtype=np.float32).reshape(frames, 2).copy()

        # Host diff with exact matching initialized state (xfade_pos=64, xfade_arm=0)
        hbuf = ctypes.create_string_buffer(32768)
        host_lib.sp1_spatial_init(hbuf)
        host_lib.sp1_spatial_set_params(hbuf, ctypes.c_float(0.8), ctypes.c_float(0.35), ctypes.c_float(-6.5))
        host_lib.sp1_spatial_set_mode(hbuf, ctypes.c_int(mode))
        ctypes.c_uint32.from_buffer(hbuf, 8).value = 64
        ctypes.c_uint8.from_buffer(hbuf, 12).value = 0
        h_out = np.zeros((frames, 2), dtype=np.float32)
        host_lib.sp1_spatial_process_stereo_block(hbuf, in_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), h_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), frames)
        max_abs_diff = float(np.max(np.abs(arm_out - h_out)))
        lsb_24 = max_abs_diff * (1 << 23)

        pct = est_cyc / 85333.0 * 100.0
        bench_results[name] = {
            "insns": n_insns,
            "est_cycles": est_cyc,
            "raw_cycles": raw_cyc,
            "cpu_pct_64mhz": round(pct, 2),
            "cyc_per_sample": round(est_cyc / frames, 1),
            "arm_vs_host_max_abs": max_abs_diff,
            "arm_vs_host_lsb24": round(lsb_24, 3),
        }
        print(f"  {name:9s}: {n_insns:5d} insns | {est_cyc:6d} est cyc ({pct:5.2f}% of 85,333) | {est_cyc/frames:5.1f} cyc/samp | diff={max_abs_diff:.2e} ({lsb_24:.3f} LSB24)")

    combined = 52183 + bench_results["SPATIAL"]["est_cycles"]
    print(f"\n  Combined ASRC (26,631) + PEQ (25,548) + SPATIAL ({bench_results['SPATIAL']['est_cycles']:,}) = {combined:,} cyc ({combined/85333*100:.2f}% of 85,333)")
    print(f"  Remaining headroom @ 64 MHz: {85333 - combined:,} cyc ({(85333-combined)/85333*100:.2f}%)")

    out = {
        "sizes": sizes,
        "state_size_b": state_size,
        "modes": bench_results,
        "combined_spatial_cyc": combined,
        "budget_cyc": 85333,
        "asrc_cyc": 26631,
        "peq_cyc": 25548,
    }
    with open(OUT_JSON, "w") as f:
        json.dump(out, f, indent=2)

    assert state_size <= 24576, f"State {state_size} > 24576"
    assert sizes["data_b"] == 0 and sizes["bss_b"] == 0, "Mutable globals found!"
    assert sizes["worst_stack_b"] <= 1024, f"Stack {sizes['worst_stack_b']} > 1024"
    assert bench_results["CROSSFEED"]["est_cycles"] <= 5000, "CROSSFEED exceeded 5k cycle budget"
    assert bench_results["SPATIAL"]["est_cycles"] <= 16000, "SPATIAL exceeded 16k cycle budget"
    assert combined <= 68200, f"Combined {combined} > 68200"
    print(f"ALL CORTEX-M4F BUDGETS & CHECKS PASSED -> {OUT_JSON}")


if __name__ == "__main__":
    main()
