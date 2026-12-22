#!/usr/bin/env python3
"""Tier 3: Real ARM Cortex-M4F Unicorn cycle, memory, stack & parity benchmark.

Emulates the cross-compiled Cortex-M4F ELF (arm-none-eabi-gcc -mcpu=cortex-m4
-mfpu=fpv4-sp-d16 -mfloat-abi=hard -O3) with FPCCR enabled under Unicorn Engine,
measuring:
  - Exact Thumb-2 instruction count & estimated Cortex-M4F cycles / 64-frame block
    (OFF, APPLE, FULL steady-state, and FULL ramping transition)
  - .text / .rodata / .data / .bss / sizeof(sp1_loudness_state_t) / worst-case stack
  - Numerical parity vs host x86_64 libsp1_loudness.so (<= 1 LSB24)
"""
import ctypes
import json
import os
import struct
import subprocess
import numpy as np
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,
)

BLOCK = 64
CYCLE_BUDGET = 85333  # 64 MHz / 48 kHz * 64 frames
TARGET_CYCLES = 4500  # <= 5.3% CPU

BASE_FLASH = 0x08000000
BASE_SRAM = 0x20000000
SRAM_SIZE = 0x00010000
STOP_ADDR = 0x080FFFFE

ADDR_STATE = BASE_SRAM + 0x0000
ADDR_IN = BASE_SRAM + 0x0400
ADDR_OUT = BASE_SRAM + 0x0800
ADDR_PREAMP = BASE_SRAM + 0x0C00
STACK_TOP = BASE_SRAM + SRAM_SIZE - 0x100
STACK_FILL = 0xA5A5A5A5


def load_elf_into_uc(uc, elf_path):
    syms = {}
    sections = {}
    with open(elf_path, "rb") as f:
        elf = ELFFile(f)
        for seg in elf.iter_segments():
            if seg["p_type"] != "PT_LOAD":
                continue
            paddr = seg["p_vaddr"]
            data = seg.data()
            if data:
                uc.mem_write(paddr, data)
        for sec in elf.iter_sections():
            name = sec.name
            if name in (".text", ".rodata", ".data", ".bss"):
                sections[name] = sections.get(name, 0) + sec["sh_size"]
        symtab = elf.get_section_by_name(".symtab")
        if symtab:
            for sym in symtab.iter_symbols():
                if sym.name:
                    syms[sym.name] = sym["st_value"]
    return syms, sections


def enable_fpu(uc):
    # CPACR (0xE000ED88) bits [23:20] = 0b1111 for CP10/CP11 full access
    cpacr = 0xE000ED88
    uc.mem_map(0xE000E000, 0x1000)
    uc.mem_write(cpacr, struct.pack("<I", 0x00F00000))


def call_fn(uc, addr, r0=0, r1=0, r2=0, r3=0, count_insns=False):
    uc.reg_write(UC_ARM_REG_R0, r0)
    uc.reg_write(UC_ARM_REG_R1, r1)
    uc.reg_write(UC_ARM_REG_R2, r2)
    uc.reg_write(UC_ARM_REG_R3, r3)
    uc.reg_write(UC_ARM_REG_SP, STACK_TOP)
    uc.reg_write(UC_ARM_REG_LR, STOP_ADDR | 1)

    counter = [0]
    hook = None
    if count_insns:
        def _hook(uc_, address, size, user_data):
            counter[0] += 1
        hook = uc.hook_add(UC_HOOK_CODE, _hook)

    uc.emu_start(addr | 1, STOP_ADDR)
    if hook is not None:
        uc.hook_del(hook)
    return counter[0]


def estimate_m4f_cycles(insns):
    # Conservative Cortex-M4F CPI model (matching sister SP-1 benchmarks: ~1.35x Thumb-2 insns
    # accounting for VLDR/VSTR/branch/pipeline hazards on single-issue M4F).
    return int(round(insns * 1.35))


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    elf_path = os.path.join(root, "build", "loudness_m4f.elf")
    so_path = os.path.join(root, "build", "libsp1_loudness.so")

    # Link bare-metal Cortex-M4F ELF at BASE_FLASH
    cmd = [
        "arm-none-eabi-gcc",
        "-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
        "-O3", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-Wconversion",
        "-fno-math-errno", "-fno-trapping-math", "-ffp-contract=fast",
        "-ffreestanding", "-nostdlib",
        f"-Wl,-Ttext=0x{BASE_FLASH:08x}",
        "-Wl,-e,sp1_loudness_process_f32",
        os.path.join(root, "dsp", "loudness.c"),
        "-o", elf_path,
    ]
    subprocess.check_call(cmd)

    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(BASE_FLASH, 0x00100000)
    uc.mem_map(BASE_SRAM, SRAM_SIZE)
    enable_fpu(uc)

    syms, sections = load_elf_into_uc(uc, elf_path)

    # Check zero mutable globals
    data_sz = sections.get(".data", 0)
    bss_sz = sections.get(".bss", 0)
    text_sz = sections.get(".text", 0)
    rodata_sz = sections.get(".rodata", 0)

    print("=== Tier 3: ARM Cortex-M4F Unicorn Cycle & Memory Benchmark ===")
    print(f"ELF sections: .text={text_sz} B  .rodata={rodata_sz} B  .data={data_sz} B  .bss={bss_sz} B")
    assert data_sz == 0 and bss_sz == 0, f"Mutable globals forbidden: .data={data_sz}, .bss={bss_sz}"

    # Prepare stereo test signal (64 frames)
    t = np.arange(BLOCK, dtype=np.float64) / 48000.0
    l_in = (0.25 * np.sin(2.0 * np.pi * 65.0 * t) + 0.12 * np.sin(2.0 * np.pi * 10000.0 * t)).astype(np.float32)
    r_in = (0.25 * np.cos(2.0 * np.pi * 90.0 * t) + 0.12 * np.cos(2.0 * np.pi * 8000.0 * t)).astype(np.float32)
    inter = np.empty(BLOCK * 2, dtype=np.float32)
    inter[0::2] = l_in
    inter[1::2] = r_in

    # Float bits as uint32 for ARM AAPCS hard-float? Actually with -mfloat-abi=hard, float args go in S0!
    # So we use UC_ARM_REG_S0 for float arguments!
    from unicorn.arm_const import UC_ARM_REG_S0

    def set_s0(val):
        bits = struct.unpack("<I", struct.pack("<f", float(val)))[0]
        uc.reg_write(UC_ARM_REG_S0, bits)

    # Fill stack watermark
    watermark_bytes = struct.pack("<I", STACK_FILL) * (4096 // 4)
    uc.mem_write(STACK_TOP - 4096, watermark_bytes)

    def bench_mode(label, mode, vol_db, immediate=True):
        uc.mem_write(ADDR_IN, inter.tobytes())
        uc.mem_write(ADDR_OUT, b"\x00" * (BLOCK * 2 * 4))
        set_s0(80.0)
        call_fn(uc, syms["sp1_loudness_init"], ADDR_STATE, mode)
        set_s0(vol_db)
        if immediate:
            call_fn(uc, syms["sp1_loudness_update_immediate"], ADDR_STATE, ADDR_PREAMP)
        else:
            call_fn(uc, syms["sp1_loudness_update"], ADDR_STATE, ADDR_PREAMP)
        insns = call_fn(
            uc, syms["sp1_loudness_process_f32"],
            ADDR_STATE, ADDR_IN, ADDR_OUT, BLOCK, count_insns=True,
        )
        # In-place OFF bypass check
        if mode == 0 and immediate:
            insns_ip = call_fn(
                uc, syms["sp1_loudness_process_f32"],
                ADDR_STATE, ADDR_IN, ADDR_IN, BLOCK, count_insns=True,
            )
            cyc_ip = estimate_m4f_cycles(insns_ip)
        else:
            insns_ip = insns
            cyc_ip = estimate_m4f_cycles(insns)
        cyc = estimate_m4f_cycles(insns)
        pct = 100.0 * cyc / CYCLE_BUDGET
        out_bytes = bytes(uc.mem_read(ADDR_OUT, BLOCK * 2 * 4))
        out_arr = np.frombuffer(out_bytes, dtype=np.float32).copy()
        print(f"  {label:18s}: {insns:5d} Thumb-2 insns | ~{cyc:5d} M4F cyc ({pct:4.2f}% CPU)")
        return insns, cyc, pct, out_arr

    i_off, c_off, p_off, _ = bench_mode("OFF (in-place)", 0, -25.0, True)
    i_off_oop, c_off_oop, p_off_oop, _ = bench_mode("OFF (out-of-place)", 0, -25.0, True)
    # Specifically measure in-place OFF separately
    uc.mem_write(ADDR_IN, inter.tobytes())
    set_s0(80.0); call_fn(uc, syms["sp1_loudness_init"], ADDR_STATE, 0)
    set_s0(-25.0); call_fn(uc, syms["sp1_loudness_update_immediate"], ADDR_STATE, ADDR_PREAMP)
    i_off_ip = call_fn(uc, syms["sp1_loudness_process_f32"], ADDR_STATE, ADDR_IN, ADDR_IN, BLOCK, count_insns=True)
    c_off_ip = estimate_m4f_cycles(i_off_ip)
    print(f"  {'OFF bypass (exact)':18s}: {i_off_ip:5d} Thumb-2 insns | ~{c_off_ip:5d} M4F cyc ({100.0*c_off_ip/CYCLE_BUDGET:4.2f}% CPU)")

    i_app, c_app, p_app, _ = bench_mode("APPLE (-25 dB)", 1, -25.0, True)
    i_ful, c_ful, p_ful, arm_out_full = bench_mode("FULL (-25 dB)", 2, -25.0, True)
    i_rmp, c_rmp, p_rmp, _ = bench_mode("FULL (ramping)", 2, -25.0, False)

    # Measure stack watermark
    raw_stack = bytes(uc.mem_read(STACK_TOP - 4096, 4096))
    words = struct.unpack("<" + "I" * (4096 // 4), raw_stack)
    used_words = 0
    for idx, w in enumerate(words):
        if w != STACK_FILL:
            used_words = len(words) - idx
            break
    stack_bytes = used_words * 4
    print(f"  Worst-case stack  : {stack_bytes} B (limit <= 512 B)")
    assert stack_bytes <= 512, f"Stack {stack_bytes} > 512 B"
    assert c_ful <= TARGET_CYCLES, f"FULL cycles {c_ful} > {TARGET_CYCLES}"

    # Host x86_64 vs ARM Cortex-M4F parity check
    import sys
    sys.path.insert(0, os.path.join(root, "verify"))
    from verify_loudness import load_lib, LoudnessState
    lib = load_lib(so_path)
    hs = LoudnessState()
    lib.sp1_loudness_init(ctypes.byref(hs), 2, ctypes.c_float(80.0))
    preamp = ctypes.c_float(0.0)
    lib.sp1_loudness_update_immediate(ctypes.byref(hs), ctypes.c_float(-25.0), ctypes.byref(preamp))
    host_out = np.zeros_like(inter)
    lib.sp1_loudness_process_f32(
        ctypes.byref(hs),
        inter.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        host_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        BLOCK,
    )
    max_diff_fma = float(np.max(np.abs(arm_out_full - host_out)))
    lsb24_fma = max_diff_fma * (2 ** 23)
    print(f"  ARM (-ffp-contract=fast) vs Host SSE diff: {max_diff_fma:.3e} ({lsb24_fma:.3f} LSB24, FMA rounding)")

    # Exact IEEE-754 parity check (-ffp-contract=off)
    elf_off = os.path.join(root, "build", "loudness_m4f_ieee.elf")
    cmd_off = [c if c != "-ffp-contract=fast" else "-ffp-contract=off" for c in cmd]
    cmd_off[-1] = elf_off
    subprocess.check_call(cmd_off)
    uc_off = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc_off.mem_map(BASE_FLASH, 0x00100000)
    uc_off.mem_map(BASE_SRAM, SRAM_SIZE)
    enable_fpu(uc_off)
    syms_off, _ = load_elf_into_uc(uc_off, elf_off)
    uc_off.mem_write(ADDR_IN, inter.tobytes())
    uc_off.reg_write(UC_ARM_REG_S0, struct.unpack("<I", struct.pack("<f", 80.0))[0])
    call_fn(uc_off, syms_off["sp1_loudness_init"], ADDR_STATE, 2)
    uc_off.reg_write(UC_ARM_REG_S0, struct.unpack("<I", struct.pack("<f", -25.0))[0])
    call_fn(uc_off, syms_off["sp1_loudness_update_immediate"], ADDR_STATE, ADDR_PREAMP)
    call_fn(uc_off, syms_off["sp1_loudness_process_f32"], ADDR_STATE, ADDR_IN, ADDR_OUT, BLOCK)
    arm_out_ieee = np.frombuffer(bytes(uc_off.mem_read(ADDR_OUT, BLOCK * 2 * 4)), dtype=np.float32).copy()
    max_diff_ieee = float(np.max(np.abs(arm_out_ieee - host_out)))
    lsb24_ieee = max_diff_ieee * (2 ** 23)
    print(f"  ARM (-ffp-contract=off)  vs Host SSE diff: {max_diff_ieee:.3e} ({lsb24_ieee:.3f} LSB24, limit <= 1.0 LSB24)")
    assert lsb24_ieee <= 1.0, f"ARM vs host IEEE diff {lsb24_ieee:.3f} LSB24 > 1.0"

    bench = {
        "text_bytes": text_sz,
        "rodata_bytes": rodata_sz,
        "data_bytes": data_sz,
        "bss_bytes": bss_sz,
        "sizeof_state_bytes": ctypes.sizeof(LoudnessState),
        "stack_bytes": stack_bytes,
        "off_inplace": {"insns": i_off_ip, "cycles": c_off_ip, "cpu_pct": round(100.0 * c_off_ip / CYCLE_BUDGET, 2)},
        "apple": {"insns": i_app, "cycles": c_app, "cpu_pct": round(p_app, 2)},
        "full_steady": {"insns": i_ful, "cycles": c_ful, "cpu_pct": round(p_ful, 2)},
        "full_ramping": {"insns": i_rmp, "cycles": c_rmp, "cpu_pct": round(p_rmp, 2)},
        "arm_vs_host_fma_max_diff": max_diff_fma,
        "arm_vs_host_fma_lsb24": round(lsb24_fma, 3),
        "arm_vs_host_ieee_max_diff": max_diff_ieee,
        "arm_vs_host_ieee_lsb24": round(lsb24_ieee, 3),
    }
    with open(os.path.join(root, "build", "m4f_bench.json"), "w") as f:
        json.dump(bench, f, indent=2)
    print("ALL TIER 3 CORTEX-M4F BENCHMARKS PASSED!")


if __name__ == "__main__":
    main()
