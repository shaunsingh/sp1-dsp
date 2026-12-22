#!/usr/bin/env python3
"""ARM Cortex-M4F Cross-Compile & Unicorn Benchmark (verify/m4f_bench/run_unicorn.py).

Cross-compiles dsp/*.c with arm-none-eabi-gcc (-mcpu=cortex-m4 -mfpu=fpv4-sp-d16
-mfloat-abi=hard -O3), executes the real Thumb-2 binary in Unicorn Cortex-M4F
with CPACR FPU enabled, measures:
  - exact ARM Thumb-2 instruction count per 64-frame stereo block
  - estimated Cortex-M4F cycle count vs 85,333 cycle budget @ 64 MHz
  - exact .text, .rodata, .data, .bss, sizeof(sp1_dsp_pipeline_t), stack depth
  - numerical differential agreement against host libsp1_dsp.so
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import struct
import subprocess
import sys
from pathlib import Path
from typing import Dict, Any

import numpy as np
from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE, UC_PROT_ALL
from unicorn.arm_const import (
    UC_ARM_REG_C1_C0_2,
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_SP,
    UC_CPU_ARM_CORTEX_M4,
)

ROOT = Path(__file__).resolve().parent.parent.parent
BENCH_DIR = Path(__file__).resolve().parent
BUILD_DIR = ROOT / "build" / "m4f_bench"

FLASH_BASE = 0x00020000
FLASH_SIZE = 512 * 1024
RAM_BASE = 0x20000000
RAM_SIZE = 256 * 1024
STACK_TOP = RAM_BASE + RAM_SIZE
STACK_PAINT_SIZE = 8192
SENTINEL_LR = 0x0009FFFE | 1  # unmapped return address inside FLASH region
CYCLE_BUDGET = 85333  # 64 frames @ 48 kHz on 64 MHz Cortex-M4F
FS = 48000.0
BLOCK = 64

sys.path.insert(0, str(ROOT / "verify"))
import oracle_p_true as oracle


def compile_m4f_elf() -> tuple[Path, Dict[str, int]]:
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    dsp_srcs = ["dsp/peq.c", "dsp/codec_math.c", "dsp/asrc.c", "dsp/stock_emmc_fmt.c"]
    common_flags = [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-Wconversion",
        "-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
        "-O3", "-fno-math-errno", "-fno-trapping-math",
        "-ffunction-sections", "-fdata-sections",
        "-Iinclude", "-Idsp",
    ]
    # Compile pure DSP objects to measure exact DSP-only footprint
    dsp_objs = []
    dsp_sizes = {"text": 0, "rodata": 0, "data": 0, "bss": 0}
    for src in dsp_srcs:
        obj = BUILD_DIR / (Path(src).stem + ".o")
        subprocess.run(
            ["arm-none-eabi-gcc", *common_flags, "-c", src, "-o", str(obj)],
            cwd=ROOT, check=True,
        )
        dsp_objs.append(str(obj))
        with obj.open("rb") as f:
            elf = ELFFile(f)
            for sec in elf.iter_sections():
                if not (sec["sh_flags"] & 0x2):  # SHF_ALLOC
                    continue
                name = sec.name
                sz = sec["sh_size"]
                if name.startswith(".text"):
                    dsp_sizes["text"] += sz
                elif name.startswith(".rodata"):
                    dsp_sizes["rodata"] += sz
                elif name.startswith(".data"):
                    dsp_sizes["data"] += sz
                elif name.startswith(".bss"):
                    dsp_sizes["bss"] += sz

    entry_obj = BUILD_DIR / "bench_entry.o"
    subprocess.run(
        ["arm-none-eabi-gcc", *common_flags, "-c", str(BENCH_DIR / "bench_entry.c"), "-o", str(entry_obj)],
        cwd=ROOT, check=True,
    )

    elf_path = BUILD_DIR / "sp1_m4f_bench.elf"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
            "-O3", "-nostartfiles", "--specs=nosys.specs",
            "-Wl,--gc-sections",
            "-Wl,--undefined=bench_setup",
            "-Wl,--undefined=bench_peq_10band",
            "-Wl,--undefined=bench_bypass",
            "-Wl,--undefined=bench_asrc",
            "-Wl,--undefined=bench_combined",
            "-Wl,--undefined=bench_sizeof_pipeline",
            f"-T{BENCH_DIR / 'link.ld'}",
            *dsp_objs, str(entry_obj), "-lm",
            "-o", str(elf_path),
        ],
        cwd=ROOT, check=True,
    )
    return elf_path, dsp_sizes


def estimate_m4f_cycles(mnemonic: str, op_str: str) -> int:
    m = mnemonic.lower()
    if m.startswith(("vfma", "vfms", "vfnma", "vfnms", "vmla", "vmls")):
        return 3
    if m.startswith(("vdiv", "vsqrt")):
        return 14
    if m.startswith(("vadd", "vsub", "vmul", "vabs", "vneg", "vmov", "vcmp", "vcvt")):
        return 1
    if m.startswith(("vldr", "vstr")):
        return 2
    if m.startswith(("vpush", "vpop", "vldm", "vstm", "push", "pop", "ldm", "stm")):
        # 1 + N registers heuristic
        regs = op_str.count(",") + 1 if "{" in op_str else 1
        return 1 + regs
    if m.startswith(("ldr", "str")):
        return 2
    if m in ("bl", "blx", "bx", "b"):
        return 2
    return 1


def load_elf_into_unicorn(elf_path: Path) -> tuple[Uc, Dict[str, int]]:
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    uc.mem_map(FLASH_BASE, FLASH_SIZE, UC_PROT_ALL)
    uc.mem_map(RAM_BASE, RAM_SIZE, UC_PROT_ALL)

    # Enable FPU CP10/CP11 full access (0xF << 20) via C1_C0_2 and SCB CPACR (0xE000ED88)
    uc.mem_map(0xE000E000, 0x1000, UC_PROT_ALL)
    uc.mem_write(0xE000ED88, struct.pack("<I", 0x00F00000))
    cpacr = uc.reg_read(UC_ARM_REG_C1_C0_2)
    uc.reg_write(UC_ARM_REG_C1_C0_2, cpacr | (0xF << 20))

    syms: Dict[str, int] = {}
    with elf_path.open("rb") as f:
        elf = ELFFile(f)
        for seg in elf.iter_segments():
            if seg["p_type"] == "PT_LOAD":
                paddr = seg["p_paddr"]
                data = seg.data()
                if data:
                    uc.mem_write(paddr, data)
        symtab = elf.get_section_by_name(".symtab")
        if symtab is not None:
            for sym in symtab.iter_symbols():
                if sym.name:
                    syms[sym.name] = sym["st_value"]

    # Zero BSS if present
    if "_sbss" in syms and "_ebss" in syms and syms["_ebss"] > syms["_sbss"]:
        uc.mem_write(syms["_sbss"], b"\x00" * (syms["_ebss"] - syms["_sbss"]))

    # Copy .data LMA->VMA if needed
    if "_sdata" in syms and "_edata" in syms and "_sidata" in syms:
        sz = syms["_edata"] - syms["_sdata"]
        if sz > 0:
            data = bytes(uc.mem_read(syms["_sidata"], sz))
            uc.mem_write(syms["_sdata"], data)

    return uc, syms


def run_func(uc: Uc, syms: Dict[str, int], name: str, arg0: int = 0, measure: bool = False) -> Dict[str, Any]:
    # Paint stack for exact high-water measurement
    if measure:
        uc.mem_write(STACK_TOP - STACK_PAINT_SIZE, b"\xA5" * STACK_PAINT_SIZE)

    uc.reg_write(UC_ARM_REG_SP, STACK_TOP)
    uc.reg_write(UC_ARM_REG_R0, arg0)
    uc.reg_write(UC_ARM_REG_LR, SENTINEL_LR)

    instr_count = 0
    est_cycles = 0
    cs = Cs(CS_ARCH_ARM, CS_MODE_THUMB)
    cycle_cache: Dict[int, int] = {}

    def hook_code(u, address, size, user_data):
        nonlocal instr_count, est_cycles
        instr_count += 1
        c = cycle_cache.get(address)
        if c is None:
            code = bytes(u.mem_read(address, min(size, 4)))
            insns = list(cs.disasm(code, address, count=1))
            c = estimate_m4f_cycles(insns[0].mnemonic, insns[0].op_str) if insns else 1
            cycle_cache[address] = c
        est_cycles += c

    h = uc.hook_add(UC_HOOK_CODE, hook_code) if measure else None
    start_addr = syms[name] | 1
    end_addr = SENTINEL_LR & ~1
    uc.emu_start(start_addr, end_addr, count=2_000_000)
    if h is not None:
        uc.hook_del(h)

    stack_used = 0
    if measure:
        raw_stk = bytes(uc.mem_read(STACK_TOP - STACK_PAINT_SIZE, STACK_PAINT_SIZE))
        for idx, b in enumerate(raw_stk):
            if b != 0xA5:
                stack_used = STACK_PAINT_SIZE - idx
                break

    return {
        "r0": int(uc.reg_read(UC_ARM_REG_R0)),
        "instructions": instr_count,
        "est_cycles": est_cycles,
        "cpu_pct_at_64mhz": round(100.0 * est_cycles / CYCLE_BUDGET, 2),
        "stack_bytes": stack_used,
    }


def make_test_input() -> np.ndarray:
    n = np.arange(BLOCK + 8, dtype=np.float64)
    sl = 0.25 * np.sin(2.0 * np.pi * 1000.0 * n / FS) + 0.1 * np.sin(2.0 * np.pi * 3500.0 * n / FS)
    sr = 0.25 * np.sin(2.0 * np.pi * 440.0 * n / FS) + 0.1 * np.sin(2.0 * np.pi * 6000.0 * n / FS)
    return np.column_stack([sl, sr]).astype(np.float32).ravel()


def verify_m4f_vs_host(uc: Uc, syms: Dict[str, int], in_lr: np.ndarray) -> Dict[str, Any]:
    """Compare real ARM Cortex-M4F 10-band PEQ output against host libsp1_dsp.so."""
    lib, pipe_size = oracle.build_and_load_lib()
    pipe = ctypes.create_string_buffer(pipe_size)
    lib.sp1_dsp_init(pipe)
    prof = oracle.PeqProfile()
    prof.preamp_db = -6.0
    prof.global_bypass = False
    bands = [
        (oracle.SP1_PEQ_LOW_SHELF, 105.0, 5.5, 0.707),
        (oracle.SP1_PEQ_PEAKING, 180.0, -2.0, 1.400),
        (oracle.SP1_PEQ_PEAKING, 320.0, 1.5, 2.000),
        (oracle.SP1_PEQ_PEAKING, 650.0, -1.8, 1.600),
        (oracle.SP1_PEQ_PEAKING, 1200.0, 2.2, 2.500),
        (oracle.SP1_PEQ_PEAKING, 2400.0, -3.0, 3.000),
        (oracle.SP1_PEQ_PEAKING, 3800.0, 3.5, 2.200),
        (oracle.SP1_PEQ_PEAKING, 6000.0, -2.5, 4.000),
        (oracle.SP1_PEQ_PEAKING, 8500.0, 1.8, 3.200),
        (oracle.SP1_PEQ_HIGH_SHELF, 11000.0, 2.0, 0.707),
    ]
    for i, (t, f, g, q) in enumerate(bands):
        prof.bands[i] = oracle.PeqBandCfg(t, f, g, q, True)
    lib.sp1_dsp_set_peq_profile(pipe, ctypes.byref(prof))
    host_out = np.zeros(BLOCK * 2, dtype=np.int32)
    lib.sp1_dsp_process_stereo_block(
        pipe,
        in_lr[: BLOCK * 2].ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        host_out.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
        BLOCK,
    )

    arm_out_bytes = bytes(uc.mem_read(syms["g_out_i2s"], BLOCK * 2 * 4))
    arm_out = np.frombuffer(arm_out_bytes, dtype=np.int32)
    max_lsb_diff = int(np.max(np.abs(arm_out - host_out)))
    assert max_lsb_diff <= 4, f"ARM M4F vs host max LSB diff too large: {max_lsb_diff}"
    return {"max_lsb_diff_vs_host": max_lsb_diff, "max_fs_diff": round(max_lsb_diff / 8388607.0, 9)}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--json-out", type=Path, default=None)
    args = parser.parse_args()

    elf_path, dsp_sizes = compile_m4f_elf()
    uc, syms = load_elf_into_unicorn(elf_path)
    in_lr = make_test_input()
    uc.mem_write(syms["g_in_lr"], in_lr.tobytes())

    pipe_sz = run_func(uc, syms, "bench_sizeof_pipeline")["r0"]

    # 1. 10-band PEQ active
    run_func(uc, syms, "bench_setup", arg0=0)
    peq_res = run_func(uc, syms, "bench_peq_10band", measure=True)
    diff_res = verify_m4f_vs_host(uc, syms, in_lr)

    # 2. Bit-transparent bypass
    run_func(uc, syms, "bench_setup", arg0=1)
    bypass_res = run_func(uc, syms, "bench_bypass", measure=True)

    # 3. ASRC only (+500 ppm)
    run_func(uc, syms, "bench_setup", arg0=0)
    asrc_res = run_func(uc, syms, "bench_asrc", measure=True)

    # 4. Combined ASRC + 10-band PEQ
    run_func(uc, syms, "bench_setup", arg0=0)
    comb_res = run_func(uc, syms, "bench_combined", measure=True)

    max_stack = max(peq_res["stack_bytes"], bypass_res["stack_bytes"], asrc_res["stack_bytes"], comb_res["stack_bytes"])

    report = {
        "dsp_section_sizes_bytes": dsp_sizes,
        "sizeof_pipeline_bytes": pipe_sz,
        "cycle_budget_per_64fr_block": CYCLE_BUDGET,
        "worst_case_stack_bytes": max_stack,
        "benchmarks": {
            "peq_10band_active": peq_res,
            "bypass_unity": bypass_res,
            "asrc_500ppm": asrc_res,
            "combined_asrc_plus_peq10": comb_res,
        },
        "m4f_vs_host_diff": diff_res,
    }
    print(json.dumps(report, indent=2))
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print("ARM CORTEX-M4F UNICORN BENCHMARK PASSED")


if __name__ == "__main__":
    main()
