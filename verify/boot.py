#!/usr/bin/env python3
"""Unicorn Cortex-M4F boot & anti-brick safety smoke test for SP-1 zephyr.elf."""
import struct
import sys
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_WRITE, UC_HOOK_MEM_READ
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_CPSR

ELF_PATH = sys.argv[1] if len(sys.argv) > 1 else "/home/factory-user/zephyr-ws/build-sp1/zephyr/zephyr.elf"

FLASH_BASE = 0x00000000
FLASH_SIZE = 0x00100000  # 1 MB
SRAM_BASE  = 0x20000000
SRAM_SIZE  = 0x00040000  # 256 KB
PERIPH_BASE = 0x40000000
PERIPH_SIZE = 0x00100000
PPB_BASE   = 0xE0000000
PPB_SIZE   = 0x00100000

WDT_BASE   = 0x40010000
WDT_RR0    = 0x40010600
WDT_RREN   = 0x40010508
WDT_RUNSTATUS = 0x40010400

uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
uc.mem_map(FLASH_BASE, FLASH_SIZE)
uc.mem_map(SRAM_BASE, SRAM_SIZE)
uc.mem_map(0x10000000, 0x00010000)  # FICR / UICR
uc.mem_map(PERIPH_BASE, PERIPH_SIZE)
uc.mem_map(0x50000000, 0x00010000)  # GPIO P0 / P1
uc.mem_map(PPB_BASE, PPB_SIZE)

# Simulate stock TE bootloader having started WDT on channel 0..7
uc.mem_write(WDT_RUNSTATUS, struct.pack("<I", 1))
uc.mem_write(WDT_RREN, struct.pack("<I", 0xFF))

# Pre-fill flash with 0xFF and load all PT_LOAD segments from ELF
uc.mem_write(FLASH_BASE, b"\xFF" * FLASH_SIZE)
with open(ELF_PATH, "rb") as f:
    elf = ELFFile(f)
    for seg in elf.iter_segments():
        if seg["p_type"] != "PT_LOAD":
            continue
        paddr = seg["p_paddr"]
        data = seg.data()
        if not data:
            continue
        assert paddr >= 0x20000 or paddr >= SRAM_BASE, f"Segment below 0x20000: 0x{paddr:08X}"
        if FLASH_BASE <= paddr < FLASH_BASE + FLASH_SIZE:
            assert paddr + len(data) <= 0xDD000, f"Segment overlaps NVS 0xDD000: 0x{paddr + len(data):08X}"
        uc.mem_write(paddr, data)

# Point Cortex-M4 VTOR to 0x20000
uc.mem_write(0xE000ED08, struct.pack("<I", 0x20000))

sp, reset_pc = struct.unpack("<II", uc.mem_read(0x20000, 8))
print(f"Vector Table @ 0x00020000: SP=0x{sp:08X} Reset=0x{reset_pc:08X}")
assert 0x20000000 <= sp <= 0x20040000, "Invalid initial SP"
assert (reset_pc & 1) == 1, "Reset vector missing Thumb bit"
assert 0x20000 <= (reset_pc & ~1) < 0xDD000, "Reset vector outside slot0"

wdt_feeds = []
periph_writes = []
faults = []

def on_mem_write(uc_inst, access, address, size, value, user_data):
    if WDT_RR0 <= address < WDT_RR0 + 32:
        ch = (address - WDT_RR0) // 4
        wdt_feeds.append((ch, value))
    elif PERIPH_BASE <= address < PERIPH_BASE + PERIPH_SIZE:
        periph_writes.append((address, value))

def on_mem_read(uc_inst, access, address, size, value, user_data):
    # Make HFCLK / CLOCK ready loops exit cleanly
    if address in (0x40000100, 0x40000104, 0x4000040C, 0x4000041C):
        uc_inst.mem_write(address, struct.pack("<I", 1))

uc.hook_add(UC_HOOK_MEM_WRITE, on_mem_write)
uc.hook_add(UC_HOOK_MEM_READ, on_mem_read)

uc.reg_write(UC_ARM_REG_SP, sp)
uc.reg_write(UC_ARM_REG_PC, reset_pc)

# Emulate early boot (250,000 instructions — covers full 46 KB BSS zero + PRE_KERNEL_1 WDT feed)
try:
    uc.emu_start(reset_pc, 0x20000 + 0x40000, timeout=2_000_000, count=250_000)
except Exception as e:
    faults.append(str(e))

final_pc = uc.reg_read(UC_ARM_REG_PC)
print(f"After 250k insns: PC=0x{final_pc:08X}, faults={faults}")
print(f"Peripheral writes observed: {len(periph_writes)}")
print(f"WDT feeds observed ({len(wdt_feeds)}): {sorted(set(c for c, v in wdt_feeds if v == 0x6E524635))}")

assert len(faults) == 0, f"CPU fault during early boot: {faults}"
valid_feeds = sorted(set(c for c, v in wdt_feeds if v == 0x6E524635))
assert valid_feeds == list(range(8)), f"Expected all 8 WDT channels fed, got {valid_feeds}"
print("UNICORN CORTEX-M4F BOOT & 8-CHANNEL WDT SMOKE TEST: PASS")
