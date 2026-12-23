#!/usr/bin/env python3
"""Unicorn Cortex-M4F boot & anti-brick safety smoke test for SP-1 zephyr.elf."""
import struct
import sys
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_READ
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC

FLASH_SIZE = 0x00100000  # 1 MB
SRAM_BASE  = 0x20000000
SRAM_SIZE  = 0x00040000  # 256 KB
PERIPH_BASE = 0x40000000
PERIPH_SIZE = 0x00100000
WDT_RR0    = 0x40010600
WDT_RREN   = 0x40010508
WDT_RUNSTATUS = 0x40010400

uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
uc.mem_map(0, FLASH_SIZE)
uc.mem_map(SRAM_BASE, SRAM_SIZE)
uc.mem_map(0x00800000, SRAM_SIZE)
uc.mem_map(0x10000000, 0x00010000)  # FICR / UICR
uc.mem_map(PERIPH_BASE, PERIPH_SIZE)
uc.mem_map(0x50000000, 0x00010000)  # GPIO P0 / P1
uc.mem_map(0xE0000000, 0x00100000)  # ppb

# stock bootloader starts all eight watchdog channels
uc.mem_write(WDT_RUNSTATUS, struct.pack("<I", 1))
uc.mem_write(WDT_RREN, struct.pack("<I", 0xFF))

uc.mem_write(0, b"\xFF" * FLASH_SIZE)
with open(sys.argv[1], "rb") as f:
    for seg in ELFFile(f).iter_segments():
        if seg["p_type"] != "PT_LOAD":
            continue
        paddr = seg["p_paddr"]
        data = seg.data()
        if not data:
            continue
        assert paddr >= 0x20000, f"Segment below 0x20000: 0x{paddr:08X}"
        if paddr < FLASH_SIZE:
            assert paddr + len(data) <= 0xDD000, f"Segment overlaps NVS 0xDD000: 0x{paddr + len(data):08X}"
        uc.mem_write(paddr, data)

uc.mem_write(0xE000ED08, struct.pack("<I", 0x20000))

sp, reset_pc = struct.unpack("<II", uc.mem_read(0x20000, 8))
print(f"Vector Table @ 0x00020000: SP=0x{sp:08X} Reset=0x{reset_pc:08X}")
assert SRAM_BASE <= sp <= SRAM_BASE + SRAM_SIZE, "Invalid initial SP"
assert (reset_pc & 1) == 1, "Reset vector missing Thumb bit"
assert 0x20000 <= (reset_pc & ~1) < 0xDD000, "Reset vector outside slot0"

faults = []

def on_mem_read(uc_inst, access, address, size, value, user_data):
    # unblock clock ready loops
    if address in (0x40000100, 0x40000104, 0x4000040C, 0x4000041C):
        uc_inst.mem_write(address, struct.pack("<I", 1))

uc.hook_add(UC_HOOK_MEM_READ, on_mem_read)

uc.reg_write(UC_ARM_REG_SP, sp)
uc.reg_write(UC_ARM_REG_PC, reset_pc)

# cover ramfunc copy, bss zeroing and pre-kernel watchdog feed
# read WDT_RR0..RR7 directly (avoiding Unicorn 2.1.4 IT+strmi.w write-hook bug)
try:
    uc.emu_start(reset_pc, 0x20000 + 0x40000, timeout=5_000_000, count=1_000_000)
except Exception as e:
    faults.append(str(e))

final_pc = uc.reg_read(UC_ARM_REG_PC)
rr = struct.unpack("<8I", uc.mem_read(WDT_RR0, 32))
wdt_feeds = [c for c, v in enumerate(rr) if v == 0x6E524635]
print(f"After 1M insns: PC=0x{final_pc:08X}, SP=0x{uc.reg_read(UC_ARM_REG_SP):08X}, faults={faults}")
print(f"WDT RR[0..7] reloaded: {wdt_feeds}")

assert not faults, f"CPU fault during early boot: {faults}"
assert wdt_feeds == list(range(8)), f"Expected all 8 WDT channels fed, got {wdt_feeds}"
print("UNICORN CORTEX-M4F BOOT & 8-CHANNEL WDT SMOKE TEST: PASS")
