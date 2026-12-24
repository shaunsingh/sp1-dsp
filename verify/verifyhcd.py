#!/usr/bin/env python3
# independent preflight, elf, sdp, ram-map, and btv2 wire-vector verifier
import argparse
import hashlib
import os
import re
import struct
import subprocess
import sys
import tempfile

OP_WRITE_RAM = 0xFC4C
OP_LAUNCH_RAM = 0xFC4E
FORBIDDEN_OPCODES = {0xFC2E, 0xFCCC, 0xFFCE}

PATCH_RAM_LO, PATCH_RAM_HI = 0x000D0000, 0x000DFFFF
SRAM_LO, SRAM_HI = 0x00200000, 0x00246FFF
ALLOWED_LAUNCH = {0xFFFFFFFF, 0x002404F0}
MAX_WRITE_DATA = 249
MAX_PATCHES = 125

BTV2_VERSION = 2
BTV2_HDR_LEN = 14
BTV2_MAX_PAYLOAD = 1536
BTV2_CODEC_SBC = 1
BTV2_CODEC_AAC_LATM = 2
BTV2_RATE_44100 = 1
BTV2_RATE_48000 = 2
BTV2_FLAG_START = 0x01
BTV2_FLAG_END = 0x02
BTV2_FLAG_DISCONTINUITY = 0x04

REQUIRED_ELF_SYMS = [
    "wiced_audio_start",
    "wiced_audio_stop",
    "wiced_audio_buffer_initialize",
    "wiced_update_cpu_clock",
    "wiced_bt_avdt_get_all_cap_req",
    "wiced_bt_avdt_get_cap_req",
    "wiced_bt_avdt_delay_report",
    "BTM_SwitchRole",
    "wiced_bt_gatt_send_write",
    "wiced_bt_a2d_pars_sbc_info",
    "wiced_bt_a2d_pars_m24info",
    "wiced_transport_free_buffer",
    "wiced_bt_free_buffer",
]

FORBIDDEN_ELF_SYMS = {
    "malloc", "calloc", "realloc", "free",
    "printf", "fprintf", "sprintf", "snprintf",
    "fopen", "fwrite", "fread", "puts", "putchar",
    "install_patch_spiffy", "wiced_audio_sink_init",
}


def crc16_ccitt_false(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def btv2_encode_frame(codec: int, rate_id: int, flags: int, seq16: int,
                      ts32: int, payload: bytes) -> bytes:
    assert 0 <= len(payload) <= BTV2_MAX_PAYLOAD
    hdr = struct.pack("<BBBBHIHH", BTV2_VERSION, codec, rate_id, flags,
                      seq16 & 0xFFFF, ts32 & 0xFFFFFFFF, len(payload), 0)
    crc = crc16_ccitt_false(hdr + payload)
    hdr = struct.pack("<BBBBHIHH", BTV2_VERSION, codec, rate_id, flags,
                      seq16 & 0xFFFF, ts32 & 0xFFFFFFFF, len(payload), crc)
    return hdr + payload


def validate_hcd_bytes(raw: bytes) -> dict:
    if not raw:
        raise ValueError("empty hcd")
    pos = 0
    writes = 0
    launches = 0
    launch_addr = None
    patch_bytes = 0
    sram_bytes = 0
    patch_min, patch_max = None, None
    sram_min, sram_max = None, None
    max_data_len = 0
    n = len(raw)

    while pos < n:
        if pos + 3 > n:
            raise ValueError(f"truncated record header at offset {pos}")
        opcode, plen = struct.unpack_from("<HB", raw, pos)
        pos += 3
        if pos + plen > n:
            raise ValueError(f"truncated record payload at offset {pos - 3}: need {plen}")
        param = raw[pos:pos + plen]
        pos += plen

        if opcode in FORBIDDEN_OPCODES:
            raise ValueError(f"forbidden flash opcode 0x{opcode:04X} at offset {pos - plen - 3}")

        if opcode == OP_WRITE_RAM:
            if launches > 0:
                raise ValueError("WRITE_RAM appears after LAUNCH_RAM")
            if plen < 4:
                raise ValueError(f"WRITE_RAM too short: {plen}")
            addr = struct.unpack_from("<I", param, 0)[0]
            data_len = plen - 4
            if data_len == 0:
                raise ValueError("zero-length WRITE_RAM")
            if data_len > MAX_WRITE_DATA:
                raise ValueError(f"WRITE_RAM data_len {data_len} > {MAX_WRITE_DATA}")
            end = addr + data_len - 1
            if end > 0xFFFFFFFF:
                raise ValueError(f"address overflow at 0x{addr:08X} len {data_len}")
            if (addr >> 24) == 0xFF or (end >> 24) == 0xFF:
                raise ValueError(f"forbidden 0xFFxxxxxx write at 0x{addr:08X}")

            in_patch = (PATCH_RAM_LO <= addr and end <= PATCH_RAM_HI)
            in_sram = (SRAM_LO <= addr and end <= SRAM_HI)
            if not (in_patch or in_sram):
                raise ValueError(f"WRITE_RAM out of range: 0x{addr:08X}..0x{end:08X}")

            if in_patch:
                patch_bytes += data_len
                patch_min = addr if patch_min is None else min(patch_min, addr)
                patch_max = end if patch_max is None else max(patch_max, end)
            else:
                sram_bytes += data_len
                sram_min = addr if sram_min is None else min(sram_min, addr)
                sram_max = end if sram_max is None else max(sram_max, end)

            if data_len > max_data_len:
                max_data_len = data_len
            writes += 1

        elif opcode == OP_LAUNCH_RAM:
            if launches > 0:
                raise ValueError("duplicate LAUNCH_RAM record")
            if plen != 4:
                raise ValueError(f"bad LAUNCH_RAM param len: {plen}")
            launch_addr = struct.unpack_from("<I", param, 0)[0]
            if launch_addr not in ALLOWED_LAUNCH:
                raise ValueError(f"unexpected launch vector 0x{launch_addr:08X}")
            if pos != n:
                raise ValueError("data follows LAUNCH_RAM")
            launches += 1

        else:
            raise ValueError(f"unexpected opcode 0x{opcode:04X}")

    if writes == 0:
        raise ValueError("no WRITE_RAM record")
    if launches != 1:
        raise ValueError(f"expected exactly 1 LAUNCH_RAM, got {launches}")

    return {
        "size_bytes": n,
        "sha256": hashlib.sha256(raw).hexdigest(),
        "write_records": writes,
        "launch_records": launches,
        "launch_addr": launch_addr,
        "max_write_data": max_data_len,
        "patch_bytes": patch_bytes,
        "patch_range": (patch_min, patch_max),
        "sram_bytes": sram_bytes,
        "sram_range": (sram_min, sram_max),
        "uart_1m_time_s": (n * 10.0) / 1_000_000.0,
    }


def make_write_rec(addr: int, data: bytes) -> bytes:
    return struct.pack("<HB I", OP_WRITE_RAM, 4 + len(data), addr) + data


def make_launch_rec(addr: int) -> bytes:
    return struct.pack("<HBI", OP_LAUNCH_RAM, 4, addr)


def run_negative_hcd_tests() -> None:
    good = make_write_rec(0x00217A38, b"\x00" * 16) + make_launch_rec(0x002404F0)
    validate_hcd_bytes(good)

    cases = [
        ("empty", b""),
        ("flash 0xFF000000", make_write_rec(0xFF000000, b"\x01") + make_launch_rec(0x002404F0)),
        ("opcode 0xFC2E", struct.pack("<HBI", 0xFC2E, 4, 0) + make_launch_rec(0x002404F0)),
        ("opcode 0xFCCC", struct.pack("<HBI", 0xFCCC, 4, 0) + make_launch_rec(0x002404F0)),
        ("opcode 0xFFCE", struct.pack("<HBI", 0xFFCE, 4, 0) + make_launch_rec(0x002404F0)),
        ("ram out of range", make_write_rec(0x00247000, b"\x01") + make_launch_rec(0x002404F0)),
        ("patch gap", make_write_rec(0x000E0000, b"\x01") + make_launch_rec(0x002404F0)),
        ("addr overflow", make_write_rec(0xFFFFFFFE, b"\x01\x02\x03\x04") + make_launch_rec(0x002404F0)),
        ("oversized write 250B", make_write_rec(0x00217A38, b"\x00" * 250) + make_launch_rec(0x002404F0)),
        ("launch only", make_launch_rec(0x002404F0)),
        ("missing launch", make_write_rec(0x00217A38, b"\x00" * 8)),
        ("duplicate launch", good + make_launch_rec(0x002404F0)),
        ("bad launch vector", make_write_rec(0x00217A38, b"\x00" * 8) + make_launch_rec(0x00123456)),
        ("truncated record", good[:-2]),
        ("write after launch", make_launch_rec(0x002404F0) + make_write_rec(0x00217A38, b"\x01")),
    ]
    for name, blob in cases:
        try:
            validate_hcd_bytes(blob)
        except ValueError:
            continue
        raise AssertionError(f"preflight failed to reject bad case: {name}")
    print(f"preflight negative tests: {len(cases)}/{len(cases)} rejected as expected")


def verify_sdp_bytes(blob: bytes) -> list:
    if len(blob) < 2 or blob[0] != 0x35:
        raise ValueError("sdp outer element is not SEQ_1 (0x35)")
    outer_len = blob[1]
    if 2 + outer_len != len(blob):
        raise ValueError(f"sdp outer len mismatch: declared {outer_len}, actual {len(blob) - 2}")
    pos = 2
    rec_lens = []
    while pos < len(blob):
        if blob[pos] != 0x35:
            raise ValueError(f"sdp record at {pos} is not SEQ_1")
        rlen = blob[pos + 1]
        pos += 2 + rlen
        rec_lens.append(rlen)
    if pos != len(blob):
        raise ValueError("sdp records do not sum to outer length")
    return rec_lens


def extract_sdp_from_elf(elf_path: str, nm_bin: str) -> bytes:
    out = subprocess.check_output([nm_bin, "-S", elf_path], text=True)
    addr = size = None
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[3] == "sp1_mid_sdp_db":
            addr = int(parts[0], 16)
            size = int(parts[1], 16)
            break
    if addr is None:
        raise ValueError("sp1_mid_sdp_db symbol not found")
    objdump_bin = nm_bin[:-2] + "objdump"
    dump = subprocess.check_output([
        objdump_bin, "-s",
        f"--start-address=0x{addr:x}",
        f"--stop-address=0x{addr + size:x}",
        elf_path,
    ], text=True)
    data = bytearray()
    for line in dump.splitlines():
        m = re.match(r"^\s*[0-9a-f]+\s+((?:[0-9a-f]{2,8}\s+)+)", line)
        if m:
            hex_part = m.group(1).strip()
            for tok in hex_part.split():
                if len(tok) in (2, 4, 6, 8) and all(c in "0123456789abcdef" for c in tok):
                    data.extend(bytes.fromhex(tok))
    if len(data) != size:
        raise ValueError(f"extracted sdp size {len(data)} != symbol size {size}")
    return bytes(data)


def verify_elf(elf_path: str, installer_path: str, nm_bin: str) -> dict:
    undef = subprocess.check_output([nm_bin, "-u", elf_path], text=True).strip()
    if undef:
        raise ValueError(f"undefined symbols present:\n{undef}")

    all_syms = subprocess.check_output([nm_bin, elf_path], text=True)
    defined = set()
    for line in all_syms.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            defined.add(parts[2])

    forbid_hit = sorted(defined & FORBIDDEN_ELF_SYMS)
    if forbid_hit:
        raise ValueError(f"forbidden symbols linked: {forbid_hit}")

    missing_req = [s for s in REQUIRED_ELF_SYMS if s not in defined]
    if missing_req:
        raise ValueError(f"missing required sdk symbols: {missing_req}")

    if os.path.exists(installer_path):
        src = open(installer_path, "r").read()
        m = re.search(r"PATCH_ENTRIES_WITH_LIBRARIES\s*\((\d+)\s*\+\s*CY_PATCH_ENTRIES_BASE\)", src)
        if not m:
            raise ValueError("PATCH_ENTRIES_WITH_LIBRARIES not found in installer")
        added = int(m.group(1))
        total_patches = 120 + added
    else:
        raise ValueError(f"missing installer file: {installer_path}")

    if total_patches > MAX_PATCHES:
        raise ValueError(f"patch count {total_patches} > {MAX_PATCHES}")

    sdp_bytes = extract_sdp_from_elf(elf_path, nm_bin)
    rec_lens = verify_sdp_bytes(sdp_bytes)
    if rec_lens != [56, 56, 56, 59] or len(sdp_bytes) != 237:
        raise ValueError(f"unexpected sdp layout: total={len(sdp_bytes)} recs={rec_lens}")

    return {
        "patches_used": total_patches,
        "patches_total": 128,
        "sdp_total_bytes": len(sdp_bytes),
        "sdp_inner_bytes": len(sdp_bytes) - 2,
        "sdp_record_lens": rec_lens,
        "undef_count": 0,
        "forbidden_count": 0,
    }


def verify_ram_map(report_path: str) -> dict:
    txt = open(report_path, "r").read()
    m_free = re.search(r"ram \(SRAM\): free 0x([0-9A-Fa-f]+) - 0x([0-9A-Fa-f]+) size \((\d+)\)", txt)
    m_used = re.search(r"ram \(SRAM\): used 0x([0-9A-Fa-f]+) - 0x([0-9A-Fa-f]+) size \((\d+)\)", txt)
    if not m_free or not m_used:
        raise ValueError("could not parse ram summary from report")
    free_before_dyn = int(m_free.group(3))
    static_used = int(m_used.group(3))
    deductions = {
        "bt_stack_pools": 17520,
        "uart_rx_pool_4x512": 2048,
        "ctl_tx_pool_8x64": 512,
        "audio_tx_pool_8x1600": 12800,
        "sdk_audio_buffers_8k_8k": 16384,
        "direct_load_overhead": 4978,
        "rtos_allowance": 20000,
    }
    dyn_total = sum(deductions.values())
    remaining = free_before_dyn - dyn_total
    if remaining < 0:
        raise ValueError(f"negative sram headroom: {remaining}")
    return {
        "static_used": static_used,
        "free_before_dyn": free_before_dyn,
        "dyn_total": dyn_total,
        "deductions": deductions,
        "remaining": remaining,
    }


def verify_crc_and_wire_vectors(proto_header: str) -> list:
    check = crc16_ccitt_false(b"123456789")
    if check != 0x29B1:
        raise AssertionError(f"crc16 check vector mismatch: 0x{check:04X}")

    vectors = [
        ("empty_sbc_48k", BTV2_CODEC_SBC, BTV2_RATE_48000, BTV2_FLAG_START, 0, 0, b""),
        ("sbc_js51_48k", BTV2_CODEC_SBC, BTV2_RATE_48000, 0, 42, 0x12345678,
         bytes([(i * 37 + 0x9C) & 0xFF for i in range(115)])),
        ("aac_latm_44k", BTV2_CODEC_AAC_LATM, BTV2_RATE_44100,
         BTV2_FLAG_START | BTV2_FLAG_END, 0xFFFF, 0xABCDEF01,
         bytes([(i * 53 + 7) & 0xFF for i in range(663)])),
        ("aac_max_1536", BTV2_CODEC_AAC_LATM, BTV2_RATE_44100,
         BTV2_FLAG_DISCONTINUITY, 1024, 0xFFFFFFFF,
         bytes([(i * 19 + 0xA5) & 0xFF for i in range(1536)])),
    ]

    results = []
    c_checks = []
    for name, codec, rate, flags, seq, ts, payload in vectors:
        frame = btv2_encode_frame(codec, rate, flags, seq, ts, payload)
        crc = struct.unpack_from("<H", frame, 12)[0]
        results.append({
            "name": name,
            "codec": codec,
            "rate_id": rate,
            "flags": flags,
            "seq16": seq,
            "ts32": ts,
            "len": len(payload),
            "crc16": crc,
            "frame_hex_hdr": frame[:14].hex(),
        })
        c_checks.append((name, frame))

    if proto_header and os.path.exists(proto_header):
        with tempfile.TemporaryDirectory() as td:
            c_src = os.path.join(td, "btv2test.c")
            c_bin = os.path.join(td, "btv2test")
            lines = [
                "#include <stdio.h>",
                "#include <string.h>",
                '#include "btv2.h"',
                "int main(void) {",
                '    const uint8_t chk[] = "123456789";',
                "    if (btv2_crc16_update(BTV2_CRC16_INIT, chk, 9) != 0x29B1U) return 1;",
                "    uint8_t enc[BTV2_MAX_FRAME_LEN];",
                "    btv2_hdr_t out;",
            ]
            for idx, (name, frame) in enumerate(c_checks):
                arr = ",".join(f"0x{b:02X}" for b in frame)
                plen = len(frame) - 14
                lines.append(f"    static const uint8_t v{idx}[] = {{{arr}}};")
                lines.append(f"    if (btv2_decode_hdr(v{idx}, sizeof(v{idx}), &out) != 0) return {10 + idx};")
                lines.append(f"    btv2_encode_hdr(enc, &out, v{idx} + 14);")
                lines.append(f"    if (memcmp(enc, v{idx}, 14) != 0) return {20 + idx};")
                if plen > 0:
                    lines.append("    memcpy(enc, v0, 14);")
            # negative header decode checks
            lines.extend([
                "    uint8_t bad[15];",
                "    memcpy(bad, v1, 15);",
                "    bad[0] = 1; if (btv2_decode_hdr(bad, sizeof(bad), &out) == 0) return 40;",
                "    memcpy(bad, v1, 15);",
                "    bad[1] = 3; if (btv2_decode_hdr(bad, sizeof(bad), &out) == 0) return 41;",
                "    memcpy(bad, v1, 15);",
                "    bad[2] = 0; if (btv2_decode_hdr(bad, sizeof(bad), &out) == 0) return 42;",
                "    memcpy(bad, v1, 15);",
                "    bad[12] ^= 0x01; if (btv2_decode_hdr(bad, sizeof(bad), &out) == 0) return 43;",
                "    memcpy(bad, v1, 15);",
                "    if (btv2_decode_hdr(bad, 13, &out) == 0) return 44;",
                '    puts("c11 btv2 vector check: PASS");',
                "    return 0;",
                "}",
            ])
            open(c_src, "w").write("\n".join(lines) + "\n")
            subprocess.check_call([
                "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                f"-I{os.path.dirname(os.path.abspath(proto_header))}",
                c_src, "-o", c_bin,
            ])
            out = subprocess.check_output([c_bin], text=True).strip()
            print(out)

    return results


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hcd")
    ap.add_argument("--elf")
    ap.add_argument("--installer")
    ap.add_argument("--report")
    ap.add_argument("--proto")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if not args.hcd and not args.selftest:
        ap.error("--hcd is required without --selftest")
    if args.selftest:
        run_negative_hcd_tests()
    if not args.hcd:
        return 0

    hcd_raw = open(args.hcd, "rb").read()
    h = validate_hcd_bytes(hcd_raw)
    print(f"hcd: PASS size={h['size_bytes']} B sha256={h['sha256']}")
    print(f"  records: write={h['write_records']} launch={h['launch_records']} "
          f"max_data={h['max_write_data']} B launch_addr=0x{h['launch_addr']:08X}")
    if h["patch_range"][0] is not None:
        print(f"  patch_ram: 0x{h['patch_range'][0]:08X}..0x{h['patch_range'][1]:08X} ({h['patch_bytes']} B)")
    if h["sram_range"][0] is not None:
        print(f"  sram:      0x{h['sram_range'][0]:08X}..0x{h['sram_range'][1]:08X} ({h['sram_bytes']} B)")
    print(f"  uart_1m_8n1_time: {h['uart_1m_time_s']:.3f} s")

    if args.elf and args.installer:
        e = verify_elf(args.elf, args.installer, args.nm)
        print(f"elf: PASS undef={e['undef_count']} forbidden={e['forbidden_count']} "
              f"patches={e['patches_used']}/{e['patches_total']}")
        print(f"  sdp: total={e['sdp_total_bytes']} B inner={e['sdp_inner_bytes']} B recs={e['sdp_record_lens']}")

    if args.report:
        r = verify_ram_map(args.report)
        print(f"ram: PASS static={r['static_used']} B free_before_dyn={r['free_before_dyn']} B "
              f"dyn={r['dyn_total']} B remaining={r['remaining']} B")

    vecs = verify_crc_and_wire_vectors(args.proto)
    print("crc16-ccitt-false check ('123456789'): 0x29B1 PASS")
    for v in vecs:
        print(f"  vec {v['name']}: codec={v['codec']} rate={v['rate_id']} flags=0x{v['flags']:02X} "
              f"seq={v['seq16']} ts=0x{v['ts32']:08X} len={v['len']} crc16=0x{v['crc16']:04X} hdr={v['frame_hex_hdr']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
