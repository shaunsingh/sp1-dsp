#!/usr/bin/env python3
import pathlib, re, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SKIP_DIRS = {'.git', '.build', 'build', '__pycache__', 'target', '.hypothesis'}
SKIP_EXT = {'.bin', '.hex', '.png', '.pyc', '.o', '.a'}
ALLOW_NAMES = {
    'CMakeLists.txt', 'Cargo.toml', 'Cargo.lock', 'flake.nix', 'flake.lock',
    'prj.conf', 'Kconfig', 'board.yml', 'board.cmake', 'sp1_defconfig',
    'sp1_nrf52840.dts', 'sp1_nrf52840_defconfig', '.gitignore', '.gitattributes',
    'Kconfig.defconfig', 'Kconfig.sp1', 'README.md', 'LICENSE',
}
CODE_EXT = {'.c', '.h', '.S', '.py', '.mjs', '.sh', '.rs', '.lua', '.fnl', '.def', '.inc', '.ld'}
TEXT_EXT = CODE_EXT | {
    '.md', '.txt', '.yml', '.yaml', '.toml', '.nix', '.conf',
    '.patch', '.overlay', '.dts', '.dtsi', '.cmake',
}
# no repeated header inclusions expected in own sources
REPEAT_INCLUDE = ()
OWN_SRC_PREFIXES = ('dsp/', 'proto/', 'cybt/', 'fw/src/', 'fw/drivers/', 'cli/src/', 'verify/')
# upstream code and license texts keep their own names, notices and style, machine strings are still checked
VENDOR_PREFIXES = ('third_party/', 'LICENSES/')
# keep literal machine identifiers out of source
HOST_RE = re.compile(
    r'\x73\x68\x61\x75\x72\x79\x61\x73(\x2d\x61\x69\x72|\x69\x6e\x67\x68)|'
    r'\x61\x73\x74\x72\x61\x6f\x70\x74\x61\x6e\x65|/(users|home|volumes)/[a-z]', re.I)
MAC_SEP_RE = re.compile(r'\b(?:[0-9A-Fa-f]{2}([:-])){5}[0-9A-Fa-f]{2}\b')
MAC_TAG_RE = re.compile(r'\b(?:addr|bda|peer|mac)=([0-9A-Fa-f]{12})\b', re.I)
ALLOW_MACS = {'000000000000', 'ffffffffffff', '010203040506', 'aabbccddeeff'}


def find_mac(text):
    for m in MAC_SEP_RE.finditer(text):
        raw = re.sub(r'[:-]', '', m.group(0)).lower()
        if raw not in ALLOW_MACS:
            return m.group(0)
    for m in MAC_TAG_RE.finditer(text):
        raw = m.group(1).lower()
        if raw not in ALLOW_MACS:
            return m.group(0)
    return None
CXX_GUARD = '__' + 'cplusplus'
TASK_RE = re.compile(r'\b(task-?\d+|od-\d+)\b', re.I)
DATASHEET_RE = re.compile(r'\b(slau|slas|sbas)\d{3}', re.I)
TRAIL_PERIOD_RE = re.compile(r'//.*[A-Za-z0-9)]\.\s*$')
SHIM_LINE_RE = re.compile(r'^\s*#\s*(ifndef|define|include|endif)\b')
INCLUDE_RE = re.compile(r'^\s*#\s*include\s+([<"][^>"]+[>"])')
PRINTABLE_RE = re.compile(rb'[ -~]{6,}')

errs = []

for p in sorted(ROOT.rglob('*')):
    rel = p.relative_to(ROOT)
    rel_s = rel.as_posix()
    if rel.parts[0] in {'reports', 'deliverables'} or SKIP_DIRS.intersection(rel.parts) or not p.is_file():
        continue
    if rel.parts[0] == 'dist' and p.suffix == '.elf':
        for m in PRINTABLE_RE.finditer(p.read_bytes()):
            s = m.group().decode('ascii')
            if hm := HOST_RE.search(s):
                errs.append(f'host/path string ({hm.group(0)}) in ELF {rel}: {s[:80]}')
                break
            if mm := find_mac(s):
                errs.append(f'mac address ({mm}) in ELF {rel}')
                break
        continue
    if rel.parts[0] == 'dist' or p.suffix in SKIP_EXT:
        continue
    if p.suffix == '.hcd':
        errs.append(f'vendor firmware image in tree: {rel}')
        continue
    if rel_s.startswith(VENDOR_PREFIXES):
        if m := HOST_RE.search(p.read_text(errors='ignore')):
            errs.append(f'local machine/user string ({m.group(0)}) in: {rel}')
        continue
    if any('_' in part and part not in ALLOW_NAMES for part in rel.parts):
        errs.append(f'underscore in path: {rel}')
    if p.name == 'audit.py' or (p.suffix not in TEXT_EXT and p.name not in {'CMakeLists.txt', 'Kconfig'}):
        continue
    txt = p.read_text(errors='ignore')
    if m := HOST_RE.search(txt):
        errs.append(f'local machine/user string ({m.group(0)}) in: {rel}')
    if mm := find_mac(txt):
        errs.append(f'mac address ({mm}) in: {rel}')
    if p.suffix in CODE_EXT:
        if CXX_GUARD in txt:
            errs.append(f'{CXX_GUARD} guard in: {rel}')
        if TASK_RE.search(txt):
            errs.append(f'TASK/OD ref in: {rel}')
        if rel_s.startswith(OWN_SRC_PREFIXES):
            if dm := DATASHEET_RE.search(txt):
                errs.append(f'datasheet id ({dm.group(0)}) in: {rel}')
            if re.search(r'spdx-license-identifier', txt, re.I):
                errs.append(f'per-file spdx header in: {rel}')
        elif 'SPDX-License-Identifier' in txt and rel_s != 'cli/lua/fennel.lua':
            errs.append(f'per-file license header in: {rel}')
    if p.suffix in {'.c', '.h'} and rel_s.startswith(OWN_SRC_PREFIXES):
        seen_inc = set()
        for lineno, line in enumerate(txt.splitlines(), 1):
            if im := INCLUDE_RE.match(line):
                hdr = im.group(1)
                if hdr in seen_inc and (rel_s, hdr) != REPEAT_INCLUDE:
                    errs.append(f'duplicate #include {hdr} at {rel}:{lineno}')
                seen_inc.add(hdr)
            if TRAIL_PERIOD_RE.search(line) and 'http://' not in line and 'https://' not in line:
                errs.append(f'trailing period in comment at {rel}:{lineno}')
    if p.suffix == '.h':
        non_blank = [ln for ln in txt.splitlines() if ln.strip()]
        if 0 < len(non_blank) <= 8 and all(SHIM_LINE_RE.match(ln) for ln in non_blank):
            errs.append(f'forwarding shim header: {rel}')

if errs:
    print(f'STYLE AUDIT FAILED ({len(errs)} issues):')
    for e in errs:
        print(' ', e)
    sys.exit(1)

print(f'STYLE AUDIT PASS: 0 hostnames/paths, 0 ELF leaks, 0 underscore paths, 0 {CXX_GUARD}, 0 TASK/OD, 0 datasheet IDs, 0 trailing periods, 0 SPDX, 0 dup includes, 0 shims')
