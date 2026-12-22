#!/usr/bin/env python3
import pathlib, re, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SKIP_DIRS = {'.git', 'build', '__pycache__', 'target', 'dist', '.hypothesis'}
SKIP_EXT = {'.bin', '.elf', '.hex', '.png', '.pyc', '.o', '.a'}
ALLOW_NAMES = {
    'CMakeLists.txt', 'Cargo.toml', 'Cargo.lock', 'flake.nix', 'flake.lock',
    'prj.conf', 'Kconfig', 'board.yml', 'board.cmake', 'sp1_defconfig',
    'sp1_nrf52840.dts', 'sp1_nrf52840_defconfig', '.gitignore', '.gitattributes',
    'Kconfig.defconfig', 'Kconfig.sp1', 'README.md', 'LICENSE',
}
TEXT_EXT = {
    '.c', '.h', '.py', '.mjs', '.sh', '.rs', '.lua', '.fnl',
    '.md', '.txt', '.yml', '.yaml', '.toml', '.nix', '.conf',
    '.patch', '.overlay', '.dts', '.dtsi', '.cmake',
}
OWN_SRC_PREFIXES = ('dsp/', 'data/', 'proto/', 'fw/src/', 'fw/drivers/', 'cli/src/', 'verify/')
HOST_RE = re.compile(r'shauryas-air|shauryasingh|astraoptane|/volumes/cm1|/users/', re.I)
SHIM_LINE_RE = re.compile(r'^\s*#\s*(ifndef|define|include|endif)\b')
INCLUDE_RE = re.compile(r'^\s*#\s*include\s+([<"][^>"]+[>"])')

errs = []

for p in sorted(ROOT.rglob('*')):
    rel = p.relative_to(ROOT)
    rel_s = rel.as_posix()
    if any(part in SKIP_DIRS for part in rel.parts) or not p.is_file():
        continue
    if p.suffix in SKIP_EXT:
        continue
    if p.name not in ALLOW_NAMES and '_' in p.name:
        errs.append(f'underscore in filename: {rel}')
    if p.name == 'audit.py':
        continue
    if p.suffix in TEXT_EXT or p.name in {'CMakeLists.txt', 'Kconfig'}:
        txt = p.read_text(errors='ignore')
        m = HOST_RE.search(txt)
        if m:
            errs.append(f'local machine/user string ({m.group(0)}) in: {rel}')
        if p.suffix in {'.c', '.h', '.py', '.mjs', '.sh', '.rs', '.fnl', '.lua'}:
            if '__cplusplus' in txt:
                errs.append(f'__cplusplus guard in: {rel}')
            if re.search(r'\bTASK-\d+\b', txt):
                errs.append(f'TASK-XX ref in: {rel}')
            if rel_s.startswith(OWN_SRC_PREFIXES):
                if re.search(r'spdx-license-identifier', txt, re.I):
                    errs.append(f'per-file spdx header in: {rel}')
            elif 'SPDX-License-Identifier' in txt and rel_s != 'cli/lua/fennel.lua':
                errs.append(f'per-file license header in: {rel}')
        if p.suffix in {'.c', '.h'}:
            seen_inc = set()
            for lineno, line in enumerate(txt.splitlines(), 1):
                im = INCLUDE_RE.match(line)
                if im:
                    hdr = im.group(1)
                    if hdr in seen_inc:
                        errs.append(f'duplicate #include {hdr} at {rel}:{lineno}')
                    seen_inc.add(hdr)
        if p.suffix == '.h':
            non_blank = [ln for ln in txt.splitlines() if ln.strip()]
            if 0 < len(non_blank) <= 8 and all(SHIM_LINE_RE.match(ln) for ln in non_blank):
                errs.append(f'forwarding shim header: {rel}')

if errs:
    print(f'STYLE AUDIT FAILED ({len(errs)} issues):')
    for e in errs:
        print(' ', e)
    sys.exit(1)

print('STYLE AUDIT PASS: 0 hostnames, 0 underscore filenames, 0 __cplusplus, 0 TASK-XX, 0 SPDX headers, 0 dup includes, 0 shims')
