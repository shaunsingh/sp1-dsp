#!/usr/bin/env python3
"""Parse presets from sp.fnl and emit a C test header (single source of truth)."""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
KIND_MAP = {
    'ls': 'LOW_SHELF',
    'pk': 'PEAKING',
    'hs': 'HIGH_SHELF',
    'lp': 'LOW_PASS',
    'hp': 'HIGH_PASS',
}
PRESET_RE = re.compile(r':([a-z0-9-]+)\s*\((?:sp1\.)?peq\s+(-?\d+(?:\.\d+)?)\s*\[(.*?)\]\)', re.S)
BAND_RE = re.compile(r'\((?:sp1\.)?(ls|pk|hs|lp|hp)\s+(\d+)(?:\s+(-?\d+(?:\.\d+)?))?\s+(\d+(?:\.\d+)?)\)')


def strip_comments(text):
    return re.sub(r';[^\n]*', '', text)


def parse_sp_fnl(path):
    text = strip_comments(pathlib.Path(path).read_text())
    presets = []
    for m in PRESET_RE.finditer(text):
        key, preamp, body = m.group(1), float(m.group(2)), m.group(3)
        bands = []
        pos = 0
        for bm in BAND_RE.finditer(body):
            gap = body[pos:bm.start()].strip()
            if gap:
                raise ValueError(f'unsupported expression in preset :{key}: {gap!r}')
            pos = bm.end()
            kind, freq, gain, q = bm.group(1), int(bm.group(2)), float(bm.group(3) or 0.0), float(bm.group(4))
            bands.append((KIND_MAP[kind], freq, gain, q))
        tail = body[pos:].strip()
        if tail:
            raise ValueError(f'unsupported expression in preset :{key}: {tail!r}')
        presets.append((key, preamp, bands))
    if not presets:
        raise ValueError(f'no (peq ...) presets found in {path}')
    return presets


def emit_header(presets, out_path):
    lines = [
        '#ifndef SP1_TEST_PRESETS_H',
        '#define SP1_TEST_PRESETS_H',
        '#include "dsp.h"',
        f'#define SP1_NUM_TEST_PRESETS {len(presets)}U',
        'static const sp1_peq_profile_t g_sp1_test_presets[SP1_NUM_TEST_PRESETS] = {',
    ]
    for _key, preamp, bands in presets:
        lines.append(f'    {{ .preamp_db = {preamp:.8f}f, .bands = {{')
        for kind, freq, gain, q in bands:
            lines.append(f'        {{ SP1_PEQ_{kind}, {freq}.0f, {gain:.8f}f, {q:.8f}f, true }},')
        lines.append('    } },')
    lines.append('};')
    lines.append('#endif')
    pathlib.Path(out_path).write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    src = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'sp.fnl'
    dst = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / 'tmp/testpresets.h'
    dst.parent.mkdir(parents=True, exist_ok=True)
    emit_header(parse_sp_fnl(src), dst)
