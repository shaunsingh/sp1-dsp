"""Render a decoded WAVEFORMATEXTENSIBLE bed to stereo IEEE float WAV."""
import argparse
import ctypes as ct
import os
from pathlib import Path
import struct
import subprocess
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PCM = bytes.fromhex('01000000 0000 1000 8000 00aa00389b71')
LAYOUTS = {(6, 0x60f): '5.1', (8, 0x63f): '7.1', (8, 0x560f): '5.1.2'}
MODES = ('downmix', 'near', 'mid', 'far')


def parse(src):
    size = os.fstat(src.fileno()).st_size
    if size < 12:
        raise ValueError('truncated RIFF header')
    riff, length, wave = struct.unpack('<4sI4s', src.read(12))
    if (riff, length + 8, wave) != (b'RIFF', size, b'WAVE'):
        raise ValueError('expected one complete RIFF WAVE')
    fmt = data = None
    while src.tell() < size:
        if size - src.tell() < 8:
            raise ValueError('truncated chunk header')
        tag, n = struct.unpack('<4sI', src.read(8))
        end = src.tell() + n + (n & 1)
        if end > size:
            raise ValueError('truncated chunk')
        if tag == b'fmt ':
            if fmt or n != 40:
                raise ValueError('expected one extensible format')
            fmt = struct.unpack('<HHIIHHHHI16s', src.read(40))
        elif tag == b'data':
            if data or not n:
                raise ValueError('expected one nonempty data chunk')
            data = src.tell(), n
        src.seek(end)
    if not fmt or not data:
        raise ValueError('missing format or audio')
    code, channels, rate, speed, stride, bits, extra, valid, mask, guid = fmt
    if (code, rate, bits, extra, valid, guid) != (0xfffe, 48000, 24, 22, 24, PCM):
        raise ValueError('need extensible PCM 48 kHz, 24 valid bits in 3 bytes')
    if (channels, mask) not in LAYOUTS or stride != channels * 3 or speed != rate * stride:
        raise ValueError(f'invalid or unsupported layout: {channels} channels, mask={mask:#x}')
    if data[1] % stride:
        raise ValueError('partial frame')
    src.seek(data[0])
    return channels, mask, data[1] // stride


def build(tmp):
    path = Path(tmp) / 'bed.so'
    subprocess.run([os.environ.get('CC', 'clang'), '-std=c11', '-O2', '-ffp-contract=off', '-fPIC', '-shared', 'dsp/bed.c', 'dsp/atmos.c',
                    '-lm', '-o', path], cwd=ROOT, check=True)
    lib = ct.CDLL(str(path))
    lib.sp1_bed_size.restype = ct.c_size_t
    lib.sp1_bed_init.argtypes = [ct.c_void_p, ct.c_uint, ct.c_uint32, ct.c_uint, ct.c_uint, ct.c_int]
    lib.sp1_bed_init.restype = ct.c_bool
    lib.sp1_bed_process.argtypes = [ct.c_void_p, ct.c_char_p, ct.c_size_t, ct.c_void_p, ct.c_size_t]
    lib.sp1_bed_process.restype = ct.c_size_t
    return lib


def render(lib, src, dst, mode):
    channels, mask, frames = parse(src)
    state = ct.create_string_buffer(lib.sp1_bed_size())
    if not lib.sp1_bed_init(state, channels, mask, 48000, 24, MODES.index(mode)):
        raise ValueError('renderer rejected format')
    if frames * 8 + 48 > 0xffffffff:
        raise ValueError('output exceeds RIFF limit')
    print(f'input=discrete-pcm channels={channels} mask={mask:#06x} layout={LAYOUTS[channels, mask]} '
          f'path={"downmix" if mode == "downmix" else "binaural"} mode={mode} objects=no')
    dst.write(struct.pack('<4sI4s4sIHHIIHH4sII4sI', b'RIFF', frames * 8 + 48, b'WAVE',
                          b'fmt ', 16, 3, 2, 48000, 384000, 8, 32, b'fact', 4, frames,
                          b'data', frames * 8))
    peak = 0.0
    while frames:
        count = min(frames, 4096)
        raw = src.read(count * channels * 3)
        out = np.empty((count, 2), dtype=np.float32)
        if lib.sp1_bed_process(state, raw, len(raw), out.ctypes.data, count) != count:
            raise ValueError('incomplete input or invalid packet')
        if not np.isfinite(out).all():
            raise ValueError('nonfinite render')
        peak = max(peak, float(np.max(np.abs(out))))
        dst.write(out.astype('<f4', copy=False).tobytes())
        frames -= count
    trim = min(0., -20 * np.log10(peak)) if peak else 0.
    print(f'float stereo peak={peak:.6g} FS, no limiter, sample-peak trim to fit FS={trim:.3f} dB')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', default='mid', choices=MODES)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR')) as work:
        library = build(work)
        with args.input.open('rb') as source, args.output.open('xb') as dest:
            try:
                render(library, source, dest, args.mode)
            except BaseException:
                args.output.unlink()
                raise
