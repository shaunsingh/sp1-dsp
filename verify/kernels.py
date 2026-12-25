#!/usr/bin/env python3
"""Run the audio code of a linked zephyr.elf in Unicorn and compare it with the host C build."""
import ctypes
import os
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from elftools.elf.elffile import ELFFile
from elftools.elf.sections import SymbolTableSection
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import (
    UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC, UC_ARM_REG_FPSCR, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
    UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_S0, UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4)

ROOT = Path(__file__).resolve().parent.parent
SRAM, SRAM_SIZE, ALIAS = 0x20000000, 0x40000, 0x00800000
STOP, STACK = 0xF0000, 0x2003FF00
# past the end of the real ram, so inputs never land on firmware variables
HEAP, HEAP_SIZE = 0x20040000, 0x20000
POS, NEG = 8388607, -8388608
# enum usbd_msg_type
RESUME, SUSPEND, RESET, CONFIGURATION = 2, 3, 4, 5
# exports the inline reverb and the layout facts python needs
SHIM = """
#include <math.h>
#include <stddef.h>
#include "ahead.h"
#include "bed.h"
#include "loudness.h"
#include "peq.h"
void fdn_run(sp1_fdn_t *st, const sp1_fdn_cfg_t *c, const float *send, float *lr, uint32_t n)
{ sp1_fdn_run_frames(st, c, send, lr, n); }
size_t fdn_size(void) { return sizeof(sp1_fdn_t); }
size_t dsp_size(void) { return sizeof(sp1_dsp_pipeline_t); }
size_t fdn_m_at(void) { return offsetof(sp1_bed_t, renderer.fdn.m0); }
size_t last_at(void) { return offsetof(sp1_bed_t, renderer.last_l); }
// the pointer follows this float, wider host pointers are padded first
size_t ahead_at(void) { return offsetof(sp1_dsp_pipeline_t, preamp_set) + sizeof(float); }
size_t ahead_size(void) { return sizeof(sp1_ahead_t); }
size_t rng_at(void) { return offsetof(sp1_dsp_pipeline_t, rng_state); }
size_t loud_size(void) { return sizeof(sp1_loudness_state_t); }
static void ramp(sp1_dsp_pipeline_t *p, float from, float to)
{
    p->digital_trim_cur = from;
    p->digital_trim_target = to;
    p->digital_trim_rem = SP1_XFADE_FRAMES;
    p->digital_trim_step = (to - from) / SP1_XFADE_FRAMES;
}
// one block of the full output stage, returns the random draws it may use
int scene(int k, sp1_dsp_pipeline_t *p, sp1_loudness_state_t *loud, float in[128])
{
    sp1_peq_profile_t flat = { .global_bypass = k < 4 || k == 9 }, wet = { .preamp_db = -3.0f };
    wet.bands[0] = (sp1_peq_band_cfg_t){ SP1_PEQ_LOW_SHELF, 120.0f, 4.0f, 0.7f, true };
    sp1_dsp_init(p);
    sp1_dsp_set_peq_profile(p, &flat);
    sp1_loudness_init(loud, SP1_LOUDNESS_FULL, 80.0f);
    for (int i = 0; i < 128; i++) in[i] = k < 4 ? 1.0f : 0.0f;
    switch (k) {
    case 0: ramp(p, 0.5f, 1.5f); return 63;
    case 1: ramp(p, 1.0f, 0x1.fffff8p-1f); return 1;
    case 2: ramp(p, 0.5f, 1.0f); return 63;
    case 3: ramp(p, 0.25f, 0.5f); return 64;
    case 4: sp1_dsp_set_peq_profile(p, &wet); in[20] = NAN; return 0;
    case 5: sp1_loudness_update_immediate(loud, -20.0f, NULL); sp1_dsp_set_peq_profile(p, &wet); loud->z1_ls[0] = NAN; return 0;
    case 6: in[20] = NAN; return 0;
    case 7: sp1_loudness_update_immediate(loud, -20.0f, NULL); loud->z1_hs[1] = NAN; return 0;
    case 8: p->digital_trim_rem = 1; p->digital_trim_target = NAN; return 0;
    case 9: p->digital_trim_rem = 1; p->digital_trim_target = INFINITY; return 0;
    case 10: p->peq_preamp_lin = NAN; return 0;
    case 11: ramp(p, 0.5f, 1.0f); p->digital_trim_step = NAN; return 0;
    default: return -1;
    }
}
static sp1_ahead_t ahead;
// a hot treble boost keeps the lookahead busy, bass filters would add their own rounding differences
void hot(sp1_dsp_pipeline_t *p, sp1_loudness_state_t *loud, uint8_t *state)
{
    sp1_peq_profile_t wet = { .preamp_db = -3.0f };
    wet.bands[0] = (sp1_peq_band_cfg_t){ SP1_PEQ_PEAKING, 3000.0f, -5.0f, 1.4f, true };
    sp1_dsp_init(p);
    sp1_dsp_set_peq_profile(p, &wet);
    sp1_dsp_set_tone_db(p, 2, 9.0f);
    sp1_loudness_init(loud, SP1_LOUDNESS_OFF, 80.0f);
    sp1_ahead_init(&ahead);
    memcpy(state, &ahead, sizeof(ahead));
}
void hot_block(sp1_dsp_pipeline_t *p, sp1_loudness_state_t *loud, const float *in, int32_t *out)
{
    p->ahead = &ahead;
    sp1_dsp_process_unified(p, loud, in, out, 64);
}
"""


def host():
    with tempfile.TemporaryDirectory() as tmp:
        shim, lib = Path(tmp, 'shim.c'), Path(tmp, 'host.so')
        shim.write_text(SHIM)
        # short enums give the state structs the same layout as the firmware
        subprocess.check_call([os.environ.get('CC', 'cc'), '-std=c11', '-O2', '-ffp-contract=off', '-fshort-enums',
                               '-fPIC', '-shared', f'-I{ROOT / "dsp"}', shim,
                               *(ROOT / 'dsp' / f'{n}.c' for n in ('ahead', 'asrc', 'atmos', 'bed', 'loudness', 'peq')),
                               '-lm', '-o', lib])
        c = ctypes.CDLL(str(lib))
    for name in ('fdn_size', 'dsp_size', 'fdn_m_at', 'last_at', 'rng_at', 'ahead_at', 'ahead_size', 'loud_size', 'sp1_bed_size', 'sp1_bed_process', 'sp1_asrc_process_q31'):
        getattr(c, name).restype = ctypes.c_size_t
    c.sp1_bed_init.restype = ctypes.c_bool
    return c


class Target:
    def __init__(self, path):
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for base, size in ((0, 0x100000), (SRAM, SRAM_SIZE), (ALIAS, SRAM_SIZE), (HEAP, HEAP_SIZE)):
            self.uc.mem_map(base, size)
        self.sym = {}
        with open(path, 'rb') as f:
            elf = ELFFile(f)
            for seg in elf.iter_segments():
                if seg['p_type'] == 'PT_LOAD' and seg['p_filesz']:
                    for at in {seg['p_paddr'], seg['p_vaddr']}:
                        self.uc.mem_write(at, seg.data())
            for sec in elf.iter_sections():
                if isinstance(sec, SymbolTableSection):
                    self.sym.update({s.name: (s['st_value'], s['st_size']) for s in sec.iter_symbols() if s.name})
        at, end = self.sym['__ramfunc_start'][0], self.sym['__ramfunc_end'][0]
        self.uc.mem_write(at - SRAM + ALIAS, bytes(self.uc.mem_read(at, end - at)))
        self.uc.mem_write(self.sym['g_icode_ok'][0], b'\1')
        self.uc.reg_write(UC_ARM_REG_C1_C0_2, 0xF << 20)
        self.uc.reg_write(UC_ARM_REG_FPEXC, 1 << 30)
        # the first fpu instruction resets fpscr, run one before any mode bit is set
        self.uc.mem_write(STOP - 16, b'\xb0\xee\x40\x0a')
        self.uc.emu_start(STOP - 16 | 1, STOP - 12)
        self.heap = HEAP

    # link time optimization may append a suffix to static names
    def find(self, name):
        return next(v for k, v in self.sym.items() if k == name or k.startswith(name + '.'))

    def put(self, data):
        data = bytes(data)
        at = self.heap
        self.heap += (len(data) + 15) & ~15
        assert self.heap <= HEAP + HEAP_SIZE, 'scratch memory is full'
        self.uc.mem_write(at, data)
        return at

    def get(self, at, count, dtype):
        return np.frombuffer(bytes(self.uc.mem_read(at, count * np.dtype(dtype).itemsize)), dtype)

    def call(self, name, *args, s0=None):
        sp = (STACK - 4 * max(0, len(args) - 4)) & ~7
        self.uc.mem_write(sp, struct.pack(f'<{max(0, len(args) - 4)}I', *args[4:]))
        for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
            self.uc.reg_write(reg, value)
        if s0 is not None:
            self.uc.reg_write(UC_ARM_REG_S0, struct.unpack('<I', struct.pack('<f', s0))[0])
        self.uc.reg_write(UC_ARM_REG_FPSCR, 1 << 24)
        self.uc.reg_write(UC_ARM_REG_SP, sp)
        self.uc.reg_write(UC_ARM_REG_LR, STOP | 1)
        # the firmware runs ram code through the icode alias
        at = self.find(name)[0]
        if at >= SRAM:
            at += ALIAS - SRAM
        self.uc.emu_start(at | 1, STOP, count=5_000_000)
        assert self.uc.reg_read(UC_ARM_REG_PC) == STOP, f'{name} did not return'
        assert self.uc.reg_read(UC_ARM_REG_SP) == sp, f'{name} moved the stack'
        assert self.uc.reg_read(UC_ARM_REG_FPSCR) >> 24 & 1, f'{name} ran without flush to zero'
        return self.uc.reg_read(UC_ARM_REG_R0)


def near(name, got, want, limit):
    got, want = np.concatenate([got], axis=None), np.concatenate([want], axis=None)
    err = float(np.abs(got.astype(np.float64) - want.astype(np.float64)).max())
    print(f'  {name:<22} max error {err:.3g} (limit {limit:g})')
    assert np.isfinite(got.astype(np.float64)).all() and err <= limit, name


def p32(x):
    return x.ctypes.data_as(ctypes.c_void_p)


def emit(t, c, rng):
    x = np.array([1, -1, np.inf, -np.inf, np.nan, -np.nan, 1.5, -1.5, .25, -.25, 0, 3e38], np.float32)
    want = [POS, -POS, 0, 0, 0, 0, POS, NEG, round(.25 * POS), -round(.25 * POS), 0, POS]
    seeds, prev = t.put(struct.pack('<I', 0x5EED1234)), t.put(bytes(4))
    out = t.put(bytes(1024))
    t.call('sp1_emit_i24_stereo', t.put(x), out, len(x) // 2, 0, seeds, prev, s0=1.0)
    assert t.get(out, len(x), np.int32).tolist() == want, 'undithered output'
    print('  dry edges              exact, non-finite input is 0')

    for span, flag in ((.9, 1), (1.4, 1), (1.4, 0)):
        x = rng.uniform(-span, span, 128).astype(np.float32)
        host_out, host_seed, host_prev = np.zeros(128, np.int32), np.array([0x5EED1234], np.uint32), np.zeros(1, np.uint32)
        c.sp1_emit_i24_stereo(p32(x), p32(host_out), ctypes.c_size_t(64), ctypes.c_float(.99), flag,
                              p32(host_seed), p32(host_prev))
        t.uc.mem_write(seeds, struct.pack('<I', 0x5EED1234))
        t.uc.mem_write(prev, bytes(4))
        t.call('sp1_emit_i24_stereo', t.put(x), out, 64, flag, seeds, prev, s0=.99)
        near(f'emit {span} dither {flag}', t.get(out, 128, np.int32), host_out, 1)
        assert t.get(seeds, 1, np.uint32)[0] == host_seed[0], 'random state'


def copy(t, rng):
    src = rng.integers(0, 256, 4096, np.uint8)
    at = t.put(src)
    for size in (*range(0, 130, 2), 1024, 1536):
        for lead in (0, 2):
            for tail in (0, 2):
                dst = t.put(b'\xa5' * (size + 8))
                t.call('sp1_copy_block', dst + tail, at + lead, size)
                got = t.get(dst, size + 8, np.uint8)
                assert (got[tail:tail + size] == src[lead:lead + size]).all(), f'copy {size}'
                assert (got[:tail] == 0xa5).all() and (got[tail + size:] == 0xa5).all(), f'copy {size} overran'
                t.heap = dst
    print('  copy                   exact')


def biquad(coef, s1, s2, x):
    b0, b1, b2, a1, a2 = coef
    y = np.empty_like(x)
    for i, v in enumerate(x):
        y[i] = b0 * v + s1
        s1, s2 = b1 * v + a1 * y[i] + s2, b2 * v + a2 * y[i]
    return y, s1, s2


def linear(t, rng):
    x = rng.uniform(-1, 1, 128).astype(np.float32)
    for frames in (1, 3, 4, 63, 64):
        want, at = x.copy(), t.put(x)
        want[:2 * frames] *= np.float32(.7)
        t.call('sp1_scale_stereo_f32', at, frames, s0=.7)
        assert (t.get(at, 128, np.float32) == want).all(), f'scale {frames}'
    y = np.r_[x[:120] * 8, np.float32([8, -8, 9, -9, 7.9999995, 0, 1e30, -1e30])].astype(np.float32)
    want, at = np.clip(np.trunc(y.astype(np.float64) * 2**28), -2**31, 2**31 - 1).astype(np.int32), t.put(bytes(512))
    t.call('sp1_cvt_f32_q28', at, t.put(y), 128)
    assert (t.get(at, 128, np.int32) == want).all(), 'q28 conversion'
    print('  scale, q28 conversion  exact')

    for name, bands in (('gen', [[1.1, -1.7, .75, 1.72, -.76], [.9, .2, .1, .4, -.3], [1, .5, .2, .1, .1]]),
                        ('peak', [[.12, 1.8, -.85], [-.2, 1.2, -.5], [.05, .3, -.4]])):
        for n in (1, 2, 3):
            coef = np.float32(bands[:n])
            cp, sp, op = t.put(coef), t.put(bytes(16 * n)), t.put(bytes(512))
            # a peak section stores b0 - 1 and shares its poles with b1 and b2
            full = [r if len(r) == 5 else (1 + r[0], -r[1], -r[2] - r[0], r[1], r[2]) for r in coef.astype(float)]
            state, seen, expect = np.zeros((n, 2, 2)), [], []
            for _ in range(8):
                x = rng.uniform(-.5, .5, 128).astype(np.float32)
                want = x.reshape(-1, 2).T.astype(float)
                for i in range(n):
                    for ch in range(2):
                        want[ch], *state[i, ch] = biquad(full[i], *state[i, ch], want[ch])
                t.call(f'sp1_bq_{name}_stereo', cp, sp, n, t.put(x), op, 64)
                seen.append(t.get(op, 128, np.float32))
                expect.append(want.T.ravel())
            near(f'{name} biquad x{n}', seen, expect, 3e-6)


def btasrc(t, rng):
    bank = t.get(t.find('sp1_btasrc_q15')[0], 129 * 20, np.int16).reshape(129, 20).astype(np.int64)
    left, right = rng.integers(-32768, 32768, (2, 600)).astype(np.int16)
    lp, rp, out, run = t.put(left), t.put(right), t.put(bytes(512)), t.put(bytes(20))
    for hz, ppm in ((44100, 0), (44100, 312), (48000, -207)):
        step, frac, at = round(hz / 48000 * (1 + ppm * 1e-6) * 2**32), 0x9234567, 0
        seen, expect = [], []
        for _ in range(8):
            t.uc.mem_write(run, struct.pack('<IIIII', frac, step & 0xFFFFFFFF, step >> 32, out, 64))
            took = t.call('sp1_btasrc_run_q15', t.find('sp1_btasrc_q15')[0], lp + 2 * at, rp + 2 * at, run)
            pos = [frac + i * step for i in range(65)]
            for p in pos[:64]:
                row, mix = p >> 25 & 127, (p & 0x1FFFFFF) / 2**25
                for x in (left, right):
                    w = x[at + (p >> 32):][:20].astype(np.int64)
                    a, b = int(w @ bank[row]), int(w @ bank[row + 1])
                    expect.append((a + (b - a) * mix) * 2**-30 * 1.25)
            seen.append(t.get(out, 128, np.float32))
            frac = int(t.get(run, 1, np.uint32)[0])
            assert took == pos[64] >> 32 and frac == pos[64] & 0xFFFFFFFF, 'btasrc cursor'
            at += took
        near(f'btasrc {hz} {ppm:+} ppm', seen, expect, 1e-6)


def fdn(t, c, rng):
    size = c.fdn_size()
    state = np.zeros(size, np.uint8)
    cfg = np.float32([.3, .29, .28, .27, .35, .2])
    at, cp = t.put(state), t.put(cfg)
    top, seen, expect = t.heap, [], []
    for i in range(80):
        n = (64, 63, 1, 32)[i % 4]
        send, lr = rng.uniform(-.5, .5, (2, 128)).astype(np.float32)
        out = t.put(lr)
        c.fdn_run(p32(state), p32(cfg), p32(send), p32(lr), n)
        t.call('sp1_fdn_run_asm', at, cp, t.put(send), out, n)
        seen.append(t.get(out, 128, np.float32))
        expect.append(lr.copy())
        t.heap = top
        assert t.get(at, 4, np.uint32).tolist() == state[:16].view(np.uint32).tolist(), 'fdn positions'
    near('fdn, 80 blocks', seen, expect, 2e-6)


def asrc(t, c, rng):
    pipe = np.zeros(c.dsp_size(), np.uint8)
    c.sp1_dsp_init(p32(pipe))
    c.sp1_asrc_reset(p32(pipe))
    c.sp1_asrc_set_ratio_q32(p32(pipe), ctypes.c_uint64(round(1.0005 * 2**32)))
    at, used, out = t.put(pipe), t.put(bytes(4)), t.put(bytes(512))
    x = rng.integers(-2**27, 2**27, 192, np.int32)
    want, took = np.zeros(128, np.float32), ctypes.c_size_t()
    made = c.sp1_asrc_process_q31(p32(pipe), p32(x), ctypes.c_size_t(96), p32(want), ctypes.c_size_t(64), ctypes.byref(took))
    assert t.call('sp1_asrc_process_q31', at, t.put(x), 96, out, 64, used) == made == 64
    assert t.get(used, 1, np.uint32)[0] == took.value, 'asrc consumed'
    near('asrc', t.get(out, 128, np.float32), want, 2e-6)


def bed(t, c, rng):
    size, bad = c.sp1_bed_size(), c.fdn_m_at()
    assert size == t.find('g_bed')[1], 'bed layout differs between host and firmware'
    for ch, mask, bits in ((6, 0x060F, 24), (8, 0x063F, 16), (8, 0x560F, 16), (8, 0x063F, 24)):
        raw = np.zeros(size + 8, np.uint8)
        state = raw[-raw.ctypes.data % 8:][:size]
        assert c.sp1_bed_init(p32(state), ch, mask, 48000, bits, 2)
        at, out = t.put(state), t.put(bytes(512))
        top, want = t.heap, np.zeros(128, np.float32)

        def block(live=8):
            pcm = rng.integers(-2**(bits - 3), 2**(bits - 3), 64 * ch, np.int32)
            pcm.reshape(64, ch)[:, live:] = 0
            pcm = pcm.view(np.uint8).reshape(-1, 4)[:, :bits // 8].copy().ravel()
            args = ctypes.c_size_t(pcm.size), p32(want), ctypes.c_size_t(64)
            assert c.sp1_bed_process(p32(state), p32(pcm), *args) == 64
            assert t.call('sp1_bed_process', at, t.put(pcm), pcm.size, out, 64) == 64
            t.heap = top
            return t.get(out, 128, np.float32), want.copy()

        near(f'{ch} ch mask {mask:04x} i{bits}', *zip(*(block() for _ in range(12))), 3e-6)
        # long enough for the probe and the quiet count to skip the silent pairs
        near('  silent rear pairs', *zip(*(block(4) for _ in range(32))), 3e-6)
        near('  rear pairs return', *zip(*(block() for _ in range(4))), 3e-6)
        for lane in range(4):
            state[bad + 4 * lane:][:4] = np.float32([np.nan]).view(np.uint8)
            t.uc.mem_write(at + bad + 4 * lane, struct.pack('<f', np.nan))
            got, expect = block()
            assert np.isfinite(got).all(), 'poisoned reverb reached the output'
            last = t.get(at + c.last_at(), 2, np.float32)
            memory = t.get(at + bad, 4, np.float32)
            assert np.isfinite(last).all() and np.isfinite(memory).all(), 'poisoned reverb survived the block'
        near('  after poisoned fdn', *block(), 3e-6)
        t.heap = HEAP


def draws(state, end):
    for n in range(200):
        if state == end:
            return n
        state ^= state << 13 & 0xFFFFFFFF
        state ^= state >> 17
        state ^= state << 5 & 0xFFFFFFFF
    raise AssertionError('random state')


def output(t, c):
    # the optimizer may bind these globals and drop the arguments, so the state goes where the firmware keeps it
    at, *_ = state = [t.find(n)[0] for n in ('g_dsp', 'g_loudness', 'peq_in')]
    # everything up to the lookahead pointer matches, null keeps the direct path
    assert t.find('g_dsp')[1] == c.ahead_at() + 4 and t.find('g_loudness')[1] == c.loud_size(), 'output stage layout'
    whole = 'sp1_dsp_process_unified' in t.sym
    for k in range(12):
        pipe, loud, x = np.zeros(c.dsp_size(), np.uint8), np.zeros(c.loud_size(), np.uint8), np.zeros(128, np.float32)
        budget = c.scene(k, p32(pipe), p32(loud), p32(x))
        for place, data in zip(state, (pipe, loud, x)):
            t.uc.mem_write(place, data.tobytes()[:c.ahead_at()] + bytes(4) if place == at else data.tobytes())
        out = t.put(bytes(512))
        seed, want = pipe[c.rng_at():][:4].view(np.uint32)[0], np.zeros(128, np.int32)
        c.sp1_dsp_process_unified(p32(pipe), p32(loud), p32(x), p32(want), ctypes.c_size_t(64))
        t.call('sp1_dsp_process_unified', *((*state, out, 64) if whole else (out,)))
        got = t.get(out, 128, np.int32)
        assert np.abs(got.astype(int) - want).max() <= 1, f'scene {k} differs from c'
        for end in (pipe[c.rng_at():][:4].view(np.uint32)[0], t.get(at + c.rng_at(), 1, np.uint32)[0]):
            assert draws(int(seed), int(end)) == budget, f'scene {k} random draws'
        if k < 4:
            frames = set((np.flatnonzero((got.reshape(-1, 2) == POS).all(1)) + 1).tolist())
            assert frames == ({32}, set(range(1, 64)), {64}, set())[k], f'scene {k} unity frames'
        else:
            assert not got.any() and not want.any(), f'scene {k} is not silent'
        t.heap = HEAP
    print('  unity ramps, faults    exact')
    assert t.find('g_ahead')[1] == c.ahead_size(), 'lookahead layout'
    pipe, loud, ahead = (np.zeros(n, np.uint8) for n in (c.dsp_size(), c.loud_size(), c.ahead_size()))
    c.hot(p32(pipe), p32(loud), p32(ahead))
    t.uc.mem_write(at, pipe.tobytes()[:c.ahead_at()] + struct.pack('<I', t.find('g_ahead')[0]))
    t.uc.mem_write(state[1], loud.tobytes())
    t.uc.mem_write(t.find('g_ahead')[0], ahead.tobytes())
    seen, expect, out = [], [], t.put(bytes(512))
    for i in range(200):
        phase = 2 * np.pi * (np.arange(64) + 64 * i) / 48000
        x = np.repeat((.4 * np.sin(1000 * phase) + .6 * np.sin(9000 * phase)) * (i > 20), 2).astype(np.float32)
        want = np.zeros(128, np.int32)
        c.hot_block(p32(pipe), p32(loud), p32(x), p32(want))
        t.uc.mem_write(state[2], x.tobytes())
        t.call('sp1_dsp_process_unified', *((*state, out, 64) if whole else (out,)))
        seen.append(t.get(out, 128, np.int32))
        expect.append(want)
    # 24 bit steps
    near('lookahead, hot treble', seen, expect, 4)
    assert .9 < np.abs(np.concatenate(seen)).max() / 2**23 <= .9501, 'lookahead ceiling'
    t.heap = HEAP


def usb(t):
    state = [t.find(n)[0] for n in ('g_streaming', 'g_stream_gen')]
    terminal = t.get(t.find('g_in_terminal')[0], 1, np.uint8)[0]
    # status is followed by three pointers, bit 2 is the live suspend flag
    base, size = t.find('sp1_usbd')
    status = base + size - 16

    def suspend(on):
        t.uc.mem_write(status, struct.pack('<I', on << 2))

    def message(kind, status=0):
        t.call('sp1_usb_msg_cb', 0, t.put(struct.pack('<Ii', kind, status)))
        return tuple(int(t.get(a, 1, np.uint32)[0]) for a in state)

    def ready():
        return t.get(t.find('g_cc_ready')[0], 1, np.uint8)[0]

    t.call('uac2_terminal_update_cb', 0, int(terminal), 1, 0, 0)
    suspend(1)
    assert message(SUSPEND) == (0, 1), 'suspend'
    suspend(0)
    assert message(RESUME) == (1, 1), 'resume'
    # both messages are still queued when the bus is already back
    assert message(SUSPEND) == (1, 2), 'late suspend lost the stop edge'
    assert message(RESUME) == (1, 2), 'late resume'
    t.call('cc_iface_ready', 0, 1)
    for kind in (RESET, CONFIGURATION):
        message(kind)
        assert ready() == 1, 'late message closed the new hid interface'
    t.call('cc_iface_ready', 0, 0)
    assert ready() == 0, 'hid interface stayed open'
    print('  late usb messages      exact')


def main():
    target, lib, rng = Target(sys.argv[1]), host(), np.random.default_rng(1)
    emit(target, lib, rng)
    copy(target, rng)
    linear(target, rng)
    target.heap = HEAP
    if any(k.startswith('sp1_btasrc_run_q15') for k in target.sym):
        btasrc(target, rng)
        target.heap = HEAP
    fdn(target, lib, rng)
    asrc(target, lib, rng)
    target.heap = HEAP
    bed(target, lib, rng)
    output(target, lib)
    usb(target)
    print('UNICORN CORTEX-M4F KERNELS AGAINST THE C CODE: PASS')


if __name__ == '__main__':
    main()
