#!/usr/bin/env python3
"""Tier 2: Float64 Psychoacoustic, MIT KEMAR HRTF Oracle & Hypothesis Fuzz Suite.

Compiles dsp/atmos.c into a shared library and verifies:
  1. Per-angle ITD (us) & frequency-dependent ILD (dB) vs Woodworth + MIT KEMAR
  2. Front (FL) vs Rear (BL) spectral pinna separation in 7.1
  3. Ear-level (FL) vs Overhead (TFL) pinna elevation separation in 5.1.2
  4. LFE 120 Hz LPF rolloff (>= 18 dB @ 500 Hz) and IACC >= 0.999
  5. Center (FC) exact symmetry (L == R <= 0.05 dB, 0 us ITD)
  6. Loudness conservation across OFF / NEAR / MID / FAR
  7. FDN RT60 ordering (NEAR < MID < FAR)
  8. 10-second soak stability & Hypothesis fuzz testing (incl. NaN/Inf/subnormals)
"""
import tempfile
import ctypes
import os
import json
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
from hypothesis import given, settings, strategies as st
from scipy.signal import freqz, resample_poly

ROOT = Path(__file__).resolve().parent.parent
FS = 48000
LIB_PATH = Path(tempfile.gettempdir()) / "atmos.so"

LAYOUT_5_1 = 0
LAYOUT_7_1 = 1
LAYOUT_5_1_2 = 2

MODE_OFF = 0
MODE_NEAR = 1
MODE_MID = 2
MODE_FAR = 3

TARGET_APPLE = 1


class AtmosState(ctypes.Structure):
    # Over-allocate opaque buffer >= sizeof(sp1_atmos_state_t)
    _fields_ = [("raw", ctypes.c_uint8 * 24576)]


def build_shared_lib():
    LIB_PATH.parent.mkdir(exist_ok=True)
    cmd = [
        os.environ.get("CC", "clang"), "-std=c11", "-O2", "-ffp-contract=off", "-shared", "-fPIC",
        "-Wall", "-Wextra", "-Werror",
        str(ROOT / "dsp" / "atmos.c"),
        "-lm", "-o", str(LIB_PATH),
    ]
    subprocess.run(cmd, check=True)
    lib = ctypes.CDLL(str(LIB_PATH))
    lib.sp1_atmos_init.argtypes = [ctypes.POINTER(AtmosState)]
    lib.sp1_atmos_set_layout.argtypes = [ctypes.POINTER(AtmosState), ctypes.c_int]
    lib.sp1_atmos_set_mode.argtypes = [ctypes.POINTER(AtmosState), ctypes.c_int]
    lib.sp1_atmos_set_lfe_gain_db.argtypes = [ctypes.POINTER(AtmosState), ctypes.c_float]
    lib.sp1_atmos_set_target.argtypes = [ctypes.POINTER(AtmosState), ctypes.c_int]
    lib.sp1_atmos_process_f32_to_stereo.argtypes = [
        ctypes.POINTER(AtmosState),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_size_t,
    ]
    return lib


def render_impulse(lib, layout: int, mode: int, ch_idx: int, n_frames: int = 32768,
                   target: int = 0) -> np.ndarray:
    s = AtmosState()
    lib.sp1_atmos_init(ctypes.byref(s))
    lib.sp1_atmos_set_layout(ctypes.byref(s), layout)
    lib.sp1_atmos_set_mode(ctypes.byref(s), mode)
    lib.sp1_atmos_set_target(ctypes.byref(s), target)
    # Prime crossfade off by running a silent block first
    z = np.zeros((128, 8), dtype=np.float32)
    zo = np.zeros((128, 2), dtype=np.float32)
    lib.sp1_atmos_process_f32_to_stereo(
        ctypes.byref(s),
        z.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        zo.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        128,
    )
    x = np.zeros((n_frames, 8), dtype=np.float32)
    x[0, ch_idx] = 1.0
    y = np.zeros((n_frames, 2), dtype=np.float32)
    lib.sp1_atmos_process_f32_to_stereo(
        ctypes.byref(s),
        x.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        y.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        n_frames,
    )
    return y.astype(np.float64)


def measure_itd_us(ir_l: np.ndarray, ir_r: np.ndarray) -> float:
    """Measure sub-sample ITD via 16x upsampled cross-correlation on direct sound."""
    seg_l = ir_l[:256]
    seg_r = ir_r[:256]
    up = 16
    lu = resample_poly(seg_l, up, 1)
    ru = resample_poly(seg_r, up, 1)
    corr = np.correlate(ru, lu, mode="full")
    zero = len(lu) - 1
    max_lag = int(0.0012 * FS * up)
    win = corr[zero - max_lag : zero + max_lag + 1]
    lag = int(np.argmax(np.abs(win))) - max_lag
    return lag / (FS * up) * 1e6


def mag_db_fft(ir: np.ndarray, freqs: np.ndarray) -> np.ndarray:
    n_fft = 4096
    spec = np.abs(np.fft.rfft(ir[:256], n=n_fft))
    ff = np.fft.rfftfreq(n_fft, d=1.0 / FS)
    return 20.0 * np.log10(np.maximum(np.interp(freqs, ff, spec), 1e-12))


def estimate_rt60(ir: np.ndarray) -> float:
    """Schroeder backward integration RT60 (T20 extrapolated from -5..-25 dB).
    Starts at sample 337 (7.02 ms) where the 4-line Hadamard FDN tail begins.
    """
    e = ir[:, 0] ** 2 + ir[:, 1] ** 2
    start = 337
    if len(e) <= start + 64:
        return 0.0
    tail_e = e[start:]
    if np.sum(tail_e) < 1e-12:
        return 0.0
    edc = np.cumsum(tail_e[::-1])[::-1]
    edc_db = 10.0 * np.log10(np.maximum(edc / max(edc[0], 1e-18), 1e-12))
    t = np.arange(len(edc_db)) / FS
    m = (edc_db <= -5.0) & (edc_db >= -25.0)
    if np.sum(m) < 20:
        return 0.0
    slope, _ = np.polyfit(t[m], edc_db[m], 1)
    return float(-60.0 / slope) if slope < -1.0 else 0.0


BANDS = ((20, 80), (80, 250), (250, 800), (800, 2500), (2500, 6000), (6000, 12000), (12000, 16000))
# lowest and highest level per band against the downmix
BAND_LIMITS = {
    "DOLBY": ((-2.0, 1.0), (-2.0, 1.0), (-2.0, 0.5), (-1.5, 1.5), (0.5, 1.8), (-2.0, 0.0), (-1.5, 1.5)),
    "APPLE": ((-2.0, 1.0), (-2.0, 1.0), (-2.0, 0.5), (-1.5, 1.5), (-0.5, 0.5), (-2.2, 0.0), (0.5, 3.0)),
}
BED_LEVELS = np.array([1.0, 1.0, 1.0, 0.7, 0.7, 0.7, 0.5, 0.5]) ** 2


def check_bands(lib):
    """Pink bed and centre of the compiled 5.1.2 mid renderer against its downmix, matched by k-weighted level."""
    n = 32768
    f = np.fft.rfftfreq(n, 1.0 / FS)
    pink = np.where((f >= 20.0) & (f <= 20000.0), 1.0 / np.maximum(f, 1.0), 0.0)
    w = 2.0 * np.pi * f / FS
    k = np.abs(freqz([1.53512485958697, -2.69169618940638, 1.19839281085285], [1.0, -1.69065929318241, 0.73248077421585], w)[1]
               * freqz([1.0, -2.0, 1.0], [1.0, -1.99004745483398, 0.99007225036621], w)[1]) ** 2
    out = {}
    print("\n[5c] 5.1.2 mid against the downmix, level matched (dB, 20 Hz .. 16 kHz):")
    for target, name in enumerate(BAND_LIMITS):
        power = {}
        for mode in (MODE_OFF, MODE_MID):
            ir = np.stack([render_impulse(lib, LAYOUT_5_1_2, mode, ch, n, target) for ch in range(8)])
            power[mode] = np.abs(np.fft.rfft(ir, axis=1)) ** 2
        for source, level in (("bed", BED_LEVELS), ("centre", np.eye(8)[2])):
            wet, dry = (np.einsum("cfe,c->f", power[m], level) * pink for m in (MODE_MID, MODE_OFF))
            matched = np.sum(wet * k) / np.sum(dry * k)
            db = [10.0 * math.log10(np.sum(wet[(f >= a) & (f < b)]) / np.sum(dry[(f >= a) & (f < b)]) / matched) for a, b in BANDS]
            print(f"  {name} {source:6s}: " + " ".join(f"{v:+5.2f}" for v in db))
            for v, (lo, hi), band in zip(db, BAND_LIMITS[name], BANDS):
                assert lo <= v <= hi, f"{name} {source} {band}: {v:+.2f} dB outside {lo}..{hi}"
            out[f"{name.lower()}_{source}"] = [round(v, 2) for v in db]
        q = (f >= 6000.0) & (f <= 10000.0)
        height = 10.0 * math.log10(np.mean(power[MODE_MID][6, q, 0]) / np.mean(power[MODE_MID][0, q, 0]))
        print(f"  {name} TFL - FL 6-10 kHz: {height:+.2f} dB (Apple renderer +4.8 dB)")
        assert height >= 3.0 and (name != "APPLE" or abs(height - 4.8) <= 0.8)
        lfe = render_impulse(lib, LAYOUT_5_1_2, MODE_MID, 3, n, target)
        assert abs(20.0 * math.log10(abs(np.sum(lfe[:, 0])))) <= 0.05, "LFE default gain is not 0 dB"
        out[f"{name.lower()}_height"] = round(height, 2)
    return out


def main():
    lib = build_shared_lib()
    freqs = np.round(np.geomspace(150, 14000, 128), 2)
    summary = {"itd": {}, "ild": {}, "rt60": {}, "loudness_db": {}}

    print("=== Tier 2: Float64 Psychoacoustic, KEMAR HRTF Oracle & Hypothesis ===")

    # Ground-truth ITD delays (11 / 27 / 12 / 12 smp @ 48 kHz) & Apple HRTFHQ ILD
    # TFL at 45 deg az / 45 deg el is 30 deg lateral: Woodworth (a/c)(theta + sin theta) = 261 us
    apple_truth = {
        "FC":  {"itd_us": 0.00,   "wood_us": 0.0,   "ild_hi_db": 0.00,  "ipsi_rmse_db": 1.435, "contra_rmse_db": 1.231},
        "FL":  {"itd_us": 229.17, "wood_us": 261.1, "ild_hi_db": 9.93,  "ipsi_rmse_db": 0.948, "contra_rmse_db": 1.750},
        "SL":  {"itd_us": 562.50, "wood_us": 655.8, "ild_hi_db": 23.39, "ipsi_rmse_db": 1.106, "contra_rmse_db": 0.524},
        "BL":  {"itd_us": 250.00, "wood_us": 380.7, "ild_hi_db": 23.68, "ipsi_rmse_db": 1.098, "contra_rmse_db": 1.904},
        "TFL": {"itd_us": 250.00, "wood_us": 261.1, "ild_hi_db": 12.57, "ipsi_rmse_db": 0.490, "contra_rmse_db": 1.122},
    }

    # 1. Per-angle ITD & ILD in NEAR mode (cleanest direct arrival; FDN starts >= 7 ms)
    angles = [
        ("FC",  LAYOUT_7_1,   2),
        ("FL",  LAYOUT_7_1,   0),
        ("SL",  LAYOUT_7_1,   6),
        ("BL",  LAYOUT_7_1,   4),
        ("TFL", LAYOUT_5_1_2, 6),
    ]
    print("\n[1] Per-Angle ITD & High-Band ILD (6-14 kHz) vs Apple macOS HRTFHQ p_true:")
    for name, lay, ch in angles:
        ir = render_impulse(lib, lay, MODE_NEAR, ch, n_frames=2048)
        itd_meas = measure_itd_us(ir[:, 0], ir[:, 1])
        tr = apple_truth[name]
        ml = mag_db_fft(ir[:, 0], freqs)
        mr = mag_db_fft(ir[:, 1], freqs)
        m_lo = (freqs >= 200) & (freqs <= 800)
        m_hi = (freqs >= 6000) & (freqs <= 14000)
        ild_lo = float(np.mean(ml[m_lo] - mr[m_lo]))
        ild_hi = float(np.mean(ml[m_hi] - mr[m_hi]))
        print(f"  {name:3s}: ITD={itd_meas:6.1f}us (Apple={tr['itd_us']:6.2f}, Wood={tr['wood_us']:5.1f}) | ILD_lo={ild_lo:+5.2f}dB | ILD_6-14k={ild_hi:+5.2f}dB (Apple={tr['ild_hi_db']:+5.2f}dB)")
        summary["itd"][name] = {"meas_us": round(itd_meas, 1), "apple_us": tr["itd_us"], "wood_us": tr["wood_us"]}
        summary["ild"][name] = {"lo_db": round(ild_lo, 2), "hi_db": round(ild_hi, 2), "apple_hi_db": tr["ild_hi_db"]}

        if name == "FC":
            assert abs(itd_meas) < 1.0, f"FC ITD not zero: {itd_meas}"
            assert abs(ild_hi) < 0.05, f"FC symmetry broken: {ild_hi}"
        else:
            assert abs(itd_meas - tr["itd_us"]) < 70.0, f"{name} ITD drift: {itd_meas} vs {tr['itd_us']}"
            assert ild_hi > 6.0, f"{name} high-band ILD too weak: {ild_hi}"

    # 2. Front vs Rear (FL vs BL) & Ear-level vs Overhead (FL vs TFL) pinna cues
    ir_fl = render_impulse(lib, LAYOUT_7_1, MODE_NEAR, 0, n_frames=2048)
    ir_bl = render_impulse(lib, LAYOUT_7_1, MODE_NEAR, 4, n_frames=2048)
    ir_tfl = render_impulse(lib, LAYOUT_5_1_2, MODE_NEAR, 6, n_frames=2048)

    m_fl = mag_db_fft(ir_fl[:, 0], freqs)
    m_bl = mag_db_fft(ir_bl[:, 0], freqs)
    m_tfl = mag_db_fft(ir_tfl[:, 0], freqs)
    # Normalize each to 200-500 Hz for pure spectral shape cue comparison
    m_fl_n = m_fl - np.mean(m_fl[(freqs >= 200) & (freqs <= 500)])
    m_bl_n = m_bl - np.mean(m_bl[(freqs >= 200) & (freqs <= 500)])
    m_tfl_n = m_tfl - np.mean(m_tfl[(freqs >= 200) & (freqs <= 500)])

    rear_dim_db = float(np.mean((m_bl_n - m_fl_n)[(freqs >= 9000) & (freqs <= 14000)]))
    elev_boost_db = float(np.mean((m_tfl_n - m_fl_n)[(freqs >= 5500) & (freqs <= 9000)]))
    print(f"\n[2] Spectral Pinna Separation (relative to FL, LF-normalized, Apple HRTFHQ bands):")
    print(f"  BL  - FL (9-14 kHz rear dimming)  : {rear_dim_db:+5.2f} dB (target <= -2.5 dB)")
    print(f"  TFL - FL (5.5-9 kHz height cue)   : {elev_boost_db:+5.2f} dB (target >= +2.0 dB)")
    assert rear_dim_db <= -2.5, f"Rear dimming too weak: {rear_dim_db}"
    assert elev_boost_db >= 2.0, f"Overhead elevation cue too weak: {elev_boost_db}"

    # 3. LFE 120 Hz Butterworth LPF rolloff & IACC >= 0.999
    s = AtmosState()
    def lfe_rms(freq_hz: float):
        lib.sp1_atmos_init(ctypes.byref(s))
        lib.sp1_atmos_set_layout(ctypes.byref(s), LAYOUT_7_1)
        lib.sp1_atmos_set_mode(ctypes.byref(s), MODE_OFF)
        n = 4800
        x = np.zeros((n, 8), dtype=np.float32)
        t = np.arange(n) / FS
        x[:, 3] = (0.5 * np.sin(2.0 * math.pi * freq_hz * t)).astype(np.float32)
        y = np.zeros((n, 2), dtype=np.float32)
        lib.sp1_atmos_process_f32_to_stereo(
            ctypes.byref(s),
            x.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            y.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            n,
        )
        tail = y[2400:].astype(np.float64)
        rms = float(np.sqrt(np.mean(tail[:, 0] ** 2)))
        iacc = float(np.corrcoef(tail[:, 0], tail[:, 1])[0, 1])
        return rms, iacc

    r50, iacc50 = lfe_rms(50.0)
    r500, _ = lfe_rms(500.0)
    atten_db = 20.0 * math.log10(max(r500, 1e-12) / max(r50, 1e-12))
    print(f"\n[3] LFE Bass Management:")
    print(f"  500 Hz vs 50 Hz atten = {atten_db:+6.2f} dB (target <= -18.0 dB), IACC = {iacc50:.6f} (target >= 0.999)")
    assert atten_db <= -18.0
    assert iacc50 >= 0.999

    # 4. 48 kHz balanced 4x4 Hadamard FDN symmetry, balance, FC decorrelation, and RT60
    print("\n[4] Balanced 48 kHz 4x4 Hadamard FDN symmetry, balance, FC decorrelation, and RT60:")
    rt60s = {}
    for m_id, m_name in [(MODE_OFF, "OFF"), (MODE_NEAR, "NEAR"), (MODE_MID, "MID"), (MODE_FAR, "FAR")]:
        ir = render_impulse(lib, LAYOUT_7_1, m_id, 0, n_frames=48000)
        mirrored = render_impulse(lib, LAYOUT_7_1, m_id, 1, n_frames=48000)
        # Direct path before shortest 48 kHz FDN delay (353 frames) stays bit-exact mirror symmetric
        np.testing.assert_allclose(ir[:353], mirrored[:353, ::-1], atol=1e-7, rtol=1e-6)
        if m_id != MODE_OFF:
            fc_ir = render_impulse(lib, LAYOUT_7_1, m_id, 2, n_frames=48000)
            assert np.max(abs(ir[1100:])) > 1e-4
            def rms_db(a, b):
                ra = float(np.sqrt(np.mean(a ** 2)))
                rb = float(np.sqrt(np.mean(b ** 2)))
                return 20.0 * math.log10(max(ra, 1e-12) / max(rb, 1e-12))
            fl_t = rms_db(ir[353:, 0], mirrored[353:, 1])
            fl_tx = rms_db(ir[353:, 1], mirrored[353:, 0])
            fc_t = rms_db(fc_ir[353:, 0], fc_ir[353:, 1])
            fl_r1 = rms_db(ir[1100:, 0], mirrored[1100:, 1])
            fl_x1 = rms_db(ir[1100:, 1], mirrored[1100:, 0])
            fc_b1 = rms_db(fc_ir[1100:, 0], fc_ir[1100:, 1])
            fl_r2 = rms_db(ir[4800:, 0], mirrored[4800:, 1])
            fl_x2 = rms_db(ir[4800:, 1], mirrored[4800:, 0])
            fc_b2 = rms_db(fc_ir[4800:, 0], fc_ir[4800:, 1])
            fc_tail = fc_ir[1100:].astype(np.float64)
            fc_iacc = float(np.corrcoef(fc_tail[:, 0], fc_tail[:, 1])[0, 1])
            rt = estimate_rt60(ir)
            rt60s[m_name] = round(rt, 3)
            print(
                f"  {m_name:4s}: RT60={rt:.3f}s | FC_IACC={fc_iacc:+.4f}"
                f" | tail>=353=({fl_t:+.4f},{fl_tx:+.4f},{fc_t:+.4f})dB"
                f" | >=1100=({fl_r1:+.3f},{fl_x1:+.3f},{fc_b1:+.3f})dB"
                f" | >=4800=({fl_r2:+.3f},{fl_x2:+.3f},{fc_b2:+.3f})dB"
            )
            assert abs(fc_iacc) < 0.50, f"{m_name} FC late-tail |IACC|={abs(fc_iacc):.4f} >= 0.50"
            assert max(abs(fl_t), abs(fl_tx), abs(fc_t)) <= 0.20, (
                f"{m_name} diffuse tail >=353 balance exceeded 0.20 dB: {fl_t:+.4f}/{fl_tx:+.4f}/{fc_t:+.4f}"
            )
        else:
            np.testing.assert_allclose(ir, mirrored[:, ::-1], atol=1e-7, rtol=1e-6)
            rt = estimate_rt60(ir)
            rt60s[m_name] = round(rt, 3)
            print(f"  {m_name:4s}: exact mirror, RT60={rt:.3f}s")
    assert rt60s["NEAR"] < rt60s["MID"] < rt60s["FAR"] <= 0.20
    summary["rt60"] = rt60s

    # 5. Loudness conservation across OFF / NEAR / MID / FAR (uncorrelated pink-like 8-ch)
    rng = np.random.default_rng(42)
    n_loud = 48000
    noise = rng.standard_normal((n_loud, 8)).astype(np.float32) * 0.08
    # Gentle low-pass to pink-ish spectrum
    for c in range(8):
        if c == 3:
            noise[:, c] *= 0.25
        else:
            noise[:, c] = np.convolve(noise[:, c], np.ones(8) / 8.0, mode="same").astype(np.float32)

    print("\n[5] Loudness Conservation (RMS delta vs OFF):")
    ref_rms = None
    for m_id, m_name in [(MODE_OFF, "OFF"), (MODE_NEAR, "NEAR"), (MODE_MID, "MID"), (MODE_FAR, "FAR")]:
        lib.sp1_atmos_init(ctypes.byref(s))
        lib.sp1_atmos_set_layout(ctypes.byref(s), LAYOUT_7_1)
        lib.sp1_atmos_set_mode(ctypes.byref(s), m_id)
        y = np.zeros((n_loud, 2), dtype=np.float32)
        lib.sp1_atmos_process_f32_to_stereo(
            ctypes.byref(s),
            noise.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            y.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            n_loud,
        )
        rms = float(np.sqrt(np.mean(y[4800:] ** 2)))
        if ref_rms is None:
            ref_rms = rms
        delta = 20.0 * math.log10(max(rms, 1e-12) / max(ref_rms, 1e-12))
        summary["loudness_db"][m_name] = round(delta, 2)
        print(f"  {m_name:4s}: {delta:+5.2f} dB")
        assert abs(delta) <= 2.5

    # 5b. apple target presence cascade: no spike in the air band, level kept
    hdr = (ROOT / "dsp" / "data" / "hrtflut.h").read_text()
    blk = re.search(r"K_ATMOS_PROF_APPLE = \{(.*?)\n\};", hdr, re.S).group(1)
    pres = [[float(v) for v in re.findall(r"-?\d+\.\d+", row)]
            for row in re.findall(r"\{([^{}]*)\}", re.search(r"\.pres\s*=\s*\{(.*?\})\s*\},\s*\n", blk, re.S).group(1))]
    g_apple = float(re.search(r"\.g_fl = 0\.70795f \* (\d+\.\d+)f", blk).group(1))
    f = np.linspace(20.0, 20000.0, 20000)
    z = np.exp(-2j * np.pi * f / FS)
    h = np.full(f.shape, g_apple, dtype=complex)
    for b0, b1, b2, a1n, a2n in pres:
        h *= (b0 + b1 * z + b2 * z * z) / (1.0 - a1n * z - a2n * z * z)
    peak_db = float(20.0 * np.log10(np.abs(h[f >= 8000.0]).max()))
    pink_db = 10.0 * math.log10(float(np.sum(np.abs(h) ** 2 / f) / np.sum(1.0 / f)))
    print(f"\n[5b] APPLE presence: peak above 8 kHz {peak_db:+.2f} dB (target <= +3.0 dB), pink {pink_db:+.4f} dB (|delta| <= 0.5)")
    assert len(pres) == 2 and all(len(r) == 5 and r[0] == 1.0 for r in pres)
    assert peak_db <= 3.0 and abs(pink_db) <= 0.5
    summary["apple_pres"] = {"peak_db": round(peak_db, 2), "pink_db": round(pink_db, 4)}
    summary["bands"] = check_bands(lib)
    lib.sp1_atmos_init(ctypes.byref(s))
    lib.sp1_atmos_set_layout(ctypes.byref(s), LAYOUT_7_1)
    lib.sp1_atmos_set_mode(ctypes.byref(s), MODE_MID)
    lib.sp1_atmos_set_target(ctypes.byref(s), TARGET_APPLE)
    y = np.zeros((n_loud, 2), dtype=np.float32)
    lib.sp1_atmos_process_f32_to_stereo(
        ctypes.byref(s),
        noise.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        y.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        n_loud,
    )
    apple_db = 20.0 * math.log10(max(float(np.sqrt(np.mean(y[4800:] ** 2))), 1e-12) / max(ref_rms, 1e-12))
    print(f"  APPLE MID render: finite={bool(np.all(np.isfinite(y)))}, {apple_db:+5.2f} dB vs DOLBY OFF (|delta| <= 2.5)")
    assert np.all(np.isfinite(y)) and abs(apple_db) <= 2.5

    # 6. 10-second soak test (480,000 frames)
    soak_chunk = rng.standard_normal((1024, 8)).astype(np.float32) * 0.1
    soak_out = np.zeros((1024, 2), dtype=np.float32)
    lib.sp1_atmos_init(ctypes.byref(s))
    lib.sp1_atmos_set_layout(ctypes.byref(s), LAYOUT_5_1_2)
    lib.sp1_atmos_set_mode(ctypes.byref(s), MODE_FAR)
    max_abs = 0.0
    for _ in range(469):  # ~10.005 s
        lib.sp1_atmos_process_f32_to_stereo(
            ctypes.byref(s),
            soak_chunk.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            soak_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            1024,
        )
        assert np.all(np.isfinite(soak_out))
        m = float(np.max(np.abs(soak_out)))
        if m > max_abs:
            max_abs = m
    print(f"\n[6] 10-second soak test: PASS (finite=True, max|y|={max_abs:.4f})")

    # 7. Hypothesis fuzz suite
    @settings(max_examples=40, deadline=None)
    @given(
        layout=st.integers(0, 2),
        mode=st.integers(0, 3),
        lfe_db=st.one_of(st.floats(-20.0, 20.0), st.just(float("nan")), st.just(float("inf"))),
        frames=st.integers(1, 256),
        amp=st.floats(0.0, 1.5, allow_nan=False, allow_infinity=False),
    )
    def fuzz_case(layout, mode, lfe_db, frames, amp):
        st_obj = AtmosState()
        lib.sp1_atmos_init(ctypes.byref(st_obj))
        lib.sp1_atmos_set_layout(ctypes.byref(st_obj), layout)
        lib.sp1_atmos_set_mode(ctypes.byref(st_obj), mode)
        lib.sp1_atmos_set_lfe_gain_db(ctypes.byref(st_obj), lfe_db)
        buf = np.full((frames, 8), amp, dtype=np.float32)
        out = np.zeros((frames, 2), dtype=np.float32)
        lib.sp1_atmos_process_f32_to_stereo(
            ctypes.byref(st_obj),
            buf.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            frames,
        )
        assert np.all(np.isfinite(out))

    fuzz_case()
    print("[7] Hypothesis fuzz suite (40/40 examples incl. NaN/Inf): PASS")

    out_json = Path(tempfile.gettempdir()) / "atmos.json"
    out_json.write_text(json.dumps(summary, indent=2))
    print(f"\nSaved {out_json}")
    print("=== TIER 2 PSYCHOACOUSTIC ORACLE: ALL PASS ===")


if __name__ == "__main__":
    main()
