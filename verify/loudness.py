#!/usr/bin/env python3
"""Tier 2: Float64 ISO 226:2023 differential oracle & Hypothesis property suite.

Loads the compiled shared library libsp1_loudness.so and verifies:
  1. ISO 226:2023 vs ISO 226:2003 Table 1 cross-check (max |diff| <= 0.6 dB).
  2. Compiled C filter magnitude response vs exact ISO 226:2023 differential
     contours at V = -5, -10, -15, -20, -25, -30 dB across 30 Hz - 16 kHz
     (RMSE <= 0.75 dB in FULL mode).
  3. Exact 0.000 dB unity bypass at V = 0 dB and in OFF mode.
  4. Strict zero-clipping invariant V + makeup_preamp + peak_boost <= 0.0 dB
     across V in [-60, 0] dB in 0.25 dB steps (matching SP1 volume steps).
  5. APPLE (0.65x) mode ergonomics and graceful max boost capping at whisper levels.
  6. Hypothesis randomized volume-ramp / mode-switch property suite (>= 50 examples).
"""
import tempfile
import ctypes
import json
import os
import re
import subprocess
import sys
import numpy as np
from scipy.interpolate import PchipInterpolator
from hypothesis import given, settings, strategies as st

FS = 48000.0
BLOCK = 64

SP1_LOUDNESS_OFF = 0
SP1_LOUDNESS_APPLE = 1
SP1_LOUDNESS_FULL = 2

# Exact ISO 226:2023 Table 1 (29 ISO 266 preferred 1/3-octave frequencies)
ISO_FREQS = np.array([
    20.0, 25.0, 31.5, 40.0, 50.0, 63.0, 80.0, 100.0, 125.0, 160.0,
    200.0, 250.0, 315.0, 400.0, 500.0, 630.0, 800.0, 1000.0, 1250.0, 1600.0,
    2000.0, 2500.0, 3150.0, 4000.0, 5000.0, 6300.0, 8000.0, 10000.0, 12500.0
], dtype=np.float64)

ISO2023_ALPHA = np.array([
    0.635, 0.602, 0.569, 0.537, 0.509, 0.482, 0.456, 0.433, 0.412, 0.391,
    0.373, 0.357, 0.343, 0.330, 0.320, 0.311, 0.303, 0.300, 0.295, 0.292,
    0.290, 0.290, 0.289, 0.289, 0.289, 0.293, 0.303, 0.323, 0.354
], dtype=np.float64)

ISO2023_LU = np.array([
    -31.5, -27.2, -23.1, -19.3, -16.1, -13.1, -10.4, -8.2, -6.3, -4.6,
    -3.2, -2.1, -1.2, -0.5, 0.0, 0.4, 0.5, 0.0, -2.7, -4.2,
    -1.2, 1.4, 2.3, 1.0, -2.3, -7.2, -11.2, -10.9, -3.5
], dtype=np.float64)

ISO2023_TF = np.array([
    78.1, 68.7, 59.5, 51.1, 44.0, 37.5, 31.5, 26.5, 22.1, 17.9,
    14.4, 11.4, 8.6, 6.2, 4.4, 3.0, 2.2, 2.4, 3.5, 1.7,
    -1.3, -4.2, -6.0, -5.4, -1.5, 6.0, 12.6, 13.9, 12.3
], dtype=np.float64)

# ISO 226:2003 Table 1 for cross-check
ISO2003_ALPHA = np.array([
    0.532, 0.506, 0.480, 0.455, 0.432, 0.409, 0.387, 0.367, 0.349, 0.330,
    0.315, 0.301, 0.288, 0.276, 0.267, 0.259, 0.253, 0.250, 0.246, 0.244,
    0.243, 0.243, 0.243, 0.242, 0.242, 0.245, 0.254, 0.271, 0.301
], dtype=np.float64)

ISO2003_LU = np.array([
    -31.6, -27.2, -23.0, -19.1, -15.9, -13.0, -10.3, -8.1, -6.2, -4.5,
    -3.1, -2.0, -1.1, -0.4, 0.0, 0.3, 0.5, 0.0, -2.7, -4.1,
    -1.0, 1.7, 2.5, 1.2, -2.1, -7.1, -11.2, -10.7, -3.1
], dtype=np.float64)

ISO2003_TF = np.array([
    78.5, 68.7, 59.5, 51.1, 44.0, 37.5, 31.5, 26.5, 22.1, 17.9,
    14.4, 11.4, 8.6, 6.2, 4.4, 3.0, 2.2, 2.4, 3.5, 1.7,
    -1.3, -4.2, -6.0, -5.4, -1.5, 6.0, 12.6, 13.9, 12.3
], dtype=np.float64)

_LOG_ISO = np.log10(ISO_FREQS)
_AF23 = PchipInterpolator(_LOG_ISO, ISO2023_ALPHA, extrapolate=False)
_LU23 = PchipInterpolator(_LOG_ISO, ISO2023_LU, extrapolate=False)
_TF23 = PchipInterpolator(_LOG_ISO, ISO2023_TF, extrapolate=False)
_AF03 = PchipInterpolator(_LOG_ISO, ISO2003_ALPHA, extrapolate=False)
_LU03 = PchipInterpolator(_LOG_ISO, ISO2003_LU, extrapolate=False)
_TF03 = PchipInterpolator(_LOG_ISO, ISO2003_TF, extrapolate=False)


def iso226_2023_spl(freqs, phon):
    # Smoothly clamp above 12.5 kHz / below 20 Hz to edge values (no ISO data beyond)
    lf = np.log10(np.clip(np.asarray(freqs, dtype=np.float64), 20.0, 12500.0))
    af = _AF23(lf)
    lu = _LU23(lf)
    tf = _TF23(lf)
    alpha_r = 0.30
    t_r = 2.4
    term = ((4e-10) ** (alpha_r - af)) * (
        10.0 ** (alpha_r * phon / 10.0) - 10.0 ** (alpha_r * t_r / 10.0)
    )
    a_f = term + 10.0 ** (af * (tf + lu) / 10.0)
    return (10.0 / af) * np.log10(a_f) - lu


def iso226_2003_spl(freqs, phon):
    lf = np.log10(np.clip(np.asarray(freqs, dtype=np.float64), 20.0, 12500.0))
    af = _AF03(lf)
    lu = _LU03(lf)
    tf = _TF03(lf)
    a_f = 4.47e-3 * (10.0 ** (0.025 * phon) - 1.15) + (
        0.4 * 10.0 ** ((tf + lu) / 10.0 - 9.0)
    ) ** af
    return (10.0 / af) * np.log10(a_f) - lu + 94.0


def iso226_diff_target(freqs, vol_db, ref_phon=80.0):
    ln = ref_phon + vol_db
    l_cur = iso226_2023_spl(freqs, ln) - iso226_2023_spl(1000.0, ln)
    l_ref = iso226_2023_spl(freqs, ref_phon) - iso226_2023_spl(1000.0, ref_phon)
    return l_cur - l_ref


class Biquad(ctypes.Structure):
    _fields_ = [
        ("b0", ctypes.c_float),
        ("b1", ctypes.c_float),
        ("b2", ctypes.c_float),
        ("a1", ctypes.c_float),
        ("a2", ctypes.c_float),
    ]


class LoudnessState(ctypes.Structure):
    _fields_ = [
        ("ls", Biquad),
        ("hs", Biquad),
        ("ls_target", Biquad),
        ("hs_target", Biquad),
        ("z1_ls", ctypes.c_float * 2),
        ("z2_ls", ctypes.c_float * 2),
        ("z1_hs", ctypes.c_float * 2),
        ("z2_hs", ctypes.c_float * 2),
        ("ref_spl_db", ctypes.c_float),
        ("volume_db", ctypes.c_float),
        ("current_att_db", ctypes.c_float),
        ("target_att_db", ctypes.c_float),
        ("peak_boost_db", ctypes.c_float),
        ("makeup_preamp_db", ctypes.c_float),
        ("coeff_alpha", ctypes.c_float),
        ("mode", ctypes.c_uint8),
        ("bypass_active", ctypes.c_uint8),
        ("ramping", ctypes.c_uint8),
    ]


def load_lib(so_path):
    lib = ctypes.CDLL(so_path)
    lib.sp1_loudness_init.argtypes = [ctypes.POINTER(LoudnessState), ctypes.c_int, ctypes.c_float]
    lib.sp1_loudness_set_mode.argtypes = [ctypes.POINTER(LoudnessState), ctypes.c_int]
    lib.sp1_loudness_set_ref_spl.argtypes = [ctypes.POINTER(LoudnessState), ctypes.c_float]
    lib.sp1_loudness_update.argtypes = [ctypes.POINTER(LoudnessState), ctypes.c_float, ctypes.POINTER(ctypes.c_float)]
    lib.sp1_loudness_update_immediate.argtypes = [ctypes.POINTER(LoudnessState), ctypes.c_float, ctypes.POINTER(ctypes.c_float)]
    lib.sp1_loudness_get_peak_boost_db.argtypes = [ctypes.POINTER(LoudnessState)]
    lib.sp1_loudness_get_peak_boost_db.restype = ctypes.c_float
    lib.sp1_loudness_get_makeup_preamp_db.argtypes = [ctypes.POINTER(LoudnessState)]
    lib.sp1_loudness_get_makeup_preamp_db.restype = ctypes.c_float
    lib.sp1_loudness_get_coeffs.argtypes = [ctypes.POINTER(LoudnessState), ctypes.POINTER(Biquad), ctypes.POINTER(Biquad)]
    lib.sp1_loudness_process_f32.argtypes = [
        ctypes.POINTER(LoudnessState),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_size_t,
    ]
    return lib


def measure_ir_mag_db(lib, mode, vol_db, freqs, ref_spl=80.0, n_fft=16384):
    s = LoudnessState()
    lib.sp1_loudness_init(ctypes.byref(s), mode, ctypes.c_float(ref_spl))
    preamp = ctypes.c_float(0.0)
    lib.sp1_loudness_update_immediate(ctypes.byref(s), ctypes.c_float(vol_db), ctypes.byref(preamp))

    x = np.zeros(n_fft * 2, dtype=np.float32)
    x[0] = 1.0  # Left impulse
    x[1] = 1.0  # Right impulse
    y = np.zeros_like(x)
    lib.sp1_loudness_process_f32(
        ctypes.byref(s),
        x.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        y.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        n_fft,
    )
    hl = y[0::2].astype(np.float64)
    hr = y[1::2].astype(np.float64)
    assert np.array_equal(hl, hr), "Stereo L/R mismatch"

    H = np.fft.rfft(hl)
    fft_freqs = np.fft.rfftfreq(n_fft, 1.0 / FS)
    mag_db = 20.0 * np.log10(np.maximum(np.abs(H), 1e-12))
    return np.interp(freqs, fft_freqs, mag_db), preamp.value, lib.sp1_loudness_get_peak_boost_db(ctypes.byref(s))


def build_shared_lib(root):
    so_path = os.path.join(tempfile.gettempdir(), "libsp1_loudness.so")
    os.makedirs(os.path.dirname(so_path), exist_ok=True)
    subprocess.run(
        [
            os.environ.get("CC", "clang"), "-std=c11", "-O2", "-ffp-contract=off", "-shared", "-fPIC",
            "-Wall", "-Wextra", "-Werror",
            f"-I{os.path.join(root, 'dsp')}",
            f"-I{os.path.join(root, 'data')}",
            os.path.join(root, "dsp", "loudness.c"),
            "-lm", "-o", so_path,
        ],
        check=True,
    )
    return so_path


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    so_path = build_shared_lib(root)
    lib = load_lib(so_path)

    print("=== Tier 2: Float64 ISO 226:2023 Differential Oracle ===")
    print(f"ctypes sizeof(LoudnessState) = {ctypes.sizeof(LoudnessState)} B")
    assert ctypes.sizeof(LoudnessState) <= 512

    # 1. ISO 226:2023 vs 2003 cross-check
    max_23_03 = 0.0
    for phon in range(20, 91, 10):
        d = float(np.max(np.abs(iso226_2023_spl(ISO_FREQS, phon) - iso226_2003_spl(ISO_FREQS, phon))))
        max_23_03 = max(max_23_03, d)
    print(f"[CHECK] ISO 226:2023 vs 2003 max |diff| (20-90 phon): {max_23_03:.3f} dB (limit <= 0.600 dB)")
    assert max_23_03 <= 0.60

    # 2. Exact 0.000 dB unity at V = 0 dB and OFF
    freqs_eval = np.geomspace(30.0, 16000.0, 400)
    freqs_full = np.r_[0., np.geomspace(20.0, 24000.0, 800)]

    mag_off, _, _ = measure_ir_mag_db(lib, SP1_LOUDNESS_OFF, -25.0, freqs_full)
    mag_u0, _, _ = measure_ir_mag_db(lib, SP1_LOUDNESS_FULL, 0.0, freqs_full)
    mag_up, _, _ = measure_ir_mag_db(lib, SP1_LOUDNESS_FULL, 3.0, freqs_full)
    max_unity = float(max(np.max(np.abs(mag_off)), np.max(np.abs(mag_u0)), np.max(np.abs(mag_up))))
    print(f"[CHECK] Unity bypass max |mag_dB| (OFF, 0 dB, +3 dB): {max_unity:.6e} dB")
    assert max_unity == 0.0

    # 3. FULL mode vs exact ISO 226:2023 differential contours
    test_vols = [-5, -10, -15, -20, -25, -30]
    rmse_results = {}
    print("\n[CHECK] FULL mode compiled C IR vs ISO 226:2023 (30 Hz - 16 kHz):")
    for v in test_vols:
        mag_c, preamp, pk_reported = measure_ir_mag_db(lib, SP1_LOUDNESS_FULL, float(v), freqs_eval)
        mag_1k = float(measure_ir_mag_db(lib, SP1_LOUDNESS_FULL, float(v), np.array([1000.0]))[0][0])
        target = iso226_diff_target(freqs_eval, float(v), 80.0)
        rmse = float(np.sqrt(np.mean((mag_c - target) ** 2)))
        max_err = float(np.max(np.abs(mag_c - target)))
        mag_wide, _, _ = measure_ir_mag_db(lib, SP1_LOUDNESS_FULL, float(v), freqs_full)
        pk_meas = float(np.max(mag_wide))
        rmse_results[str(v)] = {
            "rmse_db": round(rmse, 4),
            "max_err_db": round(max_err, 4),
            "mag_1k_db": round(mag_1k, 4),
            "peak_meas_db": round(pk_meas, 4),
            "peak_reported_db": round(float(pk_reported), 4),
            "preamp_db": round(float(preamp), 4),
        }
        print(
            f"  V={v:3d} dB: RMSE={rmse:.4f} dB (<=0.75) | max_err={max_err:.4f} dB | "
            f"1kHz={mag_1k:+.4f} dB | peak_meas={pk_meas:+.2f} dB (rep {pk_reported:+.2f} dB) | "
            f"V+peak={v + preamp + pk_meas:+.2f} dB"
        )
        assert rmse <= 0.75, f"RMSE {rmse:.4f} > 0.75 dB at V={v} dB"
        assert abs(pk_meas - pk_reported) < 0.05, f"Peak mismatch {pk_meas} vs {pk_reported}"

    # 4. APPLE mode ergonomics (0.65x scaling, capped <= +12 dB bass / <= +4.5 dB treble)
    print("\n[CHECK] APPLE mode (0.65x) ergonomics:")
    apple_summary = {}
    for v in [-10, -20, -30, -40]:
        mag_a, preamp, pk_a = measure_ir_mag_db(lib, SP1_LOUDNESS_APPLE, float(v), np.array([30.0, 63.0, 1000.0, 10000.0, 12500.0]))
        apple_summary[str(v)] = {
            "hz30": round(float(mag_a[0]), 2),
            "hz63": round(float(mag_a[1]), 2),
            "hz1k": round(float(mag_a[2]), 3),
            "hz10k": round(float(mag_a[3]), 2),
            "hz12k5": round(float(mag_a[4]), 2),
            "peak_db": round(float(pk_a), 2),
        }
        print(f"  V={v:3d} dB: 30Hz={mag_a[0]:+5.2f}  63Hz={mag_a[1]:+5.2f}  1k={mag_a[2]:+.3f}  10k={mag_a[3]:+5.2f}  12.5k={mag_a[4]:+5.2f}  peak={pk_a:+.2f}")
        assert pk_a <= 12.0, f"APPLE peak {pk_a} exceeds 12 dB cap"
        assert mag_a[4] <= 4.5, f"APPLE 12.5kHz {mag_a[4]} exceeds 4.5 dB cap"

    # 5. Strict zero-clipping invariant sweep: V in [-60, 0] dB, step 0.25 dB (241 steps)
    worst_margin_80 = -1e9
    worst_margin_65 = -1e9
    for mode in (SP1_LOUDNESS_OFF, SP1_LOUDNESS_APPLE, SP1_LOUDNESS_FULL):
        for ref_spl in (65.0, 80.0, 95.0, 120.0):
            s = LoudnessState()
            lib.sp1_loudness_init(ctypes.byref(s), mode, ctypes.c_float(ref_spl))
            for step in range(-240, 1):
                v = step * 0.25
                preamp = ctypes.c_float(0.0)
                lib.sp1_loudness_update_immediate(ctypes.byref(s), ctypes.c_float(v), ctypes.byref(preamp))
                pk = lib.sp1_loudness_get_peak_boost_db(ctypes.byref(s))
                total = v + preamp.value + pk
                assert total <= 1e-4, f"Clipping violation: mode={mode} ref={ref_spl} V={v} total={total}"
                if mode == SP1_LOUDNESS_FULL and ref_spl == 80.0:
                    worst_margin_80 = max(worst_margin_80, total)
                if mode == SP1_LOUDNESS_FULL and ref_spl == 65.0:
                    worst_margin_65 = max(worst_margin_65, total)
    print(f"\n[CHECK] Zero-clipping sweep (241 x 0.25 dB steps x 3 modes x 4 refs = 2,892 pts): PASS")
    print(f"  Worst V + preamp + peak_boost: ref=80 -> {worst_margin_80:+.4f} dB, ref=65 -> {worst_margin_65:+.4f} dB")

    # full volume is no special case for a reference under 80 dB, the response moves with the volume
    ref_step = 0.0
    for mode in (SP1_LOUDNESS_APPLE, SP1_LOUDNESS_FULL):
        for ref_spl in (65.0, 70.0, 75.0):
            below, pre_b, pk_b = measure_ir_mag_db(lib, mode, -0.01, freqs_eval, ref_spl)
            at, pre_a, pk_a = measure_ir_mag_db(lib, mode, 0.0, freqs_eval, ref_spl)
            above, pre_c, pk_c = measure_ir_mag_db(lib, mode, 0.01, freqs_eval, ref_spl)
            step = max(float(np.max(np.abs(at - below))), float(np.max(np.abs(at - above))),
                       abs(pre_a - pre_b), abs(pre_a - pre_c), abs(pk_a - pk_b), abs(pk_a - pk_c))
            assert pk_a > 0.5, f"no boost at 0 dB with ref={ref_spl}"
            ref_step = max(ref_step, step)
    print(f"[CHECK] Step across 0 dB with ref < 80: {ref_step:.4f} dB (limit < 0.05 dB)")
    assert ref_step < 0.05

    # a bt headset at 80 to 90 % of its slider (0.62 dB per percent) stays near flat with the shipped reference
    fnl = open(os.path.join(root, "sp.fnl"), encoding="utf-8").read()
    bt_ref = float(re.search(r":bt\s+\{:slot[^}]*:ref-spl (\d+)", fnl).group(1))
    for mode in (SP1_LOUDNESS_APPLE, SP1_LOUDNESS_FULL):
        for pct in range(80, 91):
            mag, _, _ = measure_ir_mag_db(lib, mode, (pct - 100) * 0.62, freqs_full, bt_ref)
            assert float(np.max(mag)) < 1.5, f"bt boost {np.max(mag):.2f} dB at {pct} %"
        gentle, _, _ = measure_ir_mag_db(lib, mode, -30.0, freqs_full, bt_ref)
        assert float(np.max(gentle)) > 3.0
    print(f"[CHECK] BT at 80..90 % with ref={bt_ref:.0f}: boost < 1.5 dB, PASS")

    # 6. Hypothesis randomized volume-ramp / mode-switch property suite (>= 50 examples)
    @given(
        events=st.lists(
            st.tuples(
                st.sampled_from([SP1_LOUDNESS_OFF, SP1_LOUDNESS_APPLE, SP1_LOUDNESS_FULL]),
                st.floats(min_value=-60.0, max_value=6.0, allow_nan=False, allow_infinity=False),
                st.floats(min_value=65.0, max_value=120.0, allow_nan=False, allow_infinity=False),
            ),
            min_size=5,
            max_size=15,
        )
    )
    @settings(max_examples=60, deadline=None)
    def prop_randomized_sweeps(events):
        s = LoudnessState()
        lib.sp1_loudness_init(ctypes.byref(s), SP1_LOUDNESS_FULL, ctypes.c_float(80.0))
        x = (0.1 * np.sin(2.0 * np.pi * 120.0 * np.arange(BLOCK) / FS)).astype(np.float32)
        inter = np.empty(BLOCK * 2, dtype=np.float32)
        inter[0::2] = x
        inter[1::2] = x
        out = np.empty_like(inter)
        for mode, vol_db, ref_spl in events:
            lib.sp1_loudness_set_mode(ctypes.byref(s), mode)
            lib.sp1_loudness_set_ref_spl(ctypes.byref(s), ctypes.c_float(ref_spl))
            preamp = ctypes.c_float(0.0)
            lib.sp1_loudness_update(ctypes.byref(s), ctypes.c_float(vol_db), ctypes.byref(preamp))
            pk = lib.sp1_loudness_get_peak_boost_db(ctypes.byref(s))
            if vol_db <= 0.0:
                assert vol_db + preamp.value + pk <= 1e-3
            lib.sp1_loudness_process_f32(
                ctypes.byref(s),
                inter.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                BLOCK,
            )
            assert np.all(np.isfinite(out))
            assert float(np.max(np.abs(out))) < 5.0

    prop_randomized_sweeps()
    print("[CHECK] Hypothesis randomized sweep/toggle property suite (60/60 examples): PASS")

    summary = {
        "iso2023_vs_2003_max_diff_db": round(max_23_03, 4),
        "unity_bypass_max_db": max_unity,
        "full_rmse_db": rmse_results,
        "apple_summary": apple_summary,
        "worst_headroom_ref80_db": round(worst_margin_80, 4),
        "worst_headroom_ref65_db": round(worst_margin_65, 4),
        "sizeof_state_bytes": ctypes.sizeof(LoudnessState),
        "hypothesis_examples": 60,
    }
    os.makedirs(os.path.join(tempfile.gettempdir()), exist_ok=True)
    with open(os.path.join(tempfile.gettempdir(), "oracle_summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print("\nALL TIER 2 ORACLE CHECKS PASSED!")


if __name__ == "__main__":
    main()
