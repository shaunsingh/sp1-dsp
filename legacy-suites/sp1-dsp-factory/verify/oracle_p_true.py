#!/usr/bin/env python3
"""Float64 SciPy Golden Differential Oracle (verify/oracle_p_true.py).

Loads the real compiled libsp1_dsp.so via ctypes and verifies every module
against independent float64 SciPy reference math (p_true).
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Dict, Any

import numpy as np
from scipy.signal import freqz, sosfreqz, windows

ROOT = Path(__file__).resolve().parent.parent
FS = 48000.0
BLOCK = 64
MAX_BANDS = 10
EMMC_BYTES = 8192
EMMC_FRAMES = 340

# Filter type enum matching include/sp1_dsp_contract.h
SP1_PEQ_BYPASS = 0
SP1_PEQ_PEAKING = 1
SP1_PEQ_LOW_SHELF = 2
SP1_PEQ_HIGH_SHELF = 3
SP1_PEQ_LOW_PASS = 4
SP1_PEQ_HIGH_PASS = 5


class PeqBandCfg(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int),
        ("freq_hz", ctypes.c_float),
        ("gain_db", ctypes.c_float),
        ("q", ctypes.c_float),
        ("enabled", ctypes.c_bool),
    ]


class PeqProfile(ctypes.Structure):
    _fields_ = [
        ("preamp_db", ctypes.c_float),
        ("global_bypass", ctypes.c_bool),
        ("bands", PeqBandCfg * MAX_BANDS),
    ]


class BiquadF32(ctypes.Structure):
    _fields_ = [
        ("b0", ctypes.c_float),
        ("b1", ctypes.c_float),
        ("b2", ctypes.c_float),
        ("a1_neg", ctypes.c_float),
        ("a2_neg", ctypes.c_float),
    ]


class Cs42l42VolSplit(ctypes.Structure):
    _fields_ = [
        ("mixer_vol_reg", ctypes.c_uint8),
        ("hp_full_scale_minus6", ctypes.c_bool),
        ("analog_mute", ctypes.c_bool),
        ("digital_trim_lin", ctypes.c_float),
    ]


class Tas2505BqQ23(ctypes.Structure):
    _fields_ = [
        ("n0", ctypes.c_int32),
        ("n1", ctypes.c_int32),
        ("n2", ctypes.c_int32),
        ("d1", ctypes.c_int32),
        ("d2", ctypes.c_int32),
    ]


def build_and_load_lib() -> tuple[ctypes.CDLL, int]:
    build_dir = ROOT / "build"
    build_dir.mkdir(exist_ok=True)
    so_path = build_dir / "libsp1_dsp.so"
    cmd = [
        "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-Wconversion",
        "-O2", "-shared", "-fPIC",
        "-Iinclude", "-Idsp",
        "dsp/peq.c", "dsp/codec_math.c", "dsp/asrc.c", "dsp/stock_emmc_fmt.c",
        "-lm", "-o", str(so_path),
    ]
    subprocess.run(cmd, cwd=ROOT, check=True)

    # Also query exact sizeof(sp1_dsp_pipeline_t) from C compiler
    size_bin = build_dir / "sizeof_pipe"
    subprocess.run(
        [
            "gcc", "-std=c11", "-O2", "-Iinclude", "-Idsp",
            "-x", "c", "-", "-o", str(size_bin),
        ],
        cwd=ROOT,
        input=b'#include <stdio.h>\n#include "sp1_dsp_state.h"\nint main(void){printf("%zu\\n", sizeof(sp1_dsp_pipeline_t));return 0;}\n',
        check=True,
    )
    pipe_size = int(subprocess.check_output([str(size_bin)], text=True).strip())

    lib = ctypes.CDLL(str(so_path))
    lib.sp1_cs42l42_split_volume.argtypes = [ctypes.c_float, ctypes.c_bool, ctypes.c_bool, ctypes.POINTER(Cs42l42VolSplit)]
    lib.sp1_cs42l42_split_volume.restype = None

    lib.sp1_peq_design_biquad.argtypes = [ctypes.POINTER(PeqBandCfg), ctypes.c_float, ctypes.POINTER(BiquadF32)]
    lib.sp1_peq_design_biquad.restype = ctypes.c_bool

    lib.sp1_tas2505_pack_biquad_q23.argtypes = [ctypes.POINTER(BiquadF32), ctypes.POINTER(Tas2505BqQ23)]
    lib.sp1_tas2505_pack_biquad_q23.restype = ctypes.c_bool

    lib.sp1_tas2505_encode_reg_bytes.argtypes = [ctypes.POINTER(Tas2505BqQ23), ctypes.c_uint8 * 15]
    lib.sp1_tas2505_encode_reg_bytes.restype = None

    lib.sp1_tas2505_stock_speaker_eq.argtypes = [Tas2505BqQ23 * 5]
    lib.sp1_tas2505_stock_speaker_eq.restype = None

    lib.sp1_dsp_init.argtypes = [ctypes.c_void_p]
    lib.sp1_dsp_init.restype = None

    lib.sp1_dsp_set_peq_profile.argtypes = [ctypes.c_void_p, ctypes.POINTER(PeqProfile)]
    lib.sp1_dsp_set_peq_profile.restype = None

    lib.sp1_dsp_set_bypass.argtypes = [ctypes.c_void_p, ctypes.c_bool]
    lib.sp1_dsp_set_bypass.restype = None

    lib.sp1_dsp_set_digital_trim.argtypes = [ctypes.c_void_p, ctypes.c_float]
    lib.sp1_dsp_set_digital_trim.restype = None

    lib.sp1_dsp_process_stereo_block.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_int32),
        ctypes.c_size_t,
    ]
    lib.sp1_dsp_process_stereo_block.restype = None

    lib.sp1_asrc_reset.argtypes = [ctypes.c_void_p]
    lib.sp1_asrc_reset.restype = None

    lib.sp1_asrc_set_ratio.argtypes = [ctypes.c_void_p, ctypes.c_double]
    lib.sp1_asrc_set_ratio.restype = None

    lib.sp1_asrc_process_stereo.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_size_t,
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_size_t,
        ctypes.POINTER(ctypes.c_size_t),
    ]
    lib.sp1_asrc_process_stereo.restype = ctypes.c_size_t

    lib.sp1_emmc_decode_sector.argtypes = [
        ctypes.c_uint8 * EMMC_BYTES,
        ctypes.c_int32 * (EMMC_FRAMES * 8),
        (ctypes.c_uint8 * 8) * 4,
    ]
    lib.sp1_emmc_decode_sector.restype = ctypes.c_bool

    lib.sp1_emmc_encode_sector.argtypes = [
        ctypes.c_int32 * (EMMC_FRAMES * 8),
        (ctypes.c_uint8 * 8) * 4,
        ctypes.c_uint8 * EMMC_BYTES,
    ]
    lib.sp1_emmc_encode_sector.restype = ctypes.c_bool

    return lib, pipe_size


def rbj_f64(ftype: int, fc: float, gain_db: float, q: float, fs: float = FS) -> np.ndarray:
    """Independent float64 RBJ reference returning one SOS row [b0,b1,b2,1,a1,a2]."""
    if ftype == SP1_PEQ_BYPASS:
        return np.array([1.0, 0.0, 0.0, 1.0, 0.0, 0.0], dtype=np.float64)
    w0 = 2.0 * math.pi * fc / fs
    c = math.cos(w0)
    s = math.sin(w0)
    alpha = s / (2.0 * q)
    A = 10.0 ** (gain_db / 40.0)
    if ftype == SP1_PEQ_PEAKING:
        b = [1.0 + alpha * A, -2.0 * c, 1.0 - alpha * A]
        a = [1.0 + alpha / A, -2.0 * c, 1.0 - alpha / A]
    elif ftype == SP1_PEQ_LOW_SHELF:
        t = 2.0 * math.sqrt(A) * alpha
        b = [A * ((A + 1) - (A - 1) * c + t), 2 * A * ((A - 1) - (A + 1) * c), A * ((A + 1) - (A - 1) * c - t)]
        a = [(A + 1) + (A - 1) * c + t, -2 * ((A - 1) + (A + 1) * c), (A + 1) + (A - 1) * c - t]
    elif ftype == SP1_PEQ_HIGH_SHELF:
        t = 2.0 * math.sqrt(A) * alpha
        b = [A * ((A + 1) + (A - 1) * c + t), -2 * A * ((A - 1) + (A + 1) * c), A * ((A + 1) + (A - 1) * c - t)]
        a = [(A + 1) - (A - 1) * c + t, 2 * ((A - 1) - (A + 1) * c), (A + 1) - (A - 1) * c - t]
    elif ftype == SP1_PEQ_LOW_PASS:
        b = [(1 - c) / 2, 1 - c, (1 - c) / 2]
        a = [1 + alpha, -2 * c, 1 - alpha]
    elif ftype == SP1_PEQ_HIGH_PASS:
        b = [(1 + c) / 2, -(1 + c), (1 + c) / 2]
        a = [1 + alpha, -2 * c, 1 - alpha]
    else:
        raise ValueError(ftype)
    inv = 1.0 / a[0]
    return np.array([b[0] * inv, b[1] * inv, b[2] * inv, 1.0, a[1] * inv, a[2] * inv], dtype=np.float64)


def verify_peq(lib: ctypes.CDLL, pipe_size: int) -> Dict[str, Any]:
    rng = np.random.default_rng(20261221)
    freqs = np.geomspace(20.0, 20000.0, 1024)
    w = 2.0 * np.pi * freqs / FS

    max_mag_err_db = 0.0
    max_phase_err_deg = 0.0

    # 20 randomized 10-band Harman/AutoEQ-like profiles
    for trial in range(20):
        sos_ref = []
        sos_dut = []
        for b in range(MAX_BANDS):
            if b == 0:
                ftype = SP1_PEQ_LOW_SHELF
                fc = float(rng.uniform(40.0, 150.0))
                gain = float(rng.uniform(-6.0, 8.0))
                q = float(rng.uniform(0.5, 1.2))
            elif b == 9:
                ftype = SP1_PEQ_HIGH_SHELF
                fc = float(rng.uniform(6000.0, 14000.0))
                gain = float(rng.uniform(-6.0, 6.0))
                q = float(rng.uniform(0.5, 1.2))
            elif trial % 5 == 0 and b == 8:
                ftype = SP1_PEQ_LOW_PASS
                fc = float(rng.uniform(12000.0, 19000.0))
                gain = 0.0
                q = float(rng.uniform(0.5, 2.0))
            elif trial % 5 == 1 and b == 1:
                ftype = SP1_PEQ_HIGH_PASS
                fc = float(rng.uniform(20.0, 80.0))
                gain = 0.0
                q = float(rng.uniform(0.5, 2.0))
            else:
                ftype = SP1_PEQ_PEAKING
                fc = float(10.0 ** rng.uniform(np.log10(60.0), np.log10(16000.0)))
                gain = float(rng.uniform(-10.0, 10.0))
                q = float(rng.uniform(0.4, 8.0))

            cfg = PeqBandCfg(ftype, fc, gain, q, True)
            bq = BiquadF32()
            assert lib.sp1_peq_design_biquad(ctypes.byref(cfg), ctypes.c_float(FS), ctypes.byref(bq))
            sos_dut.append([bq.b0, bq.b1, bq.b2, 1.0, -bq.a1_neg, -bq.a2_neg])
            sos_ref.append(rbj_f64(ftype, fc, gain, q))

        _, H_ref = sosfreqz(np.array(sos_ref), worN=w)
        _, H_dut = sosfreqz(np.array(sos_dut), worN=w)
        mag_err = np.max(np.abs(20.0 * np.log10(np.abs(H_dut) + 1e-30) - 20.0 * np.log10(np.abs(H_ref) + 1e-30)))
        phase_err = np.max(np.abs(np.angle(H_dut * np.conj(H_ref), deg=True)))
        max_mag_err_db = max(max_mag_err_db, float(mag_err))
        max_phase_err_deg = max(max_phase_err_deg, float(phase_err))

    # End-to-end time-domain impulse response FFT vs sosfreqz
    pipe = ctypes.create_string_buffer(pipe_size)
    lib.sp1_dsp_init(pipe)
    prof = PeqProfile()
    prof.preamp_db = -6.0
    prof.global_bypass = False
    test_bands = [
        (SP1_PEQ_LOW_SHELF, 105.0, 5.5, 0.707),
        (SP1_PEQ_PEAKING, 250.0, -2.5, 1.4),
        (SP1_PEQ_PEAKING, 1000.0, 3.0, 2.0),
        (SP1_PEQ_PEAKING, 3500.0, -4.0, 3.2),
        (SP1_PEQ_HIGH_SHELF, 9500.0, 2.5, 0.707),
    ]
    sos_td = []
    for i in range(MAX_BANDS):
        if i < len(test_bands):
            t, f, g, q = test_bands[i]
            prof.bands[i] = PeqBandCfg(t, f, g, q, True)
            sos_td.append(rbj_f64(t, f, g, q))
        else:
            prof.bands[i] = PeqBandCfg(SP1_PEQ_BYPASS, 1000.0, 0.0, 1.0, False)
    lib.sp1_dsp_set_peq_profile(pipe, ctypes.byref(prof))

    N_fft = 16384
    in_lr = np.zeros(N_fft * 2, dtype=np.float32)
    amp = 0.25
    in_lr[0] = amp
    in_lr[1] = amp
    out_i24 = np.zeros(N_fft * 2, dtype=np.int32)
    lib.sp1_dsp_process_stereo_block(
        pipe,
        in_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        out_i24.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
        N_fft,
    )
    ir = out_i24[0::2].astype(np.float64) / (8388607.0 * amp)
    H_td = np.fft.rfft(ir)
    f_td = np.fft.rfftfreq(N_fft, 1.0 / FS)
    mask = (f_td >= 30.0) & (f_td <= 20000.0)
    _, H_td_ref = sosfreqz(np.array(sos_td), worN=2.0 * np.pi * f_td[mask] / FS)
    H_td_ref *= 10.0 ** (-6.0 / 20.0)
    td_mag_err_db = float(np.max(np.abs(
        20.0 * np.log10(np.maximum(np.abs(H_td[mask]), 1e-12)) -
        20.0 * np.log10(np.maximum(np.abs(H_td_ref), 1e-12))
    )))

    # Bit-transparent bypass check (exact 24-bit representable samples -> 0 LSB error!)
    lib.sp1_dsp_init(pipe)
    prof.global_bypass = True
    prof.preamp_db = 0.0
    lib.sp1_dsp_set_peq_profile(pipe, ctypes.byref(prof))
    exact_ints = rng.integers(-8000000, 8000000, size=512, dtype=np.int32)
    in_bp = (exact_ints.astype(np.float64) / 8388607.0).astype(np.float32)
    out_bp = np.zeros(512, dtype=np.int32)
    lib.sp1_dsp_process_stereo_block(
        pipe,
        in_bp.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        out_bp.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
        256,
    )
    bypass_max_lsb_err = int(np.max(np.abs(out_bp - np.round(in_bp.astype(np.float64) * 8388607.0).astype(np.int32))))

    assert max_mag_err_db <= 0.05, f"PEQ max_mag_err_db={max_mag_err_db}"
    assert td_mag_err_db <= 0.05, f"PEQ td_mag_err_db={td_mag_err_db}"
    assert bypass_max_lsb_err == 0, f"Bypass LSB err={bypass_max_lsb_err}"

    return {
        "profiles_tested": 20,
        "max_mag_err_db": round(max_mag_err_db, 6),
        "max_phase_err_deg": round(max_phase_err_deg, 6),
        "td_impulse_max_mag_err_db": round(td_mag_err_db, 6),
        "bypass_max_lsb_err": bypass_max_lsb_err,
    }


def verify_cs42l42_volume(lib: ctypes.CDLL) -> Dict[str, Any]:
    max_err_db = 0.0
    saw_minus6_transition = False
    for low_z in (False, True):
        prev_gain_db = -1e9
        prev_fs6 = None
        for step in np.arange(-95.75, 0.001, 0.25):
            v = Cs42l42VolSplit()
            lib.sp1_cs42l42_split_volume(ctypes.c_float(step), False, low_z, ctypes.byref(v))
            assert not v.analog_mute
            assert 0x00 <= v.mixer_vol_reg <= 0x3E
            assert 0.0 <= v.digital_trim_lin <= 1.0
            hw_db = (-6.0 if v.hp_full_scale_minus6 else 0.0) - float(v.mixer_vol_reg)
            tot_db = hw_db + 20.0 * math.log10(max(v.digital_trim_lin, 1e-12))
            err = abs(tot_db - float(step))
            max_err_db = max(max_err_db, err)
            assert tot_db >= prev_gain_db - 1e-5, f"Non-monotonic at {step} dB (low_z={low_z})"
            if low_z and prev_fs6 is True and not v.hp_full_scale_minus6:
                saw_minus6_transition = True
            prev_gain_db = tot_db
            prev_fs6 = v.hp_full_scale_minus6

        # Mute check
        vm = Cs42l42VolSplit()
        lib.sp1_cs42l42_split_volume(ctypes.c_float(-10.0), True, low_z, ctypes.byref(vm))
        assert vm.analog_mute and vm.mixer_vol_reg == 0x3F and vm.digital_trim_lin == 0.0
        lib.sp1_cs42l42_split_volume(ctypes.c_float(-96.0), False, low_z, ctypes.byref(vm))
        assert vm.analog_mute and vm.mixer_vol_reg == 0x3F and vm.digital_trim_lin == 0.0

    assert max_err_db <= 0.01, f"CS42L42 vol max err={max_err_db}"
    assert saw_minus6_transition, "Missing -6 dB FULL_SCALE_VOL transition for low-Z"
    return {
        "steps_tested": int(len(np.arange(-95.75, 0.001, 0.25)) * 2),
        "max_gain_err_db": round(max_err_db, 7),
        "low_z_minus6_transition": saw_minus6_transition,
        "monotonic": True,
    }


def verify_tas2505_q23(lib: ctypes.CDLL) -> Dict[str, Any]:
    rng = np.random.default_rng(1337)
    freqs = np.geomspace(20.0, 20000.0, 512)
    w = 2.0 * np.pi * freqs / FS
    max_q23_err_db = 0.0

    # Test 50 randomized biquads with |b|, |a1/2|, |a2| < 1 (within Q1.23 representable range)
    checked = 0
    for _ in range(100):
        ftype = int(rng.choice([SP1_PEQ_PEAKING, SP1_PEQ_LOW_PASS, SP1_PEQ_HIGH_PASS]))
        fc = float(10.0 ** rng.uniform(np.log10(80.0), np.log10(12000.0)))
        gain = float(rng.uniform(-12.0, -0.5)) if ftype == SP1_PEQ_PEAKING else 0.0
        q = float(rng.uniform(0.6, 5.0))
        cfg = PeqBandCfg(ftype, fc, gain, q, True)
        bq = BiquadF32()
        assert lib.sp1_peq_design_biquad(ctypes.byref(cfg), ctypes.c_float(FS), ctypes.byref(bq))
        if abs(bq.b0) > 0.999 or abs(bq.b1 * 0.5) > 0.999 or abs(bq.b2) > 0.999:
            continue
        q23 = Tas2505BqQ23()
        assert lib.sp1_tas2505_pack_biquad_q23(ctypes.byref(bq), ctypes.byref(q23))

        # Encode to 15 big-endian bytes and decode back
        raw = (ctypes.c_uint8 * 15)()
        lib.sp1_tas2505_encode_reg_bytes(ctypes.byref(q23), raw)
        decoded = []
        for idx in range(5):
            u = (raw[3 * idx] << 16) | (raw[3 * idx + 1] << 8) | raw[3 * idx + 2]
            if u & 0x800000:
                u -= 0x1000000
            decoded.append(u)
        assert decoded == [q23.n0, q23.n1, q23.n2, q23.d1, q23.d2]

        # Transfer function from SLAU472D Eq. 2
        scale = 8388608.0
        b_q = np.array([q23.n0 / scale, 2.0 * q23.n1 / scale, q23.n2 / scale])
        a_q = np.array([1.0, -2.0 * q23.d1 / scale, -q23.d2 / scale])
        b_ref = np.array([bq.b0, bq.b1, bq.b2], dtype=np.float64)
        a_ref = np.array([1.0, -bq.a1_neg, -bq.a2_neg], dtype=np.float64)
        _, H_q = freqz(b_q, a_q, worN=w)
        _, H_r = freqz(b_ref, a_ref, worN=w)
        err = float(np.max(np.abs(20.0 * np.log10(np.abs(H_q) + 1e-30) - 20.0 * np.log10(np.abs(H_r) + 1e-30))))
        max_q23_err_db = max(max_q23_err_db, err)
        checked += 1
        if checked >= 50:
            break

    # Verify stock TE 5-biquad AAC/Dirac curve matches research/codec-dsp-registers.md §2.3
    stock = (Tas2505BqQ23 * 5)()
    lib.sp1_tas2505_stock_speaker_eq(stock)
    check_pts = [
        (20.0, -52.93),
        (100.0, -25.71),
        (250.0, -13.64),
        (500.0, -13.59),
        (1000.0, -21.74),
        (2000.0, -13.08),
        (3000.0, -11.75),
        (4000.0, -21.85),
        (10000.0, -8.67),
        (20000.0, -23.40),
    ]
    scale = 8388608.0
    max_stock_err_db = 0.0
    stock_table = {}
    for freq_hz, expected_db in check_pts:
        H_tot = 1.0 + 0.0j
        for i in range(5):
            b_q = np.array([stock[i].n0 / scale, 2.0 * stock[i].n1 / scale, stock[i].n2 / scale])
            a_q = np.array([1.0, -2.0 * stock[i].d1 / scale, -stock[i].d2 / scale])
            _, Hi = freqz(b_q, a_q, worN=[2.0 * math.pi * freq_hz / FS])
            H_tot *= Hi[0]
        got_db = 20.0 * math.log10(abs(H_tot))
        max_stock_err_db = max(max_stock_err_db, abs(got_db - expected_db))
        stock_table[f"{int(freq_hz)}Hz"] = round(got_db, 2)

    assert max_q23_err_db <= 0.02, f"TAS2505 Q23 err={max_q23_err_db}"
    assert max_stock_err_db <= 0.15, f"Stock speaker EQ curve mismatch: {max_stock_err_db} dB"

    return {
        "random_biquads_tested": checked,
        "max_q23_err_db": round(max_q23_err_db, 6),
        "stock_eq_max_doc_err_db": round(max_stock_err_db, 3),
        "stock_eq_curve_db": stock_table,
    }


def measure_thdn_db(signal: np.ndarray, fundamental_hz: float, fs: float = FS) -> float:
    """Measure THD+N (dB) on steady-state signal using Kaiser(beta=14) window."""
    N = len(signal)
    win = np.kaiser(N, 14.0)
    spec = np.abs(np.fft.rfft(signal * win)) ** 2
    k0 = int(round(fundamental_hz * N / fs))
    fund_mask = np.zeros_like(spec, dtype=bool)
    lo = max(0, k0 - 10)
    hi = min(len(spec), k0 + 11)
    fund_mask[lo:hi] = True
    spec[:10] = 0.0
    p_fund = np.sum(spec[fund_mask])
    p_noise = np.sum(spec[~fund_mask])
    return float(10.0 * np.log10(max(p_noise, 1e-30) / max(p_fund, 1e-30)))


def measure_multitone_thdn_db(signal: np.ndarray, tones_hz: list[float], fs: float = FS) -> float:
    N = len(signal)
    win = np.kaiser(N, 14.0)
    spec = np.abs(np.fft.rfft(signal * win)) ** 2
    fund_mask = np.zeros_like(spec, dtype=bool)
    for f in tones_hz:
        k0 = int(round(f * N / fs))
        fund_mask[max(0, k0 - 10):min(len(spec), k0 + 11)] = True
    spec[:10] = 0.0
    p_fund = np.sum(spec[fund_mask])
    p_noise = np.sum(spec[~fund_mask])
    return float(10.0 * np.log10(max(p_noise, 1e-30) / max(p_fund, 1e-30)))


def run_asrc(lib: ctypes.CDLL, pipe_size: int, in_lr: np.ndarray, ratio: float, max_out: int) -> np.ndarray:
    pipe = ctypes.create_string_buffer(pipe_size)
    lib.sp1_asrc_reset(pipe)
    lib.sp1_asrc_set_ratio(pipe, ctypes.c_double(ratio))
    out_lr = np.zeros(max_out * 2, dtype=np.float32)
    consumed = ctypes.c_size_t(0)
    in_frames = len(in_lr) // 2
    produced = lib.sp1_asrc_process_stereo(
        pipe,
        in_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        in_frames,
        out_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        max_out,
        ctypes.byref(consumed),
    )
    return out_lr[: produced * 2].reshape(-1, 2)


def verify_asrc(lib: ctypes.CDLL, pipe_size: int) -> Dict[str, Any]:
    N_out = 8192
    skip = 256
    drifts_ppm = [0.0, 500.0, -500.0]
    results = {}
    worst_thdn_db = -999.0

    for ppm in drifts_ppm:
        ratio = 1.0 + ppm * 1e-6
        N_in = int(math.ceil((N_out + skip + 128) * ratio))
        t = np.arange(N_in, dtype=np.float64) / FS
        key = f"{int(ppm):+d}ppm"
        results[key] = {}

        for tone_hz in [1000.0, 10000.0]:
            sig = 0.5 * np.sin(2.0 * np.pi * tone_hz * t)
            in_lr = np.column_stack([sig, sig]).astype(np.float32).ravel()
            out = run_asrc(lib, pipe_size, in_lr, ratio, N_out + skip)
            steady = out[skip:skip + N_out, 0].astype(np.float64)
            # Output frequency shifts by ratio * tone_hz
            thdn = measure_thdn_db(steady, tone_hz * ratio, FS)
            results[key][f"{int(tone_hz)}Hz_thdn_db"] = round(thdn, 2)
            worst_thdn_db = max(worst_thdn_db, thdn)

        tones = [997.0, 6011.0, 12007.0]
        msig = sum(0.2 * np.sin(2.0 * np.pi * f * t) for f in tones)
        in_lr = np.column_stack([msig, msig]).astype(np.float32).ravel()
        out = run_asrc(lib, pipe_size, in_lr, ratio, N_out + skip)
        steady = out[skip:skip + N_out, 0].astype(np.float64)
        mthdn = measure_multitone_thdn_db(steady, [f * ratio for f in tones], FS)
        results[key]["multitone_thdn_db"] = round(mthdn, 2)
        worst_thdn_db = max(worst_thdn_db, mthdn)

    # Passband ripple check (20 Hz .. 20 kHz) and alias rejection (28 kHz .. 47 kHz) from actual header table
    coeff_lines = []
    for line in (ROOT / "dsp" / "asrc_table.h").read_text().splitlines():
        if "sp1_asrc_deltas" in line:
            break
        if line.startswith("    {"):
            coeff_lines.append(line.strip().strip("{},"))
    coeffs = np.loadtxt(
        coeff_lines,
        delimiter=",",
        converters=lambda s: float(s.replace("f", "")),
    )
    # Reassemble prototype in exact chronological sample order (mu decreases as t increases)
    h_inter = coeffs[:-1][::-1].T.ravel().astype(np.float64)
    pb_freqs = np.array([20.0, 100.0, 1000.0, 10000.0, 18000.0, 20000.0])
    sb_freqs = np.array([28000.0, 32000.0, 38000.0, 44000.0, 47000.0])
    n_idx = np.arange(len(h_inter), dtype=np.float64)
    pb_mags = np.array([20.0 * math.log10(abs(np.sum(h_inter * np.exp(-1j * 2 * math.pi * f / (FS * 128.0) * n_idx))) / 128.0) for f in pb_freqs])
    sb_mags = np.array([20.0 * math.log10(abs(np.sum(h_inter * np.exp(-1j * 2 * math.pi * f / (FS * 128.0) * n_idx))) / 128.0) for f in sb_freqs])
    passband_ripple_db = float(np.max(np.abs(pb_mags)))
    worst_alias_db = float(np.max(sb_mags))

    # Also measure real C ASRC steady-state gain at 20 kHz vs 1 kHz under +500 ppm drift
    ratio = 1.0 + 500.0 * 1e-6
    N_in = int(math.ceil((N_out + skip + 128) * ratio))
    tt = np.arange(N_in, dtype=np.float64) / FS
    rms_gains = {}
    for ftest in [1000.0, 10000.0, 18000.0, 20000.0]:
        s = 0.5 * np.sin(2.0 * np.pi * ftest * tt)
        in_lr = np.column_stack([s, s]).astype(np.float32).ravel()
        out = run_asrc(lib, pipe_size, in_lr, ratio, N_out + skip)
        steady = out[skip:skip + N_out, 0].astype(np.float64)
        rms_gains[f"{int(ftest)}Hz_gain_db"] = round(20.0 * math.log10(np.sqrt(np.mean(steady**2)) / (0.5 / math.sqrt(2.0))), 4)

    assert worst_thdn_db <= -90.0, f"ASRC worst THD+N={worst_thdn_db:.2f} dB"
    assert passband_ripple_db <= 0.05, f"ASRC passband ripple={passband_ripple_db:.4f} dB"
    assert worst_alias_db <= -85.0, f"ASRC alias rejection={worst_alias_db:.2f} dB"

    return {
        "drifts": results,
        "worst_thdn_db": round(worst_thdn_db, 2),
        "passband_ripple_20_20k_db": round(passband_ripple_db, 4),
        "worst_alias_28k_47k_db": round(worst_alias_db, 2),
        "c_runtime_gains_500ppm": rms_gains,
    }


def verify_emmc(lib: ctypes.CDLL) -> Dict[str, Any]:
    rng = np.random.default_rng(4242)
    pcm_arr_t = ctypes.c_int32 * (EMMC_FRAMES * 8)
    trl_arr_t = (ctypes.c_uint8 * 8) * 4
    sec_arr_t = ctypes.c_uint8 * EMMC_BYTES

    for _ in range(50):
        pcm_in = rng.integers(-8388608, 8388608, size=EMMC_FRAMES * 8, dtype=np.int32)
        trl_in = rng.integers(0, 256, size=(4, 8), dtype=np.uint8)
        c_pcm_in = pcm_arr_t(*pcm_in.tolist())
        c_trl_in = trl_arr_t(*[(ctypes.c_uint8 * 8)(*row.tolist()) for row in trl_in])
        c_sec = sec_arr_t()
        assert lib.sp1_emmc_encode_sector(c_pcm_in, c_trl_in, c_sec)

        c_pcm_out = pcm_arr_t()
        c_trl_out = trl_arr_t()
        assert lib.sp1_emmc_decode_sector(c_sec, c_pcm_out, c_trl_out)
        assert np.array_equal(pcm_in, np.ctypeslib.as_array(c_pcm_out))
        for sb in range(4):
            assert np.array_equal(trl_in[sb], np.ctypeslib.as_array(c_trl_out[sb]))

    return {"sectors_tested": 50, "bit_exact": True}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--json-out", type=Path, default=None)
    args = parser.parse_args()

    lib, pipe_size = build_and_load_lib()
    report = {
        "sizeof_pipeline_bytes": pipe_size,
        "peq": verify_peq(lib, pipe_size),
        "cs42l42_volume": verify_cs42l42_volume(lib),
        "tas2505_q23": verify_tas2505_q23(lib),
        "asrc": verify_asrc(lib, pipe_size),
        "emmc_codec": verify_emmc(lib),
    }

    print(json.dumps(report, indent=2))
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print("ORACLE P_TRUE VERIFICATION PASSED")


if __name__ == "__main__":
    main()
