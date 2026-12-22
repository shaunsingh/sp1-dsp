#!/usr/bin/env python3
"""Fit compact minimum-phase IIR biquads to real MIT KEMAR diffuse-field HRIRs.

Source dataset:
  Bill Gardner & Keith Martin, MIT Media Lab, May 1994
  https://sound.media.mit.edu/resources/KEMAR/diffuse.zip (44.1 kHz, 128-tap)

Design target for 64 MHz Cortex-M4F (8-ch -> 2-ch @ 48 kHz, 64-frame block):
  For each symmetric stereo speaker pair (FL/FR, SL/SR, BL/BR, TFL/TFR):
    - Ipsilateral (near ear): 1 biquad (pinna / front-back / height cue)
    - Contralateral (far ear): 1 biquad (head-shadow + far-ear pinna cue)
    - Fractional ITD delay (linear-interpolated delay line)
  Notice: Because contralateral head-shadow and ipsilateral pinna are linear and
  symmetric for L/R pairs, we run 1 biquad per ear per pair -> super compact & fast!
"""
import json
import math
import os
import wave
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import freqz, resample_poly

FS_IN = 44100
FS_OUT = 48000
HEAD_RADIUS_M = 0.0875
SOUND_SPEED_MS = 343.0

KEMAR_DIR = Path(os.environ.get("KEMAR_DIR", "/tmp/kemar"))


def load_hrir_48k(rel_path: str) -> tuple[np.ndarray, np.ndarray]:
    """Load KEMAR stereo HRIR WAV -> (ipsi, contra) float64 resampled to 48 kHz.

    In MIT KEMAR diffuse/ files, channel 1 is the ipsilateral (near) ear for +az
    and channel 0 is the contralateral (far) ear.
    """
    path = KEMAR_DIR / rel_path
    with wave.open(str(path), "rb") as w:
        sr = w.getframerate()
        nch = w.getnchannels()
        nfr = w.getnframes()
        raw = np.frombuffer(w.readframes(nfr), dtype="<i2").reshape(nfr, nch)
    x = raw.astype(np.float64) / 32768.0
    # 44100 -> 48000 = 160 / 147 exact rational ratio
    contra = resample_poly(x[:, 0], 160, 147)
    ipsi = resample_poly(x[:, 1], 160, 147)
    return ipsi, contra


def woodworth_itd_us(az_deg: float, el_deg: float = 0.0) -> float:
    """Woodworth spherical-head ITD formula with elevation projection."""
    az = math.radians(abs(az_deg))
    el = math.radians(el_deg)
    # Lateral angle from median plane (theta = 0 in front, pi/2 at ear)
    sin_theta = math.sin(az) * math.cos(el)
    theta = math.asin(min(1.0, max(0.0, sin_theta)))
    if az > math.pi / 2.0:
        theta_eff = math.pi - theta
        # Use front/back symmetric Woodworth projection
        itd_s = (HEAD_RADIUS_M / SOUND_SPEED_MS) * (math.sin(theta) + theta)
    else:
        itd_s = (HEAD_RADIUS_M / SOUND_SPEED_MS) * (math.sin(theta) + theta)
    _ = theta_eff if az > math.pi / 2.0 else 0.0
    return itd_s * 1e6


def measure_hrir_itd_us(ipsi: np.ndarray, contra: np.ndarray, fs: int = FS_OUT) -> float:
    """Sub-sample cross-correlation ITD (upsampled 16x)."""
    up = 16
    i_up = resample_poly(ipsi, up, 1)
    c_up = resample_poly(contra, up, 1)
    corr = np.correlate(c_up, i_up, mode="full")
    zero_lag = len(i_up) - 1
    # Only search plausible positive delays (0 .. 1.0 ms)
    max_lag = int(0.0011 * fs * up)
    seg = corr[zero_lag : zero_lag + max_lag]
    lag = int(np.argmax(np.abs(seg)))
    return lag / (fs * up) * 1e6


def smooth_mag_db(ir: np.ndarray, freqs_hz: np.ndarray, frac_oct: float = 1.0 / 3.0) -> np.ndarray:
    """Compute fractional-octave power-smoothed magnitude response in dB."""
    n_fft = 4096
    spec = np.abs(np.fft.rfft(ir, n=n_fft)) ** 2
    fft_f = np.fft.rfftfreq(n_fft, d=1.0 / FS_OUT)
    out_db = np.zeros_like(freqs_hz)
    bw_ratio = 2.0 ** (frac_oct / 2.0)
    for k, fc in enumerate(freqs_hz):
        lo = fc / bw_ratio
        hi = fc * bw_ratio
        mask = (fft_f >= lo) & (fft_f <= hi)
        if not np.any(mask):
            idx = int(np.argmin(np.abs(fft_f - fc)))
            p = spec[idx]
        else:
            p = float(np.mean(spec[mask]))
        out_db[k] = 10.0 * math.log10(max(p, 1e-18))
    return out_db


def biquad_from_params(kind: str, f0: float, q: float, gain_db: float) -> tuple[float, float, float, float, float]:
    """Audio EQ Cookbook normalized biquad (a0 = 1) -> (b0, b1, b2, a1, a2)."""
    f0 = float(np.clip(f0, 80.0, 18000.0))
    q = float(np.clip(q, 0.35, 8.0))
    gain_db = float(np.clip(gain_db, -24.0, 18.0))
    w0 = 2.0 * math.pi * f0 / FS_OUT
    cos_w = math.cos(w0)
    sin_w = math.sin(w0)
    alpha = sin_w / (2.0 * q)
    a_amp = 10.0 ** (gain_db / 40.0)

    if kind == "highshelf":
        sq = 2.0 * math.sqrt(a_amp) * alpha
        b0 = a_amp * ((a_amp + 1.0) + (a_amp - 1.0) * cos_w + sq)
        b1 = -2.0 * a_amp * ((a_amp - 1.0) + (a_amp + 1.0) * cos_w)
        b2 = a_amp * ((a_amp + 1.0) + (a_amp - 1.0) * cos_w - sq)
        a0 = (a_amp + 1.0) - (a_amp - 1.0) * cos_w + sq
        a1 = 2.0 * ((a_amp - 1.0) - (a_amp + 1.0) * cos_w)
        a2 = (a_amp + 1.0) - (a_amp - 1.0) * cos_w - sq
    elif kind == "lowshelf":
        sq = 2.0 * math.sqrt(a_amp) * alpha
        b0 = a_amp * ((a_amp + 1.0) - (a_amp - 1.0) * cos_w + sq)
        b1 = 2.0 * a_amp * ((a_amp - 1.0) - (a_amp + 1.0) * cos_w)
        b2 = a_amp * ((a_amp + 1.0) - (a_amp - 1.0) * cos_w - sq)
        a0 = (a_amp + 1.0) + (a_amp - 1.0) * cos_w + sq
        a1 = -2.0 * ((a_amp - 1.0) + (a_amp + 1.0) * cos_w)
        a2 = (a_amp + 1.0) + (a_amp - 1.0) * cos_w - sq
    elif kind == "peak":
        b0 = 1.0 + alpha * a_amp
        b1 = -2.0 * cos_w
        b2 = 1.0 - alpha * a_amp
        a0 = 1.0 + alpha / a_amp
        a1 = -2.0 * cos_w
        a2 = 1.0 - alpha / a_amp
    else:
        raise ValueError(f"Unknown kind: {kind}")
    return (b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0)


def fit_single_biquad(
    freqs_hz: np.ndarray,
    target_db: np.ndarray,
    kind: str,
    init_params: tuple[float, float, float],
    bounds_lo: tuple[float, float, float],
    bounds_hi: tuple[float, float, float],
    weights: np.ndarray,
) -> tuple[dict, float]:
    """Fit one Audio EQ Cookbook biquad (log_f0, q, gain_db) to target_db."""
    w = 2.0 * math.pi * freqs_hz / FS_OUT

    def residual(p):
        f0 = math.exp(p[0])
        b0, b1, b2, a1, a2 = biquad_from_params(kind, f0, p[1], p[2])
        _, h = freqz([b0, b1, b2], [1.0, a1, a2], worN=w)
        mag_db = 20.0 * np.log10(np.maximum(np.abs(h), 1e-12))
        return weights * (mag_db - target_db)

    res = least_squares(
        residual,
        x0=[math.log(init_params[0]), init_params[1], init_params[2]],
        bounds=(
            [math.log(bounds_lo[0]), bounds_lo[1], bounds_lo[2]],
            [math.log(bounds_hi[0]), bounds_hi[1], bounds_hi[2]],
        ),
        max_nfev=2000,
    )
    f0_opt = float(math.exp(res.x[0]))
    q_opt = float(res.x[1])
    g_opt = float(res.x[2])
    b0, b1, b2, a1, a2 = biquad_from_params(kind, f0_opt, q_opt, g_opt)
    _, h = freqz([b0, b1, b2], [1.0, a1, a2], worN=w)
    mag_db = 20.0 * np.log10(np.maximum(np.abs(h), 1e-12))
    rms_err = float(np.sqrt(np.mean((mag_db - target_db) ** 2)))
    return {
        "kind": kind,
        "f0_hz": round(f0_opt, 1),
        "q": round(q_opt, 3),
        "gain_db": round(g_opt, 2),
        "b0": b0, "b1": b1, "b2": b2, "a1": a1, "a2": a2,
        "rms_err_db": round(rms_err, 3),
    }, rms_err


def main():
    freqs = np.geomspace(150.0, 14000.0, 128)
    # Emphasize speech/localization band (300 Hz - 11 kHz)
    weights = np.where((freqs >= 300.0) & (freqs <= 11000.0), 1.0, 0.55)
    # Normalize all curves to low-frequency (150-300 Hz) FC median so LF is flat
    fc_i, _ = load_hrir_48k("elev0/H0e000a.wav")
    fc_db_raw = smooth_mag_db(fc_i, freqs)
    lf_ref = float(np.mean(fc_db_raw[(freqs >= 150.0) & (freqs <= 350.0)]))

    speakers = [
        ("FC",  0.0,   0.0,  "elev0/H0e000a.wav",  None),
        ("FL",  30.0,  0.0,  "elev0/H0e030a.wav",  None),
        ("SL",  90.0,  0.0,  "elev0/H0e090a.wav",  None),
        ("BL",  135.0, 0.0,  "elev0/H0e135a.wav",  None),
        ("TFL", 30.0,  35.0, "elev30/H30e030a.wav", "elev40/H40e032a.wav"),
    ]

    result = {
        "dataset": "MIT Media Lab KEMAR diffuse-field equalized HRIR (Gardner & Martin, 1994)",
        "url": "https://sound.media.mit.edu/resources/KEMAR/diffuse.zip",
        "fs_hz": FS_OUT,
        "freqs_hz": [round(float(f), 2) for f in freqs],
        "speakers": {},
    }

    print(f"{'Spk':4s} {'Az':>4s} {'El':>4s} {'ITD_Wood':>9s} {'ITD_KEMAR':>10s} {'Ipsi_Fit':>9s} {'Contra_Fit':>11s}")
    print("-" * 62)

    for name, az, el, p1, p2 in speakers:
        i1, c1 = load_hrir_48k(p1)
        if p2 is not None:
            i2, c2 = load_hrir_48k(p2)
            # Align & average magnitude-smoothly (50/50 for +30/+40 -> +35 deg)
            ipsi_db = 0.5 * (smooth_mag_db(i1, freqs) + smooth_mag_db(i2, freqs)) - lf_ref
            contra_db = 0.5 * (smooth_mag_db(c1, freqs) + smooth_mag_db(c2, freqs)) - lf_ref
            itd_kemar = 0.5 * (measure_hrir_itd_us(i1, c1) + measure_hrir_itd_us(i2, c2))
        else:
            ipsi_db = smooth_mag_db(i1, freqs) - lf_ref
            contra_db = smooth_mag_db(c1, freqs) - lf_ref
            itd_kemar = measure_hrir_itd_us(i1, c1)

        # Normalize per-speaker LF (150-250 Hz) gently to keep bass balanced
        lf_i = float(np.mean(ipsi_db[freqs <= 250.0]))
        lf_c = float(np.mean(contra_db[freqs <= 250.0]))
        ipsi_norm = ipsi_db - lf_i
        contra_norm = contra_db - lf_c

        itd_wood = woodworth_itd_us(az, el)

        if name == "FC":
            ipsi_fit, e_i = fit_single_biquad(
                freqs, ipsi_norm, "peak", (2800.0, 1.0, 0.0), (500.0, 0.4, -10.0), (10000.0, 4.0, 10.0), weights
            )
            contra_fit, e_c = ipsi_fit, e_i
            itd_kemar = 0.0
        elif name == "TFL":
            # Height cue: capture the ~6-9 kHz Blauert pinna elevation boost
            ipsi_fit, e_i = fit_single_biquad(
                freqs, ipsi_norm, "peak", (7200.0, 1.4, 5.5), (3000.0, 0.45, -12.0), (11000.0, 5.0, 14.0), weights
            )
            # Second peak/shelf captures the 9-12 kHz pinna elevation notch shift
            ipsi_fit2_target = ipsi_norm - (
                20.0 * np.log10(np.maximum(np.abs(freqz(
                    [ipsi_fit["b0"], ipsi_fit["b1"], ipsi_fit["b2"]],
                    [1.0, ipsi_fit["a1"], ipsi_fit["a2"]],
                    worN=2.0 * math.pi * freqs / FS_OUT
                )[1]), 1e-12))
            )
            ipsi_fit2, _ = fit_single_biquad(
                freqs, ipsi_fit2_target, "highshelf", (9500.0, 0.9, -6.0), (5000.0, 0.5, -14.0), (13000.0, 3.0, 6.0), weights
            )
            ipsi_fit["stage2"] = ipsi_fit2
            # Recompute combined RMS error
            w_rad = 2.0 * math.pi * freqs / FS_OUT
            _, h1 = freqz([ipsi_fit["b0"], ipsi_fit["b1"], ipsi_fit["b2"]], [1.0, ipsi_fit["a1"], ipsi_fit["a2"]], worN=w_rad)
            _, h2 = freqz([ipsi_fit2["b0"], ipsi_fit2["b1"], ipsi_fit2["b2"]], [1.0, ipsi_fit2["a1"], ipsi_fit2["a2"]], worN=w_rad)
            e_i = float(np.sqrt(np.mean((20.0 * np.log10(np.maximum(np.abs(h1 * h2), 1e-12)) - ipsi_norm) ** 2)))
            ipsi_fit["rms_err_db"] = round(e_i, 3)
            contra_fit, e_c = fit_single_biquad(
                freqs, contra_norm, "highshelf", (1800.0, 0.707, -8.0), (400.0, 0.4, -20.0), (6000.0, 2.0, -1.0), weights
            )
        elif name == "BL":
            # Rear dimming: capture 3.5-6 kHz rear pinna shadow notch + HF tilt
            ipsi_fit, e_i = fit_single_biquad(
                freqs, ipsi_norm, "peak", (4600.0, 1.4, -8.0), (2500.0, 0.5, -16.0), (7500.0, 5.0, 4.0), weights
            )
            ipsi_fit2_target = ipsi_norm - (
                20.0 * np.log10(np.maximum(np.abs(freqz(
                    [ipsi_fit["b0"], ipsi_fit["b1"], ipsi_fit["b2"]],
                    [1.0, ipsi_fit["a1"], ipsi_fit["a2"]],
                    worN=2.0 * math.pi * freqs / FS_OUT
                )[1]), 1e-12))
            )
            ipsi_fit2, _ = fit_single_biquad(
                freqs, ipsi_fit2_target, "lowshelf", (1200.0, 0.7, 2.5), (400.0, 0.4, -6.0), (3500.0, 2.0, 8.0), weights
            )
            ipsi_fit["stage2"] = ipsi_fit2
            w_rad = 2.0 * math.pi * freqs / FS_OUT
            _, h1 = freqz([ipsi_fit["b0"], ipsi_fit["b1"], ipsi_fit["b2"]], [1.0, ipsi_fit["a1"], ipsi_fit["a2"]], worN=w_rad)
            _, h2 = freqz([ipsi_fit2["b0"], ipsi_fit2["b1"], ipsi_fit2["b2"]], [1.0, ipsi_fit2["a1"], ipsi_fit2["a2"]], worN=w_rad)
            e_i = float(np.sqrt(np.mean((20.0 * np.log10(np.maximum(np.abs(h1 * h2), 1e-12)) - ipsi_norm) ** 2)))
            ipsi_fit["rms_err_db"] = round(e_i, 3)
            contra_fit, e_c = fit_single_biquad(
                freqs, contra_norm, "highshelf", (1400.0, 0.707, -12.0), (400.0, 0.4, -22.0), (5000.0, 2.0, -2.0), weights
            )
        else:
            ipsi_fit, e_i = fit_single_biquad(
                freqs, ipsi_norm, "highshelf", (3000.0, 0.707, 1.5), (600.0, 0.4, -10.0), (10000.0, 2.5, 10.0), weights
            )
            contra_fit, e_c = fit_single_biquad(
                freqs, contra_norm, "highshelf", (1500.0, 0.707, -10.0), (400.0, 0.4, -22.0), (5000.0, 2.0, -1.0), weights
            )

        print(f"{name:4s} {az:4.0f} {el:4.0f} {itd_wood:7.1f}us {itd_kemar:8.1f}us {e_i:7.2f}dB {e_c:9.2f}dB")

        result["speakers"][name] = {
            "az_deg": az,
            "el_deg": el,
            "itd_woodworth_us": round(itd_wood, 1),
            "itd_kemar_us": round(itd_kemar, 1),
            "itd_design_samples_48k": round(itd_wood * 1e-6 * FS_OUT, 3),
            "kemar_ipsi_db": [round(float(v), 3) for v in ipsi_norm],
            "kemar_contra_db": [round(float(v), 3) for v in contra_norm],
            "ipsi_biquad": ipsi_fit,
            "contra_biquad": contra_fit,
        }

    out_path = Path(__file__).resolve().parent / "kemar_fitted_hrtf.json"
    out_path.write_text(json.dumps(result, indent=2))
    print(f"\nSaved {out_path}")

    print("\n--- Fitted Biquad Summary ---")
    for name, sp in result["speakers"].items():
        ip, ct = sp["ipsi_biquad"], sp["contra_biquad"]
        print(f"{name:3s} IPSI   ({ip['kind']:9s}): f0={ip['f0_hz']:7.1f} Hz  Q={ip['q']:.3f}  G={ip['gain_db']:+6.2f} dB  err={ip['rms_err_db']:.2f} dB")
        print(f"{name:3s} CONTRA ({ct['kind']:9s}): f0={ct['f0_hz']:7.1f} Hz  Q={ct['q']:.3f}  G={ct['gain_db']:+6.2f} dB  err={ct['rms_err_db']:.2f} dB")


if __name__ == "__main__":
    main()
