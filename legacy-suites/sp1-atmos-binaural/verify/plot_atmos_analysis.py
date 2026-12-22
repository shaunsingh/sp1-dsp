#!/usr/bin/env python3
"""Tier 4: 3-Panel Publication Analysis Chart (reports/atmos-binaural-analysis.png).

Panel 1: Per-angle binaural ITD & high-band ILD (6-9 kHz) vs MIT KEMAR p_true
Panel 2: Front (FL) vs Rear (BL) vs Overhead (TFL) spectral pinna cues + LFE 120 Hz LPF
Panel 3: Full 64 MHz Cortex-M4F cycle stack (8-ch Atmos + 2-ch ASRC + 10-band PEQ vs 85,333)
"""
import ctypes
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import butter, freqz

ROOT = Path(__file__).resolve().parent.parent
OUT_PNG = ROOT / "reports" / "atmos-binaural-analysis.png"
LIB_PATH = Path("/tmp/libsp1_atmos.so")
FS = 48000


class AtmosState(ctypes.Structure):
    _fields_ = [("raw", ctypes.c_uint8 * 24576)]


def render_ir_mag_db(lib, layout: int, ch: int, freqs: np.ndarray) -> np.ndarray:
    s = AtmosState()
    lib.sp1_atmos_init(ctypes.byref(s))
    lib.sp1_atmos_set_layout(ctypes.byref(s), layout)
    lib.sp1_atmos_set_mode(ctypes.byref(s), 1)  # NEAR
    z = np.zeros((128, 8), dtype=np.float32)
    zo = np.zeros((128, 2), dtype=np.float32)
    lib.sp1_atmos_process_f32_to_stereo(ctypes.byref(s), z.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), zo.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 128)
    x = np.zeros((1024, 8), dtype=np.float32)
    x[0, ch] = 1.0
    y = np.zeros((1024, 2), dtype=np.float32)
    lib.sp1_atmos_process_f32_to_stereo(ctypes.byref(s), x.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), y.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 1024)
    n_fft = 4096
    spec = np.abs(np.fft.rfft(y[:256, 0].astype(np.float64), n=n_fft))
    ff = np.fft.rfftfreq(n_fft, d=1.0 / FS)
    db = 20.0 * np.log10(np.maximum(np.interp(freqs, ff, spec), 1e-12))
    return db - np.mean(db[(freqs >= 200) & (freqs <= 500)])


def main():
    kemar = json.loads((ROOT / "verify" / "kemar_fitted_hrtf.json").read_text())
    psycho = json.loads((ROOT / "verify" / "atmos_psycho_results.json").read_text())
    m4f = json.loads((ROOT / "verify" / "atmos_m4f_metrics.json").read_text())

    lib = ctypes.CDLL(str(LIB_PATH))
    lib.sp1_atmos_init.argtypes = [ctypes.POINTER(AtmosState)]
    lib.sp1_atmos_set_layout.argtypes = [ctypes.POINTER(AtmosState), ctypes.c_int]
    lib.sp1_atmos_set_mode.argtypes = [ctypes.POINTER(AtmosState), ctypes.c_int]
    lib.sp1_atmos_process_f32_to_stereo.argtypes = [
        ctypes.POINTER(AtmosState), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.c_size_t
    ]

    plt.rcParams.update({
        "figure.facecolor": "#0f172a",
        "axes.facecolor": "#1e293b",
        "axes.edgecolor": "#475569",
        "axes.labelcolor": "#e2e8f0",
        "text.color": "#f8fafc",
        "xtick.color": "#cbd5e1",
        "ytick.color": "#cbd5e1",
        "grid.color": "#334155",
        "font.size": 9.5,
    })

    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.9), dpi=140)
    fig.subplots_adjust(wspace=0.28, left=0.055, right=0.98, top=0.83, bottom=0.15)
    fig.suptitle(
        "SP-1 8-Channel Atmos (7.1 & 5.1.2) Binaural Renderer — Measured HRTF Fit & Cortex-M4F Budget",
        fontsize=13, fontweight="bold", y=0.95, color="#f8fafc",
    )

    # Panel 1: Per-angle ITD vs Woodworth & MIT KEMAR p_true
    ax = axes[0]
    names = ["FC\n0°/0°", "FL\n±30°/0°", "TFL\n±30°/+35°", "BL\n±135°/0°", "SL\n±90°/0°"]
    keys = ["FC", "FL", "TFL", "BL", "SL"]
    x_pos = np.arange(len(keys))
    w = 0.26
    itd_c = [psycho["itd"][k]["meas_us"] for k in keys]
    itd_k = [psycho["itd"][k]["apple_us"] for k in keys]
    itd_w = [psycho["itd"][k]["wood_us"] for k in keys]
    ax.bar(x_pos - w, itd_w, width=w, color="#64748b", label="Woodworth Model")
    ax.bar(x_pos, itd_k, width=w, color="#38bdf8", label="Apple HRTFHQ (p_true)")
    ax.bar(x_pos + w, itd_c, width=w, color="#22c55e", label="SP-1 C11 Renderer")
    ax.set_xticks(x_pos)
    ax.set_xticklabels(names)
    ax.set_ylabel("ITD (µs)")
    ax.set_title("1. Per-Angle ITD vs Apple HRTFHQ", fontweight="bold", pad=10)
    ax.grid(axis="y", alpha=0.5)
    ax.legend(fontsize=8, loc="upper left", facecolor="#0f172a", edgecolor="#475569")

    # Panel 2: Front (FL) vs Rear (BL) vs Overhead (TFL) pinna cues + LFE 120 Hz LPF
    ax = axes[1]
    freqs = np.array(kemar["freqs_hz"])
    m_fl = render_ir_mag_db(lib, 1, 0, freqs)
    m_bl = render_ir_mag_db(lib, 1, 4, freqs)
    m_tfl = render_ir_mag_db(lib, 2, 6, freqs)
    ax.semilogx(freqs, m_fl, color="#38bdf8", lw=2.0, label="FL (±30° / 0°)")
    ax.semilogx(freqs, m_bl, color="#f59e0b", lw=2.0, label="BL (±135° rear dim)")
    ax.semilogx(freqs, m_tfl, color="#a855f7", lw=2.2, label="TFL (±30°/+35° height)")
    b, a = butter(2, 120.0 / 24000.0, btype="low")
    _, h_lfe = freqz(b, a, worN=np.geomspace(20, 14000, 200), fs=FS)
    ax.semilogx(np.geomspace(20, 14000, 200), 20.0 * np.log10(np.maximum(np.abs(h_lfe), 1e-4)),
                color="#ef4444", ls="--", lw=1.6, label="LFE 120 Hz LPF")
    ax.axvspan(4500, 7000, color="#f59e0b", alpha=0.09)
    ax.axvspan(6000, 9000, color="#a855f7", alpha=0.10)
    ax.set_xlim(40, 14000)
    ax.set_ylim(-28, 12)
    ax.set_xlabel("Frequency (Hz)")
    ax.set_ylabel("Magnitude (dB, LF-norm)")
    ax.set_title("2. Pinna Front/Rear/Height & LFE LPF", fontweight="bold", pad=10)
    ax.grid(True, which="both", alpha=0.4)
    ax.legend(fontsize=7.6, loc="lower left", facecolor="#0f172a", edgecolor="#475569")

    # Panel 3: Full 64 MHz Cortex-M4F Cycle Stack vs 85,333-cycle deadline
    ax = axes[2]
    bmap = {(r["layout"], r["mode"]): r["cycles"] for r in m4f["benchmarks"]}
    cfgs = [
        ("7.1\nOFF",   bmap[("7.1", "OFF")]),
        ("5.1\nMID",   bmap[("5.1", "MID")]),
        ("7.1\nMID",   bmap[("7.1", "MID")]),
        ("5.1.2\nFAR", bmap[("5.1.2", "FAR")]),
    ]
    labels = [c[0] for c in cfgs]
    atmos_vals = np.array([c[1] for c in cfgs])
    asrc_vals = np.full(len(cfgs), m4f["asrc_cycles"])
    peq_vals = np.full(len(cfgs), m4f["peq_cycles"])
    x3 = np.arange(len(cfgs))
    ax.bar(x3, atmos_vals, width=0.55, color="#22c55e", label="8-ch Atmos Binaural")
    ax.bar(x3, asrc_vals, width=0.55, bottom=atmos_vals, color="#38bdf8", label="2-ch ASRC (26.6k)")
    ax.bar(x3, peq_vals, width=0.55, bottom=atmos_vals + asrc_vals, color="#a855f7", label="10-band PEQ (25.5k)")
    ax.axhline(85333, color="#ef4444", ls="--", lw=1.8, label="64 MHz Budget (85,333)")
    for i, tot in enumerate(atmos_vals + asrc_vals + peq_vals):
        ax.text(i, tot - 3200, f"{tot/1000:.1f}k\n({tot/85333*100:.1f}%)",
                ha="center", va="top", fontsize=7.6, color="#f8fafc", fontweight="bold")
    ax.set_xticks(x3)
    ax.set_xticklabels(labels)
    ax.set_ylim(0, 99000)
    ax.set_ylabel("Cortex-M4F Cycles / 64-Frame Block")
    ax.set_title("3. Full Pipeline Budget @ 64 MHz", fontweight="bold", pad=10)
    ax.grid(axis="y", alpha=0.5)
    ax.legend(fontsize=7.6, loc="lower right", facecolor="#0f172a", edgecolor="#475569")

    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT_PNG, dpi=140)
    sz_kb = OUT_PNG.stat().st_size / 1024.0
    print(f"Saved {OUT_PNG} ({sz_kb:.1f} KB)")
    assert OUT_PNG.stat().st_size < 2 * 1024 * 1024


if __name__ == "__main__":
    main()
