#!/usr/bin/env python3
"""Tier 4: Generate 2-panel ISO 226:2023 dynamic loudness verification PNG chart."""
import ctypes
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from verify_loudness import (
    SP1_LOUDNESS_APPLE, SP1_LOUDNESS_FULL,
    LoudnessState, iso226_diff_target, load_lib, measure_ir_mag_db,
)


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    so_path = os.path.join(root, "build", "libsp1_loudness.so")
    out_path = os.path.join(root, "reports", "loudness-iso226-analysis.png")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    lib = load_lib(so_path)

    freqs = np.geomspace(20.0, 20000.0, 600)
    vols = [-5, -10, -15, -20, -25, -30]
    colors = ["#4c78a8", "#54a24b", "#f58518", "#e45756", "#b279a2", "#1f2937"]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 8.2), dpi=150)
    fig.patch.set_facecolor("white")

    # Panel 1: Exact ISO 226:2023 differential contours (dashed) vs compiled C M4F filter (solid)
    ax1.set_xscale("log")
    for v, col in zip(vols, colors):
        target = iso226_diff_target(freqs, float(v), 80.0)
        mag_c, _, _ = measure_ir_mag_db(lib, SP1_LOUDNESS_FULL, float(v), freqs)
        rmse = float(np.sqrt(np.mean((mag_c[(freqs >= 30.0) & (freqs <= 16000.0)] -
                                      target[(freqs >= 30.0) & (freqs <= 16000.0)]) ** 2)))
        ax1.plot(freqs, target, linestyle="--", linewidth=1.3, color=col, alpha=0.75)
        ax1.plot(freqs, mag_c, linestyle="-", linewidth=1.9, color=col,
                 label=f"V = {v:3d} dB  (RMSE {rmse:.2f} dB)")

    # Reference 0 dB line
    ax1.axhline(0.0, color="#6b7280", linewidth=0.9, linestyle=":")
    ax1.axvspan(20.0, 30.0, color="#f3f4f6", alpha=0.8)
    ax1.axvspan(12500.0, 20000.0, color="#f3f4f6", alpha=0.8)
    ax1.text(14000, -1.7, "Ext.\n>12.5 kHz", fontsize=7.5, color="#6b7280", ha="left")
    ax1.set_xlim(20.0, 20000.0)
    ax1.set_ylim(-2.5, 18.0)
    ax1.set_xticks([20, 31.5, 63, 125, 250, 500, 1000, 2000, 4000, 8000, 12500, 20000])
    ax1.set_xticklabels(["20", "31.5", "63", "125", "250", "500", "1k", "2k", "4k", "8k", "12.5k", "20k"])
    ax1.set_ylabel("Compensation Gain (dB)")
    ax1.set_title("SP-1 Dynamic Loudness: Compiled C 2-Biquad Filter (solid) vs. Exact ISO 226:2023 (dashed) — L_ref = 80 phon",
                  fontsize=11, fontweight="bold", pad=10)
    ax1.grid(True, which="both", linestyle=":", linewidth=0.5, alpha=0.7)
    ax1.legend(loc="upper right", fontsize=8.2, ncol=2, frameon=True, facecolor="white", framealpha=0.92)

    # Panel 2: Boost curves + Zero-Clipping Headroom Envelope vs Volume Attenuation
    v_sweep = np.linspace(-40.0, 0.0, 161)
    full_bass, full_treb, full_pk = [], [], []
    apple_bass, apple_treb, apple_pk = [], [], []
    eval_pts = np.array([40.0, 12500.0])

    for v in v_sweep:
        mf, _, pf = measure_ir_mag_db(lib, SP1_LOUDNESS_FULL, float(v), eval_pts)
        ma, _, pa = measure_ir_mag_db(lib, SP1_LOUDNESS_APPLE, float(v), eval_pts)
        full_bass.append(mf[0]); full_treb.append(mf[1]); full_pk.append(pf)
        apple_bass.append(ma[0]); apple_treb.append(ma[1]); apple_pk.append(pa)

    full_pk = np.array(full_pk)
    apple_pk = np.array(apple_pk)

    ax2.plot(v_sweep, full_bass, color="#e45756", linewidth=2.0, label="FULL Bass (40 Hz) — 1.0x ISO 226:2023")
    ax2.plot(v_sweep, full_treb, color="#f58518", linewidth=1.8, linestyle="-.", label="FULL Treble (12.5 kHz)")
    ax2.plot(v_sweep, apple_bass, color="#4c78a8", linewidth=2.0, label="APPLE Bass (40 Hz) — 0.65x (cap +12 dB)")
    ax2.plot(v_sweep, apple_treb, color="#54a24b", linewidth=1.8, linestyle="-.", label="APPLE Treble (12.5 kHz)")

    # Zero-clipping envelope: V + peak_boost(V)
    ax2.plot(v_sweep, v_sweep + full_pk, color="#111827", linewidth=2.0, linestyle="--",
             label="Zero-Clipping Margin: V + peak_boost(V) <= 0 dB")
    ax2.axhline(0.0, color="#6b7280", linewidth=0.9, linestyle=":")
    ax2.fill_between(v_sweep, 0.0, 20.0, color="#fee2e2", alpha=0.25)
    ax2.text(-39.0, 17.5, "No-clip ceiling = 0 dBFS", fontsize=7.5, color="#991b1b")

    ax2.set_xlim(-40.0, 0.0)
    ax2.set_ylim(-25.0, 20.0)
    ax2.set_xlabel("Volume Attenuation V (dB relative to 0 dBFS / 80 phon reference)")
    ax2.set_ylabel("Gain / Headroom Margin (dB)")
    ax2.set_title("Bass/Treble Boost Ergonomics (FULL vs. APPLE 0.65x) & Guaranteed Zero-Clipping Envelope",
                  fontsize=11, fontweight="bold", pad=10)
    ax2.grid(True, linestyle=":", linewidth=0.5, alpha=0.7)
    ax2.legend(loc="lower right", fontsize=8.0, frameon=True, facecolor="white", framealpha=0.92)

    plt.tight_layout(h_pad=2.2)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    sz_kb = os.path.getsize(out_path) / 1024.0
    print(f"=== Tier 4: Saved {out_path} ({sz_kb:.1f} KB) ===")
    assert sz_kb < 2048.0, f"PNG too large: {sz_kb:.1f} KB"


if __name__ == "__main__":
    main()
