#!/usr/bin/env python3
"""
Generate publication-grade 3-panel PNG chart for SP-1 Spatial Upmixer:
  1. Mono-signal frequency response neutrality (20 Hz - 20 kHz)
  2. Hard-panned binaural ILD (dB vs freq) + early impulse response (ITD + FDN)
  3. Cortex-M4F cycle budget stacked bar vs. 85,333-cycle 64 MHz deadline
"""
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PSYCHO_JSON = "/tmp/spatial_psycho_metrics.json"
M4F_JSON = "/tmp/spatial_m4f_metrics.json"
OUT_PNG = os.path.join(ROOT, "reports", "spatial-upmix-analysis.png")


def main():
    with open(PSYCHO_JSON) as f:
        pm = json.load(f)
    with open(M4F_JSON) as f:
        mm = json.load(f)

    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 9.5,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.25,
        "grid.linestyle": "--",
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    fig = plt.figure(figsize=(14.5, 5.4), dpi=160)
    gs = fig.add_gridspec(1, 3, width_ratios=[1.1, 1.25, 1.1], wspace=0.28, left=0.055, right=0.985, top=0.77, bottom=0.13)

    fig.suptitle(
        "Teenage Engineering SP-1  ·  Cortex-M4F Stereo-to-Spatial Upmixer Verification (48 kHz / 64 MHz)",
        fontsize=13, fontweight="bold", y=0.95,
    )
    fig.text(
        0.5, 0.885,
        f"Pure C11 · Zero malloc · .data/.bss = 0 B · State = {mm['state_size_b']:,} B · Stack = {mm['sizes']['worst_stack_b']} B · ARM vs Host ≤ {max(v['arm_vs_host_lsb24'] for v in mm['modes'].values()):.3f} LSB24",
        ha="center", fontsize=9.2, color="#444444",
    )

    colors = {
        "OFF": "#6b7280",
        "CROSSFEED": "#2563eb",
        "STUDIO": "#059669",
        "SPATIAL": "#d97706",
    }

    # Panel 1: Mono Vocal FR Neutrality
    ax1 = fig.add_subplot(gs[0, 0])
    freqs = np.array(pm["mono_fr"]["freqs"])
    for mode in ["OFF", "CROSSFEED", "STUDIO", "SPATIAL"]:
        y = np.array(pm["mono_fr"][mode])
        lw = 2.2 if mode != "OFF" else 1.5
        ls = "--" if mode == "OFF" else "-"
        rip = pm["mono_ripple_db"][mode]
        ax1.semilogx(freqs, y, color=colors[mode], linewidth=lw, linestyle=ls, label=f"{mode} (ripple {rip:.4f} dB)")
    ax1.axvspan(200, 4000, color="#10b981", alpha=0.08, label="Vocal band (0.2–4 kHz)")
    ax1.set_title("1. Mono FR Neutrality\n(Zero Comb-Filter Hollowing)")
    ax1.set_xlabel("Frequency (Hz)")
    ax1.set_ylabel("Magnitude (dB)")
    ax1.set_xlim(20, 20000)
    ax1.set_ylim(-2.5, 2.5)
    ax1.legend(loc="lower left", fontsize=7.8, frameon=True, framealpha=0.92)

    # Panel 2: Split top=ILD vs freq, bottom=Hard-panned IR (ITD + early reflections)
    gs2 = gs[0, 1].subgridspec(2, 1, hspace=0.45)
    ax2a = fig.add_subplot(gs2[0, 0])
    for mode in ["CROSSFEED", "STUDIO", "SPATIAL"]:
        fb = np.array(pm["binaural"][mode]["ild_freqs"])
        ild = np.array(pm["binaural"][mode]["ild_curve"])
        itd_us = pm["binaural"][mode]["itd_us"]
        ax2a.semilogx(fb, ild, color=colors[mode], linewidth=1.9, label=f"{mode} (ITD {itd_us:.0f} µs)")
    ax2a.set_title("2. Hard-Panned Binaural ILD & Early IR\n(Woodworth ±30° = 261 µs · Brown-Duda Shelf)")
    ax2a.set_ylabel("ILD L−R (dB)")
    ax2a.set_xlim(180, 20000)
    ax2a.set_ylim(-5, 38)
    ax2a.legend(loc="upper left", fontsize=7.6, frameon=True, framealpha=0.92)

    ax2b = fig.add_subplot(gs2[1, 0])
    ir_l = np.array(pm["binaural"]["SPATIAL"]["ir_l_early"])
    ir_r = np.array(pm["binaural"]["SPATIAL"]["ir_r_early"])
    pk = max(np.max(np.abs(ir_l)), 1e-9)
    t_ms = np.arange(len(ir_l)) / 48.0
    ax2b.plot(t_ms, ir_l / pk, color="#1f2937", linewidth=1.15, label="Ipsilateral L (direct + FDN)")
    ax2b.plot(t_ms, ir_r / pk, color="#d97706", linewidth=1.15, alpha=0.92, label="Contralateral R (ITD + shadow)")
    ax2b.set_xlabel("Time (ms)")
    ax2b.set_ylabel("Norm. Amp")
    ax2b.set_xlim(0, 16)
    ax2b.set_ylim(-0.35, 1.12)
    ax2b.legend(loc="upper right", fontsize=7.4, frameon=True, framealpha=0.92)

    # Panel 3: Cortex-M4F Cycle Budget Stacked Bar
    ax3 = fig.add_subplot(gs[0, 2])
    mode_order = ["OFF", "CROSSFEED", "STUDIO", "SPATIAL"]
    x = np.arange(len(mode_order))
    asrc = np.full(len(mode_order), mm["asrc_cyc"])
    peq = np.full(len(mode_order), mm["peq_cyc"])
    spat = np.array([mm["modes"][m]["est_cycles"] for m in mode_order])
    budget = mm["budget_cyc"]

    ax3.bar(x, asrc, width=0.58, color="#334155", label=f"Kaiser 28-tap ASRC ({mm['asrc_cyc']:,})")
    ax3.bar(x, peq, width=0.58, bottom=asrc, color="#64748b", label=f"10-band DF2T PEQ ({mm['peq_cyc']:,})")
    ax3.bar(x, spat, width=0.58, bottom=asrc + peq, color=[colors[m] for m in mode_order], label="Spatial Upmixer")
    ax3.axhline(budget, color="#dc2626", linestyle="--", linewidth=1.8, label="64 MHz Deadline (85,333 cyc)")
    ax3.axhline(68200, color="#0f766e", linestyle=":", linewidth=1.4, label="80% DSP Cap (68,200 cyc)")

    totals = asrc + peq + spat
    for xi, tot, sc in zip(x, totals, spat):
        pct = tot / budget * 100.0
        ax3.text(xi, tot + 1300, f"{pct:.1f}%\n(+{sc:,})", ha="center", va="bottom", fontsize=7.6, fontweight="bold")

    ax3.set_title("3. Cortex-M4F Cycle Budget\n(64-Frame Block @ 48 kHz / 64 MHz)")
    ax3.set_xticks(x)
    ax3.set_xticklabels(mode_order, fontsize=8.8)
    ax3.set_ylabel("Estimated Cycles / Block")
    ax3.set_ylim(0, 99000)
    ax3.legend(loc="lower right", fontsize=7.1, frameon=True, framealpha=0.94)

    os.makedirs(os.path.dirname(OUT_PNG), exist_ok=True)
    fig.savefig(OUT_PNG, dpi=160)
    sz_kb = os.path.getsize(OUT_PNG) / 1024.0
    print(f"Saved {OUT_PNG} ({sz_kb:.1f} KB)")


if __name__ == "__main__":
    main()
