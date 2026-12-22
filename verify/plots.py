#!/usr/bin/env python3
import ctypes
import math
import pathlib
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

ROOT = pathlib.Path(__file__).resolve().parent.parent
PLOTS = ROOT / "plots"
PLOTS.mkdir(parents=True, exist_ok=True)
FS = 48000.0

# oxocarbon light palette (ibm carbon on pure white)
BG = "#ffffff"
FG = "#161616"
SUB = "#525252"
GRID = "#e0e0e0"
BLUE = "#0f62fe"
MAGENTA = "#ee5396"
TEAL = "#009d9a"
PURPLE = "#6929c4"
CYAN = "#1192e8"
RED = "#da1e28"
AQUA = "#3ddbd9"
VIOLET = "#8a3ffc"

plt.rcParams.update({
    "figure.facecolor": BG,
    "axes.facecolor": BG,
    "axes.edgecolor": SUB,
    "axes.linewidth": 0.9,
    "axes.labelcolor": FG,
    "text.color": FG,
    "xtick.color": FG,
    "ytick.color": FG,
    "xtick.labelsize": 9.5,
    "ytick.labelsize": 9.5,
    "axes.titlesize": 11.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 10,
    "legend.frameon": True,
    "legend.facecolor": BG,
    "legend.edgecolor": GRID,
    "legend.fontsize": 8.5,
    "font.family": "DejaVu Sans",
    "savefig.facecolor": BG,
    "savefig.edgecolor": BG,
})

def style_ax(ax, title=None, xlabel=None, ylabel=None):
    ax.set_facecolor(BG)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color(SUB)
    ax.spines["bottom"].set_color(SUB)
    ax.grid(True, which="major", linestyle="--", linewidth=0.6, color=GRID, alpha=0.95)
    ax.grid(True, which="minor", linestyle=":", linewidth=0.4, color=GRID, alpha=0.65)
    if title:
        ax.set_title(title, pad=8, color=FG)
    if xlabel:
        ax.set_xlabel(xlabel, color=SUB)
    if ylabel:
        ax.set_ylabel(ylabel, color=SUB)

def build_so(td):
    so = pathlib.Path(td) / "libsp1dsp.so"
    subprocess.check_call([
        "gcc", "-shared", "-fPIC", "-O2", "-std=c11",
        f"-I{ROOT}/dsp", f"-I{ROOT}/data",
        str(ROOT / "dsp/peq.c"),
        str(ROOT / "dsp/asrc.c"),
        str(ROOT / "dsp/codec.c"),
        str(ROOT / "dsp/spatial.c"),
        str(ROOT / "dsp/atmos.c"),
        str(ROOT / "dsp/loudness.c"),
        "-lm", "-o", str(so),
    ])
    return ctypes.CDLL(str(so))

def plot_peq(td):
    # extract exact preset + stock speaker eq responses directly via tiny c helper
    src = pathlib.Path(td) / "dumppeq.c"
    exe = pathlib.Path(td) / "dumppeq"
    src.write_text(r'''
#include <stdio.h>
#include <math.h>
#include "dsp.h"
#include "peq.h"
#include "dyson.h"

int main(void) {
    printf("NAMES\n");
    for (int s = 0; s < 4; s++) printf("%s\n", g_sp1_default_preset_names[s]);
    printf("PRESETS\n");
    for (int s = 0; s < 4; s++) {
        printf("S %d %.6f\n", s, g_sp1_default_presets[s].preamp_db);
        for (int b = 0; b < 10; b++) {
            sp1_biquad_f32_t bq;
            sp1_peq_design_biquad(&g_sp1_default_presets[s].bands[b], 48000.0f, &bq);
            printf("B %.9f %.9f %.9f %.9f %.9f\n", bq.b0, bq.b1, bq.b2, -bq.a1_neg, -bq.a2_neg);
        }
    }
    sp1_tas2505_bq_q23_t stk[5];
    sp1_tas2505_stock_speaker_eq(stk);
    printf("STOCK\n");
    for (int i = 0; i < 5; i++) {
        double n0 = stk[i].n0 / 8388608.0;
        double n1 = stk[i].n1 / 8388608.0;
        double n2 = stk[i].n2 / 8388608.0;
        double d1 = stk[i].d1 / 8388608.0;
        double d2 = stk[i].d2 / 8388608.0;
        printf("K %.12f %.12f %.12f %.12f %.12f\n", n0, 2.0*n1, n2, -2.0*d1, -d2);
    }
    return 0;
}
''')
    subprocess.check_call([
        "gcc", "-O2", "-std=c11", f"-I{ROOT}/dsp", f"-I{ROOT}/data",
        str(src), str(ROOT / "dsp/peq.c"), str(ROOT / "dsp/codec.c"), "-lm", "-o", str(exe)
    ])
    lines = subprocess.check_output([str(exe)], text=True).splitlines()
    freqs = np.logspace(np.log10(20.0), np.log10(20000.0), 1024)
    w = 2.0 * np.pi * freqs / FS
    z_inv = np.exp(-1j * w)
    z_inv2 = z_inv ** 2

    presets = []
    stock = []
    cur_p = None
    mode = None
    for l in lines:
        if l in ("NAMES", "PRESETS", "STOCK"):
            mode = l
            continue
        if mode == "PRESETS":
            if l.startswith("S "):
                if cur_p: presets.append(cur_p)
                cur_p = {"preamp": float(l.split()[2]), "bqs": []}
            elif l.startswith("B "):
                cur_p["bqs"].append([float(x) for x in l.split()[1:]])
        elif mode == "STOCK" and l.startswith("K "):
            stock.append([float(x) for x in l.split()[1:]])
    if cur_p: presets.append(cur_p)

    # double-precision bq reference for slot 0 error check
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.8), dpi=220,
                                   gridspec_kw={"height_ratios": [1.55, 1.0]},
                                   constrained_layout=True)
    labels = ["Slot 0: Crinacle DF Tilt + Bass (-2 dB)", "Slot 1: Harman OE 2018 (-3 dB)",
              "Slot 2: Crinacle IEF Neutral (-4 dB)", "Slot 3: Flat / Bypass (0 dB)"]
    colors = [BLUE, MAGENTA, TEAL, SUB]
    lstyles = ["-", "-", "-", "--"]
    for idx, pr in enumerate(presets):
        H = np.full_like(freqs, 10.0 ** (pr["preamp"] / 20.0), dtype=np.complex128)
        for b0, b1, b2, a1, a2 in pr["bqs"]:
            H *= (b0 + b1 * z_inv + b2 * z_inv2) / (1.0 + a1 * z_inv + a2 * z_inv2)
        db = 20.0 * np.log10(np.maximum(np.abs(H), 1e-12))
        ax1.semilogx(freqs, db, color=colors[idx], linestyle=lstyles[idx], linewidth=2.0, label=labels[idx])
    ax1.axhline(0.0, color=RED, linestyle=":", linewidth=0.9, alpha=0.7, label="0 dBFS ceiling")
    ax1.set_xlim(20, 20000)
    ax1.set_ylim(-16.0, 5.0)
    ax1.legend(loc="upper left", ncol=2)
    style_ax(ax1, "Dyson Zone 10-Band PEQ Presets (Compiled dsp/peq.c @ 48 kHz)", None, "Magnitude (dB)")

    H_stk = np.ones_like(freqs, dtype=np.complex128)
    for b0, b1, b2, a1, a2 in stock:
        H_stk *= (b0 + b1 * z_inv + b2 * z_inv2) / (1.0 + a1 * z_inv + a2 * z_inv2)
    stk_db = 20.0 * np.log10(np.maximum(np.abs(H_stk), 1e-12))
    ax2.semilogx(freqs, stk_db, color=PURPLE, linewidth=2.0, label="TAS2505 PRB_P3 Stock Speaker EQ (Q1.23, 5 biquads)")
    ax2.axhline(0.0, color=GRID, linewidth=0.8)
    ax2.set_xlim(20, 20000)
    ax2.set_ylim(-38, 4)
    ax2.legend(loc="lower right")
    style_ax(ax2, "TAS2505 Internal Speaker Excursion Protection EQ (Q1.23 @ 48 kHz)", "Frequency (Hz)", "Magnitude (dB)")
    fig.suptitle("SP-1 Equalizer & Speaker Protection Measurements", fontsize=13.5, fontweight="bold", color=FG)
    fig.savefig(PLOTS / "peq.png")
    plt.close(fig)

def plot_spatial(td):
    src = pathlib.Path(td) / "dumpspat.c"
    exe = pathlib.Path(td) / "dumpspat"
    src.write_text(r'''
#include <stdio.h>
#include "spatial.h"
#define N 76800
static sp1_spatial_state_t s;
static float in[N * 2], out[N * 2];
int main(void) {
    for (int mode = 0; mode < 4; mode++) {
        sp1_spatial_init(&s);
        sp1_spatial_set_mode(&s, (sp1_spatial_mode_t)mode);
        // prime coherence tracker with a decorrelated stereo burst so fdn/amb are active
        for (int b = 0; b < 64; b++) {
            float wbuf[128];
            for (int i = 0; i < 64; i++) {
                float t = (float)(b * 64 + i) / 48000.0f;
                wbuf[i*2] = 0.0f;
                wbuf[i*2+1] = 0.0f;
                if (b < 20) {
                    wbuf[i*2] = (float)(0.25 * ((((b*64+i)*1103515245u+12345u)>>16)&0xFF) / 255.0 - 0.125);
                    wbuf[i*2+1] = (float)(0.25 * ((((b*64+i+777)*1103515245u+12345u)>>16)&0xFF) / 255.0 - 0.125);
                }
                (void)t;
            }
            sp1_spatial_process_stereo_block(&s, wbuf, out, 64);
        }
        // settle fdn tail with zeros before impulse
        for (int i = 0; i < N * 2; i++) in[i] = 0.0f;
        for (int off = 0; off < 32768; off += 64) {
            sp1_spatial_process_stereo_block(&s, &in[off*2], &out[off*2], 64);
        }
        // now measure actual impulse response with ambient/fdn active
        s.coh_r = 0.15f;
        s.pan_abs = 0.35f;
        in[0] = 1.0f;
        for (int off = 0; off < N; off += 64) {
            sp1_spatial_process_stereo_block(&s, &in[off*2], &out[off*2], 64);
        }
        printf("M %d\n", mode);
        for (int i = 0; i < N; i++) printf("%.8e %.8e\n", out[i*2], out[i*2+1]);
    }
    return 0;
}
''')
    subprocess.check_call([
        "gcc", "-O2", "-std=c11", f"-I{ROOT}/dsp",
        str(src), str(ROOT / "dsp/spatial.c"), "-lm", "-o", str(exe)
    ])
    raw = subprocess.check_output([str(exe)], text=True).splitlines()
    modes = {}
    cur = None
    for l in raw:
        if l.startswith("M "):
            cur = int(l.split()[1])
            modes[cur] = []
        else:
            a, b = l.split()
            modes[cur].append((float(a), float(b)))
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.8), dpi=220,
                                   gridspec_kw={"height_ratios": [1.3, 1.0]},
                                   constrained_layout=True)
    names = ["Off (Bypass)", "Crossfeed (BS2B)", "Studio (Stage FDN)", "Spatial (Concert Hall)"]
    cols = [SUB, TEAL, BLUE, MAGENTA]
    freqs = np.fft.rfftfreq(4096, 1.0 / FS)
    mask = (freqs >= 20) & (freqs <= 20000)
    for m in range(4):
        arr = np.array(modes[m])
        # clean direct+early window (first 256 samples < 7ms fdn tail), zero-padded to 4096
        h_ll = np.fft.rfft(arr[:256, 0], 4096)
        h_lr = np.fft.rfft(arr[:256, 1], 4096)
        tot_db = 10.0 * np.log10(np.maximum(np.abs(h_ll) ** 2 + np.abs(h_lr) ** 2, 1e-18))
        ax1.semilogx(freqs[mask], tot_db[mask], color=cols[m], linewidth=1.9,
                     linestyle="--" if m == 0 else "-", label=f"{names[m]} (L→L+R power)")
        if m == 1:
            ll_db = 20.0 * np.log10(np.maximum(np.abs(h_ll), 1e-9))
            ax1.semilogx(freqs[mask], ll_db[mask], color=TEAL, linewidth=1.3,
                         linestyle=":", alpha=0.85, label="Crossfeed (L→L direct)")
    ax1.set_xlim(20, 20000)
    ax1.set_ylim(-10, 8)
    ax1.legend(loc="lower left", ncol=2)
    style_ax(ax1, "Direct+Early Binaural Power Conservation (ir[:256], 48 kHz)", None, "Magnitude (dB)")

    t_ms = np.arange(0, 76800) / FS * 1000.0
    for m in (1, 2, 3):
        arr = np.array(modes[m])
        e = np.cumsum((arr[::-1, 0] ** 2 + arr[::-1, 1] ** 2))[::-1]
        edc = 10.0 * np.log10(np.maximum(e / max(e[0], 1e-30), 1e-12))
        ax2.plot(t_ms[::64], edc[::64], color=cols[m], linewidth=1.9, label=names[m])
    ax2.axhline(-60.0, color=RED, linestyle=":", linewidth=0.9, label="RT60 (-60 dB)")
    ax2.set_xlim(0, 400)
    ax2.set_ylim(-85, 3)
    ax2.legend(loc="upper right")
    style_ax(ax2, "Schroeder Energy Decay Curve (EDC / RT60 Envelope)", "Time (ms)", "Energy Decay (dB)")
    fig.suptitle("SP-1 Spatial Upmixer Measured Responses (Compiled dsp/spatial.c)", fontsize=13.5, fontweight="bold", color=FG)
    fig.savefig(PLOTS / "spatial.png")
    plt.close(fig)

def plot_atmos(td):
    src = pathlib.Path(td) / "dumpatm.c"
    exe = pathlib.Path(td) / "dumpatm"
    src.write_text(r'''
#include <stdio.h>
#include "atmos.h"
#define N 4096
static sp1_atmos_state_t s;
static float in8[N * 8], out2[N * 2];
static void prime_silence(void) {
    for (int i = 0; i < 128 * 8; i++) in8[i] = 0.0f;
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, 128);
}
int main(void) {
    // channels in 7.1: 0=FL, 2=FC, 3=LFE, 4=BL, 6=SL
    int chans71[] = {0, 2, 3, 4, 6};
    for (int k = 0; k < 5; k++) {
        sp1_atmos_init(&s);
        sp1_atmos_set_layout(&s, SP1_LAYOUT_7_1);
        sp1_atmos_set_mode(&s, SP1_ATMOS_MID);
        prime_silence();
        for (int i = 0; i < N * 8; i++) in8[i] = 0.0f;
        in8[chans71[k]] = 1.0f;
        sp1_atmos_process_f32_to_stereo(&s, in8, out2, N);
        printf("C %d\n", chans71[k]);
        for (int i = 0; i < N; i++) printf("%.8e %.8e\n", out2[i*2], out2[i*2+1]);
    }
    // 5.1.2 height TFL = slot 6 (prime 128 silent frames after set_layout to clear xfade_arm!)
    sp1_atmos_init(&s);
    sp1_atmos_set_layout(&s, SP1_LAYOUT_5_1_2);
    sp1_atmos_set_mode(&s, SP1_ATMOS_MID);
    prime_silence();
    for (int i = 0; i < N * 8; i++) in8[i] = 0.0f;
    in8[6] = 1.0f;
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, N);
    printf("C 99\n");
    for (int i = 0; i < N; i++) printf("%.8e %.8e\n", out2[i*2], out2[i*2+1]);
    return 0;
}
''')
    subprocess.check_call([
        "gcc", "-O2", "-std=c11", f"-I{ROOT}/dsp", f"-I{ROOT}/data",
        str(src), str(ROOT / "dsp/atmos.c"), "-lm", "-o", str(exe)
    ])
    raw = subprocess.check_output([str(exe)], text=True).splitlines()
    irs = {}
    cur = None
    for l in raw:
        if l.startswith("C "):
            cur = int(l.split()[1])
            irs[cur] = []
        else:
            a, b = l.split()
            irs[cur].append((float(a), float(b)))

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.8), dpi=220,
                                   gridspec_kw={"height_ratios": [1.45, 1.0]},
                                   constrained_layout=True)
    freqs = np.fft.rfftfreq(4096, 1.0 / FS)
    mask = (freqs >= 20) & (freqs <= 20000)
    hb_mask = (freqs >= 6000) & (freqs <= 14000)
    spec = [
        (0,  "FL (±30°, 0°)",    BLUE),
        (2,  "FC (0°, 0°)",      TEAL),
        (6,  "SL (±90°, 0°)",    CYAN),
        (4,  "BL (±135°, 0°)",   PURPLE),
        (99, "TFL (±30°, +35°)", MAGENTA),
        (3,  "LFE (120 Hz LPF)", RED),
    ]
    itd_labels, itd_vals, ild_vals = [], [], []
    up = 16
    for cid, label, col in spec:
        arr = np.array(irs[cid])
        # clean direct-sound window before 7ms fdn tail, zero-padded to 4096
        ir_l = arr[:256, 0]
        ir_r = arr[:256, 1]
        H_l = np.fft.rfft(ir_l, 4096)
        H_r = np.fft.rfft(ir_r, 4096)
        mag_l = 20.0 * np.log10(np.maximum(np.abs(H_l), 1e-9))
        ax1.semilogx(freqs[mask], mag_l[mask], color=col, linewidth=1.9, label=label)

        # 16x upsampled cross-correlation ITD
        if cid in (2, 3):
            itd_us = 0.0
        else:
            l_up = signal.resample_poly(ir_l[:160], up, 1)
            r_up = signal.resample_poly(ir_r[:160], up, 1)
            cc = signal.correlate(r_up, l_up, mode="full")
            lags = np.arange(-len(l_up) + 1, len(l_up))
            itd_us = float(lags[int(np.argmax(cc))]) / (FS * up) * 1e6

        # high-band (6-14 kHz) ILD matching atmos.py
        if cid == 3:
            ild_db = 0.0
        else:
            e_l = float(np.mean(np.abs(H_l[hb_mask]) ** 2))
            e_r = float(np.mean(np.abs(H_r[hb_mask]) ** 2))
            ild_db = 10.0 * np.log10(max(e_l, 1e-20) / max(e_r, 1e-20))

        itd_labels.append(label.split()[0])
        itd_vals.append(max(0.0, itd_us))
        ild_vals.append(max(0.0, ild_db))
    ax1.set_xlim(20, 20000)
    ax1.set_ylim(-40, 12)
    ax1.legend(loc="lower left", ncol=3)
    style_ax(ax1, "Atmos Direct-Sound Ipsilateral Transfer Responses (ir[:256], Apple HRTFHQ-fit @ 48 kHz)", None, "Magnitude (dB)")

    x = np.arange(len(itd_labels))
    w = 0.36
    ax2_r = ax2.twinx()
    ax2.bar(x - w/2, itd_vals, width=w, color=BLUE, label="ITD (µs, 16× xcorr, left axis)")
    ax2_r.bar(x + w/2, ild_vals, width=w, color=MAGENTA, label="ILD 6–14 kHz (dB, right axis)")
    ax2.set_ylim(0, 820)
    ax2_r.set_ylim(0, 28)
    ax2.set_xticks(x)
    ax2.set_xticklabels(itd_labels)
    ax2_r.spines["top"].set_visible(False)
    ax2_r.spines["left"].set_visible(False)
    ax2_r.spines["right"].set_color(MAGENTA)
    ax2_r.tick_params(axis="y", colors=MAGENTA)
    ax2_r.set_ylabel("ILD 6–14 kHz (dB)", color=MAGENTA)
    style_ax(ax2, "Measured Interaural Time & High-Band Level Differences (7.1 / 5.1.2)", "Channel", "ITD (µs)")
    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_r.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="upper right")
    fig.suptitle("SP-1 8-Channel Atmos Binaural Renderer (Compiled dsp/atmos.c)", fontsize=13.5, fontweight="bold", color=FG)
    fig.savefig(PLOTS / "atmos.png")
    plt.close(fig)

def plot_loudness(td):
    src = pathlib.Path(td) / "dumploud.c"
    exe = pathlib.Path(td) / "dumploud"
    src.write_text(r'''
#include <stdio.h>
#include "loudness.h"
int main(void) {
    sp1_loudness_state_t s;
    float vols[] = {0.0f, -10.0f, -20.0f, -30.0f, -40.0f, -50.0f, -60.0f};
    printf("CURVES\n");
    for (int i = 0; i < 7; i++) {
        sp1_loudness_init(&s, SP1_LOUDNESS_FULL, 80.0f);
        float mk = 0.0f;
        sp1_loudness_update_immediate(&s, vols[i], &mk);
        sp1_loudness_biquad_t ls, hs;
        sp1_loudness_get_coeffs(&s, &ls, &hs);
        printf("V %.1f %.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f %.6f\n",
               vols[i], ls.b0, ls.b1, ls.b2, ls.a1, ls.a2,
               hs.b0, hs.b1, hs.b2, hs.a1, hs.a2, mk);
    }
    printf("SWEEP\n");
    for (int v = -60; v <= 0; v++) {
        sp1_loudness_init(&s, SP1_LOUDNESS_FULL, 80.0f);
        float mk = 0.0f;
        sp1_loudness_update_immediate(&s, (float)v, &mk);
        printf("S %d %.6f %.6f\n", v, sp1_loudness_get_peak_boost_db(&s), mk);
    }
    return 0;
}
''')
    subprocess.check_call([
        "gcc", "-O2", "-std=c11", f"-I{ROOT}/dsp", f"-I{ROOT}/data",
        str(src), str(ROOT / "dsp/loudness.c"), "-lm", "-o", str(exe)
    ])
    raw = subprocess.check_output([str(exe)], text=True).splitlines()
    freqs = np.logspace(np.log10(20.0), np.log10(20000.0), 512)
    w = 2.0 * np.pi * freqs / FS
    zi, zi2 = np.exp(-1j * w), np.exp(-2j * w)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.8), dpi=220,
                                   gridspec_kw={"height_ratios": [1.45, 1.0]},
                                   constrained_layout=True)
    cols = [SUB, AQUA, CYAN, BLUE, PURPLE, VIOLET, MAGENTA]
    vols_sw, peaks, mks = [], [], []
    ci = 0
    for l in raw:
        if l.startswith("V "):
            p = [float(x) for x in l.split()[1:]]
            vol = p[0]
            lb0, lb1, lb2, la1, la2 = p[1:6]
            hb0, hb1, hb2, ha1, ha2 = p[6:11]
            Hl = (lb0 + lb1 * zi + lb2 * zi2) / (1.0 + la1 * zi + la2 * zi2)
            Hh = (hb0 + hb1 * zi + hb2 * zi2) / (1.0 + ha1 * zi + ha2 * zi2)
            db = 20.0 * np.log10(np.maximum(np.abs(Hl * Hh), 1e-12))
            ax1.semilogx(freqs, db, color=cols[ci], linewidth=2.0, label=f"{vol:+.0f} dB vol")
            ci += 1
        elif l.startswith("S "):
            _, v, pk, mk = l.split()
            vols_sw.append(float(v))
            peaks.append(float(pk))
            mks.append(float(mk))
    ax1.set_xlim(20, 20000)
    ax1.set_ylim(-1, 18.5)
    ax1.legend(loc="upper center", ncol=4)
    style_ax(ax1, "ISO 226:2023 Dynamic Loudness Compensation Curves (FULL Mode @ 80 dB ref)", None, "Boost (dB)")

    vols_sw = np.array(vols_sw)
    peaks = np.array(peaks)
    mks = np.array(mks)
    headroom = vols_sw + peaks + mks
    ax2.plot(vols_sw, headroom, color=TEAL, linewidth=2.2, label="Net Peak: vol + boost + makeup (≤ 0 dBFS)")
    ax2.plot(vols_sw, peaks, color=BLUE, linewidth=1.6, linestyle="--", label="Peak Loudness Boost (dB)")
    ax2.axhline(0.0, color=RED, linestyle=":", linewidth=1.0, label="0 dBFS Clipping Ceiling")
    ax2.set_xlim(-60, 0)
    ax2.set_ylim(-48, 20)
    ax2.legend(loc="lower right")
    style_ax(ax2, "Zero-Clipping Headroom Sweep Across Volume (-60 to 0 dBFS)", "Master Volume (dBFS)", "Level (dB)")
    fig.suptitle("SP-1 Dynamic Equal-Loudness (Compiled dsp/loudness.c)", fontsize=13.5, fontweight="bold", color=FG)
    fig.savefig(PLOTS / "loudness.png")
    plt.close(fig)

def main():
    with tempfile.TemporaryDirectory() as td:
        plot_peq(td)
        plot_spatial(td)
        plot_atmos(td)
        plot_loudness(td)
    print("generated 4 oxocarbon light plots in spfw/plots/")

if __name__ == "__main__":
    main()
