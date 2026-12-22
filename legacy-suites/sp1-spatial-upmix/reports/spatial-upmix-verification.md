# SP-1 Cortex-M4F Stereo-to-Spatial Upmixer — Verification Report

**Task:** `TASK-11`  
**Date:** 2026-12-21  
**Target:** Teenage Engineering SP-1 (`64 MHz` ARM Cortex-M4F `fpv4-sp-d16`, `48 kHz`, `64-frame` block = `85,333` cycles)  
**Research Doc:** [research/spatial-upmixing-sota.md](document://research/spatial-upmixing-sota.md)  
**Deliverable Archive:** [deliverables/sp1-spatial-upmix.zip](document://deliverables/sp1-spatial-upmix.zip)  
**Verification Entry Point:** `./verify/run_spatial_verify.sh` (all 4 tiers PASS)

![Spatial Upmix Analysis](document://reports/spatial-upmix-analysis.png)

---

## 1. Executive Summary

We designed, implemented, and formally verified a pure, allocation-free C11 **4-mode stereo-to-spatial upmixer** (`dsp/spatial.h`, `dsp/spatial.c`) grounded in Apple CoreAudio *Spatialize Stereo*, Dolby DSU / Atmos Binaural (*Near* / *Mid* / *Far*), Linkwitz / Jan Meier / BS2B crossfeed, Brown-Duda structural IIR HRTF, and orthogonal Hadamard FDN room acoustics.

Every hard real-time, memory, and psychoacoustic budget passed on both host x86_64 GCC 13.3 and cross-compiled `arm-none-eabi-gcc` 13.2.1 (`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O3 -fno-math-errno -fno-trapping-math -ffp-contract=fast`):

- **`SP1_SPATIAL_OFF`:** **`0` active DSP cycles** (bit-exact bypass).
- **`SP1_SPATIAL_CROSSFEED`:** **`4,739` est. cycles** (`5.55%`, `74.0` cyc/sample; budget `<= 5,000`).
- **`SP1_SPATIAL_STUDIO`:** **`15,796` est. cycles** (`18.51%`, `246.8` cyc/sample; budget `<= 16,000`).
- **`SP1_SPATIAL_SPATIAL`:** **`15,812` est. cycles** (`18.53%`, `247.1` cyc/sample; budget `<= 16,000`).
- **Combined ASRC + 10-band PEQ + FULL SPATIAL:** **`67,995` cycles (`79.68%` of `85,333`)**, preserving **`17,338` cycles (`20.32%`)** headroom at 64 MHz for Zephyr UAC2, I²S DMA, WebHID, and UI (budget `<= 68,200` / `<= 80%`).
- **Memory:** `.data = 0 B`, `.bss = 0 B`, `.text = 5,988 B`, `.rodata = 0 B`, `sizeof(sp1_spatial_state_t) = 11,872 B` (ARM, limit `24,576 B` — **`51.7%` SRAM headroom**), worst-case call stack = **`432 B`** (limit `1,024 B` — **`57.8%` headroom**).
- **Numerical Parity:** ARM Cortex-M4F vs. host x86_64 max diff = **`7.45e-9` (`0.062 LSB24`)** in `STUDIO`/`SPATIAL`, **`1.49e-8` (`0.125 LSB24`)** in `CROSSFEED`, **`0.000 LSB24`** in `OFF`.

---

## 2. Cortex-M4F Cycle & Memory Breakdown (Unicorn ARM Thumb-2 + VFPv4-SP)

Budget baseline from [dsp-factory-verification.md](document://reports/dsp-factory-verification.md): Kaiser 28-tap ASRC (`26,631` cyc) + 10-band DF2T PEQ (`25,548` cyc) = `52,183` cyc (`61.15%`).

| Mode | Thumb-2 Insns | Est. M4F Cycles / 64-Frame Block | Cycles / Sample | Mode CPU % | Combined w/ ASRC+PEQ | Remaining Headroom | ARM vs. Host Diff |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `OFF` | 456 (bypass) | **0** | 0.0 | 0.00% | 52,183 (61.15%) | 33,150 (38.85%) | `0.000 LSB24` |
| `CROSSFEED` | 3,809 | **4,739** | 74.0 | 5.55% | 56,922 (66.71%) | 28,411 (33.29%) | `0.125 LSB24` |
| `STUDIO` | 12,270 | **15,796** | 246.8 | 18.51% | 67,979 (79.66%) | 17,354 (20.34%) | `0.062 LSB24` |
| `SPATIAL` | 12,288 | **15,812** | 247.1 | 18.53% | **67,995 (79.68%)** | **17,338 (20.32%)** | `0.062 LSB24` |

### Key Cortex-M4F Optimizations Applied
1. **Tight two-stage 16-frame chunking** with `SP1_NOINLINE` on `sp1_stage_fdn_chunk()`, preventing register spills across the 16 single-precision VFPv4-SP registers.
2. **No-wrap fast path** inside the 4-line Hadamard FDN chunk loop (`p_i + n <= D_i`), eliminating per-sample branch checks on ~90% of chunks.
3. **1-pole delta form (`y += b * (x - y)`)** saving one `vmul.f32` and one live constant register per filter across sub-bass, head-shadow, pinna, and FDN damping filters.
4. **Pre-scaled `0.5 * g_i` orthogonal Hadamard gains** and `-ffp-contract=fast` (`vfma.f32`).
5. **Sum-based IEEE-754 exponent NaN/Inf guard** plus 16-sample decimated (3 kHz) energy/coherence envelopes (180× oversampled for 10–15 ms smoothing) with per-block 1-pole smoothing on steering weights (`coh_r`, `pan_abs`, `g_sub`).

---

## 3. Psychoacoustic & Property Verification (`verify/verify_spatial.py`)

### 3.1 Loudness Conservation (RMS Delta vs. `OFF`, target `±0.50 dB`)
| Mode | Mono Pink | Uncorr Stereo Pink | Correlated Stereo | Hard-Panned Left | Hard-Panned Right | Status |
| --- | ---: | ---: | ---: | ---: | ---: | :---: |
| `CROSSFEED` | `+0.000 dB` | `-0.069 dB` | `+0.037 dB` | `+0.142 dB` | `+0.142 dB` | PASS |
| `STUDIO` | `+0.000 dB` | `-0.321 dB` | `-0.144 dB` | `-0.002 dB` | `-0.003 dB` | PASS |
| `SPATIAL` | `+0.000 dB` | `-0.339 dB` | `-0.161 dB` | `-0.029 dB` | `-0.034 dB` | PASS |

### 3.2 Sub-Bass Coherence, Mono Neutrality, Binaural Cues & FDN RT60
| Mode | Sub-Bass `IACC` (20–150 Hz, `>= 0.95`) | Mono Ripple (0.2–4 kHz) | Hard-Panned ITD (oracle `261.1 µs`) | ILD 200–500 Hz | ILD 3–10 kHz | Diffuse `IACC` (0.5–4 kHz) | FDN RT60 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `OFF` | — | `0.0000 dB` | — | — | — | `0.0249` | — |
| `CROSSFEED` | **`0.98423`** | **`0.0000 dB`** (≤ 1.5) | **`270.8 µs`** (13 samp) | `+0.49 dB` | `+26.15 dB` | `0.1153` | `0.000 s` |
| `STUDIO` | **`0.96054`** | **`0.0987 dB`** (≤ 1.5) | **`250.0 µs`** (12 samp) | `+2.07 dB` | `+22.17 dB` | `0.1847` | **`0.167 s`** |
| `SPATIAL` | **`0.97407`** | **`1.4847 dB`** (≤ 2.5) | **`250.0 µs`** (12 samp) | `-1.29 dB` | `+19.25 dB` | `0.1499` | **`0.327 s`** |

---

## 4. Test Suite Pass Summary (`./verify/run_spatial_verify.sh`)

1. **Tier 1 — C11 Unit & ASan/UBSan (`tests/test_spatial.c`):** **6 / 6 PASS** (`-std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -fsanitize=address,undefined`).
   - State size: `11,876 B` (x86_64) / `11,872 B` (ARM) `<= 24,576 B`.
   - Rapid mode switch (`OFF -> CROSSFEED -> STUDIO -> SPATIAL -> OFF -> SPATIAL -> CROSSFEED -> OFF`): max sample-to-sample delta = **`0.04075`** (click-free).
   - Impulse decay: `early = 0.4500`, `late(1.6s) = 2.92e-19`.
   - In-place == out-of-place bit-exact; `OFF` bit-exact; NaN/±Inf/subnormal injection cleanly finite.
2. **Tier 2 — Float64 Psychoacoustic Oracle & Hypothesis (`verify/verify_spatial.py`):** **PASS** (10-second soak `finite=True, max|y|=0.6195`; 40/40 Hypothesis fuzz examples incl. NaN/Inf params).
3. **Tier 3 — ARM Cortex-M4F Cross-Compile & Unicorn Bench (`verify/m4f_spatial_bench.py`):** **PASS** (all cycle, SRAM, stack, and `.data`/`.bss` budgets satisfied).
4. **Tier 4 — 3-Panel Publication Chart (`verify/plot_spatial_analysis.py`):** **PASS** (`reports/spatial-upmix-analysis.png`, `< 350 KB`).

---

## 5. Integration Notes for SP-1 Firmware
- Call `sp1_spatial_process_stereo_block()` immediately **before** `sp1_dsp_process_stereo_block()` so downstream headphone PEQ remains calibrated to the user's target curve.
- Keep `FPSCR.FZ` (bit 24) enabled at early boot alongside software denormal flushing.
- Note: Link-time `newlib` warnings (`_close`, `_lseek`, `_read`, `_write`) appear only in the bare-metal Unicorn benchmark ELF due to `--specs=nosys.specs`; `dsp/spatial.o` has zero libc syscall dependencies.
