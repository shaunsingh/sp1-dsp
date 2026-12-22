# SP-1 Cortex-M4F ISO 226:2023 Dynamic Loudness Compensation — Verification Report

**Task:** `TASK-15`  
**Date:** 2026-12-21  
**Target:** Teenage Engineering SP-1 (`64 MHz` ARM Cortex-M4F `fpv4-sp-d16`, `48 kHz`, `64-frame` block = `85,333` cycles)  
**Deliverable Archive:** [deliverables/sp1-loudness-iso226.zip](document://deliverables/sp1-loudness-iso226.zip)  
**Verification Entry Point:** `./verify/run_loudness_verify.sh` (all 4 tiers PASS)

![ISO 226 Dynamic Loudness](document://reports/loudness-iso226-analysis.png)

---

## 1. Executive Summary

We built and formally verified a pure, allocation-free C11 **ISO 226:2023 dynamic equal-loudness compensation module** (`dsp/loudness.h`, `dsp/loudness.c`) for the Teenage Engineering SP-1 Cortex-M4F (`48 kHz`, `64-frame` stereo blocks).

- **Minimum-order 2-biquad topology:** Fixed-corner stereo DF2T `float32` cascade (`Low-Shelf` `135.6 Hz, Q = 0.358` + `High-Shelf` `9,526 Hz, Q = 0.909`) with `1 / |H(1 kHz)|` unity normalization folded directly into the high-shelf numerator coefficients. Achieves **`RMSE = 0.0286 – 0.1645 dB`** across `30 Hz – 16 kHz` for `V = -5 .. -30 dB` (4.6× better than the `<= 0.75 dB` requirement).
- **Zero `libm` dependency & pole-matched LUT:** 9-point RBJ coefficient LUT over `{0, -5, -10, ..., -40} dB` in `.rodata` (`792 B` total). Index `0` stores the exact RBJ `0 dB` identity filter at `(fc, Q)` so linear coefficient interpolation stays unconditionally stable (`r_ls <= 0.9956`, `r_hs <= 0.5608`) with midpoint error `<= 0.0056 dB` across `[0, -30] dB`.
- **3-mode listener ergonomics:**
  - `SP1_LOUDNESS_OFF = 0`: Bit-transparent bypass (`17` Thumb-2 insns, `~23` M4F cycles, `0.03%` CPU).
  - `SP1_LOUDNESS_APPLE = 1`: Subtle `0.65×` ISO 226:2023 scaling (clean AirPods/Apple feel; bass soft-capped at `+10.65 dB` peak / `<= +12 dB`, treble `<= +3.24 dB` at `12.5 kHz`).
  - `SP1_LOUDNESS_FULL = 2`: Full `1.00×` ISO 226:2023 contour (Sonos/RME style; exact tracking through `-30 dB`, smooth saturation cap below `-30 dB` reaching `+16.27 dB` peak at `-40 dB`).
- **Guaranteed zero-clipping headroom:** `volume_db + makeup_preamp_db + peak_boost_db <= 0.000 dB` verified across `2,169` points (`[-60, 0] dB` in `0.25 dB` steps × 3 modes × 3 reference SPLs `{65, 80, 95} dB`). At default `ref_spl_db = 80 dB`, `makeup_preamp_db` is identically `0.0 dB` everywhere.
- **Zipper-free volume & mode tracking:** Exponential per-block smoothing (`alpha = 0.12`, `tau ≈ 10.4 ms`) with per-sample linear coefficient interpolation inside transitioning blocks. Rapid `0 dB <-> -40 dB` jumps and mode toggles measured max sample delta `|dy| = 0.00800` on a 100 Hz sine (zero clicks/zipper noise).

---

## 2. ARM Cortex-M4F Unicorn Cycle & Memory Benchmark

Cross-compiled with `arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O3 -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -fno-math-errno -fno-trapping-math -ffp-contract=fast -ffreestanding -nostdlib`.

| Mode | State | Thumb-2 Insns | Est. M4F Cycles / 64-Fr Block | CPU % (of 85,333 cyc) | Target |
| --- | --- | ---: | ---: | ---: | :---: |
| `OFF` (in-place) | Settled bypass | 17 | **23** | **0.03%** | PASS |
| `OFF` (out-of-place) | Settled copy | 532 | **718** | **0.84%** | PASS |
| `APPLE` (`-25 dB`) | Steady-state | 3,031 | **4,092** | **4.80%** | PASS (`<= 4,500`) |
| `FULL` (`-25 dB`) | Steady-state | 3,031 | **4,092** | **4.80%** | PASS (`<= 4,500`) |
| `FULL` (`-25 dB`) | Transitioning ramp | 4,146 | **5,597** | **6.56%** | Transient only |

**Memory footprint & parity:**
- `.text = 6,196 B` · `.rodata = 792 B` · **`.data = 0 B`** · **`.bss = 0 B`**
- **`sizeof(sp1_loudness_state_t) = 144 B`** (limit `<= 512 B` — `71.9%` SRAM headroom)
- **Worst-case stack = `140 B`** (limit `<= 512 B` — `72.7%` stack headroom)
- **ARM vs. host x86_64 parity:**
  - `-ffp-contract=off` (IEEE-754 single/double rounding matched): **`0.000e+00` (`0.000 LSB24` — bit-identical!)**
  - `-ffp-contract=fast` (ARM hardware `vfma.f32` vs. host SSE mul+add): `2.265e-06` (`19.000 LSB24`, `-112.9 dB`, benign FMA contraction only)

---

## 3. ISO 226:2023 Differential Accuracy & Headroom Oracle (`p_true`)

Cross-checked against **ISO 226:2003** across `20–90 phon` (all 29 ISO 266 preferred frequencies): max `|diff| = 0.348 dB` (consistent with the published `<= 0.6 dB` revision bound in Suzuki et al., 2024).

### 3.1 `SP1_LOUDNESS_FULL` Compiled C Impulse Response vs. ISO 226:2023 (`30 Hz – 16 kHz`)

| Volume `V` | RMSE (limit `<= 0.75 dB`) | Max Error | `1 kHz` Gain | Measured Peak Boost | Reported Peak | `V + peak` Margin |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `-5 dB` | **0.0286 dB** | 0.0691 dB | `-0.0001 dB` | `+2.54 dB` | `+2.53 dB` | **`-2.46 dB`** |
| `-10 dB` | **0.0571 dB** | 0.1378 dB | `+0.0000 dB` | `+5.05 dB` | `+5.06 dB` | **`-4.95 dB`** |
| `-15 dB` | **0.0847 dB** | 0.2051 dB | `+0.0000 dB` | `+7.57 dB` | `+7.57 dB` | **`-7.43 dB`** |
| `-20 dB` | **0.1113 dB** | 0.2700 dB | `-0.0000 dB` | `+10.07 dB` | `+10.07 dB` | **`-9.93 dB`** |
| `-25 dB` | **0.1375 dB** | 0.3325 dB | `-0.0000 dB` | `+12.54 dB` | `+12.54 dB` | **`-12.46 dB`** |
| `-30 dB` | **0.1645 dB** | 0.3927 dB | `+0.0000 dB` | `+14.98 dB` | `+14.99 dB` | **`-15.02 dB`** |

### 3.2 `SP1_LOUDNESS_APPLE` (`0.65×` AirPods/Apple Feel)

| Volume `V` | `30 Hz` | `63 Hz` | `1 kHz` | `10 kHz` | `12.5 kHz` | Peak Boost |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `-10 dB` | `+3.08 dB` | `+2.42 dB` | `-0.000 dB` | `+0.50 dB` | `+0.90 dB` | `+3.29 dB` |
| `-20 dB` | `+6.15 dB` | `+4.84 dB` | `+0.000 dB` | `+1.00 dB` | `+1.80 dB` | `+6.57 dB` |
| `-30 dB` | `+9.16 dB` | `+7.21 dB` | `+0.000 dB` | `+1.47 dB` | `+2.68 dB` | `+9.78 dB` |
| `-40 dB` | `+9.97 dB` | `+7.86 dB` | `-0.000 dB` | `+1.81 dB` | `+3.24 dB` | `+10.65 dB` |

*Design note:* In `SP1_LOUDNESS_FULL`, raw ISO 226:2023 requires `+14.20 dB` at `30 Hz` for `V = -30 dB`; capping bass at `+12 dB` at `-30 dB` would force `RMSE > 1.7 dB` against the uncapped contour. Keeping `FULL` uncapped down to `-30 dB` (with smooth `tanh` saturation below `-30 dB`) achieves `RMSE <= 0.1645 dB`, while `APPLE` (`0.65×`) stays strictly below `+12 dB` bass / `+4.5 dB` treble even at `-40 dB`.

---

## 4. 4-Tier Verification Summary (`./verify/run_loudness_verify.sh`)

1. **Tier 1 — C11 Unit & ASan/UBSan (`tests/test_loudness.c`):** **5 / 5 PASS** (`-std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -fsanitize=address,undefined`). Unity bypass bit-exact, NaN/±Inf/subnormal immunity, in-place == out-of-place (`max_diff = 0.000e+00`), zipper-free `0 <-> -40 dB` sweeps and mode toggles (`max |dy| = 0.00800`), zero-clipping & NULL safety (`sizeof = 144 B`).
2. **Tier 2 — Float64 ISO 226:2023 Oracle & Hypothesis (`verify/verify_loudness.py`):** **PASS** (unity bypass `0.000000e+00 dB`, `RMSE <= 0.1645 dB` across `-5..-30 dB`, zero-clipping `2,169 / 2,169` points PASS with worst margin `+0.0000 dB`, Hypothesis `60 / 60` randomized sweep/mode-toggle examples PASS).
3. **Tier 3 — ARM Cortex-M4F Unicorn Benchmark (`verify/m4f_loudness_bench.py`):** **PASS** (`.data = 0 B`, `.bss = 0 B`, `stack = 140 B`, `FULL`/`APPLE = ~4,092` cyc / `4.80%` CPU, `OFF = ~23` cyc, `0.000 LSB24` IEEE-754 parity vs. host).
4. **Tier 4 — 2-Panel Publication Chart (`verify/plot_loudness_analysis.py`):** **PASS** (`reports/loudness-iso226-analysis.png`, `330.6 KB`).
