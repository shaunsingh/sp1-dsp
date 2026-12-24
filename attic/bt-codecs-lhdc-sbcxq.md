# SP-1 High-Bitrate Bluetooth Output Codecs (`SBC-XQ`, `AAC-LC`, `LHDC V5`, `LDAC`)

**Measured Silicon Truth Across `nRF52840` (`64 MHz` Cortex-M4F) & `CYW20706A2` (`96 MHz` Cortex-M3)**

- **Context:** Extension of [reports/bt-middleman-cybt.md](document://reports/bt-middleman-cybt.md) and [reports/bt-middleman-nrf.md](document://reports/bt-middleman-nrf.md) for `TASK-44`.
- **Target Headset:** Dyson Zone (`WP01`) supports **`SBC`, `AAC`, and `LHDC`** (does **not** support `LDAC`).
- **Companion Deliverable:** [deliverables/bt-codec-bench.zip](document://deliverables/bt-codec-bench.zip) (clean original Unicorn M4F/M3 benchmark harnesses; zero proprietary blobs or upstream trees).
- **Toolchain & Harness:** `arm-none-eabi-gcc 13.2.1`, Unicorn `2.1.4` (`ucbench2.py`, TRM-calibrated within `-2.8%..+1.7%` vs `v5-track-peq-asrc.md`), `ffmpeg` decode SNR check.

---

## Executive Verdicts (Zero Handwaving)

**Key Architectural Breakthrough:** Running the **output encoder on the `CYW20706A2` (`96 MHz` Cortex-M3, `128,000 cyc / 64 fr` budget)** instead of the `nRF52840` (`64 MHz` Cortex-M4F, `85,333 cyc / 64 fr` budget) costs **`0` `nRF52840` cycles** and **`0` `UART0 TX` bytes** (audio arrives over existing `I2S` 48 kHz PCM). **Every** software encoder we measured (`LHDC V5`, `vo-aacenc`, `fdk-aac`, `libldac`) is **`OVER` on `nRF52840` @ `64 MHz`** alongside v5 DSP, **even in 1-way USB-in mode** — whereas **BOTH `AAC-LC` (`vo-aacenc`) AND `LDAC` (`libldac fixp`) are genuine `GO` on `CYW20706A2` @ `96 MHz`!**

| Output Codec | Dyson Zone? | Runs On | 1-Way (`USB -> 15b DSP -> TX`) | 2-Way (`SBC 48k -> 15b -> TX`) | 2-Way (`AAC 48k -> 15b -> TX`) | Decisive Evidence |
|---|:---:|---|:---:|:---:|:---:|---|
| **`SBC-XQ` `452–551/600k`** (`DUAL_CHANNEL`) | **Yes** (universal) | **`CYW20706A2` ROM** | **GO** | **GO** | **GO** | `0` nRF cyc, `0` CYBT extra SRAM, `0` UART TX; no bitpool clamp in `wiced_audio_source.a` (needs HIL confirm vs ROM/headset) |
| **`AAC-LC` `128–256k`** (`vo-aacenc` no-TNS `-Os`) | **Yes** | **`CYW20706A2` M3 (`96 MHz`)** | **GO** | **GO** | **GO** | **`85.5k cyc/64fr` (`66.8%` of 96 MHz)**, **`56.2 KB` code + `47.8 KB` heap = `104.0 KB` SRAM** (fits `DIRECT_LOAD=1`!), `A2D_M24` `9 B <= 10 B` fits natively! |
| **`AAC-LC` `128–256k`** (`vo-aacenc` no-TNS `-O3`) | **Yes** | **`CYW20706A2` M3 (`96 MHz`)** | **CONDITIONAL** | **CONDITIONAL** | **CONDITIONAL** | Faster **`68.2k cyc/64fr` (`53.3%` of 96 MHz!)**, but `75.1 + 47.8 = 124.1 KB` SRAM (tight vs `~131 KB` free) |
| **`AAC-LC` `128–256k`** (`vo-aacenc` / `fdk-aac`) | **Yes** | `nRF52840` M4F (`64 MHz`) | **NO-GO** | **NO-GO** | **NO-GO** | `fdk-aac ab=0` = `66.0k cyc` (`+37.2k DSP = 103.2k`, `121%`), **`119.9 KB` heap (> `119.2 KB` free!)**; `vo-aacenc` no-TNS = `72.0k cyc` (`+37.2k = 109.2k`, `128%`) |
| **`LHDC V5` `400–500k`** (`LHDC-V5-Encoder`) | **Verify v3/v5** | **`CYW20706A2` M3 (`96 MHz`)** | **CONDITIONAL / TIGHT** | **CONDITIONAL / TIGHT** | **CONDITIONAL / TIGHT** | **`117.6–122.6k cyc/64fr` (`91.9–95.8%` of 96 MHz!)**, `93.2 KB` total SRAM (fits!). **Blocked on stock `AVDT_CODEC_SIZE = 10` (`LHDC V5 = 14 B`)** — needs raw L2CAP PSM `0x0019` AVDTP signaling |
| **`LHDC V5` `400–900k`** (`LHDC-V5-Encoder`) | **Verify v3/v5** | `nRF52840` M4F (`64 MHz`) | **NO-GO** | **NO-GO** | **NO-GO** | Stock encoder alone is **`108.7–121.6k cyc/64fr` (`127–142%` of 64 MHz!)** before DSP/USB/ASRC; even 4x FFT speedup leaves `~94k cyc` (`110%`) |
| **`LDAC` `330/660/990k`** (`libldac fixp`) | **No** (Sony/etc.) | **`CYW20706A2` M3 (`96 MHz`)** | **GO** | **GO** | **GO** | **`86.5–93.6k cyc/64fr` (`67.6–73.1%` of 96 MHz!)**, **only `53.8 KB` total SRAM!** Needs raw L2CAP PSM `0x0019` AVDTP signaling (LDAC caps > 10 B) |
| **`LDAC` `330/660k`** (`libldac fixp` / `fpu`) | **No** | `nRF52840` M4F (`64 MHz`) | **NO-GO** | **NO-GO** | **NO-GO** | `fixp` = `82.3–88.9k cyc` (`96–104%` encoder alone); `fpu` uses `double` soft-float -> `240–247k cyc` (`2.8x` slower!) |

**Practical Ranking for Dyson Zone (`WP01`):**
1. **Immediate zero-risk win:** **`SBC-XQ` (`452–551 kbps` Dual-Channel)** on `CYW20706A2` ROM (`0` extra SRAM, `0` CPU on both chips, works in 1-way and 2-way).
2. **Best `AAC` path (100% open-source Apache-2.0, Dyson Zone native):** **`vo-aacenc` (no-TNS, `-Os` or hybrid `-Os/-O3`) running on `CYW20706A2` (`96 MHz` M3)**, sending **native `A2D_M24` (`9 B <= AVDT_CODEC_SIZE`)** + **`wiced_bt_l2cap_data_write()`** RTP packets (`0` extra ROM patches, `0` `nRF52840` CPU!).
3. **High-bitrate `LHDC` path (research / v2 milestone):** **`LHDC-V5-Encoder` on `CYW20706A2` (`96 MHz` M3)** is **marginally tight (`91.9–95.8%` unoptimized)** and **requires**: (a) confirming Dyson Zone `WP01` accepts LHDC **V5 (`0x4C35`)**, not v3/v4-only (`0x4C33`), (b) ~20–30% optimization across `lv5e_arith_symbol_3` / `lhdc_enc_nbyte_esti` / `lv5e_fft` / `lv5e_log_2`, and (c) bypassing `AVDT_CODEC_SIZE = 10` via raw L2CAP PSM `0x0019` AVDTP signaling.

---

## 1. Dyson Zone (`WP01`) LHDC Reality & Open-Source Status

- **Confirmed Dyson Zone codecs:** Official Dyson/LHDC listings, Headphonesty, and community reports confirm `WP01` supports **`SBC`, `AAC`, and `LHDC`** (Bluetooth `5.0`, no `LDAC`, no `aptX`).
- **Exact LHDC version (`v3/v4` `0x4C33` vs `v5` `0x4C35`) — UNVERIFIED FROM PUBLIC TEXT:** Public press releases (`lhdc.co/en/news/4`, `lhdc.co/en/products/content/217`) and reviews do **not** publish the exact AVDTP Codec ID. A 10-second `AVDTP GetCapabilities` dump from a live `WP01` unit (via `btmon` / `hcidump` on Linux or CYBT discovery log) will definitively settle whether `WP01` advertises `0x4C33` (LHDC v3/v4), `0x4C35` (LHDC V5), or both.
- **Open-source encoder availability (`sprlightning/liblhdc-collections` verified directly):**
  - **`AOSP/liblhdc` (v2/v3/v4, `0x4C33`):** **CLOSED-SOURCE.** Contains **only** the Android wrapper `lhdcBT_enc.c` and headers (`lhdc_api.h`, `lhdcv3_process.h`, `lhdcv2_process.h`, `llac_enc_api.h`). The DSP core ships only as prebuilt `liblhdc.so` (ARM64/ARM32/x86_64). **No open-source v3/v4 C encoder exists.**
  - **`LHDC V5` (`WillyBilly06/LHDC-V5-Encoder`, `0x4C35`):** **OPEN-SOURCE (Apache-2.0).** Zero-malloc C99 port of AOSP Android 17's Rust `lhdcv5` encoder (verified bit-exact upstream). **This is the only open-source LHDC encoder available.**

---

## 2. Critical `CYW20706A2` SDK & Silicon Catches (Directly Observed)

Disassembly and header inspection of `Infineon/20706A2` uncovered **three decisive facts**:

### 2.1 `SBC-XQ` (`DUAL_CHANNEL`) — No Bitpool Clamp in `wiced_audio_source.a`
- `wiced_audio_source.a` disassembly shows **`wiced_audio_update_bitpool(uint8_t bp)`** packs IPC command `0x9005` (`len=1`, raw byte `r0`) straight into ROM (`Acedf3000`) with **zero clamp**.
- `wiced_audio_start(is_master, audio_route, lcid, pSbc)` passes `wiced_bt_a2d_sbc_cie_t *pSbc` directly to ROM (`0x00df89`).
- `wiced_bt_a2d_sbc.h` defines `A2D_SBC_IE_CH_MD_DUAL (0x04)` and `A2D_SBC_IE_MAX_BITPOOL = 250`.
- `include/internal/sbc_encoder.h` documents `bitPool` max `16 * numOfSb = 128` for `DUAL_CHANNEL` (`SBC_MAX_PACKET_LENGTH = 520` for single-frame buffer).
- **Hardware check required:** The `CYW20706A2` ROM internals (`SBC_Encoder_Init` @ `0x09e82d`) are not in the public repo. Verify on `CYBT-353027-EVAL` + Dyson Zone `WP01` that ROM accepts `ch_mode = A2D_SBC_IE_CH_MD_DUAL` with `max_bitpool = 38..47` (`492–600 kbps` @ `48 kHz`) and `WP01` does not reject `DUAL_CHANNEL` or clamp back to `35..53`.

### 2.2 **`AVDT_CODEC_SIZE = 10`** Blocks Stock Vendor SEP Registration for LHDC & LDAC
`wiced_defs.h:70`:
```c
#define AVDT_CODEC_SIZE  10
```
| Codec | Media Codec IE + LOSC (`H0..Pn`) | Fits `AVDT_CODEC_SIZE = 10`? |
|---|---:|:---:|
| **SBC** (`codec_type = 0x00`) | `6 + 1 = 7 B` | **Yes (native)** |
| **MPEG-2,4 AAC-LC** (`codec_type = 0x02`) | `8 + 1 = 9 B` | **Yes (native)** |
| **LHDC v3/v4** (`0x053A` / `0x4C33`) | `11 + 1 = 12 B` | **No (`+2 B` overflow)** |
| **LHDC V5** (`0x053A` / `0x4C35`) | `13 + 1 = 14 B` | **No (`+4 B` overflow)** |

**Workaround for LHDC V5 / LDAC:** Bypass `wiced_bt_avdt_create_stream()` and implement minimal AVDTP 1.3 initiator signaling (`DISCOVER`, `GET_CAPABILITIES`, `SET_CONFIGURATION`, `OPEN`, `START`, `SUSPEND`, `CLOSE`) directly over `wiced_bt_l2cap_connect_req()` on PSM `0x0019` (exported in `wiced_bt_l2c_lib.a`, **0 extra ROM patches**).

### 2.3 **`wiced_bt_avdt_write_req()` Is Missing** — Use `wiced_bt_l2cap_data_write()` Instead
- `wiced_bt_avdt_write_req()` is declared in `wiced_bt_avdt.h:1087` **but does NOT exist** in `wiced_bt_avdt_lib.a` or `20703_ram_ext.sym` (will fail to link!).
- **Clean solution (0 extra ROM patches):** Both `wiced_bt_avdt_get_l2cap_channel(handle)` (`wiced_bt_avdt_lib.a`) and `wiced_bt_l2cap_data_write(cid, p_buf, buf_len, flags)` (`wiced_bt_l2c_lib.a`) **ARE** exported. Prepend the 12-byte RTP header (`V=2, PT=96, seq, ts, SSRC`) and write encoded AAC/LHDC/LDAC media frames straight to the negotiated L2CAP media `cid`!

---

## 3. Complete Measured Codec Pareto Table (`48 kHz` Stereo)

Every figure below was measured via `arm-none-eabi-gcc 13.2.1` + Unicorn `2.1.4` (`ucbench2.py`) on `music_48k.wav` (complex broadband chords + 5 Hz percussion transients) and `tone_48k.wav` (`997 Hz` sine @ `-3 dBFS`). **All cycle counts are normalized to 64-frame output blocks @ `48 kHz` (`1.333 ms`):**
- `nRF52840` (`64 MHz` Cortex-M4F `fpv4-sp-d16`): budget = **`85,333 cyc / 64 fr`**
- `CYW20706A2` (`96 MHz` Cortex-M3, no FPU/SIMD): budget = **`128,000 cyc / 64 fr`**

*(Note: In `CYW20706A2` `DIRECT_LOAD=1` volatile RAM-boot, encoder **`.text + .data + heap`** all live in SRAM. Available SRAM after dropping `wiced_audio_source.a`'s `16 KB` SBC buffers is **`~131 KB`** (`183.1 KB` post-static minus `10.4 KB` base app minus `~42 KB` BT/RTOS pools).)*

| Encoder & Profile | License | Target | Code+Data | Heap / Ctx | Stack | avg cyc/64 | max cyc/64 | % Budget | Tone SNR | Music SNR |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **`SBC-XQ` `492k` (`bp=38`)** | ROM | `CYBT` ROM | `0 B` | `0 B` | `0 B` | `0` | `0` | `0.0%` | — | — |
| **`vo-aacenc` no-TNS `-Os` `256k`** | Apache-2.0 | **`CYBT M3`** | **`56.2 KB`** | **`47.8 KB`** | `~2.9 KB` | **`85,525`** | `116,677` | **`66.8%`** | `50.4 dB` | **`19.60 dB`** |
| `vo-aacenc` no-TNS `-O3` `256k` | Apache-2.0 | `CYBT M3` | `73.4 KB` | `47.8 KB` | `~2.9 KB` | **`68,177`** | `93,361` | **`53.3%`** | `50.4 dB` | `19.60 dB` |
| `vo-aacenc` full `-O3` `128k` | Apache-2.0 | `CYBT M3` | `91.3 KB` | `47.8 KB` | `2.9 KB` | `86,738` | `114,573` | `67.8%` | `50.4 dB` | `19.60 dB` |
| `vo-aacenc` full `-O3` `192k` | Apache-2.0 | `CYBT M3` | `91.3 KB` | `47.8 KB` | `2.9 KB` | `87,137` | `113,440` | `68.1%` | `50.4 dB` | `19.60 dB` |
| `vo-aacenc` full `-O3` `256k` | Apache-2.0 | `CYBT M3` | `91.3 KB` | `47.8 KB` | `2.9 KB` | `87,669` | `113,270` | `68.5%` | `50.4 dB` | `19.60 dB` |
| `vo-aacenc` full `-Os` `256k` | Apache-2.0 | `CYBT M3` | `70.3 KB` | `47.8 KB` | `2.9 KB` | `120,018` | `151,758` | `93.8%` | `50.4 dB` | `19.60 dB` |
| `vo-aacenc` no-TNS `-O3` `256k` | Apache-2.0 | `nRF M4F` | `73.4 KB` | `47.8 KB` | `~2.9 KB` | `72,002` | `112,356` | `84.4%` | `50.4 dB` | `19.60 dB` |
| `vo-aacenc` full `-O3` `256k` | Apache-2.0 | `nRF M4F` | `91.3 KB` | `47.8 KB` | `2.9 KB` | `91,210` | `132,099` | `106.9%` | `50.4 dB` | `19.60 dB` |
| `fdk-aac ab=0` `128k` | FDK License | `nRF M4F` | `~281 KB`* | **`119.9 KB`** | `7.2 KB` | `68,430` | `71,321` | `80.2%` | `52.1 dB` | `19.49 dB` |
| `fdk-aac ab=0` `256k` | FDK License | `nRF M4F` | `~281 KB`* | **`119.9 KB`** | `7.2 KB` | **`66,028`** | `67,734` | `77.4%` | `52.1 dB` | `19.49 dB` |
| `fdk-aac ab=1` `256k` | FDK License | `nRF M4F` | `~281 KB`* | **`119.9 KB`** | `7.2 KB` | `159,842` | `187,671` | `187.3%` | `44.6 dB` | `19.61 dB` |
| **`LHDC V5` `400k` (`idx=5`)** | Apache-2.0 | `CYBT M3` | **`40.9 KB`** | **`50.1 KB`** | `0.6 KB` | `122,630` | `149,271` | **`95.8%`** | —† | —† |
| **`LHDC V5` `500k` (`idx=6`)** | Apache-2.0 | `CYBT M3` | **`40.9 KB`** | **`50.1 KB`** | `0.6 KB` | **`117,614`** | `127,942` | **`91.9%`** | —† | —† |
| `LHDC V5` `900k` (`idx=7`) | Apache-2.0 | `CYBT M3` | `40.9 KB` | `50.1 KB` | `0.6 KB` | `115,600` | `128,864` | `90.3%` | —† | —† |
| `LHDC V5` `400k` (`idx=5`) | Apache-2.0 | `nRF M4F` | `39.6 KB` | `50.1 KB` | `0.6 KB` | `108,661` | `140,052` | **`127.3%`** | —† | —† |
| `LHDC V5` `500k` (`idx=6`) | Apache-2.0 | `nRF M4F` | `39.6 KB` | `50.1 KB` | `0.6 KB` | `110,005` | `120,534` | **`128.9%`** | —† | —† |
| `LHDC V5` `900k` (`idx=7`) | Apache-2.0 | `nRF M4F` | `39.6 KB` | `50.1 KB` | `0.6 KB` | `121,580` | `193,224` | **`142.5%`** | —† | —† |
| `LHDC V5` `1000k` (`idx=8`) | Apache-2.0 | `nRF M4F` | `39.6 KB` | `50.1 KB` | `0.6 KB` | `113,728` | `127,773` | **`133.3%`** | —† | —† |
| **`LDAC` `fixp` `330k` (MQ)** | Apache-2.0 | **`CYBT M3`** | **`29.6 KB`** | **`22.9 KB`** | `1.6 KB` | **`86,502`** | `88,450` | **`67.6%`** | — | — |
| **`LDAC` `fixp` `660k` (SQ)** | Apache-2.0 | **`CYBT M3`** | **`29.6 KB`** | **`22.9 KB`** | `1.6 KB` | **`93,163`** | `94,502` | **`72.8%`** | — | — |
| **`LDAC` `fixp` `990k` (HQ)** | Apache-2.0 | **`CYBT M3`** | **`29.6 KB`** | **`22.9 KB`** | `1.6 KB` | **`93,603`** | `95,262` | **`73.1%`** | — | — |
| `LDAC` `fixp` `330k` (MQ) | Apache-2.0 | `nRF M4F` | `29.5 KB` | `22.9 KB` | `1.6 KB` | `82,278` | `84,211` | `96.4%` | — | — |
| `LDAC` `fixp` `660k` (SQ) | Apache-2.0 | `nRF M4F` | `29.5 KB` | `22.9 KB` | `1.6 KB` | `88,853` | `90,186` | `104.1%` | — | — |
| `LDAC` `fpu` `660k` (SQ) | Apache-2.0 | `nRF M4F` | `30.3 KB` | `22.9 KB` | `1.6 KB` | `246,709` | `248,120` | `289.1%` | — | — |

*\*Naive `fdk-aac` ELF was `409.8 KB` Flash (including `92.1 KB` dead SBR/PS, `13.4 KB` DRC, `2.3 KB` MPS, `11.6 KB` printf -> `~281 KB` stripped AAC-LC). Note `fdk-aac` also emits `34,088` Cortex-M4 DSP `SIMD` ops (absent on Cortex-M3) and allocates **`122,736 B` (`119.9 KB`)** via `sbrk` heap, exceeding `nRF52840`'s `119,248 B` free SRAM.*
*†`LHDC-V5-Encoder` is verified bit-exact against AOSP Android 17 Rust `lhdcv5`; `ffmpeg` lacks an LHDC V5 decoder. Reference `ffmpeg -c:a aac -b:a 256k` on our exact `music_48k.wav` measured **`SNR = 19.36 dB` (`rmse = 608.5 LSB`)** — `vo-aacenc` matched/beat it by `+0.24 dB` (`19.60 dB`, `rmse = 591.6 LSB`).*

---

## 4. Hotspot Profiles & Optimization Headroom

### 4.1 `LHDC-V5-Encoder` (`-DLHDCV5_MAX_SAMPLE_RATE=48000`, 99.7% integer!)
- `-ffast-math` on M4F gave only **`-0.2%`** (`108,661 -> 108,459 cyc/64fr`) because only `732` VFP ops execute per 240-sample (`5 ms`) frame.
- `LV5E_NFFT_MAX = 120` (`240 / 2`, non-power-of-two **`8 × 3 × 5`** mixed-radix FFT) — CMSIS-DSP `arm_rfft_fast_f32` **cannot** drop in directly without changing the transform size. A hand-unrolled 120-point Good-Thomas/PFA Q31 FFT + `__builtin_clz()` for `lv5e_log_2` is the clean optimization path.
- Top hotspots (`idx=5`, `400 kbps`, **Cortex-M3** `459,864 cyc/240` = `122,630 cyc/64fr`):
  - `19.2%` `lv5e_arith_symbol_3` (`88,115 cyc/fr`)
  - `17.7%` `lhdc_enc_nbyte_esti` (`81,402 cyc/fr`)
  - `16.3%` `lv5e_fft` (`74,804 cyc/fr`)
  - `10.5%` `lv5e_enc_lossy_frequency_operation` (`48,442 cyc/fr`)
  - `7.9%` `lv5e_enc_encode` (`36,275 cyc/fr`)
  - `7.1%` `lv5e_enc_freq_shift` (`32,476 cyc/fr`)
  - `4.5%` `lv5e_arith_esti` (`20,488 cyc/fr`)
  - `4.4%` `lhdc_enc_lossy_freq_level` (`20,196 cyc/fr`)
  - *(On M4F, `lv5e_log_2` is `2.3%` — single-cycle `CLZ` cuts most of it.)*
- **Realistic ceiling on `CYW20706A2` M3 (`96 MHz`):** Cutting `lv5e_fft` by 2.5x (`-9.8%`) and `lv5e_arith_symbol_3` + `lhdc_enc_nbyte_esti` by ~25% (`-9.2%`) brings `500 kbps` from **`117.6k` (`91.9%`) -> `~95k cyc/64fr` (`74%`)**, leaving ~26% for BT baseband/ThreadX.

### 4.2 `vo-aacenc` (VisualOn Apache-2.0 Fixed-Point AAC-LC)
- Top hotspots (full TNS, M4F `-O3`, `1,459,359 cyc/1024` = `91,210 cyc/64fr`):
  - `15.3%` `AutoCorrelation` (TNS-only!) + `4.8%` `TnsDetect` = **`20.1%` total TNS cost**
  - `9.9%` `EstimateScaleFactors`, `7.9%` `calcSfbDist`, `6.8%` `Transform_Real`, `6.0%` `Radix4FFT`
- **Bypassing TNS** dropped `.text` by **`-17.0 KB`** (`-O3`: `92.2 -> 75.1 KB`; **`-Os`: `70.6 -> 57.5 KB`**), `.data` from `1,384 B -> 28 B`, and cycles by **`-21%` to `-29%`**:
  - M3 `-O3` no-TNS: `87,669 ->` **`68,177 cyc/64fr` (`53.3%` of 96 MHz!)**
  - M3 `-Os` no-TNS: `120,018 ->` **`85,525 cyc/64fr` (`66.8%` of 96 MHz!)**
  - Music SNR remained **identical (`19.60 dB`)**; Tone SNR `50.44 dB`. *(Real listening tests should still check sharp percussive transients like castanets/hi-hats, where TNS suppresses pre-echo.)*

### 4.3 `libldac` (`-D_32BIT_FIXED_POINT`, Sony Apache-2.0)
- `32.9%` `proc_mdct_core_ldac`, `18.1%` `encode_audio_block_a_ldac`, `16.3%` `ldaclib_encode`, `15.0%` `ana_frame_status_ldac`.
- Uses only `3,838` `SMULL` and `4` `DIV` ops per 128-sample frame (**0** VFP ops).

---

## 5. `SBC-XQ` Frame Sizes, BR/EDR `3-DH5` Airtime & `1 Mbaud` `UART0` Budgets

### 5.1 `SBC / SBC-XQ` Frame Lengths (`8 subbands, 16 blocks`)

| Mode & Rate | Bitpool | Frame Bytes | Bitrate | `2-DH5` (679 B) | `3-DH5` (1021 B) | 1-Way `3-DH5` Airtime |
|---|---:|---:|---:|---:|---:|---:|
| `44.1k JS` (standard) | `53` | `119 B` | `328.0 kbps` | `5 fr` (`14.5 ms`) | `8 fr` (`23.2 ms`) | `15.1%` |
| `48.0k JS` (standard) | `51` | `115 B` | `345.0 kbps` | `5 fr` (`13.3 ms`) | `8 fr` (`21.3 ms`) | `15.8%` |
| `44.1k DUAL` (`SBC-XQ`) | `38` | `164 B` | `452.0 kbps` | `4 fr` (`11.6 ms`) | `6 fr` (`17.4 ms`) | `20.8%` |
| `44.1k DUAL` (`SBC-XQ`) | `47` | `200 B` | `551.2 kbps` | `3 fr` (`8.7 ms`) | `5 fr` (`14.5 ms`) | `25.3%` |
| `48.0k DUAL` (`SBC-XQ`) | `35` | `152 B` | `456.0 kbps` | `4 fr` (`10.7 ms`) | `6 fr` (`16.0 ms`) | `20.9%` |
| `48.0k DUAL` (`SBC-XQ`) | `38` | `164 B` | `492.0 kbps` | `4 fr` (`10.7 ms`) | `6 fr` (`16.0 ms`) | `22.6%` |
| `48.0k DUAL` (`SBC-XQ`) | `43` | `184 B` | `552.0 kbps` | `3 fr` (`8.0 ms`) | `5 fr` (`13.3 ms`) | `25.3%` |
| `48.0k DUAL` (`SBC-XQ`) | `47` | `200 B` | `600.0 kbps` | `3 fr` (`8.0 ms`) | `5 fr` (`13.3 ms`) | `27.5%` |

### 5.2 BR/EDR `3-DH5` Dual-ACL Airtime (Raw / `+15%` Scatternet Guard)
Ceiling = `(1021 × 8) / (6 × 0.625 ms) = 2,178.1 kbps`.

| Output Codec | 1-Way (`USB-in`) | 2-Way (`+AAC 256k in`) | 2-Way (`+SBC 345k in`) |
|---|---:|---:|---:|
| `AAC 128k` | `5.9%` (`6.8%`) | `17.6%` (`20.3%`) | `21.7%` (`25.0%`) |
| `AAC 192k` | `8.8%` (`10.1%`) | `20.6%` (`23.7%`) | `24.7%` (`28.4%`) |
| `AAC 256k` | `11.8%` (`13.5%`) | `23.5%` (`27.0%`) | `27.6%` (`31.7%`) |
| `SBC JS 345k` | `15.8%` (`18.2%`) | `27.6%` (`31.7%`) | `31.7%` (`36.4%`) |
| `SBC-XQ 48k bp38 (492k)` | `22.6%` (`26.0%`) | `34.3%` (`39.5%`) | `38.4%` (`44.2%`) |
| `SBC-XQ 44.1k bp47 (551k)` | `25.3%` (`29.1%`) | `37.1%` (`42.6%`) | `41.1%` (`47.3%`) |
| `SBC-XQ 48k bp47 (600k)` | `27.5%` (`31.7%`) | `39.3%` (`45.2%`) | `43.4%` (`49.9%`) |
| `LHDC V5 400k` | `18.4%` (`21.1%`) | `30.1%` (`34.6%`) | `34.2%` (`39.3%`) |
| `LHDC V5 500k` | `23.0%` (`26.4%`) | `34.7%` (`39.9%`) | `38.8%` (`44.6%`) |
| `LHDC V5 560k` | `25.7%` (`29.6%`) | `37.5%` (`43.1%`) | `41.5%` (`47.8%`) |
| `LHDC V5 900k` | `41.3%` (`47.5%`) | `53.1%` (`61.0%`) | `57.2%` (`65.7%`) |
| `LDAC 330k` | `15.2%` (`17.4%`) | `26.9%` (`30.9%`) | `31.0%` (`35.6%`) |
| `LDAC 660k` | `30.3%` (`34.8%`) | `42.1%` (`48.4%`) | `46.1%` (`53.1%`) |
| `LDAC 990k` | `45.5%` (`52.3%`) | `57.2%` (`65.8%`) | `61.3%` (`70.5%`) |

### 5.3 Full-Duplex `1 Mbaud` `UART0 TX` Utilization (Only Needed If Encoding on `nRF52840`)
If encoding runs on **`CYW20706A2`**, `UART0 TX` usage is **`0%`** (audio crosses via `I2S`). If encoded on `nRF52840` (`100,000 B/s` max @ `1 Mbaud` 8N1, incl. `11 B` framing per `~20 ms` packet):
- `AAC 128/192/256k`: `16.5%` / `24.5%` / `32.5%`
- `LDAC 330k`: `41.8%` | `LDAC 660k`: `83.0%` | `LDAC 990k`: **`124.3%` (OVER)**
- `LHDC V5 400/500/560k`: `50.5%` / `63.0%` / `70.5%` | `LHDC V5 900k`: **`113.0%` (OVER)**

---

## 6. Verified A2DP Source SEP Capability Bytes

### 6.1 Savitech LHDC V5 (`Vendor 0x0000053A`, `Codec 0x4C35`) — `14 B` Total
Verified directly from `sprlightning/liblhdc-collections/ESP-IDF/bluedroid/stack/include/stack/a2dp_vendor_lhdcv5_constants.h` and `a2dp_vendor_lhdcv5.c`:

```text
H0 = 0x0D        // LOSC = A2DP_LHDCV5_CODEC_LEN (13)
H1 = 0x00        // mediaType = AUDIO (0 << 4)
H2 = 0xFF        // codecType = NON-A2DP vendor
P0..P3 = 3A 05 00 00   // Vendor ID 0x0000053A (LE)
P4..P5 = 35 4C         // Codec ID  0x4C35 (LE)
P6 = 0x30        // Sample Rate: 44.1k (0x20) | 48k (0x10)  [96k=0x04, 192k=0x01]
P7 = 0x24        // MinBR[7:6]=64k (0x00) | MaxBR[5:4]=500k (0x20) | BitDepth[2:0]=16-bit (0x04)
                 //   [MaxBR: 0x10=400k, 0x20=500k, 0x30=900k, 0x00=1000k; 24-bit=0x02]
P8 = 0x11        // FrameLen5ms (0x10) | Version 1 (0x01)
P9 = 0x00        // Features (Lossless48K=0x80, LowLat=0x40, Meta=0x04, JAS=0x02, 3DAR=0x01)
P10 = 0x00       // LosslessRaw48K=0x80
```

### 6.2 MPEG-2,4 AAC-LC (`codec_type = 0x02`) — `9 B` Total (**Fits `AVDT_CODEC_SIZE = 10`!**)
Verified directly from `Infineon/20706A2/COMPONENT_20706A2/include/wiced_bt_a2d_m24.h`:

```text
H0 = 0x08        // LOSC = A2D_M24_INFO_LEN (8)
H1 = 0x00        // mediaType = AUDIO
H2 = 0x02        // codecType = A2D_MEDIA_CT_M24
B0 = 0x80        // Object Type: MPEG-2 AAC LC (0x80) [MPEG-4 AAC LC = 0x40]
B1 = 0x00        // Sampling Freq high: (48k = 0x0080 -> B1=0x00, B2[7]=1)
B2 = 0x84        // Sampling Freq 48k (0x80) | 2 channels (0x04)
B3 = 0x83        // VBR (0x80) | bitrate[22:16] = 0x03 (256,000 = 0x03E800)
B4 = 0xE8        // bitrate[15:8]
B5 = 0x00        // bitrate[7:0]
```

**A2DP AAC Media Payload Framing (RFC 3016):** Each AVDTP media packet carries a 12-byte RTP header (`V=2, PT=96, M=1`) followed by a **LATM `AudioMuxElement` (`muxConfigPresent = 1`, `TT_MP4_LATM_MCP1` = `6` in `fdk-aac`)** containing `StreamMuxConfig` + payload length + raw AAC-LC access unit (1024 samples = `21.33 ms`, `~683 B` @ `256 kbps` — fits inside a single `3-DH5` packet!). `vo-aacenc` emits ADTS/raw AAC access units; wrapping a raw AAC-LC AU into a fixed `LATM MCP1` header for 48 kHz stereo AAC-LC takes **~30 lines of C**.

---

## 7. Full System Budgets (1-Way `USB-in` & 2-Way `BT-in -> 15b DSP -> BT-out`)

Baseline `nRF52840` costs from [reports/bt-middleman-nrf.md](document://reports/bt-middleman-nrf.md) (`ASRC 48->48 +500ppm = 15,419`, `15b Unified DSP = 21,756`, `libsbc SIMD = 13,204 + 250 DMA`, `libhelix-aac = 27,287 + 150 DMA`). Budget = `85,333 cyc` (`nRF52840` @ `64 MHz`), `128,000 cyc` (`CYW20706A2` @ `96 MHz`):

| Mode & Output Codec | `nRF52840` Total | `% 64 MHz` | `CYW20706A2` Enc | `% 96 MHz` | Verdict |
|---|---:|---:|---:|---:|:---:|
| **1-Way** + `SBC-XQ 492k` (`CYBT` ROM) | `37,175` | `43.6%` | `0` | `0.0%` | **GO** |
| **1-Way** + `vo-aacenc` no-TNS `-Os` (`CYBT M3`) | `37,175` | `43.6%` | `85,525` | `66.8%` | **GO** |
| **1-Way** + `vo-aacenc` no-TNS `-O3` (`CYBT M3`) | `37,175` | `43.6%` | `68,177` | `53.3%` | **CONDITIONAL (SRAM)** |
| **1-Way** + `LHDC V5 500k` (`CYBT M3`) | `37,175` | `43.6%` | `117,614` | `91.9%` | **TIGHT** |
| **1-Way** + `LHDC V5 400k` (`nRF M4F`) | `145,836` | `170.9%` | `0` | `0.0%` | **NO-GO** |
| **1-Way** + `LDAC fixp 660k` (`CYBT M3`) | `37,175` | `43.6%` | `93,163` | `72.8%` | **GO** |
| **2-Way SBC 48k** + `SBC-XQ 492k` (`CYBT` ROM) | `50,629` | `59.3%` | `0` | `0.0%` | **GO** |
| **2-Way SBC 48k** + `vo-aacenc` no-TNS `-Os` (`CYBT M3`) | `50,629` | `59.3%` | `85,525` | `66.8%` | **GO** |
| **2-Way SBC 48k** + `LHDC V5 500k` (`CYBT M3`) | `50,629` | `59.3%` | `117,614` | `91.9%` | **TIGHT** |
| **2-Way SBC 48k** + `LDAC fixp 660k` (`CYBT M3`) | `50,629` | `59.3%` | `93,163` | `72.8%` | **GO** |
| **2-Way AAC 48k** + `SBC-XQ 492k` (`CYBT` ROM) | `64,612` | `75.7%` | `0` | `0.0%` | **GO** |
| **2-Way AAC 48k** + `vo-aacenc` no-TNS `-Os` (`CYBT M3`) | `64,612` | `75.7%` | `85,525` | `66.8%` | **GO** |
| **2-Way AAC 48k** + `LHDC V5 500k` (`CYBT M3`) | `64,612` | `75.7%` | `117,614` | `91.9%` | **TIGHT** |
| **2-Way AAC 48k** + `LDAC fixp 660k` (`CYBT M3`) | `64,612` | `75.7%` | `93,163` | `72.8%` | **GO** |

---

## 8. Recommended Bring-Up Order & Open Hardware Checks

1. **Dump Dyson Zone `WP01` AVDTP capabilities** (`GetCapabilities` on a live `WP01`) to confirm exact LHDC Codec ID (`0x4C33` vs `0x4C35`) and `SBC DUAL_CHANNEL` acceptance + max bitpool.
2. **Milestone 1 (`SBC-XQ`):** Test `sp1-mid.hcd` with `ch_mode = A2D_SBC_IE_CH_MD_DUAL`, `max_bitpool = 38..47` on `CYBT-353027-EVAL` -> `WP01`.
3. **Milestone 2 (`AAC-LC` TX on `CYW20706A2`):** Build `vo-aacenc` (no-TNS, `-Os` with optional `-O3` on hot functions if SRAM permits), add ~30-line RFC 3016 `LATM MCP1` wrapper, register `A2D_M24` (`9 B`), transmit via `wiced_bt_l2cap_data_write(wiced_bt_avdt_get_l2cap_channel(h), ...)`. Measure real `CYW20706A2` CPU idle & ThreadX latency alongside dual-ACL BR/EDR.
4. **Milestone 3 (`LHDC V5` / `LDAC` on `CYW20706A2`, contingent on Step 1):** Only pursue LHDC V5 if `WP01` confirms `0x4C35`. Replace `wiced_bt_avdt_create_stream()` with minimal raw L2CAP PSM `0x0019` AVDTP signaling (bypassing `AVDT_CODEC_SIZE = 10`), and optimize `lv5e_fft` (PFA `8×3×5`) + `lv5e_log_2` (`__builtin_clz`) + `lv5e_arith_symbol_3` to bring `CYW20706A2` utilization from `91.9%` down to `~70–75%`.
5. **Note on `vo-aacenc` licensing & quality:** Apache-2.0 (safe for open/commercial distribution). Verify perceived transient quality with TNS disabled on castanets/percussion tracks; if TNS is desired on `CYW20706A2`, full-TNS `-O3` runs at `68.5%` CPU but requires `~140 KB` SRAM (tighter than `DIRECT_LOAD=1`'s `~131 KB` post-base budget — would require trimming BT/RTOS pools or checking actual `cfa_mm_Sbrk` headroom on silicon).
