# CYW20706A2 AAC-LC `DIRECT_LOAD=1` Build & LHDC-V5 Cortex-M3 Optimization

**Scope:** Follow-up to [reports/bt-codecs-lhdc-sbcxq.md](document://reports/bt-codecs-lhdc-sbcxq.md) for SP-1 (`CYBT-353027-02` / `CYW20706A2` @ `96 MHz` Cortex-M3, no FPU/SIMD, `DIRECT_LOAD=1` volatile RAM-boot). Reproducible source-only kit published at [deliverables/bt-aac-lhdc-kit.zip](document://deliverables/bt-aac-lhdc-kit.zip).

## Executive Summary

1. **Real linked `sp1-mid-aac.hcd` (`DIRECT_LOAD=1`) builds cleanly** across `-Os`, hybrid (`hot8+basic` `-O3` / rest `-Os`), and `-O3` profiles with **zero undefined symbols**, **zero libc `malloc`/`stdio`**, and **126/128 ROM patch slots** (2 free).
   - **Recommended profile (`hybrid`):** `149,933 B` `.hcd` (`1.499 s` @ `1 Mbaud` 8N1), `135,736 B` static SRAM (including a **`49 KB` static `vo-aacenc` arena** and `10 KB` PCM ring/frame/RTP buffers), **`57,744 B` free SRAM** (`34.2 KB` remaining after `17.5 KB` BT pools + `6 KB` TX pool), and `70,305 cyc/64fr` (`54.9%` avg, `75.7%` max @ `256k`; `54.4%` avg / `75.4%` max @ `192k`).
2. **Zero-malloc C99 RFC 3016 RTP + MPEG-4 LATM muxer verified end-to-end** (`796 B` `.text`, `0 B` `.data`/`.bss` on M3). Feeding `vo-aacenc` no-TNS `-Os` (`adtsUsed=0`) through RTP/LATM -> strip 12 B RTP -> `ffmpeg -f loas` reports `aac_latm` LC `48 kHz` stereo with full-tail SNR matching ADTS (`26.93` / `28.82` / `29.46 dB` music at `128k` / `192k` / `256k`; `56.54 dB` tone).
3. **`I2S RX -> App SRAM` SDK audit is conclusive:** `20706A2` ships **no public I2S RX capture HAL API**. The only zero-undocumented-MMIO intercept path is patching exported `SBC_Encoder_encode` (`0x09e581`) via exported ROM helper `Ad1dee800` (`0x0d09a5`) using **1 of 3 free ROM patch slots** (`125 -> 126/128`). Because the 20706A2 ROM binary is absent from the SDK, caller behavior on `return 0` and ISR vs thread context require hardware (HIL) verification.
4. **Bit-exact `LHDC-V5-Encoder` Cortex-M3 optimization hit the `<= 75%` target at both `400k` and `500k`:**
   - `400k` (`idx=5`): `117,200 (91.6%)` -> **`94,018 cyc/64fr (73.5%)`**, `max64` `116.6%` -> **`92.5%`**.
   - `500k` (`idx=6`): `118,712 (92.7%)` -> **`95,353 cyc/64fr (74.5%)`**, `max64` `101.3%` -> **`81.3%`**.
   - `900k` (`idx=7`): `130,207 (101.7%)` -> **`104,725 cyc/64fr (81.8%)`**, `max64` `158.2%` -> **`125.3%`**.
   - **6/6 bit-exact SHA-256 matches** across both `music_48k.wav` and `tone_48k.wav`, while `.text` **shrank** by `248 B` (`41,904 -> 41,656 B`) and stack shrank by `8 B` (`636 -> 628 B`).

---

## 1. CYW20706A2 `I2S RX -> App SRAM` Audit

Every header, prebuilt archive (`libraries/prebuilt/*.a`), and symbol table (`20703_ram_ext.sym`) in `Infineon/20706A2` was checked:

| Candidate | Location | Finding | Verdict |
|---|---|---|---|
| `wiced_audio_register_codec_handler()` | `wiced_bt_audio_codec.h:250` | Declared in header (`WICED_AUDIO_CODEC_AAC_ENC = 1<<4`), **absent** from `20703_ram_ext.sym` and all `.a` archives | Dead header declaration |
| `wiced_i2s_test_*` | `wiced_i2s_test.h`, `wiced_i2s_test.a` | **TX only.** `lite_host_testFillFifo` writes 128 x 32-bit stereo words to `0x00326000` (bank 0, IRQ `0x400`) and `0x00326200` (bank 1, IRQ `0x800`) via `install_patch_aa_processFIFOInterrupt` (`A6827a000`) | TX only, not RX |
| `class Pcm` (`bufferRead`, `intConfig`) | `include/internal/pcmdriver.h` | Internal C++ BCM20703 mic driver (`PCM_FIFO_DEPTH=40`, 8/16 kHz); symbols **absent** from `20703_ram_ext.sym` | Unavailable |
| `arip_audHandleI2S2Fifo_patch` | `wiced_audio_source.a` | Configures MMIO `0x00326c2c` (direction bits `4`/`8`), `0x00327000`..`0x00327264` (`arip` block), `0x00326c04` (IRQ mask). RX FIFO base/IRQ bitmask are inside closed ROM | Unprovable without ROM dump |
| **`SBC_Encoder_encode` ROM patch** | `20703_ram_ext.sym:619`, `sbc_encoder.h:256` | Exported at `0x09e581`. `Ad1dee800` (`0x0d09a5`, identical patch installer used by all 5 patches in `wiced_audio_source.a`) redirects it to RAM using **1 slot** (`125 -> 126/128`) while `wiced_audio_start(WICED_FALSE, AUDIO_ROUTE_I2S, ...)` drives I2S RX slave mode | **Best path (needs HIL check)** |

**HIL items required before production:**
1. Confirm `wiced_audio_start(AUDIO_ROUTE_I2S)` calls patched `SBC_Encoder_encode` with `len` in bytes vs samples (shim currently guards `len >= 256 ? len>>2 : len>>1`).
2. Confirm returning `0` cleanly suppresses ROM SBC media packet transmission without wedging the audio state machine or interfering with `wiced_bt_l2cap_data_write(src_lcid, ...)`.
3. Confirm whether `SBC_Encoder_encode` runs in ISR or audio-thread context (the shim pushes into a lock-free `1024`-stereo-sample SPSC ring and encodes from a 5 ms `wiced_timer_t` callback).

---

## 2. Zero-Malloc C99 RTP + MPEG-4 LATM (`RFC 3016`) Muxer

Implemented in `sp1_rtp_latm.{h,c}` (`arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -std=c99 -Wall -Wextra -Werror -pedantic`):
- **Footprint:** `796 B` `.text`, `0 B` `.data`, `0 B` `.bss`, zero heap allocation.
- **Format:** Fixed 12 B RTP header (`V=2, M=1, PT=96`) + `AudioMuxElement(muxConfigPresent=1)` with `StreamMuxConfig` (`audioMuxVersion=0`, `allStreamsSameTimeFraming=1`, `numSubFrames=0`, `numProgram=0`, `numLayer=0`, 16-bit AAC-LC `AudioSpecificConfig` `0x1190` for 48 kHz stereo, `frameLengthType=0`, `latmBufferFullness=0xFF`, multi-byte `PayloadLengthInfo` for `len >= 255`).
- **Unit tests (`test_rtp_latm.py`):** Passed payload lengths `1, 254, 255, 256, 510, 511, 600, 128`, `cfg_period=4` (`useSameStreamMux` toggle), `44.1k`/`48k` `sr_index`, overflow guard, and reset.
- **Round-trip (`vo-aacenc` no-TNS `-Os` on Unicorn M3, `adtsUsed=0` -> RTP/LATM -> strip 12 B RTP -> 3 B LOAS sync -> `ffmpeg -f loas`):**
  - `ffprobe`: `codec_name=aac_latm`, `profile=LC`, `sample_rate=48000`, `channels=2`, `channel_layout=stereo`.

| Vector | Bitrate | `cfg_p` | Avg Raw | Avg RTP+LATM | Max Pkt | Overhead | Full-Tail SNR (`lag=1600`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `music_48k.wav` | `128k` | `1` | `341.3 B` | `361.1 B` | `550 B` | `19.8 B` | **`26.93 dB`** |
| `music_48k.wav` | `192k` | `1` | `512.0 B` | `532.7 B` | `744 B` | `20.7 B` | **`28.82 dB`** |
| `music_48k.wav` | `256k` | `1` | `682.6 B` | `703.8 B` | **`900 B`** | `21.1 B` | **`29.46 dB`** |
| `music_48k.wav` | `256k` | `8` | `682.6 B` | `699.4 B` | `895 B` | `16.8 B` | **`29.46 dB`** |
| `tone_48k.wav` | `128k/192k/256k` | `1` | `341.3–682.6 B` | `361.3–703.6 B` | `435–704 B` | `20.0–21.0 B` | **`56.54 dB`** |

**MTU catch:** At `256k`, peak `vo-aacenc` RTP/LATM frames reach **`900 B`**, exceeding the legacy `672 B` and `895 B` A2DP MTUs (`192k` peaks at `744 B`, `128k` at `550 B`). `sp1_mid_aac_shim.h` uses `1024 B` buffers and defaults to `192000 bps` (safe for standard `895 B` / 3-DH5 `1017 B` L2CAP MTUs); `256k` requires negotiating `MTU >= 900 B`.

---

## 3. Hybrid `-Os/-O3` `vo-aacenc` Sweep & Linked `sp1-mid-aac.hcd`

### `vo-aacenc` no-TNS Cortex-M3 (`96 MHz`, budget `128,000 cyc/64fr`) Pareto Sweep (`256k` music)

| Config | `-O3` TUs (rest `-Os`) | `.text` | Total w/ `48,928 B` heap | `avg64` (`%`) | `max64` (`%`) |
|---|---|---:|---:|---:|---:|
| `all_os` | *(none)* | `57,524 B` | `104.0 KB` | `85,711` (`67.0%`) | `117,432` (`91.7%`) |
| `basic_o3` | `basicop2`, `oper_32b` | `58,064 B` | `104.5 KB` | `83,786` (`65.5%`) | `113,841` (`88.9%`) |
| `hot2` | `sf_estim`, `transform` | `59,400 B` | `105.8 KB` | `80,023` (`62.5%`) | `109,514` (`85.6%`) |
| `hot4` | + `quantize`, `bit_cnt` | `60,712 B` | `107.1 KB` | `77,353` (`60.4%`) | `105,662` (`82.5%`) |
| `hot6` | + `bitbuffer`, `block_switch` | `62,108 B` | `108.5 KB` | `76,595` (`59.8%`) | `104,957` (`82.0%`) |
| `hot6_basic` | `hot6` + `basicop2`, `oper_32b` | `62,648 B` | `109.0 KB` | `74,670` (`58.3%`) | `101,366` (`79.2%`) |
| `hot8` | `hot6` + `dyn_bits`, `band_nrg` | `64,280 B` | `110.6 KB` | `72,230` (`56.4%`) | `100,498` (`78.5%`) |
| **`hot8_basic`** | `hot8` + `basicop2`, `oper_32b` | **`64,820 B`** | **`111.1 KB`** | **`70,305` (`54.9%`)** | **`96,908` (`75.7%`)** |
| `all_o3` | *(all)* | `75,136 B` | `121.2 KB` | `68,329` (`53.4%`) | `93,993` (`73.4%`) |

At `192k`, `hot8_basic` measures **`69,634 cyc/64fr` (`54.4%` avg)** / **`96,487` (`75.4%` max)**.

### Real Linked `DIRECT_LOAD=1` (`0x2404F0`) `.hcd` Builds (`Infineon/20706A2` + `cgs v1.6.0.0002`)

Static `.bss` **explicitly reserves the `49 KB` `vo-aacenc` arena + `10 KB` audio buffers** (zero hidden `cfa_mm_Sbrk`), and `sp1_mid_aac_cfg.c` drops both `8 KB` SBC buffers (`16 KB` reclaimed).

| Image | `.text` | `.rodata` | `.data` | `.bss` | Total Static SRAM | Free SRAM (`..0x246E00`) | Free below `DIRECT_LOAD` (`0x2404F0`) | Patches | `.hcd` Size | `1 Mbaud` Load |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `sp1-mid.hcd` (baseline SBC/XQ) | `7,812 B` | `468 B` | `28 B` | `372 B` | `8,876 B` | `184,604 B` | `157,708 B` | `125/128` | `81,767 B` | `0.818 s` |
| `sp1-mid-aac-os.hcd` | `42,740 B` | `24,520 B` | `56 B` | `60,928 B` | `128,440 B` | **`65,040 B`** | `38,144 B` | `126/128` | `142,434 B` | `1.424 s` |
| **`sp1-mid-aac-hybrid.hcd`** | `50,032 B` | `24,524 B` | `56 B` | `60,928 B` | `135,736 B` | **`57,744 B`** | `30,848 B` | `126/128` | `149,933 B` | `1.499 s` |
| `sp1-mid-aac-o3.hcd` | `60,316 B` | `24,560 B` | `56 B` | `60,928 B` | `146,056 B` | **`47,424 B`** | `20,528 B` | `126/128` | `160,547 B` | `1.605 s` |

After subtracting `sp1_mid_cfg_buf_pools` (`17,520 B`) + `tx_pool` (`6,144 B`) = `23,664 B`, **`sp1-mid-aac-hybrid.hcd` retains `34,080 B` (`33.3 KB`)** of dynamic headroom for BT stack/timers.

**Tooling catch (fixed in `build-direct-aac.sh`):** Infineon's `make/scripts/READELF.pm` unconditionally calls `read($ELFFILE, $buf, $sh_size)` even for `SHT_NOBITS` (`.bss`), failing with `section 5 read incorrectly` once `.bss` exceeds trailing ELF metadata (`60,928 B` > symtab/strtab). `build-direct-aac.sh` copies `READELF.pm` into `$OUT/scripts_fix/` and skips `seek`/`read` when `sh_type == 8`.

**`AVDTP GetCapabilities` raw hex dump:** `sp1_mid_aac.c` emits `SP1_EVT_PEER_CODEC_CAP (0x0515)` on every `AVDT_GETCAP_CFM_EVT` with `[err(1), seid(1), psc_mask(2 LE), num_codec(1), codec_len(1), raw_bytes(10), ascii_hex(20)]`. Because `CYW20706A2` ROM truncates `p_cfg->codec_info` at `AVDT_CODEC_SIZE = 10`, inspecting Dyson Zone `WP01`'s full `12–14 B` LHDC IE (`0x4C33` vs `0x4C35`) still requires a raw L2CAP PSM `0x0019` capture (e.g. BlueZ `btmon` or an `avdt_msg_prs` patch).

---

## 4. Bit-Exact `LHDC-V5-Encoder` Cortex-M3 Optimization (`lhdcv5_m3_opt.patch`)

Measured on Unicorn `2.1.4` TRM-calibrated Cortex-M3 @ `96 MHz` (`128,000 cyc / 64 fr` budget, `48 kHz` stereo, `mtu=1023`, `-O3 -DLHDCV5_MAX_SAMPLE_RATE=48000`, steady-state frames `2..19` of `20 x 5 ms` frames).

### Key Changes (`985`-line diff across 5 files)
1. **`lhdcv5_int.h` / `lhdcv5_math.c`:** Replaced 4-branch + 256 B LUT `lv5e_log_2()` with inline `val ? (uint8_t)(32 - __builtin_clz(val)) : 0` (exact for all `2^32` inputs; 2 cycles).
2. **`lhdcv5_fft.c`:** Separated `kf_work_120` (`noinline`) from `240`/`480` to eliminate `164 B` of stack spills. Added `kf_bfly5_m1_all` (eliminates `4` unit-twiddle complex multiplies × `24` rows = `384 SMULLs`/FFT, mathematically exact since `|x| < 2^29` after `inv5`), `kf_bfly3_m5_all`, `kf_bfly2_m15_all`, and forward-only `kf_bfly4_m30_fwd` (each skips `u=0` unit twiddles and batches all groups to remove 66 function calls/frame).
3. **`lhdcv5_arith.c`:** Added register-hoisted batch `lv5e_arith_encode_buf()` eliminating double-pointer aliasing reloads and per-symbol call frames; kept variable count lean (avoiding a 9-variable register spill caught during profiling that cost `+2,940 cyc/64fr`!). Added branchless `symbol_num == 3` fast path in `noinline symbol_data_calc` and register-counter `table_len == 3` fast path in `lv5e_arith_esti`.
4. **`lhdcv5_freq.c`:** Specialized 48 kHz 16-bit post-twiddle (`num2 == 120`, `scalar_shift == 15`, `pos_twid_scalar_shift == 22`) replacing runtime variable 64-bit shifts with immediate shifts and `(re << 7) - (re << 3)` multiply-by-120.
5. **`lhdcv5_process.c`:** Hoisted `valid` and added `__restrict` in `lhdc_enc_nbyte_esti` / `coef_calc` (fixing a compiler reload of `level->valid` every iteration!), split `lhdc_enc_symbol_generation_step_2` into two branchless-outer loops, called `lv5e_arith_encode_buf`, and cast FIR filter constants in `lv5e_enc_freq_shift` to `int32_t` (single `SMULL`).
   - *Catch during validation:* Splitting `step_1` broke `idx_max + 1` semantics on the first iteration past `idx_max`; SHA-256 caught it immediately and `step_1` was kept exact.

### Before / After Results (`music_48k.wav`)

| Bitrate | Baseline `avg64` (`%`) | Optimized `avg64` (`%`) | Avg Delta | Baseline `max64` (`%`) | Optimized `max64` (`%`) | Max Delta | SHA-256 |
|---|---:|---:|---:|---:|---:|---:|---|
| `400k` (`idx=5`) | `117,200` (`91.6%`) | **`94,018` (`73.5%`)** | **`-23,182` (`-18.1 pp`)** | `149,271` (`116.6%`) | **`118,458` (`92.5%`)** | `-30,813` (`-24.1 pp`) | **BIT-EXACT** |
| `500k` (`idx=6`) | `118,712` (`92.7%`) | **`95,353` (`74.5%`)** | **`-23,359` (`-18.2 pp`)** | `129,630` (`101.3%`) | **`104,011` (`81.3%`)** | `-25,619` (`-20.0 pp`) | **BIT-EXACT** |
| `900k` (`idx=7`) | `130,207` (`101.7%`) | **`104,725` (`81.8%`)** | **`-25,482` (`-19.9 pp`)** | `202,479` (`158.2%`) | **`160,361` (`125.3%`)** | `-42,118` (`-32.9 pp`) | **BIT-EXACT** |

- **Code & memory:** `.text` `41,904 -> 41,656 B` (`-248 B`), `ctx = 51,332 B` (unchanged), peak stack `636 -> 628 B` (`-8 B`).
- **SHA-256 verified 6/6:** `music_48k.wav` and `tone_48k.wav` at `idx=5/6/7` all match baseline bit-for-bit (exact digests recorded in `README.md` inside [deliverables/bt-aac-lhdc-kit.zip](document://deliverables/bt-aac-lhdc-kit.zip)).
- **Remaining caveats for LHDC on `CYW20706A2`:** `400k`/`500k` now have `25–26%` average CPU headroom (`7.5–18.7%` peak headroom on `music_48k.wav`), but still require (a) Dyson Zone `WP01` Codec ID check (`0x4C33` vs `0x4C35`), and (b) raw L2CAP PSM `0x0019` AVDTP `SET_CONFIG` because LHDC V5's 14 B IE exceeds `AVDT_CODEC_SIZE = 10`.

---

## 5. Next Steps (HIL)

1. Flash `sp1-mid-aac-hybrid.hcd` (built locally from the kit) onto `CYBT-353027-02` over `1 Mbaud` `UART0` (`~1.5 s`).
2. Pair with Dyson Zone `WP01`; record `SP1_EVT_PEER_CODEC_CAP (0x0515)` and run a BlueZ `btmon` `AVDTP GetCapabilities` dump to settle `0x4C33` vs `0x4C35`.
3. Validate `SBC_Encoder_encode` (`0x09e581`) patch-trap `return 0` behavior, `len` unit, and ISR vs thread context on live I2S slave PCM, and verify negotiated L2CAP MTU (`>= 744 B` for `192k`, `>= 900 B` for `256k`).
