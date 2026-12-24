# SP-1 `nRF52840` BT Audio Middleman Proof (`BT-In -> v5 DSP -> BT-Out`)

- **Scope:** `nRF52840` (`64 MHz`, `fpv4-sp-d16`, `256 KB` SRAM, `756 KB` Flash) compressed-audio UART RX, SBC & AAC-LC decoding, `44.1 -> 48 kHz` `asrc.S` verification, and end-to-end CPU/SRAM/Flash/latency budget against actual v5 DSP (`spfw-v4.2.1` + `v5-track-peq-asrc` v2 + `v5-track-atmos-spatial` v2).
- **Deliverable:** [deliverables/bt-middleman-nrf.zip](document://deliverables/bt-middleman-nrf.zip) (`proto/sbcrx.{h,c}`, `verify/sbcrx.c`, and Cortex-M4F Unicorn benchmark harnesses).
- **Companion Track:** `CYW20706` radio/SDK/`.hcd` + volatile RAM-boot (`proto/cybtload.{h,c}`) lives in the sibling track report.

## Executive Verdict: **GO** (with 2-line `dsp/asrc.c` bypass for `44.1 kHz`)

Running **live compressed BT decode + ASRC + full v5 DSP** on the `nRF52840` fits comfortably inside our `85,333 cyc` (`1.333 ms` @ `64 MHz`) block budget, `119,248 B` free SRAM, and `551,256 B` free Flash:

- **SBC (`google/libsbc`, Apache-2.0, `arm-v7em` SIMD):**
  - `48 kHz` JS `bp=51` (`345 kbps`) + ASRC + `15b` (`10b PEQ + 3b Tone + 2b Loudness`): **`50,629 cyc` (`59.3%`)** — **GO** (`+15%` margin = `68.2%`). With `Spatial 2.0`: `10b PEQ + Spatial` = **`65,074 cyc` (`76.3%`, GO)**; `15b + Spatial` = **`71,187 cyc` (`83.4%`, TIGHT)**.
  - `44.1 kHz` JS `bp=53` (`328 kbps`) + `15b`: **`OVER` (`85,743 cyc`, `100.5%`)** on unmodified v5 `2-row` ASRC cache (`+2ws`), but **`GO` (`58,038 cyc`, `68.0%`)** with direct-SRAM `28 KB` table or **`GO` (`65,206 cyc`, `76.4%`)** with direct-Flash (`+2ws`, `0 B` extra SRAM) once `dsp/asrc.c` skips `sp1_asrc_copy_row` + `run_pairs` when `|step - 2^32| >= 2^25`.
- **AAC-LC (`libhelix-aac` ARMv7E-M, SBR disabled, `RPSL 1.0`):**
  - Avoids double-SBC loss from iPhone/macOS sources!
  - `48 kHz 256 kbps` + ASRC + `15b`: **`64,612 cyc` (`75.7%`)** — **GO** (`+15%` margin = `87.1%`). Must decode on a lower-priority thread (`K_PRIO_PREEMPT(2)`) because one 1024-sample AAC frame is a `6.8–7.1 ms` burst.
  - `44.1 kHz 256 kbps` + direct-SRAM ASRC + `10b PEQ`: **`65,742 cyc` (`77.0%`, GO)**; with `15b`: **`71,855 cyc` (`84.2%`, TIGHT)**. Disable `Spatial 2.0` during AAC-LC decode.
- **Combined Flash (both SBC + AAC-LC + `sbcrx`):** **`59,492 B` (`58.1 KB`)** out of `551,256 B` free (`10.8%`).

## 1. Cortex-M4F Unicorn Decoder Benchmarks

Compiled with `arm-none-eabi-gcc 13.2.1` (`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -O3 -ffp-contract=off -ffunction-sections -fdata-sections -nostdlib -Wl,--gc-sections`). Timing uses a TRM-calibrated model (`1 + N` `LDM`/`STM`/`PUSH`/`POP`/`VLDM`/`VSTM`, `2` cyc taken-branch refill, `7` cyc avg `SDIV`/`UDIV`, `1` cyc `SMULL`/`SMLAL`/SIMD, `1` cyc FP RAW interlock).

Calibration vs repo `v5-track-peq-asrc.md` (`asrc.S`, `48 -> 48 kHz`):

| Rate | `v5-track-peq-asrc.md` | This TRM Model | Delta |
|---|---:|---:|---:|
| `48 -> 48 kHz`, `0 ppm` (cold) | `13,551 cyc` | `13,527 cyc` | `-0.18%` |
| `48 -> 48 kHz`, `+100 ppm` | `13,872 cyc` | `13,918 cyc` | `+0.33%` |
| `48 -> 48 kHz`, `+500 ppm` | `15,160 cyc` | `15,419 cyc` | `+1.71%` |
| `48 -> 48 kHz`, `-500 ppm` | `15,797 cyc` | `15,354 cyc` | `-2.81%` |

*(Unicorn JIT note: code hooks are attached once before `emu_start` and gated with a Python flag so Unicorn 2.1.4 never reuses unhooked translated blocks across runs.)*

### 1.1 SBC Decoder (`google/libsbc`, Apache-2.0, zero-malloc)

Canonical A2DP streams (8 subbands, 16 blocks, Joint Stereo, Loudness): `44.1 kHz bp=53` (`119 B/fr`, `327,993 bps`), `48 kHz bp=51` (`115 B/fr`, `345,000 bps`), `48 kHz bp=49` (`111 B/fr`, `333,000 bps`). Decoder-only ELF (`sbc_encode` GC'd):

- **C-only:** `10,480 B` Flash, `0 B` `.data`, `660 B` `sbc_t`, `512 B` PCM buf, `968 B` peak stack.
- **`arm-v7em` SIMD (`-DSBC_ASM`, `src/arm-v7em/sbc.s`):** **`9,164 B` Flash** (`-1,316 B`), `0 B` `.data`, `660 B` `sbc_t`, `512 B` PCM buf, `968 B` peak stack.

| Variant & Stream | Insns / 128 | TRM cyc / 128 (max) | cyc / 64 in | **cyc / 64 out @ 48k** | SIMD ops | Lag / SNR vs WAV |
|---|---:|---:|---:|---:|---:|---|
| C-only `44.1k JS bp53 music` | 28,963 | 43,466 (43,599) | 21,733 | 19,967 | 2,560 | 73 / 25.2 dB |
| C-only `44.1k JS bp53 tone` | 27,310 | 41,674 (42,187) | 20,837 | 19,144 | 2,560 | 73 / 48.4 dB |
| C-only `48.0k JS bp51 music` | 28,724 | 43,150 (43,668) | 21,575 | 21,575 | 2,560 | 73 / 24.8 dB |
| C-only `48.0k JS bp51 tone` | 27,746 | 42,159 (42,220) | 21,080 | 21,080 | 2,560 | 73 / 52.5 dB |
| C-only `48.0k JS bp49 music` | 28,569 | 42,925 (43,566) | 21,462 | 21,462 | 2,560 | 73 / 24.1 dB |
| **SIMD `44.1k JS bp53 music`** | **17,161** | **26,725 (26,857)** | **13,362** | **12,277** | **1,792** | **73 / 25.2 dB** |
| SIMD `44.1k JS bp53 tone` | 15,508 | 24,933 (25,447) | 12,467 | 11,454 | 1,792 | 73 / 48.4 dB |
| **SIMD `48.0k JS bp51 music`** | **16,922** | **26,409 (26,928)** | **13,204** | **13,204** | **1,792** | **73 / 24.8 dB** |
| SIMD `48.0k JS bp51 tone` | 15,944 | 25,418 (25,478) | 12,709 | 12,709 | 1,792 | 73 / 52.5 dB |
| SIMD `48.0k JS bp49 music` | 16,767 | 26,184 (26,826) | 13,092 | 13,092 | 1,792 | 73 / 24.1 dB |

Enabling `google/libsbc`'s built-in `arm-v7em/sbc.s` (`SHASX`/`SHSAX`/`PKHTB`/`SMLAD`) cuts cycles by **`-38.5%`** (`43,466 -> 26,725` cyc/frame) and shrinks Flash by `1,316 B` with identical output.

*(Total `SBC` middleman SRAM incl. `16 x 160 B` compressed ring + `1 KB` stack = **`4,756 B` / `4.6 KB`**.)*

### 1.2 AAC-LC Decoder (`libhelix-aac`, SBR disabled, zero-malloc `AACInitDecoderPre`)

Source: `pschatzmann/arduino-libhelix` (`libhelix-aac`, ARM inline asm enabled for `smull`/`ssat`/`clz`/`smlal`, `__builtin_abs` inlined, `HELIX_FEATURE_AUDIO_CODEC_AAC_SBR` disabled).

- **License caveat:** `libhelix-aac` is **RPSL 1.0** (not Apache-2.0/MIT). Acceptable for open-source/personal builds; confirm RPSL compliance (or substitute a commercially licensed decoder) before closed-source redistribution.
- **Footprint:** **`48,184 B` Flash**, `0 B` `.data`, **`20,896 B` static arena** (`AACInitDecoderPre` exact minimum), `4,096 B` 1-frame PCM buf, **`424 B` peak stack**.
- **Output parity:** Cross-checked against `ffmpeg` decoded `48 kHz 256 kbps` AAC-LC tone: `lag=0`, `rmse=34.16 LSB`, **`SNR=50.6 dB`**.

| Stream (`256 kbps` stereo ADTS) | Insns / 1024 | TRM cyc / 1024 (max) | cyc / 64 in | **cyc / 64 out @ 48k** | `smull` | `div` |
|---|---:|---:|---:|---:|---:|---:|
| `44.1k 256k music` | 317,304 | 456,172 (466,522) | 28,511 | **26,194** | 19,167 | 0 |
| `44.1k 256k tone` | 310,112 | 443,991 (454,703) | 27,749 | 25,495 | 19,464 | 0 |
| `48.0k 256k music` | 306,210 | 436,599 (447,489) | 27,287 | **27,287** | 19,037 | 0 |
| `48.0k 256k tone` | 303,652 | 433,652 (443,367) | 27,103 | 27,103 | 19,172 | 0 |

*(Total `AAC-LC` middleman SRAM incl. `4 x 1,536 B` AU ring + `2,048`-frame `i16` PCM jitter buffer + `1 KB` stack = **`40,352 B` / `39.4 KB`**.)*

## 2. `44.1 -> 48 kHz` `asrc.S` Verification (`ratio = 0.91875 ± 500 ppm`)

### 2.1 Critical Cache-Thrash Finding & 2-Line Fix

At `44.1 -> 48 kHz`, phase advances `0.91875 * 128 = 117.6` rows/sample (`-10.4 mod 128`). Thus **`idx0` changes on every output sample**:
- `v5`'s `2-row` (`448 B`) SRAM cache gets **`0%` hits**, executing `sp1_asrc_copy_row` (`224 B` Flash -> SRAM) **64 times/block** (`3,584` Flash word reads).
- `sp1_asrc_run_pairs_q31_asm` fails `idx1 != idx0` on all 64 samples, paying prologue/epilogue overhead before falling through to `sp1_asrc_dot_q31_asm`.

| Strategy (`64` output frames @ `48 kHz`) | Extra SRAM | `48->48` `+500 ppm` | `44.1->48` `0 ws` | `44.1->48` `Flash rd` | `44.1->48` **`est(+2ws)`** | `44.1->48` `est(+3ws)` |
|---|---:|---:|---:|---:|---:|---:|
| v5 `2-row` cache + `run_pairs` (current) | 448 B | **15,419** | 44,292 | 3,584 | **51,460** | 55,044 |
| `4-row` cache (no `run_pairs`) | 896 B | 25,590 | 36,237 | 3,584 | 43,405 | 46,989 |
| **Direct Flash read (bypass copy + `run_pairs`)** | **0 B** | 23,786 | 23,755 | 3,584 | **30,923** | 34,507 |
| **Full 128-row SRAM table (bypass `run_pairs`)** | **28,672 B** | 23,786 | **23,755** | **0** | **23,755** | **23,755** |

**Fix:** Keep v5's `2-row cache + run_pairs` when `|step - 2^32| < 2^25` (`48 -> 48 kHz ±7,800 ppm`), and branch straight to `sp1_asrc_dot_q31_asm` (reading Flash or a `28 KB` SRAM copy) when `|step - 2^32| >= 2^25`. That alone saves **`20,537 cyc/block` (`-46.4%`)** at `0 B` SRAM or **`27,705 cyc/block` (`-53.8%`)** vs `+2ws` with the `28 KB` SRAM mirror (`85.8 KB` SRAM still free in SBC mode!).

### 2.2 Exact `44.1 -> 48 kHz` THD+N & Imaging Rejection (4-term Blackman-Harris, 16,384 pt)

| Tone | `0 ppm` THD+N (gain) | `+500 ppm` THD+N | `-500 ppm` THD+N | Worst Spur (`0 ppm`) |
|---|---:|---:|---:|---|
| `997 Hz` | **`-89.64 dB`** (`+0.0020 dB`) | `-88.41 dB` | `-92.78 dB` | `-98.00 dB @ 1,019.5 Hz` |
| `10 kHz` | **`-89.83 dB`** (`+0.0003 dB`) | `-96.65 dB` | `-89.41 dB` | `-97.58 dB @ 10,022.5 Hz` |
| `18 kHz` | **`-81.01 dB`** (`-0.0073 dB`) | `-81.02 dB` | `-81.02 dB` | `-85.04 dB @ 21,899.4 Hz` |
| **`19 kHz`** | **`-49.01 dB`** (`-0.1823 dB`) | `-49.01 dB` | `-49.01 dB` | **`-52.75 dB @ 22,901.4 Hz`** |

At `19 kHz` (`44.1 kHz` input), the first spectral image (`44.1 - 19 = 25.1 kHz`) folds to ultrasonic `48 - 25.1 = 22.9 kHz` at `-52.2..-52.8 dB` because `genasrc.py` projected `0..20 kHz` referenced to `48 kHz`. Inaudible in practice (SBC/AAC also roll off sharply near `19 kHz`), and cleanly fixable with a `44.1`-tuned filter bank if ultrasonic cleanliness matters.

## 3. End-to-End `nRF52840` Budget (`64` Output Frames @ `48 kHz` = `85,333 cyc`)

Using measured v5 DSP costs (`PEQ 6b = 11,293`, `PEQ 10b = 15,643`, `Unified 15b [10+3+2] = 21,756`, `Spatial 2.0 2.0x = 20,558`), `ASRC 48->48 +500 ppm = 15,419`, and `UARTE0 EasyDMA + sbcrx = 250 (SBC) / 150 (AAC)` amortized cycles/block:

| Configuration | Dec | ASRC | DSP | Spatial | Total | % Budget | `+15%` Margin | Verdict |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `SBC 48k` + ASRC + `6b PEQ` | 13,204 | 15,419 | 11,293 | 0 | **40,166** | 47.1% | 54.1% | **GO** |
| `SBC 48k` + ASRC + `10b PEQ` | 13,204 | 15,419 | 15,643 | 0 | **44,516** | 52.2% | 60.0% | **GO** |
| `SBC 48k` + ASRC + `15b (10+3+2)` | 13,204 | 15,419 | 21,756 | 0 | **50,629** | 59.3% | 68.2% | **GO** |
| `SBC 48k` + ASRC + `10b` + `Spatial` | 13,204 | 15,419 | 15,643 | 20,558 | **65,074** | 76.3% | 87.7% | **GO** |
| `SBC 48k` + ASRC + `15b` + `Spatial` | 13,204 | 15,419 | 21,756 | 20,558 | **71,187** | 83.4% | 95.9% | TIGHT |
| `SBC 44.1k` + v5 cache(`+2ws`) + `15b` | 12,277 | 51,460 | 21,756 | 0 | **85,743** | 100.5% | 115.6% | **OVER** |
| `SBC 44.1k` + DirFlash(`+2ws`) + `15b` | 12,277 | 30,923 | 21,756 | 0 | **65,206** | 76.4% | 87.9% | **GO** |
| `SBC 44.1k` + DirSRAM(`28 KB`) + `15b` | 12,277 | 23,755 | 21,756 | 0 | **58,038** | 68.0% | 78.2% | **GO** |
| `SBC 44.1k` + DirSRAM + `15b` + `Spatial` | 12,277 | 23,755 | 21,756 | 20,558 | **78,596** | 92.1% | 105.9% | TIGHT |
| `AAC 48k` + ASRC + `6b PEQ` | 27,287 | 15,419 | 11,293 | 0 | **54,149** | 63.5% | 73.0% | **GO** |
| `AAC 48k` + ASRC + `10b PEQ` | 27,287 | 15,419 | 15,643 | 0 | **58,499** | 68.6% | 78.8% | **GO** |
| `AAC 48k` + ASRC + `15b (10+3+2)` | 27,287 | 15,419 | 21,756 | 0 | **64,612** | 75.7% | 87.1% | **GO** |
| `AAC 48k` + ASRC + `10b` + `Spatial` | 27,287 | 15,419 | 15,643 | 20,558 | **79,057** | 92.6% | 106.5% | TIGHT |
| `AAC 48k` + ASRC + `15b` + `Spatial` | 27,287 | 15,419 | 21,756 | 20,558 | **85,170** | 99.8% | 114.8% | **OVER** |
| `AAC 44.1k` + DirSRAM + `10b PEQ` | 26,194 | 23,755 | 15,643 | 0 | **65,742** | 77.0% | 88.6% | **GO** |
| `AAC 44.1k` + DirSRAM + `15b` | 26,194 | 23,755 | 21,756 | 0 | **71,855** | 84.2% | 96.8% | TIGHT |
| `AAC 44.1k` + v5 cache(`+2ws`) + `15b` | 26,194 | 51,460 | 21,756 | 0 | **99,560** | 116.7% | 134.2% | **OVER** |

### 3.1 Memory vs `v5-r2-all` Free Headroom (`119,248 B` SRAM, `551,256 B` Flash)

| Profile | Added SRAM | Remaining Free SRAM | Added Flash | Remaining Free Flash |
|---|---:|---:|---:|---:|
| `SBC` (`48k` or `DirFlash`) + `sbcrx` | `4,756 B` (4.6 KB) | `114,492 B` (111.8 KB) | `11,308 B` (11.0 KB) | `539,948 B` (527.3 KB) |
| `SBC` (`44.1k DirSRAM 28 KB`) + `sbcrx` | `33,428 B` (32.6 KB) | `85,820 B` (83.8 KB) | `11,308 B` (11.0 KB) | `539,948 B` (527.3 KB) |
| `AAC-LC` (`48k` or `DirFlash`) + `sbcrx` | `40,352 B` (39.4 KB) | `78,896 B` (77.0 KB) | `50,328 B` (49.1 KB) | `500,928 B` (489.2 KB) |
| `AAC-LC` (`44.1k DirSRAM 28 KB`) + `sbcrx` | `69,024 B` (67.4 KB) | `50,224 B` (49.0 KB) | `50,328 B` (49.1 KB) | `500,928 B` (489.2 KB) |
| **Both `SBC + AAC-LC + sbcrx` Flash** | — | — | **`59,492 B` (58.1 KB)** | **`491,764 B` (480.2 KB)** |

## 4. `1 Mbaud` UART0 Wire Framing Spec & `proto/sbcrx.{h,c}`

Exact `16 MHz / 16` divider on `nRF52840` `UARTE0` (`0.0%` baud error, `100,000 B/s` @ `8N1`):

- **Header:** identical `0x19` WICED magic + `opcode:u16 LE` + `len:u16 LE` (`5 B`), multiplexing cleanly with existing `proto/cybt.h` control traffic.
- **Compressed audio (`0x140A`):** `[codec:u8, flags:u8, seq:u16 LE, raw_frame...]`.
  - `codec`: `0` = SBC, `1` = AAC-LC.
  - `flags`: bit 0 = sync, bit 1 = discontinuity (resets jitter target), bits 2..3 = sample rate (`0=44.1k, 1=48k, 2=32k, 3=16k`).
  - `seq`: wrapping `u16` tracking dropped packets (drives SBC PLC count).
- **Control/metadata:** `0x140B` (`STREAM_CFG`), `0x140C` (`STREAM_STOP`); all other opcodes pass straight to `on_ctrl` callback.
- **Wire utilization @ `1 Mbaud`:**
  - `SBC 44.1k 328k` (`128 B / 2.90 ms`): `44.1 KB/s` (**`44.1%`** utilization).
  - `SBC 48k 345k` (`124 B / 2.67 ms`): `46.5 KB/s` (**`46.5%`** utilization).
  - `AAC-LC 256k` (`~700 B / 21.3 ms`): `~32.8 KB/s` (**`32.8%`** utilization).

## 5. End-to-End Audio Latency Estimate (SP-1 Segment Only, Excl. Source/Headphone BT Buffering)

| Segment | SBC (`48 kHz`) | AAC-LC (`48 kHz`) |
|---|---:|---:|
| `UARTE0` frame transfer (`1 Mbaud`) | `1.24 ms` | `~6.8 ms` |
| Codec algorithmic delay | `1.52 ms` (`73` spl) | `21.3 ms` (`1024` spl) |
| Jitter buffer target (`384` spl SBC / `1024+384` AAC) | `8.00 ms` | `~29.3 ms` |
| `ASRC` (`14` spl) + `v5 DSP` (`64` spl) + `I2S` (`2 x 64` spl) | `4.29 ms` | `4.29 ms` |
| **SP-1 Internal Subtotal (RX wire -> I2S TX)** | **`~15.1 ms`** | **`~61.7 ms`** |

*(Total Phone -> Dyson Zone glass-to-ear latency adds the source A2DP TX + CYW20706 Sink/Source + Dyson Zone Sink buffers, typically `+80..180 ms` for SBC or `+120..220 ms` for AAC.)*

## 6. Host Verification Summary (`deliverables/bt-middleman-nrf.zip`)

- `proto/sbcrx.c` + `verify/sbcrx.c` under `gcc -std=c11 -O2 -Wall -Wextra -Werror -Wpedantic -Wconversion -fsanitize=address,undefined`: **`ALL SBCRX TESTS PASSED`**
  - `sbcrx_sbc_frame_len` exact on `44.1k bp53` (`119 B`), `48k bp51` (`115 B`), `48k bp49` (`111 B`), rejects bad sync/bitpools.
  - Byte-by-byte junk + `0xFFFF` oversized-length resync, `65535 -> 2` sequence wrap gap detection, multiplexed control callback, truncated SBC rejection, full-ring drop accounting, and `1,536 B` max AAC CPE slot.
  - Closed-loop PI rate controller (`kp=20.0`, `ki=0.008`, conditional anti-windup, clamped `±500 ppm`):
    - `48000 -> 48000 (+250 ppm)`: `final=383.92`, `target=384`, `err=0.08`, `int=+250.98 ppm`.
    - `48000 -> 48000 (-300 ppm)`: `final=384.00`, `target=384`, `err=0.00`, `int=-300.67 ppm`.
    - `44100 -> 48000 (+200 ppm)`: `final=383.88`, `target=384`, `err=0.12`, `int=+200.92 ppm`.
    - `44100 -> 48000 (-450 ppm)`: `final=383.81`, `target=384`, `err=0.19`, `int=-450.91 ppm`.
- `arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -std=c11 -O3 -ffp-contract=off -Wall -Wextra -Werror -Wpedantic -Wconversion`: **`2,144 B` Flash, `0 B` `.data`, `0 B` `.bss`**.
- `verify/audit.py`: **`STYLE AUDIT PASS`** (0 hostnames/paths, 0 underscore paths, 0 `__cplusplus`, 0 `TASK/OD`, 0 datasheet IDs, 0 trailing periods, 0 SPDX, 0 dup includes, 0 shims).
- **Not verified here:** real `nRF52840` silicon DWT counters, real `UARTE0 EasyDMA` contention with `I2S0` DMA, and `CYW20706` live `0x140A` streaming.
