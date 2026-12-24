# `TASK-44` Independent Dual-Platform Audit: Standalone BT Middleman + Output Codecs

**Date:** 2026-12-23
**Baseline Anchors:**
- Live `spfw` `v5.3` (`dist/zephyr.bin`, `204,112 B`, SHA-256 `a29ad9b24a6adad050089a41b130c6e7d0a00894dec15a5d2f345425a79ed436`, 28-tap ASRC)
- Live 64 MHz silicon `v5.3` HIL (`7.1 slot0_FULL` `61,595 cyc` / `72.2%`, `2.0 slot3_FULL` `30,331 cyc`, `2.0 slot0_FULL` `34,653 cyc`, `2.0 DOLBY_slot0_FULL` `55,922 cyc`, `S6 drag` peak `83,811 cyc`, `0/0/0`)
- Live `macOS bluetoothd` Dyson Zone (`44:6F:F8:xx:xx:xx`) capture (`2026-12-23 13:21:47–13:21:48`)

**Independent Reviewers (Parallel, Read-Only):**
- **`gpt-6.3-astra`** (via spare `droid` key; `autolith` and `codex` hit the ChatGPT Plus usage limit resetting `2026-12-28 09:08 AM`)
- **`claude-opus-5-6`** (via fresh spare `droid` session)

**Scope & Safety:** Read-only audit of all 5 `TASK-44` reports (`bt-middleman-cybt.md`, `bt-middleman-nrf.md`, `bt-middleman-e2e.md`, `bt-codecs-lhdc-sbcxq.md`, `bt-aac-hcd-and-lhdc-opt.md`) and all 3 deliverable zips (`bt-middleman-complete.zip`, `bt-aac-lhdc-kit.zip`, `bt-codec-bench.zip`) against real `v5.3` `spfw`, `zephyr.elf`, and live Dyson Zone logs. No files modified in `spfw`, no commits/pushes, no hardware flashed or volatile-booted.

---

## 1. Executive Summary & Unanimous Verdict Table

**Unanimous verdict: `NO-GO` to integrate any of the three `TASK-44` packages wholesale or volatile-boot them on the SP-1.**

The work contains strong reusable building blocks (the RFC 3016 RTP/LATM bit writer, basic `libsbc` decoder wrapper, ASRC direct-lookup concept, and `cybtload` packet encoders), but the standalone CYBT firmware, nRF receiver, benchmarks, and `v5.3` `spfw` implement incompatible contracts. None of the four target chains can play audio end to end as delivered.

| Configuration | `gpt-6.3-astra` | `claude-opus-5-6` | Combined Verdict | Est. nRF CPU (64 MHz) | Decisive Reason |
| --- | :---: | :---: | :---: | :---: | --- |
| **Apple-facing `48 kHz`-only Sink SEP** | `NO-GO` | `NO-GO` (unverified w/ Apple, violates A2DP 1.2) | **`NO-GO`** | — | Live `macOS bluetoothd` logged `Bad48KHzCodecs` / `Disable48KHz=ffffffff` and forced `44.1 kHz`. `44.1 kHz` AAC-LC + ASRC is mandatory. |
| **AAC-LC `44.1k` -> ASRC -> `15b` -> `LHDC V5`** | `NO-GO` | `NO-GO` | **`NO-GO`** | `81–95%+` | Dyson `SEID 9` unconfirmed as `0x4C35` (V5) vs `0x4C33` (V3/V4); missing vendor AVDTP `0x0019` signaling/packetizer; no PCM capture; confirmed signed-shift UB in `lhdcv5_m3_opt.patch`; `900k` peak `125.3%`. |
| **AAC-LC `44.1k` -> ASRC -> `15b` -> `AAC-LC`** | `NO-GO` | `NO-GO` | **`NO-GO`** | `81–95%+` | AAC branch never starts I2S capture; zero-sized audio buffers; trap disables normal SBC; `192k`/`256k` exceed `MTU=679 B`; `12.5 ms` timer drops `14.7%` PCM; CYW20706 SRAM unproven/negative with SDK buffers. |
| **AAC-LC `44.1k` -> ASRC -> `15b` -> `SBC-XQ`** | `CONDITIONAL` | `CONDITIONAL` | **`CONDITIONAL`** | `~81.3k` (`95.3%` SRAM ASRC) | Best north-star target. Needs unified wire protocol, LATM+Helix on nRF, DMA `1 Mbaud` UART, `4,096`-frame Q31 jitter FIFO, and faster `44.1 -> 48 kHz` ASRC (`<= 16.3k` for 85% target). |
| **SBC `48k` -> `15b` -> `SBC-XQ` (no Spatial)** | `CONDITIONAL` | `CONDITIONAL` | **`CONDITIONAL`** | `~58.0–58.7k` (`68.8%`) | Best first working middleman milestone. Avoids unproven CYBT PCM capture and `44.1 kHz` ASRC penalty. |
| **SBC `48k` -> `15b` + Spatial `2.0` -> `SBC-XQ`** | Tight | `NO-GO` (for now) | **`NO-GO` (for now)** | `~79.0–80.4k` (`92.5–94.3%`) | Too little transient/fade margin (`+21.7k` live Spatial). |

---

## 2. Live Dyson Zone (`44:6F:F8:xx:xx:xx`) Ground Truth

Observed directly from `macOS bluetoothd` (`AVDTP v1.3 / 259`, `2026-12-23 13:21:47–13:21:48`):

- **3 A2DP Sink SEPs (all `mediaType=0`, `dir=SNK`, all support Delay Reporting):**
  - `SEID 1`: **`SBC`**
  - `SEID 2`: **`MPEG-2,4 AAC`** (requests `AAC_LC max bitrate = 264 kbps`)
  - `SEID 9`: **`VENDOR-SPECIFIC`** (non-Apple: `Length of AVDTP Codec Info is too short for Apple Vendor-Specific Codec`). Raw vendor/codec bytes (`0x4C33` vs `0x4C35`, etc.) are **not** printed by `bluetoothd`; must be confirmed by volatile CYBT `AVDTP GetAllCaps` probe after `cybtload` sign-off (PacketLogger is not installed).
- **Apple `48 KHz AAC allowlist` (`Bad48KHzCodecs`):**
  - `Bad48KHzCodecs: Disabling 48 KHz - Device is NOT in 48 KHz AAC allowlist`
  - `Disable48KHz bitmap for device ... is ffffffff`
  - `GetPreferredSampleRate: Reducing sample rate - Device is NOT in 48 KHz AAC allowlist`
  - `Sink requested AAC_LC max bitrate of 264 outside the range of minimum bitrate 96 and platform default of 256. Setting bitrate to platform default.`
- **Actual negotiated stream:**
  - **`44.1 KHz`, `AAC-LC`, `VBR max: 224 kbps`**
  - **`MTU = 679 B`, `RTP_len = 663 B`** (`1 frame * (12 + 651) B = 663` per RTP every `23.22 ms`), estimated latency `139 ms`, absolute volume supported, HFP `mSBC`.
- **Direct architectural consequences:**
  1. `44.1 kHz` AAC-LC input + `nRF52840` `44.1 -> 48 kHz` ASRC is **mandatory** for Apple hosts.
  2. Any future `vo-aacenc` TX to Dyson Zone must bound raw AAC AU size `<= 651 B` (and for the conservative `663 B` RTP envelope with this LATM muxer's `+21 B` overhead, **`<= 642 B` raw AU**; against `MTU=679 B`, `<= 658 B` raw AU). At `48 kHz`, `651 B` caps mean bitrate at `244.1 kbps` (`224.3 kbps` at `44.1 kHz`).

---

## 3. Hallucination & Report-vs-Code Truth Table

| Claim | Source Report | Status | Independent Evidence (Both Platforms) |
| --- | --- | :---: | --- |
| CYBT and nRF pass audio directly end to end | `bt-middleman-e2e.md` | **FALSE** | CYBT sends 6 B `{codec, 0, ts32}` (`AAC=2`); nRF expects 4 B `{codec, flags, seq16}` (`AAC=1`). Contract test accepted `0/20` AAC and corrupted SBC payloads. |
| AAC hybrid image captures I2S & encodes AAC | `bt-aac-hcd-and-lhdc-opt.md` | **FALSE** | `sp1_mid_aac.c:557-565` never calls `wiced_audio_start()` in the AAC branch; audio buffers are zero-sized in `sp1_mid_aac_cfg.c:91-95`. |
| `Ad1dee800` (`0x0d09a5`) is a ROM helper | `bt-aac-hcd-and-lhdc-opt.md` | **FALSE** | Exists in SDK `.sym` file (`0x0d09a4`), but sits in **patch RAM** (`0xD0200–0xDFF48`), not ROM. |
| `E2E` passes `12/12` under ASan/UBSan | `bt-middleman-e2e.md` | **FALSE** | Both platforms reproduced ASan `stack-buffer-overflow` abort at case 4 (dual-ch upstream `libsbc` encoder) + UBSan signed shift at `libsbc/src/sbc.c:672`. |
| `+200 ppm` drift lock verified | `bt-middleman-e2e.md` | **EXAGGERATED** | `+0` and `+200 ppm` rows identical; `10 s` run still unlocked. |
| Existing `spfw` supports `1 Mbaud` audio transport | `bt-middleman-nrf.md` | **FALSE** | `v5.3` `zephyr.dts` is `115,200` baud, async DMA UART disabled, `cybt.c` RX ring is `2,048 B` polled from `main`, `proto/wiced.h` caps payloads at `256 B`. |
| `Helix` AAC decoder + LATM demux delivered | `bt-middleman-nrf.md` | **FALSE** | Neither exists anywhere in the 3 zips. Benchmarks used ADTS, not A2DP LATM. |
| `SBC + sbcrx` uses `4,756 B` SRAM | `bt-middleman-nrf.md` | **FALSE** | `sizeof(sbcrx_ring_t)` alone is **`12,412 B`** (`8 * 1,548 + 28`). |
| `15b` DSP costs `21,756` or `24,775 cyc` | `nrf` / `e2e` | **STALE** | Live `v5.3` calibration (`6b=16,580`, `9b=20,847`) yields **`~26.5k–28.2k cyc`** steady-state (`28,000` planning allocation). |
| `34,080 B` CYW20706 dynamic headroom | `bt-aac-hcd-and-lhdc-opt.md` | **EXAGGERATED** | Omits `2,048 B` RX pool (`32,032 B`), `4,978 B` direct-load region (`27,054 B`), `20,000 B` RTOS/stacks (`7,054 B`), and `8+8 KB` SDK audio buffers (**`-9,330 B`** if allocated). Below `0x2404F0`: only `5,136 B` left after pools! |
| `CYW20706` runs at `96 MHz` | `codecs` / `hcd` | **UNVERIFIED** | Selectable enum exists, but kit never sets a clock or links the clock library. At `48 MHz`, AAC peaks at `110%`! |
| `48 kHz` dual-ch bp38 = `452 kbps` | `e2e`, `sp1_mid_aac.c:415` | **FALSE** | `164 * 8 * 48,000 / 128 = 492 kbps`. |
| `LHDC` `500 kbps` profile throughput | `bt-aac-hcd-and-lhdc-opt.md` | **EXAGGERATED** | `5,652 B` over `100 ms` = **`452.16 kbps`**, not `500 kbps`. |
| `LHDC` patch touches 5 files, `patch -p1`, 6 matching SHA-256s, bit-exact safe | `bt-aac-hcd-and-lhdc-opt.md` | **PARTIAL / FALSE** | Touches **6** files; `patch -p1` fails (bad path prefixes); `6/6` local match vs stock, **only `4/6`** matched published hashes; **UBSan confirmed signed-shift UB** in `lhdcv5_freq.c:157-158`. |
| `FDK-AAC` is Apache-2.0 | `bt-codec-bench/README.md` | **FALSE** | Custom Fraunhofer license (no patent grant). Benchmarked encoder-only, not decoder. |
| `AVDT_CODEC_SIZE == 10 B`, no `wiced_bt_avdt_write_req` | `bt-codecs-lhdc-sbcxq.md` | **VERIFIED** | Confirmed against Infineon SDK headers/symbols. |
| `sp1_rtp_latm.{h,c}` muxes valid AAC-LC LATM | `bt-aac-hcd-and-lhdc-opt.md` | **VERIFIED** | Clean `45`-bit config and length loop for stereo LC (`AU 1..1536` checked). Missing caller-side MTU/AU cap. |
| `Google libsbc` is Apache-2.0 | `bt-middleman-nrf.md` | **VERIFIED** | Confirmed. |
| `Helix` license is `RPSL` | `bt-middleman-nrf.md` | **QUALIFIED** | Source notices are `RPSL/RCSL`, but `arduino-libhelix` ships a **GPLv3** `LICENSE` file; pin and verify distribution terms before shipping. |
| `Dyson Zone` accepts `LHDC V5` | `bt-codecs-lhdc-sbcxq.md` | **UNVERIFIED** | Live log proves `SEID 9` is non-Apple vendor-specific only; raw ID (`0x4C35` vs `0x4C33`) unknown. |

---

## 4. Ranked Consolidated Findings

### `[BLOCKER]`
1. **Incompatible CYBT <-> nRF wire format** (`cybt/sp1-mid.c:347-365`, `sp1_mid_aac.c:315-377`, `proto/sbcrx.{h,c}`): 6 B vs 4 B header, `AAC=2` vs `1`, missing sample rate / sequence / fragmentation / CRC.
2. **AAC firmware never starts I2S capture & zeroes audio buffers** (`sp1_mid_aac.c:557-565`, `sp1_mid_aac_cfg.c:91-95`): empty PCM ring, reports `AUDIO_STARTED` even on init failure; zero codec buffer skips ROM source init (breaks SBC/XQ fallback too).
3. **ROM trap unconditionally disables normal SBC encoding** (`sp1_mid_aac_shim.c:315-334`): installed at boot, always returns `0` without calling original `SBC_Encoder_encode`.
4. **AVDTP selects first sink (`SEID 1` SBC), not requested codec; sets dual MPEG-2/4 AAC-LC bits** (`sp1_mid_aac.c:387-392,455-520`): fails to inspect all SEPs via `GetAllCapabilities`, skips capability intersection, ignores `OPEN` errors and `peer_mtu`.
5. **No SBC multi-frame A2DP payload unpacking or nRF AAC/LATM receive path** (`dsp/sbcdec.c:35-74`): drops 80% of frames in multi-frame SBC packets (`20/100`); zero LATM parser or Helix decoder delivered.
6. **Live `v5.3` `SP1_RING_FRAMES = 1024` cannot fit one `1,024`-frame AAC AU** (`fw/src/stream.h:9-32`): max empty admission is `1024 - 1 - 28 = 995` frames; `sp1_valid_packet()` accepts only `47-49` USB frames. Needs a separate `4,096`-frame Q31 BT jitter FIFO.
7. **AAC output lacks MTU / `<= 651 B` AU enforcement** (`sp1_mid_aac_shim.c:240-266`): `192k` (`744 B`) and `256k` (`900 B`) both exceed Dyson Zone's `MTU=679 B` (`663 B` RTP envelope -> `<= 642 B` raw AU with this LATM muxer).
8. **LHDC V5 not implemented; V3/V4 mismatch** (`sp1_mid_aac.c:50-51,395-404`): advertises `0x4C33` in 10 B instead of `0x4C35` in 14 B; no packetizer or raw `0x0019` AVDT plumbing.
9. **SDP database record lengths off by 5 bytes** (`sp1-mid-cfg.c:97-174`, `sp1_mid_aac_cfg.c:97-174`): outer sequence declares `240 B` vs actual `235 B` (`A2DP Sink/Source 57 vs 56`, `AVRCP CT 62 vs 59`). Caught by `gpt-6.3-astra`.
10. **`cybtload` is helpers only, not a safe loader** (`proto/cybtload.{h,c}`, `verify/check-hcd.c`): no UART I/O, reset strap, H4 event assembler, baud switch, retries, read-length check (`255 B` requested vs `251 B` HCI max!), whole-HCD preflight, or single-final-launch check.
11. **`48 kHz`-only Sink SEP policy** (`sp1_mid_aac.c:1041,1063`): violates A2DP 1.2 Table 4.15; contradicted by live `macOS bluetoothd` `Bad48KHzCodecs`.

### `[HIGH]`
- **PCM ring overflow (`14.7%` loss):** `5 ms` timer rounds to `12.5 ms` in SDK with only 1-frame (`1,024`) ring (`sp1_mid_aac.c:560,1093`, `shim.h:24`).
- **ROM trap ABI/context/stack unproven** (`shim.c:309-334`): guessed `len` heuristic, unknown ISR vs thread context, `Ad1dee800` spins forever at 128 patches.
- **UART0 & `spfw` control mismatch:** `v5.3` is `115,200` baud with per-byte ISR (`6.5-15k cyc/block`), `256 B` payload cap (drops `683-900 B` AAC frames), mismatched `AUDIO_CONNECTED` byte 8 / `AUDIO_STOPPED` / `AUDIO_DISCONN` / AVRCP formats, and `bonds[0]`-only overwrite.
- **Congestion miscounted as drop:** `L2CAP_DATAWRITE_CONGESTED` means accepted, not dropped (`shim.c:262`). Raw `0x140D` TX exceeds `512 B` RX buffer and puts `1 KB` on callback stack.
- **`LHDC` confirmed signed-shift UB:** `lhdcv5_freq.c:157-158` (`(re << 7) - (re << 3)` on negative values); revert to widened multiply. Also `restrict` aliasing UB in `lhdcv5_arith.c`.
- **Do NOT copy kit's `dsp/` tree:** diverged from live `v5.3`.
- **Drift control absent from shipped code** (`verify/e2e.c:345` only; `spfw` `rate.h` fixed at `1.0`).
- **Helix decode scheduling:** `6.8-7.3 ms` burst at `prio 2` collides with `system_work_q` and delays `main`/WDT (`prio 4`).

---

## 5. Exact `v5.3`-Calibrated Resource Budgets

### `nRF52840` Memory (Parsed Directly from `zephyr.elf`)
- **SRAM free:** `0x20040000 - 0x2001EF10` = **`135,408 B` (`132.23 KiB`)** (`noinit` stacks already included).
  - Planned AAC additions: `20,896` Helix arena + `4,096` S16 frame + `12,412` `sbcrx_ring_t` + `28,672` full SRAM ASRC table + `32,768` `4,096`-frame Q31 jitter FIFO + `9,216` worker stack/DMA/reassembly/state = **`108,060 B`**, leaving **`~27,348 B`** headroom.
- **Flash free:** `774,144 - 204,112` = **`570,032 B` (`556.67 KiB`)** (plenty even with both decoders `~59.5 KB` and an optional embedded HCD `~150 KB`, subject to vendor licensing).
- **`.ramfunc` padding watch:** `15,376 B` payload / `16,384 B` padded -> only **`1,008 B`** left before `fw/ramfunc.ld` bumps to `32 KiB`.

### `nRF52840` CPU (Budget `85,333 cyc` per 64 frames @ `64 MHz`)
- **Live `v5.3` `15b` calibration:** `6b + Loud FULL = 16,580`, `9b + Loud FULL = 20,847` (`~1,422 cyc/band` marginal) -> **`15b` steady-state planning estimate = `~28,000 cyc`** (range `26.5k–29.5k`).
- **Critical `44.1 -> 48 kHz` ASRC trap:** live `12.8k` is near-unity only; at `44.1 kHz` (`8.125%` phase jump), the 2-row cache misses badly (`~51.5k` modeled Flash, `~30.9–32.3k` direct Flash, **`~23.8–25.1k` full SRAM table**).
- **Modeled totals (with DMA UART):**
  - `SBC 48k` + near-unity ASRC (`12.8k`) + `15b` (`28.0k`) + decode (`15.9k`) + glue: **`~58.7k` (`68.8%`)** — best milestone.
  - `SBC 48k` + `15b` + `Spatial 2.0` (`+21.7k`): **`~80.4k` (`94.3%`)** — too tight for transients.
  - `SBC 44.1k` + SRAM ASRC (`25.1k`) + `15b` + decode (`14.9k`) + glue: **`~70.0k` (`82.0%`)**.
  - **`AAC-LC 44.1k` + SRAM ASRC (`25.1k`) + `15b` (`28.0k`) + Helix (`26.2k avg / 26.8k max`) + glue (`2.0k`):** **`~81.3k` (`95.3%` avg; `~2.63 ms` burst margin per `23.22 ms` frame!)** — needs ASRC cut down to `~16.3k` (or real silicon beat of emulator numbers) to hit `<= 85%`.
  - `AAC-LC 44.1k` + Spatial `2.0`: **`~103k` (`120.7%`) -> `NO-GO`**.

### `CYW20706A2` SRAM (`0x246E00 - 0x217A38 = 193,480 B` envelope)
- Static AAC hybrid: `~135,736 B` (`57,744 B` left) - `17,520` BT pools - `6,144` TX - `2,048` RX = **`32,032 B`**.
- Minus `4,978 B` direct-load region = `27,054 B`; minus `20,000 B` RTOS/stacks = **`7,054 B`**; minus SDK `8+8 KB` audio buffers = **`-9,330 B`**!
- Below `0x2404F0`: only **`5,136 B`** left after pools (and **`-5,184 B`** for `-O3`). Dual-role AAC SRAM is **not proven feasible**.

---

## 6. Safe Step-by-Step Live Bring-Up Plan

1. **Phase 0 (Offline, no hardware):** pin all upstream revs; fix SDP lengths; define one shared versioned wire/control protocol (matching `v5.3` or bumped version); add SBC multi-frame + AAC LATM depacketizers; fix `libsbc` sanitizer failures & LHDC signed-shift UB; clear Helix (`RPSL/RCSL` vs `GPLv3`) & vendor HCD licensing.
2. **Phase 1 (Loader on disposable `CYBT-353027-EVAL` first):** build complete fail-closed `cybtload` state machine (`251 B` max reads, whole-HCD preflight, single final launch, verified launch vector — do not guess `0xFFFFFFFF` vs `0x002404F0`); verify repeatable cold-reset rollback to stock firmware and matching `BD_ADDR`/Flash hash.
3. **Phase 2 (Discovery-only Dyson Zone `SEID 9` probe):** RAM-load minimal probe (no encoder trap, no audio stream); call `GetAllCapabilities` on `SEIDs 1, 2, 9` preserving full raw bytes beyond 10 B to confirm `0x4C35` (LHDC V5) vs `0x4C33` (V3/V4) vs other vendor, dual-ch SBC, and bitpool max.
4. **Phase 3 (Standard 1-way SBC / SBC-XQ TX):** baseline SBC firmware with stock `8+8 KB` buffers and **no trap**; verify I2S alignment, SBC, then negotiated XQ.
5. **Phase 4 (1-way BT Sink + `1 Mbaud` EasyDMA UART):** advertise `44.1 + 48 kHz` for both SBC and AAC-LC; verify `1 Mbaud` flow control, burst queues, and real Apple-to-SP-1 negotiation.
6. **Phase 5 (`nRF52840` silicon perf gate):** benchmark UART DMA, SBC, Helix AAC, **real `44.1 -> 48 kHz` SRAM ASRC**, `15b`, and fades/drags separately on real 64 MHz silicon; require `<= 85%` sustained target and zero missed `85,333`-cyc deadlines.
7. **Phase 6 (Dual-role middleman):** bring up `SBC 48k -> 15b -> SBC/XQ`, then `SBC 44.1k -> ASRC -> 15b -> XQ`, then **`AAC-LC 44.1k -> ASRC -> 15b -> SBC-XQ`**.
8. **Phase 7 (Optional research only):** `vo-aacenc` TX (`<= 642/651 B` AU cap, trap verified on EVAL board first) and `LHDC V5` TX (only if `SEID 9` confirms `0x4C35`, `400k/500k` profiles only).
