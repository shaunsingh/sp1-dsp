# SP-1 End-to-End BT Audio Middleman Verification Report (`BT-In -> v5 DSP -> BT-Out`)

**Verdict:** **GO** — All 4 integration deliverables are implemented, compiled, and end-to-end verified on Linux (`arm-none-eabi-gcc 13.2.1`, host ASan/UBSan, real `CYW20706A2` `cgs v1.6.0.0002`, and Cortex-M4F Unicorn 2.1.4).

**Deliverables:**
- **Source package:** [deliverables/bt-middleman-complete.zip](document://deliverables/bt-middleman-complete.zip) (`cybt/`, `proto/`, `dsp/`, `verify/`, `README.md` — **zero proprietary `.hcd`/`.elf` binaries**, `verify/audit.py` PASS)
- **Prior track reports:** [reports/bt-middleman-cybt.md](document://reports/bt-middleman-cybt.md), [reports/bt-middleman-nrf.md](document://reports/bt-middleman-nrf.md)

---

## 1. End-to-End Architecture

```text
Phone / Mac (SBC or AAC-LC)
   │ BR/EDR A2DP Sink (raw AVDT p_data_cback, 0 ROM patches)
   ▼
CYW20706A2 (cybt/sp1-mid.c, 125/128 patches, volatile DIRECT_LOAD=1 RAM-boot)
   │ 1 Mbaud UART0 (WICED HCI 0x19 + 0x140A audio + 0x05xx/0x07xx/0x11xx ctrl)
   ▼
nRF52840 (proto/sbcrx.{h,c} -> SPSC ring -> EMA-smoothed PI rate controller)
   │ dsp/sbcdec.{h,c} -> google/libsbc (-DSBC_ASM ARMv7E-M SIMD, Apache-2.0)
   │ dsp/asrc.c (fast bypass when |step - 2^32| >= 2^25) + dsp/m4f/asrc.S
   │ dsp/peq.c + dsp/m4f/biquad.S (unfactored) + loudness.c + (+ spatial.c) + emit.S
   ▼
24-bit I2S (48 kHz slave to CS42L42) ──► CYW20706A2 A2DP Source (wiced_audio_source.a, 5 patches)
   OR 1 Mbaud UART0 TX (0x140D) ────────► raw wiced_bt_l2cap_data_write() (AAC-LC / LHDC plug-in)
   ▼
Dyson Zone (WP01) / BT Headphones
```

### Key Integration Findings (Verified Directly Against SDK Binaries & Unicorn)

1. **`125 / 128` ROM Patches (3 Free Slots):** `wiced_transport_lib.a` contains **zero** patch installers; it only pulled `wiced_spi_lib.a` (1 patch) and `spiffy_lib.a` (1 patch) through 4 unreachable SPI symbols (`spi_get_mode`, `spi_slave_tx_data`, `wiced_trans_spi_init`, `wiced_trans_spi_register_data_received_cb`). Providing no-op stubs in `cybt/sp1-spi-stub.c` for UART-only builds removes both patch libraries cleanly (**`127 -> 125 / 128`**, 3 free slots even with `SP1_ENABLE_BLE_CENTRAL=1`).
2. **Mandatory `BT_HDR` & Transport RX Ownership:** Disassembly of `wiced_audio_sink.a` confirms it calls `wiced_bt_free_buffer(p_pkt)` immediately after `wiced_transport_send_buffer(0x140a, ...)`, and `wiced_transport.h` mandates `wiced_transport_free_buffer(data)` in `WICED_TRANSPORT_UART_HCI_MODE`. `cybt/sp1-mid.c` now frees both on every exit path, reserves `>= 1` TX pool slot for control traffic (`SP1_TX_LOW_WATER = 2`), tracks `tx_inflight` via `p_tx_complete_cback`, and reports congestion via `0x140E` (`SP1_EVT_BACKPRESSURE`).
3. **Extensible Source TX for Dyson Zone (`WP01`: `SBC` / `SBC-XQ` / `AAC-LC` / `LHDC`):**
   - `wiced_bt_avdt_create_stream()` has a hard **3-entry** static `p_ctrl_cback` table (`cmp r1, #3`). Slots 1–2 hold A2DP Sink SBC + AAC-LC; slot 3 is dynamically replaceable via `wiced_bt_avdt_remove_stream()` + `register_src_endpoint()` (`SP1_CMD_SRC_SET_CODEC` `0x0513`) without exceeding the 3-slot table.
   - `wiced_bt_avdt_write_req()` is declared in `wiced_bt_avdt.h` but **not exported** in `20703_ram_ext.sym` or any `20706A2` prebuilt `.a`. Raw compressed TX from `UART0` opcode `0x140D` (`nRF52840 -> CYW20706`) therefore wraps a 12-byte RTP header and transmits directly via **`wiced_bt_l2cap_data_write(g_mid.src_lcid, ...)`** (with `#if SP1_USE_AVDT_WRITE_REQ` for newer stacks).
   - **`AVDT_CODEC_SIZE` is `10 B` (`wiced_defs.h:70`):** SBC / SBC-XQ (`7 B`) and MPEG-2,4 AAC-LC (`9 B`) fit directly in `codec_info[10]`. A full vendor-specific **LHDC v3/v4 (`0x053A` / `0x4C33`)** codec IE is `12 B`, so `build_src_codec_info()` clamps cleanly to `10 B` (zero overflow) and documents that full 12-byte LHDC signaling requires 1 extra patch slot (out of 3 free) to emit `SET_CONFIGURATION` directly.
4. **Packet-Burst PI Smoothing (`+21.86 dB` 10 kHz THD+N Gain):** Feeding raw `±64`-frame discrete `128`-sample SBC packet arrival jitter directly into `sbcrx_pi_step(kp=20.0)` slammed the controller into `±500 ppm` rail clamps every block (`48k 10 kHz` THD+N `-41.90 dB`, `44.1k 10 kHz` `-33.12 dB`). Adding a 1-pole EMA (`fill_ema += (fill - fill_ema) * 0.01f`) eliminated rail oscillation completely: `48k 10 kHz` jumped to **`-63.76 dB`** (**`+21.86 dB`**), `44.1k 10 kHz` to **`-53.91 dB`** (**`+20.79 dB`**), and the 10 s `44.1k -200 ppm` soak locked at **`int = -199.9 ppm`** (`0.1 ppm` error).
5. **Unicorn 2.1.4 TRM Model Fix (`VLDR`/`VSTR`):** The original `ucbench.py` matched `(hw1 & 0xFE00) == 0xEC00` before `(hw1 & 0xFF20) == 0xED00`, charging `VLDR`/`VSTR` their byte offset immediate instead of `1` cycle and requiring `UC_CPU_ARM_CORTEX_M4` for Thumb `IT` + `libgcc` `__adddf3`. Fixing both in `verify/uce2e.py` aligned `Spatial 2.0 APPLE 1.0x` cleanly to **`21,053 cyc`** (matching `v5-track-atmos-spatial.md`'s `20,514 cyc` within `+2.6%`).

---

## 2. `CYW20706A2` Linux `DIRECT_LOAD=1` Build Proof (`125 / 128` Patches)

Built with `arm-none-eabi-gcc 13.2.1` + `cybt/build-direct.sh` against public `Infineon/20706A2`, `TARGET_CYBT-353027-EVAL`, and `btsdk-tools/Linux64/CGS/cgs v1.6.0.0002`. **Zero compiler warnings, zero errors.**

| Build Config | Patches | `sp1-mid.hcd` | Records (`WRITE_RAM` / `LAUNCH_RAM`) | Static App SRAM | Free SRAM (pre-pools) | `verify/check-hcd.c` |
|---|---:|---:|---:|---:|---:|---|
| Default (`SBC_XQ=1`, `BLE=0`) | **`125 / 128`** | **`81,767 B`** | `322` / `1` (`0` Flash) | `8,876 B` | `184,604 B` | **PASS** (`patched_at=28`, post CRC32 `0x19961132`) |
| With BLE Central (`BLE=1`) | **`125 / 128`** | **`82,520 B`** | `325` / `1` (`0` Flash) | `9,608 B` | `183,872 B` | **PASS** (`patched_at=28`, post CRC32 `0x0CEBEED9`) |

- **Default SHA-256 (local reproduction only, omitted from ZIP per Infineon license):**
  - `sp1-mid.elf`: `54992ea78509500cb2774b2239692db8f88b9a6d9d922cbb61e8c671d12cabcd`
  - `sp1-mid.hcd`: `8ea0d1e4de22272512138f7ae565764597dffa958beeeb6e91c25823afcbb36a`
- **Coalesced volatile RAM regions:** patch code `0x0D0200..0x0DFF48`, patch data `0x216AD0..0x217A38`, app `0x217A38..0x219CE4`, `DIRECT_LOAD` config `0x2404F0..0x241862`. Zero `0xFFxxxxxx` Flash records.
- **Installed patches (`lib-installer.c`):** strictly the **5** patches from `wiced_audio_source.a` (`arip_audHandleI2S2Fifo`, `wiced_audio_request_samples`, `mpaf_transProcHostData`, `avdt_msg_prs_discover_rsp`, `avdt_msg_send`).
- **Implemented WICED HCI control surface:** `0x0005` push bond, `0x0007` inquiry, `0x0501..0x0504` source connect/disc/start/stop, `0x0511..0x0512` sink connect/disc, `0x0513` source codec switch (`SBC` / `SBC-XQ` / `AAC-LC` / `LHDC`), `0x0514` stats, `0x07xx`/`0x11xx` AVRCP CT/TG + origin-tagged echo-free pass-through bridge, `0x140A` sink audio RX, `0x140D` source raw TX, `0x140E` backpressure event, `0xFF02` version/group bitmap, and `0x0201..0x0204` BLE GATT Central stubs behind `SP1_ENABLE_BLE_CENTRAL`.

---

## 3. Host ASan/UBSan End-to-End Bitstream Results (`verify/e2e.c`)

Real `google/libsbc` encoder -> `0x140A` UART frames (split-chunk streaming, `65535 -> 0` seq wrap) -> `sbcrx.c` -> EMA PI -> `dsp/sbcdec.c` -> `dsp/asrc.c` -> `spfw-v5` Unified DSP -> optional `Spatial 2.0` -> 24-bit I2S output. **12/12 cases passed** with `0` underruns, `0` overruns, `0` drops, `0` seq gaps, and `0` non-finite samples.

| Case | `fs_in` / Drift | Blocks | Fill Range | End Fill / PI Int | Fund (dBFS) | THD+N | SNR |
|---|---:|---:|---:|---:|---:|---:|---:|
| `48k JS bp51 997Hz bypass` | `48000 / +0 ppm` | `600` | `368..449` | `432 / +46.5` | `-6.02` | **`-62.56 dB`** | **`62.58 dB`** |
| `48k JS bp51 997Hz +200ppm` | `48000 / +200 ppm` | `600` | `368..449` | `432 / +46.5` | `-6.02` | **`-62.56 dB`** | **`62.58 dB`** |
| `48k JS bp51 10kHz -200ppm` | `48000 / -200 ppm` | `600` | `321..402` | `338 / -67.6` | `-6.01` | **`-63.76 dB`** | **`63.95 dB`** |
| `48k XQ DC bp38 997Hz +200` | `48000 / +200 ppm` | `600` | `368..449` | `432 / +46.5` | `-6.02` | **`-65.07 dB`** | **`65.08 dB`** |
| `44.1k JS bp53 997Hz bypass` | `44100 / +0 ppm` | `600` | `317..445` | `366 / -13.1` | `-6.02` | **`-62.24 dB`** | **`62.25 dB`** |
| `44.1k JS bp53 997Hz +200ppm` | `44100 / +200 ppm` | `600` | `320..450` | `364 / +2.9` | `-6.02` | **`-62.22 dB`** | **`62.23 dB`** |
| `44.1k JS bp53 10kHz -200ppm` | `44100 / -200 ppm` | `600` | `314..443` | `368 / -23.5` | `-6.02` | **`-53.91 dB`** | **`53.92 dB`** |
| `48k JS 15b+Loud mlt +200ppm` | `48000 / +200 ppm` | `600` | `368..449` | `432 / +46.5` | pk `-4.48` | finite=1 | `ur=0 ov=0` |
| `44.1k JS 15b+Loud mlt -200` | `44100 / -200 ppm` | `600` | `314..443` | `368 / -23.5` | pk `-4.31` | finite=1 | `ur=0 ov=0` |
| `48k JS 15b+Spat2 mlt +200` | `48000 / +200 ppm` | `600` | `368..449` | `432 / +46.5` | pk `-4.63` | finite=1 | `ur=0 ov=0` |
| `48k JS PI soak +200ppm 10s` | `48000 / +200 ppm` | **`7,500`** | `348..478` | `351 / +119.3` | `-6.02` | **`-62.52 dB`** | **`62.56 dB`** |
| `44.1k JS PI soak -200ppm 10s` | `44100 / -200 ppm` | **`7,500`** | `313..448` | `368 / -199.9` | `-6.02` | **`-63.25 dB`** | **`63.27 dB`** |

- Companion ASan/UBSan unit tests: `verify/cybtload.c` (**PASS**), `verify/sbcrx.c` (**PASS**, incl. new `0x140D` raw TX encoding).

---

## 4. Real Cortex-M4F Unicorn End-to-End Cycles (`verify/uce2e.py`)

Measured on actual `spfw-v5` assembly (`asrc.S`, post-`v5-rc3` unfactored `biquad.S`, `emit.S`, `spatial.S`, `hrtf.S`, `fdn.S`) + `google/libsbc` `-DSBC_ASM` (`src/arm-v7em/sbc.s`) + `proto/sbcrx.c` + `dsp/sbcdec.c`. Block budget: **`85,333 cyc` (`1.333 ms` @ `64 MHz`)**. `dec` includes `sbcrx_parser_feed` + `sp1_sbcdec_decode_q31` + `pcm_to_q31` + `sbcrx_pi_step` + `memcpy`, scaled to 64 output frames.

### Direct-Flash ASRC Fast Bypass (`0 B` extra SRAM)

| Configuration | Dec | ASRC | DSP (`v5`) | Spatial 2.0 | Total (0 ws) | Flash rd | Total (+2 ws) | % Budget | Stack | Verdict |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `48k JS bp51 +200ppm \| 10b PEQ` | 15,949 | 14,419 | 16,729 | 0 | 47,096 | 93 | **47,283** | **55.4%** | 1,636 B | **GO** |
| `48k JS bp51 +200ppm \| 15b (10+3+2)` | 15,949 | 14,419 | 24,775 | 0 | 55,142 | 93 | **55,329** | **64.8%** | 1,636 B | **GO** |
| `48k XQ DC bp38 +200 \| 15b (10+3+2)` | 16,620 | 14,419 | 24,775 | 0 | 55,814 | 93 | **56,001** | **65.6%** | 1,636 B | **GO** |
| `48k JS bp51 +200ppm \| 10b + Spat2` | 15,949 | 14,419 | 16,729 | 21,053 | 68,149 | 93 | **68,336** | **80.1%** | 2,924 B | **GO** |
| `48k JS bp51 +200ppm \| 15b + Spat2` | 15,949 | 14,419 | 24,775 | 21,053 | 76,195 | 93 | **76,382** | **89.5%** | 2,924 B | **TIGHT** |
| `44.1k JS bp53 +200 \| 15b (10+3+2)` | 14,893 | 25,114 | 24,775 | 0 | 64,782 | 3,584 | **71,950** | **84.3%** | 1,636 B | **TIGHT/GO** |
| `44.1k JS bp53 +200 \| 15b + Spat2` | 14,893 | 25,114 | 24,775 | 21,053 | 85,835 | 3,584 | **93,003** | **109.0%** | 2,924 B | **OVER** |

### Full-SRAM ASRC Fast Bypass (`SP1_ASRC_FULL_SRAM=1`, `28,672 B` SRAM)

| Configuration | Dec | ASRC | DSP (`v5`) | Spatial 2.0 | Total | Flash rd | % Budget | Stack | Verdict |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `44.1k JS bp53 +200 \| 15b (10+3+2)` | 14,893 | **25,114** | 24,775 | 0 | **64,782** | **0** | **75.9%** | 1,636 B | **GO** |
| `44.1k JS bp53 +200 \| 15b + Spat2` | 14,893 | 25,114 | 24,775 | 21,053 | **85,835** | **0** | **100.6%** | 2,924 B | **OVER** |

- **Post-`v5-rc3` unfactored `biquad.S` delta vs earlier estimate:** `10b PEQ` = **`16,729 cyc`** (`+1,086` vs `15,643`), `15b (10+3+2)` = **`24,775 cyc`** (`+3,019` vs `21,756`).
- **44.1 -> 48 kHz ASRC fast bypass speedup vs unmodified v5 `2-row` cache (`51,460 cyc` est `+2ws`):** Direct-Flash **`32,282 cyc` (`-37.3%`)**; Full-SRAM **`25,114 cyc` (`-51.2%`)**.
- **Incremental `nRF52840` M4F object sizes (`arm-none-eabi-gcc -O3`):** `sbcrx.o` `2,292 B`, `sbcdec.o` `500 B`, `libsbc` SIMD (`sbc.o` + `bits.o` + `sbc.s`, incl. encoder before GC) `19,698 B` (`~9,164 B` decoder-only after `--gc-sections`). Test ELF total (`Direct-Flash` `122,812 B` text / `33,824 B` bss; `Full-SRAM` `122,844 B` text / `62,504 B` bss; includes a second `28,672 B` `sp1_asrc_q30` copy inside `e2eentry.c` for table-addr inspection — real integrated `.text + .rodata` is `94,140 B`).

---

## 5. Hardware Bring-Up Checklist (Disposable `CYBT-353027-EVAL` First)

1. **Volatile RAM-boot launch vector:** verify `CYW20706A2` ROM accepts `LAUNCH_RAM 0xFFFFFFFF` (as emitted by `cgs`) vs `0x002404F0`, and confirm factory `BD_ADDR` patch at file offset `28` appears in `wiced_bt_dev_read_local_addr()`.
2. **Stubbed SPI libs check:** confirm `wiced_transport_init()` with `WICED_TRANSPORT_UART` never invokes the 4 stubbed SPI symbols in `cybt/sp1-spi-stub.c`.
3. **I2S slave lock:** verify `wiced_audio_start(WICED_FALSE, AUDIO_ROUTE_I2S, ...)` locks cleanly to `CS42L42`'s external `3.072 MHz` BCLK / `48 kHz` LRCLK without contention.
4. **SBC-XQ interoperability:** verify `wiced_audio_source.a` transmits `A2D_SBC_IE_CH_MD_DUAL` `48 kHz` `bp=38` (`452 kbps`) cleanly to Dyson Zone (`WP01`).
5. **Raw `0x140D` TX (`AAC-LC` / `LHDC`):** validate `wiced_bt_l2cap_data_write(src_lcid, rtp_buf, ...)` packet pacing and L2CAP congestion flow control; if enabling LHDC v3/v4, use 1 of the 3 free patch slots to emit the full 12-byte vendor IE in AVDTP `SET_CONFIGURATION`.
6. **EMA PI smoothing in firmware:** apply the `alpha = 0.01f` fill EMA before `sbcrx_pi_step()` in `fw/src/audio.c` (prevents packet-burst rail clamping).
7. **30-min RF + DMA soak:** run live phone A2DP Sink (SBC + AAC) + Dyson Zone A2DP Source (`SBC` / `SBC-XQ`) at `1,000,000` baud with hardware `RTS`/`CTS`, measuring real `nRF52840` DWT cycles (`UARTE0` EasyDMA + `I2S0` DMA contention) and confirming `0` underruns/overruns.
8. **Not yet verified on silicon:** hardware `CYBT-353027-02` volatile boot, `BT_HDR` pool behavior under RF retransmissions, live `BLE GATT Central` coexistence with dual BR/EDR A2DP, and real `nRF52840` DWT cycle counters.
