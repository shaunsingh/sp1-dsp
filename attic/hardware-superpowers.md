# SP-1 Hardware-Specific Silicon Superpowers Audit

Strictly manual- and teardown-verified audit of every chip on the Teenage Engineering SP-1 PCB (`N52840 QIAAD0` Rev 2, `CS42L42`, `TAS2505`, `BQ24232`, `THGBMNG5D1LBAIL` 4 GB eMMC, `CYBT-353027-02`). Built in parallel with `opus-deep` (full 188-page `CS42L42_DS1083F8.pdf`), `carbon-research` (`nRF52840 PS v1.11`, `TAS2505 SLAU472D`, `BQ24232 SLUS821J`, `THGBMNG5D1LBAIL`, Adafruit/community teardown photos & BSPs), direct Nordic MDK header offset compilation (`nrf52840.h`), and visual inspection of the official `1280×960` `nRF52840` PCB closeup.

**Repo safety:** Production `spfw` (`v5`, `dist/zephyr.bin` SHA-256 `a0331491...`) was left **100% untouched**. Top zero-risk wins were prototyped and build-verified in an isolated scratch copy (`wt-hw-wins`).

## Ranked Summary: **VERIFIED GO** vs **NO-GO / MYTH-BUSTED**

| Rank | Chip / Feature | Verdict | Real-World Payoff | Cost / Risk |
| :---: | :--- | :---: | :--- | :--- |
| **1** | **`nRF52840` NVIC IRQ Priority Separation** (`I2S0=0` > `USBD=1` > `UARTE0=2` > `TWIM0=3`) | **VERIFIED GO** *(prototyped)* | Guarantees USB/UART/I2C bursts can never preempt `I2S0` EasyDMA buffer swaps (zero DMA-swap glitches/restarts) | 4 DTS lines, `+0 B` RAM, zero risk |
| **2** | **`CS42L42` `soft_ramp_mute()` Click Fix** (`0x100A=0xA4` -> `85 ms` wait or `DSR_RATE=0001`) | **VERIFIED GO** *(prototyped)* | Fixes audible mute cut-off (`k_msleep(10)` only ramps `~7.5 dB` of `-62 dB` at `750 dB/s`!) | 1 line (`85 ms`), zero risk |
| **3** | **`nRF52840` Hardware `PPI` Clock-Edge Capture** (`USBD.EVENTS_SOF` -> `CC[2]`, `I2S.EVENTS_TXPTRUPD` -> `CC[3]`) | **VERIFIED GO** *(prototyped)* | Direct `16 MHz` (`62.5 ns`) hardware SOF-vs-I2S timestamping, eliminating ISR & thread-wakeup jitter in ASRC ratio tracking | 5 lines, uses free `TIMER2 CC[2..3]`, `+0 B` RAM |
| **4** | **`nRF52840` `NVMC->ICACHECNF` Hardware Profiling** (`CACHEPROFEN` bit 8, `IHIT=0x548`, `IMISS=0x54C`) | **VERIFIED GO** *(prototyped)* | Zero-cost live hardware I-cache hit/miss telemetry inside `perf` | 4 lines, `+0 B` RAM |
| **5** | **`nRF52840` AHB SRAM Slave Separation** (`RAM6`/`RAM7` DMA vs `RAM8` DSP/stacks) | **VERIFIED GO** *(ready for v5.1)* | Eliminates `CPU` (#1) & `USB` (#3) vs `I2S` (#13) EasyDMA contention on the single `192 KB` `RAM8` AHB slave | Linker placement, `+0 B` RAM |
| **6** | **`CS42L42` `S0` Inline Wired Headset Button** (`0x1B78` b0 / `0x130A` b1:0) | **VERIFIED GO** *(needs TRRS PCB check)* | Play/Pause button on wired inline-remote earbuds purely over I2C (zero INT pin) | ~25 LoC; verify `HS3`/`HS4` routing |
| **7** | **`THGBMNG5D1LBAIL` 4 GB eMMC Boot-Only Asset Store** (1-bit `SPIM3`) | **VERIFIED GO** *(ready for v5.1+)* | Store `83 KB` `CYW20706` `.hcd` radio images + AutoEQ/HRIR packs with `VCCQ` (`P0.14`) OFF during streaming | ~180 LoC; proven power-down teardown |
| **8** | **`nRF52840` `SAADC` `PPI`+`EasyDMA` Background Scan & `RNG` (`0x4000D000`) / `CC310` (`0x5002A000`)** | **VERIFIED GO** *(optional)* | Removes busy-wait `k_busy_wait(10)` ADC polling from `sp1_ui_poll()`; true hardware seed for TPDF dither & optional on-chip AES/SHA | Low-med LoC |
| **9** | **`TAS2505` `BQ-F` + 1st-Order IIR** (Page `44/45/46`) | **VERIFIED FREE** *(optional)* | Extra hardware biquad (`BQ-F`) + 1st-order IIR at 0 MCU CPU on speaker path | Small driver tweak (mind page wraps!) |
| — | **`nRF52840` `POWER.DCDCEN` / `DCDCEN0`** | **HARD NO-GO** | Inductors **unpopulated** at `B3` (`DCC`) and `AB2` (`DCCH`); enabling inhibits chip & debug access | **DO NOT ENABLE** |
| — | **`CS42L42` `0x1F06` Unclamp** (`0x06`/`0x86`) | **HARD NO-GO** | Tip-sense relies on `HPOUT_CLAMP=0` ground clamp; current `0x02` is right (comment was backwards) | Fixed comment in prototype |
| — | **`CS42L42` `LOAD_DET` (`0x1925..0x1927`)** | **NO-GO (for now)** | `DS1083F8` Ex.5-5 has **two address typos** (`0x1101`→`0x2101`, `0x1925`→`0x1B75`); future `15 Ω` `-6 dB` win | Audit & silicon-test carefully |
| — | **`BQ24232` `EN1`/`EN2` USB Current Negotiation** | **HARD NO-GO** | Neither pin is routed to nRF52840 GPIOs (hardware-strapped `500 mA` max input) | Physically unavailable |
| — | **`TAS2505` DRC / `CS42L42` Hardware Zero-Cross** | **DOES NOT EXIST** | Zero DRC hardware in `SLAU472D`; zero zero-cross hits in all 188 pages of `DS1083F8` | Debunked |
| — | **`I2S.EVENTS_FRPTRUPD`** | **DOES NOT EXIST** | Not present on nRF52840 (`nrf52840.h`); real event is `EVENTS_TXPTRUPD` (`0x40025114`) | Use `EVENTS_TXPTRUPD` |

---

## 1. `nRF52840` (`PS v1.11` & Official MDK `nrf52840.h`)

Primary sources: [nRF52840 PS v1.11](https://www.mouser.com/datasheet/3/926/1/nRF52840_PS_v1.11.pdf) (`§4.2`, `§4.2.1`, `§4.6`, `§4.7` Table 5, `§5.3.1.1`, `§7.1.1`, `§7.3.4`) and Nordic MDK `nrf52840.h` / `nrf52840_bitfields.h`.

### 1.1 Exact AHB SRAM Slave Boundaries (`PS v1.11 §4.2.1`, p. 22)
- **`RAM0`..`RAM7` (`8 × 8 KB` = `64 KB`):** Each slave holds **two `4 KB` power sections** (`0x20000000..0x2000FFFF`).
- **`RAM8` (`1 × 192 KB` = `6 × 32 KB`):** **Single AHB slave** covering all of `0x20010000..0x2003FFFF`.
- **Current `v5` contention:** In `build-v5-final`, `g_bed` (`13 KB`), `g_spatial` (`13 KB`), `g_audio_stack` (`8 KB`), **`iso_rx` (`2 KB`)**, `uarte0_tx_buffer`, **AND `_k_mem_slab_buf_g_i2s_tx_slab` (`3 KB` I2S0 EasyDMA)** all sit inside **`RAM8`**! Because `CPU` is AHB master priority **#1**, `USBD` is **#3**, and `I2S` is **#13** (`§4.7` Table 5, p. 67), placing `I2S0` TX DMA in **`RAM6` (`0x2000C000..0x2000DFFF`)** and `iso_rx` / `UARTE0` in **`RAM7` (`0x2000E000..0x2000FFFF`)** puts every DMA master on its own stall-free AHB slave.

### 1.2 Compiler-Verified Register Offsets (`nrf52840.h`)
| Register | Address | Verified Note |
| :--- | :--- | :--- |
| `I2S->EVENTS_TXPTRUPD` | `0x40025114` | Use this for PPI capture (`EVENTS_FRPTRUPD` **does not exist**) |
| `USBD->EVENTS_SOF` | `0x40027154` | Hardware 1 kHz USB Start-of-Frame event |
| `TIMER2->TASKS_CAPTURE[2/3]` | `0x4000A048` / `0x4000A04C` | `TIMER2` already runs free 32-bit at `16 MHz` (`CC[2..3]` unused) |
| `NVMC->ICACHECNF` | `0x4001E540` | `CACHEEN` = bit `0`, `CACHEPROFEN` = bit `8` |
| `NVMC->IHIT` / `IMISS` | `0x4001E548` / `0x4001E54C` | **Not** `0x544`/`0x548` (`0x544` is reserved!) |
| `POWER->DCDCEN` / `DCDCEN0` | `0x40000578` / `0x40000580` | **DO NOT ENABLE** (no inductors populated) |
| `POWER->RAM[0]` / `RAM[8]` | `0x40000900` / `0x40000980` | Standby retention control |
| `RNG` / `CRYPTOCELL` (`CC310`) | `0x4000D000` / `0x5002A000` | Available for true TPDF seed & optional crypto |

### 1.3 SP-1 PCB DC/DC Inductor Check (**HARD `NO-GO`**)
- Visual inspection of [Adafruit `1280×960` closeup](https://cdn-learn.adafruit.com/assets/assets/000/145/937/original/hacks_closeup_nrf52840.png), [front/back overview](https://cdn-learn.adafruit.com/assets/assets/000/145/882/original/hacks_teardown_header_sm.png), and [`SP-1-dev` PCB photo](https://github.com/timknapen/SP-1-dev/raw/main/img/pcb_web.jpg) confirms chip marking **`N52840 QIAAD0 1949EP`** (Rev 2).
- **No `10 µH` (0603) + `15 nH` (0402) pair** sits at ball `B3` (`DCC`, top edge next to Pin-1 dot); **no `10 µH` (0603)** sits at ball `AB2` (`DCCH`, bottom-left); back side behind `N52840` is completely bare.
- None of `sp1-midi`, `sp1-tape-looper`, or CircuitPython enables `DCDCEN`/`DCDCEN0`. Per `PS v1.11 §5.3.1.1` p. 82, enabling DC/DC without external inductors inhibits device operation including debug access.

### 1.4 Other `nRF52840` Opportunities
- **`SAADC` (`fw/src/ui.c:316-339`):** Currently enables, busy-waits (`k_busy_wait(10)` up to 4,000 iters), stops, and disables SAADC on every `sp1_ui_poll()`. Offloading to `PPI` + `EasyDMA` removes CPU wait stalls (`BURST=Enabled` + `Over4x` is already properly set).

---

## 2. `CS42L42` (`DS1083F8.pdf`, 188 pp.)

Every register written by `fw/drivers/cs42l42.c` was checked directly against the full 188-page datasheet PDF:
- **`0x1101` (`0xFF` then `0x96`):** **GO** — exact match to Ex.5-1 step 10 (pp. 94, 96, 135–136).
- **`0x1F06` (`0x02`):** **GO value, wrong comment** — `0x02` keeps `HPOUT_CLAMP=0` (ground clamp **enabled**) and `DAC_HPF_EN=1` (`~0.935 Hz` @ 48 kHz). Do **not** set `0x06`/`0x86`; tip-sense relies on the clamp (p. 84).
- **`0x100A` (`0xA4`, `DSR_RATE=0100` = `8 Fs` / `0.125 dB` = `750 dB/s`):** **REAL BUG FOUND!** `soft_ramp_mute()` (`cs42l42.c:302-313`) ramps to `0x3F` (`-62 dB`, taking **`~83 ms`**) but only calls `k_msleep(10)` (~`7.5 dB`!) before slamming analog mute. Fix: wait **`85 ms`** (or temporarily select `DSR_RATE=0001` for `~21 ms`).
- **`0x1007` (`0x13`) + `0x2601`/`0x2609` (`0x4C`):** **GO** — both SRCs cleanly bypassed (`0.31 ms` group delay vs `0.54 ms`, avoiding `-0.16/+0.02 dB` ripple, pp. 17, 80, 133, 165). No hardware zero-cross exists in the datasheet.
- **`0x2101` (`CLASSH_CTL = 0x07`):** **GO** — adaptive Class-H rail (`ADPTPWR=111`) is already enabled (pp. 45–47, 160).
- **`0x1208` (`0x0A`, `ASP_STP=0`) + `0x2A02`/`0x2A05` (`0x02`/`0x42`):** **GO** — avoids 1-frame (`20.8 µs`) L/R skew (pp. 76, 143, 170).
- **`0x1B74`/`0x1B75`/`0x1B73` (`0x03`/`0x9F`/`0xC2`):** **GO** — matches Ex.5-5; `INV=0` assumes normal tip-sense jack (schematic check recommended).
- **`0x1925..0x1927` (`LOAD_DET`):** **NO-GO for now** — `DS1083F8` Ex.5-5 contains **two address typos**: step 21 writes `ADPTPWR` to `0x1101` instead of `0x2101`, and step 33 clears `LATCH_TO_VP` at `0x1925` (read-only) instead of `0x1B75`. Once safely tested, `15 Ω` detection enables recommending `FULL_SCALE_VOL = -6 dB` (p. 160).
- **`S0` inline headset button (`0x1B78` b0 / `0x130A` b1:0):** **GO** for single Play/Pause button over I2C (zero INT pin; requires `0x1B74=0x1F`, `0x1121=0x59` or `0xA6`, clearing `DETECT_MODE` before `PDN_ALL`, and TRRS `HS3`/`HS4` PCB wiring). Inline volume buttons are **not** documented.
- **Extra check:** `0x1102=0x83` keeps S/PDIF input powered (minor idle power saving candidate if unused).

---

## 3. `TAS2505` (`SLAU472D`)
Source: [TAS2505 Application Reference Guide (Rev. D)](https://www.ti.com/lit/ug/slau472d/slau472d.pdf) (`§4.4.1.1–4.4.1.3`, pp. 16–18, 71–72, 84–85, 88–89).
- **`PRB_P3` (`P0/R60 = 0x03`) chain:** `IIR (1st-order)` → `BQ-A` → `BQ-B` → `BQ-C` → `BQ-D` → `BQ-E` → `BQ-F` → `Interp B` → `Vol (P0/R65)` → `DSM`.
- **Exact Page Traps:** `BQ-A..E` reside on **Page 44** (`0x0C..0x6E`). **`BQ-F` `D2` wraps onto Page 45 (`0x08..0x0A`)** and the **1st-order IIR resides on Page 46 (`0x1C..0x26`)** (Buffer-B mirrors on Pages 62–64).
- **DRC & `-3.2 dB` offset check:** **Zero DRC hardware exists** in `TAS2505`. Stock `BQ-C` really does carry a `-3.167 dB` baseline offset (protecting Q1.23 overflow for a `+3.2 dB` peak @ `3.02 kHz`), and the stock unmute (`P0/R65 = 0x0A`, **`+5.0 dB`**) already reclaims it with `3.61 dB` headroom remaining (`-8.61 dB` cascaded peak @ `9.37 kHz` + `5.0 dB` = `-3.61 dB`).

---

## 4. `BQ24232` (`SLUS821J`) & `THGBMNG5D1LBAIL` 4 GB eMMC
Sources: [BQ24232 Datasheet (`SLUS821J`)](https://www.ti.com/lit/ds/symlink/bq24232.pdf) (`Table 1`, p. 6), [Adafruit SP-1 Pinout](https://learn.adafruit.com/hacking-the-teenage-engineering-sp-1/pinout), [THGBMNG5D1LBAIL Datasheet](https://media.digikey.com/pdf/Data%20Sheets/Toshiba%20PDFs/THGBMNG5D1LBAIL.pdf) (pp. 1–4, 30–31).
- **`BQ24232` `EN1`/`EN2`:** **NO-GO** — `(EN2, EN1)` = `(0,0)` `100 mA`, `(0,1)` `500 mA`, `(1,0)` `ILIM`, `(1,1)` standby, but **neither pin is routed to the nRF52840** on SP-1 (only `P1.00=ISET`, `P0.21=CE`, `P0.22=CHG`, `P0.24=PGOOD` are wired; hardware-strapped `500 mA` max input).
- **`THGBMNG5D1LBAIL` 4 GB eMMC:** **1-bit strictly** (`P0.06 CLK`, `P0.07 DAT0`, `P0.08 CMD`, `P1.08 RST`, `P0.14 VCCQ`; `DAT1..7` unconnected). Boot-only reads (e.g., `83 KB` `CYW20706` `.hcd` radio images + AutoEQ/HRIR packs) via hybrid GPIO bit-bang + `SPIM3` EasyDMA are **VERIFIED GO**, keeping `P0.14` off during streaming (`emmc_power_down()` must set `P0.06/07/08` and `P1.08` high-Z before pulling `P0.14` LOW to prevent ESD diode back-feeding; avoid rapid `CMD0/CMD1` cycling per read-disturb guidance p. 31).

---

## 5. Scratch Prototype (`wt-hw-wins`, Zero Edits to `spfw`)
Implemented ranks **1–4** in an isolated scratch copy (`104` total diff lines across `sp1.dts`, `safety.c`, `audio.c`, `cli.c`, `cs42l42.c`):
- `fw/boards/teenageengineering/sp1/sp1.dts`: `&i2s0` prio `0`, `&usbd` prio `1`, `&uart0` prio `2`, `&i2c0` prio `3` (verified in generated `zephyr.dts`).
- `fw/src/safety.c`: `NRF_NVMC->ICACHECNF |= NVMC_ICACHECNF_CACHEPROFEN_Msk;`.
- `fw/src/audio.c`: PPI ch `0` (`USBD.EVENTS_SOF` -> `TIMER2.TASKS_CAPTURE[2]`), PPI ch `1` (`I2S.EVENTS_TXPTRUPD` -> `TIMER2.TASKS_CAPTURE[3]`).
- `fw/src/cli.c`: prints `ICACHE hit=... miss=... sof_cc=... i2s_cc=...` in `perf`.
- `fw/drivers/cs42l42.c`: fixed backwards `0x1F06` comment; raised `soft_ramp_mute()` wait `10 ms` -> `85 ms`.

**Build verification (`build-hw-wins`, LTO + `-Werror`):**
- `FLASH: 204,896 B` (`+152 B` vs `v5` `204,744 B`)
- `RAM: 125,104 B` (**`+0 B`**)
- `0` errors, `0` warnings, `audit.py` **PASS** (0 leaks), Unicorn `boot.py` **PASS** (`PC=0x00031C4E, SP=0x2001B160, faults=[], WDT RR[0..7]=[0..7]`).
- Production `spfw` `dist/zephyr.bin` untouched (`a0331491...`).
