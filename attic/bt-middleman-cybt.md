# SP-1 `CYBT-353027-02` (`CYW20706A2`) Dual-Role BT Audio Middleman Report

## Executive Verdicts

| Question | Verdict | Decisive Evidence |
|---|---|---|
| **Volatile RAM-Boot (`DIRECT_LOAD=1`)** | **GO (Zero SPI Flash Risk)** | Official `CYW20706A2` `DIRECT_LOAD=1` builds emit **328 `WRITE_RAM` (`0xFC4C`) records strictly in volatile RAM + 1 `LAUNCH_RAM` (`0xFC4E`)**. Zero `0xFFxxxxxx` Flash writes, zero `DOWNLOAD_MINIDRIVER` (`0xFC2E`), zero `CHIP_ERASE` (`0xFFCE`). Cold reset with `CTS` high restores untouched factory `Audio_Watch`. |
| **Dual-Role A2DP Sink + A2DP Source (1 chip)** | **CONDITIONAL GO (Architecture-Specific)** | Naive `wiced_audio_sink.a` + `wiced_audio_source.a` **FAILS at compile time** (`120 + 4 + 5 = 129 > 128` hardware ROM patch entries). Bypassing `wiced_audio_sink.a` via raw `wiced_bt_avdt_create_stream()` `p_data_cback` (forwarding SBC/AAC packets straight to `1 Mbaud` `UART0`) + `wiced_audio_source.a` (`AUDIO_ROUTE_I2S`, `is_master = 0`) fits at **`127 / 128` patches** (or **`125 / 128`** without `wiced_spi_lib.a`/`spiffy_lib.a`). |
| **Linux `.hcd` SDK Buildability Today** | **GO (NO ModusToolbox Installer Needed)** | Actually compiled, linked, patch-installed, CGS-packed, and emitted a real **`83,355 B` `sp1-mid.hcd`** on Linux using `arm-none-eabi-gcc 13.2.1` + public Infineon GitHub repos (`20706A2`, `TARGET_CYBT-353027-EVAL`, `btsdk-tools/Linux64/CGS/cgs`). |
| **SBC & AAC-LC Sink Pass-Through** | **GO (Codec-Agnostic)** | Both direct AVDT `p_data_cback` and `wiced_audio_sink.a` `AUDIO_ROUTE_COMPRESSED_TRANSPORT` (`0x04`) bypass on-chip SBC decode, I2S, PLL, and `Timer2`, passing raw SBC (`0x00`) or MPEG-2,4 AAC-LC (`0x02`) RTP payloads over `UART0`. |
| **BLE GATT Central Bonus (`WP01` Control)** | **CONDITIONAL GO (Needs HIL)** | `wiced_bt_gatt_lib.a` + `wiced_bt_ble_lib.a` reside in ROM (**0 extra patch slots**). Fits easily in free SRAM (`~116 KB` headroom left). Runtime coexistence with dual BR/EDR A2DP requires hardware qualification (not yet tested on silicon). |

**Deliverable:** [deliverables/bt-middleman-cybt.zip](document://deliverables/bt-middleman-cybt.zip) (clean original sources: `proto/cybtload.{h,c}`, `verify/cybtload.c`, `verify/check-hcd.c`, `cybt/{sp1-mid.c,sp1-mid-cfg.c,build-direct.sh,Makefile}`, `README.md`).

> **Licensing note:** The generated `sp1-mid.hcd` (`83,355 B`, SHA-256 `16b3547c0505d2d12ac77ad49acfb883071effc2af62508058896147330f8444`) links Infineon's proprietary `20706A2` ROM patch libraries (`20706A2/LICENSE.txt`) and is therefore omitted from the ZIP; `cybt/build-direct.sh` regenerates it locally in ~2 seconds from the public GitHub repos.

---

## 1. Volatile RAM-Boot Proof (`ZERO` SPI Flash Writes)

### Verified SP-1 Hardware Wiring (`nRF52840` <-> `CYBT-353027-02`)

Cross-checked against `sp1.dts`, `sp1-pinctrl.dtsi`, and `feldd-sp1-firmware` hardware captures:

| Signal | Direction | `nRF52840` Pin | Role |
|---|---|---|---|
| `UART0 TX` | `nRF -> CYBT RX` | `P1.02` | HCI / WICED-HCI / download commands |
| `UART0 RX` | `CYBT TX -> nRF` | `P1.04` | HCI acks / compressed A2DP Sink audio |
| `UART0 RTS` | `nRF -> CYBT CTS` | `P1.01` | **Recovery strap (held LOW across `CY_nRST` release)** |
| `UART0 CTS` | `CYBT RTS -> nRF` | `P1.03` | Hardware flow control |
| `CY_nRST` | `nRF -> CYBT RST_N` | `P0.10` | Active-low reset (NFC pin, `nfct-pins-as-gpios`) |
| `CY_SPI_CSN` | Optional path | `P1.05` | **Not needed** for UART Recovery Reset; leave unasserted |
| `I2S_SCK_S` / `LRCK_S` / `SDOUT` | TX-only from `nRF` | `P0.12` / `P0.11` / `P1.09` | Post-DSP 48 kHz PCM (`CS42L42` is clock master) |

### Recovery Reset & Volatile Download Sequence

Per Infineon `002-32056 Rev. *B` (§3.1–3.2), `ChipLoad` disassembly, and `feldd-sp1-firmware` SP-1 hardware captures:

1. Drive `CYBT` `CTS` LOW (`nRF` `RTS` `P1.01` = LOW). Keep `P1.05` high-Z / unasserted.
2. Assert `CY_nRST` (`P0.10`) LOW for `>= 10 ms`.
3. Release `CY_nRST` (`P0.10`) HIGH; wait `>= 10 ms`; release `CTS` HIGH.
4. Loop `HCI_RESET` (`01 03 0C 00`) at `115,200` baud until `04 0E 04 01 03 0C 00` arrives (`100 ms` per attempt — the ROM re-runs autobaud on every entry).
5. **Read-only Static Section backup (no minidriver needed):** issue `READ_RAM` (`01 4D FC 05 00 00 00 FF 40`) twice from `0xFF000000`. Require both snapshots to be byte-identical (flash determinism check). Walk `[u8 tag][u16 LE len][payload]` TLV records:
   - Tag `0x40` (`len = 6`): **factory `BD_ADDR`** (confirmed at data offset **`21`**, byte `0x15`, in both `feldd` hardware capture and our `cgs`-generated header).
   - Tag `0x02` (`len = 10`): DS base (`LE32`) and VS base/len.
6. Optional speed-up: `UPDATE_BAUDRATE` (`01 18 FC 06 00 00 40 42 0F 00`) to `1,000,000` bps (max `nRF52840` `UARTE0` rate; cuts `83.4 KB` wire time from **`7.24 s` -> `0.83 s`**).
7. Patch the SP-1's factory 6-byte `BD_ADDR` into the volatile `.hcd` `0x002404F0` record (offset `28` = `7 + 21` in file).
8. Stream **only** `WRITE_RAM` (`0xFC4C`, chunks `<= 249 B` per `DLMaxWriteSize = 249`) to volatile RAM (`0x000D0000..0x000DFFFF` patch RAM, `0x00200000..0x00246FFF` SRAM). **Never send `0xFC2E` (`DOWNLOAD_MINIDRIVER`) or `0xFFCE` (`CHIP_ERASE`).**
9. Send `LAUNCH_RAM` (`0xFC4E`) with `0xFFFFFFFF` (emitted by `cgs`). *Hardware note:* verify on a disposable `CYBT-353027-EVAL` board whether `DIRECT_LOAD=1` ROM launch expects `0xFFFFFFFF` or `0x002404F0`.
10. **Instant rollback:** pull `P0.10` LOW with `CTS` HIGH to erase volatile SRAM and cold-boot TE's untouched factory `Audio_Watch` from SPI Flash.

### Official Opcodes Confirmed Directly From `btsdk-tools/Linux64/ChipLoad`

| Command | Opcode | Wire Format | Expected Ack | Volatile RAM-Boot |
|---|---:|---|---|---|
| `HCI_RESET` | `0x0C03` | `01 03 0C 00` | `04 0E 04 01 03 0C 00` | Allowed |
| `UPDATE_BAUDRATE` | `0xFC18` | `01 18 FC 06 00 00 <baud LE32>` | `04 0E 04 01 18 FC 00` | Allowed |
| `WRITE_RAM` | `0xFC4C` | `01 4C FC <4+N> <addr LE32> <N B>` | `04 0E 04 01 4C FC 00` | Allowed **only** in PRAM/SRAM |
| `READ_RAM` | `0xFC4D` | `01 4D FC 05 <addr LE32> <len8>` | `04 0E <4+N> 01 4D FC 00 <N B>` | Allowed (SS backup @ `0xFF000000`) |
| `LAUNCH_RAM` | `0xFC4E` | `01 4E FC 04 <addr LE32>` | `04 0E 04 01 4E FC 00` | Allowed |
| `DOWNLOAD_MINIDRIVER` | `0xFC2E` | `01 2E FC 00` | — | **Forbidden (rejected)** |
| `VERIFY_CRC` | `0xFCCC` | `01 CC FC 08 <addr> <len>` | — | **Forbidden (rejected)** |
| `CHIP_ERASE` | `0xFFCE` | `01 CE FF 04 <addr LE32>` | — | **Forbidden (rejected)** |

---

## 2. Dual-Role `CYW20706A2` Hardware ROM Patch Analysis (Key Discovery)

Disassembly and `wiced-gen-lib-installer.pl` inspection of `Infineon/20706A2` revealed the exact hardware bottleneck:

- **`NUM_PATCH_ENTRIES = 128`** (`CYBT-353027-EVAL.mk`).
- **Base `wiced_uart` firmware (`build 423`)**: **`120 / 128` patch entries (93%)**, **`64,840 / 65,024 B` patch RAM (99.7% — only `184 B` free!)**.
- **`wiced_audio_sink.a`** installs **4** ROM patches:
  1. `lite_host_proc_route_config_req` (`lite_host_sync_patch.o`)
  2. `addin_get_sbc_frame_len_in_jitter_buf` (`lite_host_patch.o`)
  3. `addin_Sample_volume_ctrl` (`arip_api_patch.o`)
  4. `addin_Timer2DoneInt` (`timer_patch.o`)
- **`wiced_audio_source.a`** installs **5** ROM patches:
  1. `addin_arip_audHandleI2S2Fifo` (`arip_api_lib.o`)
  2. `wiced_audio_request_samples` (`wiced_audio_buff_ctrl_patch.o`)
  3. `mpaf_transProcHostData` (`wiced_audio_buff_ctrl_patch.o`)
  4. `avdt_msg_prs_discover_rsp` (`avdt_msg_patch.o`)
  5. `addin_avdt_msg_send` (`avdt_msg_patch.o`)
- **Zero symbol overlap** between `wiced_audio_sink.a` and `wiced_audio_source.a`.

### Compile-Time Proof

Linking **both** stock audio patch libraries fails hard:

```text
#define PATCH_ENTRIES_WITH_LIBRARIES (9 + CY_PATCH_ENTRIES_BASE)
#if PATCH_ENTRIES_WITH_LIBRARIES > NUM_PATCH_ENTRIES
#error Too many patch entries for device, after adding libraries   // 129 > 128
```

Adding `FM25Q04_sflash.a` (required only for SPI Flash builds, not `DIRECT_LOAD=1`) would push it to `130 > 128`.

### Clean Architectural Fix (`127 / 128` Today, `125 / 128` Optional)

1. **A2DP Source (`I2S` 48 kHz slave -> SBC -> Dyson Zone):** link `wiced_audio_source.a` (**5** patches). `wiced_audio_request_samples` returns immediately for `AUDIO_ROUTE_I2S (0x00)`.
2. **A2DP Sink (Phone/Mac -> raw SBC or AAC -> `1 Mbaud` `UART0` -> `nRF52840`):** **omit `wiced_audio_sink.a` (0 patches)**. Disassembly of `wiced_bt_avdt_lib.a` proves `wiced_bt_avdt_create_stream()` wraps `p_ctrl_cback` for **up to `3` concurrent AVDT streams** (`cmp r1, #3`) and passes `p_data_cback` directly to ROM `AVDT_CreateStream()`. This delivers raw reassembled AVDTP media payloads for **both SBC and MPEG-2,4 AAC-LC** with zero ROM patch slots.
   *(Secondary observation: even inside `wiced_audio_sink.a`, `wiced_audio_sink_configure()` branches on `audio_route == 4 || 5` and skips all SBC decode, jitter buffer, I2S, PLL, and `Timer2` setup — proving compressed pass-through is inherently codec-agnostic.)*
3. **Optional 2-slot patch savings:** `wiced_transport_lib.a` pulls dead SPI fallback code from `wiced_spi_lib.a` (1 patch) and `spiffy_lib.a` (1 patch), bringing our prototype build to **`127 / 128`**. Driving `UART0` HCI directly without `wiced_transport_lib.a`'s SPI reference drops total patch usage to **`125 / 128`** (3 free slots).

---

## 3. Actual Linux `DIRECT_LOAD=1` Build & Memory Map

Built with `arm-none-eabi-gcc 13.2.1` + `wiced-gen-lib-installer.pl` + `bt_pre_build.bash --direct` + `wiced-gen-cgs.pl DIRECT_LOAD=0x2404F0` + `btsdk-tools/Linux64/CGS/cgs v1.6.0.0002`:

- **`sp1-mid.elf`:** `57 KB` (SHA-256 `856241d467f84d147f2064d10c79b7eba6cf982e014ac0c7894f1c4f0107c6a9`)
- **`sp1-mid.hcd`:** `83,355 B`, `329` records (`328` `WRITE_RAM` + `1` `LAUNCH_RAM 0xFFFFFFFF`), SHA-256 `16b3547c0505d2d12ac77ad49acfb883071effc2af62508058896147330f8444`
- **Coalesced `WRITE_RAM` ranges (100% volatile RAM, zero `0xFFxxxxxx`):**
  - `0x000D0200 .. 0x000DFF48` (`64,840 B`) — patch code RAM
  - `0x002168F0 .. 0x00216D90` (`1,184 B`) — base patch data RAM
  - `0x00217A38 .. 0x0021A17A` (`10,050 B`) — SP-1 dual-role app + libraries (`.setup 236 B`, `.text 9,328 B`, `.rodata 440 B`, `.data 46 B`, `.bss 312 B`)
  - `0x002404F0 .. 0x00241862` (`4,978 B`) — `DIRECT_LOAD` config/SS+DS header (TLV `0x40` `BD_ADDR` at offset `+21`, TLV `0x02` DS base at `+27`)

### `CYW20706A2` SRAM Budget (`DIRECT_LOAD=1`, `0x217A38..0x246E00`)

| Region / Pool | Bytes | Notes |
|---|---:|---|
| Static app + libs (`.setup/.text/.rodata/.data/.bss`) | `10,364` | Measured from `wiced-gen-cgs.pl` report |
| Free SRAM before dynamic allocations | **`183,116`** | `0x21A2B4 .. 0x246E00` |
| Stack buffer pools (`16×64 + 6×360 + 8×1024 + 6×1024`) | `17,520` | Dual AVDT + AVRC + BLE GATT Central |
| A2DP Source buffers (`8 KB` TX + `8 KB` SBC enc) | `16,384` | `wiced_audio_buffer_initialize()` |
| Transport buffers (`4×512` RX + `6×1024` TX) | `8,192` | `1 Mbaud` UART0 compressed-audio TX |
| `DIRECT_LOAD` config area reserved (`0x2404F0..0x241862`) | `4,978` | Kept reserved conservatively |
| Estimated RTOS / ThreadX / AVDT / AVRC / GATT CBs | `20,000` | Conservative allowance |
| **Remaining SRAM headroom** | **`116,042`** | **`63.4%` of post-static SRAM** |

---

## 4. Airtime & `UART0` Throughput Budgets

### BR/EDR Dual-ACL Scatternet Airtime

- **3-DH5 single-direction ceiling:** `(1021 × 8) / (6 × 0.625 ms) = 2,178.1 kbps`.
- **Dual SBC + SBC (`328 + 328 = 656 kbps`):** **`30.1%`** raw (**`34.6%`** with `+15%` L2CAP/RTP/scatternet guard).
- **AAC-in + SBC-out (`256 + 328 = 584 kbps`):** **`26.8%`** raw (**`30.8%`** with `+15%` guard).
- **Topology & sniff rules:** call `wiced_bt_dev_cancel_sniff_mode()` on both audio links; allow Slave role on the Phone/Mac link (iOS/macOS commonly insist on Master) and keep Master role toward headphones; in noisy 2.4 GHz environments, drop Source SBC bitpool dynamically (`53 -> 35`, `328 -> 229 kbps`) if retransmissions spike.

### `UART0` Throughput (`nRF52840` `UARTE0` <-> `CYW20706A2` HCI UART, 8N1)

| Baud Rate | Raw Capacity | vs SBC 328k (`41.0 KB/s`) | vs AAC 256k (`32.0 KB/s`) | `83.4 KB` `.hcd` Wire Time |
|---:|---:|---:|---:|---:|
| `115,200` | `11.52 KB/s` | `0.28×` (cannot carry) | `0.36×` (cannot carry) | `7.24 s` |
| `460,800` | `46.08 KB/s` | `1.12×` (tight) | `1.44×` | `1.81 s` |
| `921,600` | `92.16 KB/s` | `2.25×` | `2.88×` | `0.90 s` |
| **`1,000,000`** | **`100.00 KB/s`** | **`2.44×`** (`42.6%` w/ framing) | **`3.12×`** (`33.8%` w/ framing) | **`0.83 s`** |

*Note:* `42.6%` SBC / `33.8%` AAC include WICED HCI (`5 B`) + `sp1-mid` (`6 B`) + RTP (`12 B`) per packet (`+3.8%` SBC, `+5.5%` AAC). `TARGET_CYBT-353027-EVAL.mk` confirms `HCI_UART_MAX_BAUD = 1000000` (and up to `3,000,000` on parts/hosts that support it).

---

## 5. Verification Summary (`proto/cybtload.{h,c}` & Prototype)

- **`verify/cybtload.c` (ASan + UBSan + `-std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion`):** **`cybtload unit tests: PASS`** (reset/baud framing, `1,000,000` LE32 check, volatile PRAM/SRAM bounds, unconditional rejection of `0xFFxxxxxx` / `0x0` / `> 249 B` chunks / `0xFC2E` / `0xFFCE` / `0xFCCC`, dual-snapshot SS TLV parser, `BD_ADDR` patch, IEEE CRC-32 `0xCBF43926`).
- **`verify/check-hcd.c` against real `83,355 B` `sp1-mid.hcd`:**
  `REAL HCD CHECK PASS: bytes=83355 recs=329 write_ram=328 launch_ram=1 post_crc32=0x29C7E2C9 bd_addr_patch_rc=0 patched_at=28`
- **Cortex-M4F (`nRF52840`) footprint (`arm-none-eabi-gcc -Os`):** `text = 1,156 B`, `data = 0 B`, `bss = 0 B`.
- **Hygiene / leak audit:** `AUDIT PASS: 0 leaks, 0 underscore paths, 0 __cplusplus, 0 TASK/OD, 0 SPDX, 0 dup includes, 0 trailing periods`.

---

## 6. Required Silicon Bring-Up & Next Steps (Disposable `CYBT-353027-EVAL` First)

1. **Volatile launch vector check:** confirm whether `CYW20706A2` ROM `DIRECT_LOAD=1` boots via `LAUNCH_RAM 0xFFFFFFFF` (as emitted by `cgs`) or `0x002404F0`, and verify factory `BD_ADDR` substitution survives into `wiced_bt_dev_read_local_addr()`.
2. **I2S slave clock phase check:** confirm `wiced_audio_start(WICED_FALSE, AUDIO_ROUTE_I2S, ...)` locks cleanly to SP-1's external `3.072 MHz` BCLK / `48 kHz` LRCLK from `CS42L42` without master-master contention.
3. **`on_snk_data()` `BT_HDR` ownership & backpressure:** confirm whether `wiced_bt_avdt_data_cback_t` requires explicit `wiced_bt_free_buffer(p_pkt)` in ROM and register a `tx_complete` callback / flow-control counter.
4. **Full control bridge:** wire `on_hci_rx()` to expose connect/disconnect/inquiry, AVRCP CT/TG pass-through (`0x07xx`/`0x11xx`), and BLE GATT Central scan/connect/write verbs for Dyson `WP01`.
5. **Drop `wiced_spi_lib.a` + `spiffy_lib.a`** on UART-only builds if extra ROM patch slots are ever needed (`127 -> 125 / 128`).
6. **Hardware RF soak:** verify simultaneous phone A2DP Sink (SBC **and** iPhone AAC) + Dyson Zone A2DP Source (SBC) + optional BLE GATT Central link for 30 minutes with `nRF52840` `UARTE0` at `1,000,000` baud and hardware RTS/CTS.
