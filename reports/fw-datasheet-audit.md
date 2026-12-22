# SP-1 Firmware First-Principles Hardware & Datasheet Audit

Scope: `spfw/fw/`, `proto/cybt.{h,c}`, `verify/cybt.c` (post `2bdd47e`, including `autolith` GPT 6.3 Astra pass `q-4PgRZW`).

## 1. Real Hardware / Protocol Bugs Fixed

1. **`fw/drivers/cs42l42.c` — CS42L42 `DS1083F8` PLL Lock Failure Fallthrough**
   - Previously, if `PLL_LOCK_STATUS` (`0x130E` bit 0) did not lock within 20 ms, `sp1_cs42l42_init()` exited the loop and wrote `OSC_SWITCH = 1` (`0x1107 = 0x01`) anyway, switching `MCLK` onto an unlocked PLL.
   - **Fix**: tracks `bool locked = false;`; returns `-ETIMEDOUT` with `g_online = false` before touching `OSC_SWITCH`.
   - Earlier in `2bdd47e`: moved `HP_CTL = 0x0D` (muted) and `PWR_CTL1 = 0x96` (DAC/HP powered) ahead of `PLL_START = 1` (`0x1501 = 0x01`) per `DS1083F8`.

2. **`fw/drivers/tas2505.c` — TAS2505 `SLAU472D` Atomic Coefficient Write & Errno Handling**
   - `sp1_tas2505_adaptive_swap_biquad()` previously issued 3 separate `tas_write()` calls per Q1.23 coefficient (releasing `tas_lock` between bytes), and `sp1_tas2505_set_mute()` bitwise-ORed negative errnos (`tas_write(...) | tas_write(...)`).
   - **Fix**: holds `tas_lock` across each 3-byte coefficient burst (`buf[4]`), matching `sp1_tas2505_init()`, preserves the page 44/45 (62/63) boundary wrap at `0x80 -> 0x08`, and short-circuits clean negative errnos in `sp1_tas2505_set_mute()`.

3. **`proto/cybt.{h,c}`, `fw/drivers/cybt.c`, `verify/cybt.c` — CYW20706 WICED HCI Audio Handle**
   - Previously, `cybt_encode_{start_stereo,stop_stereo,disconnect}` omitted the 16-bit LE A2DP `audio_handle`, and `CYBT_EVT_AUDIO_NO_SERVICE` (`0x0503`) / `CYBT_EVT_AUDIO_FAILED` (`0x0504`) were unhandled.
   - **Fix**: captures `audio_handle` from `CYBT_EVT_AUDIO_CONNECTED`, clears `audio_handle` and `streaming_req` on `0x0503`/`0x0504`/`0x0505` (disconnect/fail) and `power_off()`, and passes `handle` in `START_STEREO`, `STOP_STEREO`, and `DISCONNECT`.

4. **`fw/app.overlay` & `fw/boards/teenageengineering/sp1/*` — Header Cleanup**
   - Removed leftover SPDX headers and redundant boilerplate comments (by `autolith` Astra `q-4PgRZW`).

## 2. Verified Invariants (No Change Needed)

- **`fw/src/safety.c` (`nRF52840 PS`)**:
  - `sp1_safety_wdt_feed_all()` reloads all enabled channels `0..7` in `NRF_WDT->RREN`.
  - `sp1_safety_early_init()` sets `FPSCR.FZ` (bit 24) and enables `CoreDebug->DEMCR.TRCENA` + `DWT->CTRL.CYCCNTENA`.
  - `sp1_safety_boot()` saves/clears `RESETREAS` and `GPREGRET`; starts 8 s WDT only if not already running (preserving bootloader WDT).
  - `sp1_safety_enter_dfu()` kills codec rails, clears `RESETREAS`, writes `GPREGRET = 0x57`, `__DSB()`, `NVIC_SystemReset()`.
  - `sp1_safety_system_off()` runs `sp1_board_prepare_system_off()` (disabling `NRF_PWM0..3` + `PSEL.OUT[0..3]` before clearing LEDs), clears `RESETREAS`, `__DSB()`, sets `SYSTEMOFF = 1`.
- **`fw/src/ui.c`**: `sp1_quiesce_bootloader()` clears NVIC + `PWM0..3` + `SAADC->EVENTS_{STARTED,END,DONE,RESULTDONE,STOPPED}` prior to Zephyr init.
- **`fw/src/audio.c` + `main.c` + `cli.c`**: `sp1_audio_update_loudness_vol()` returns `makeup` dB (`<= 0.0f`) applied directly to `sp1_cs42l42_split_volume(target_db + makeup_db, ...)`; `ui_cycle_loudness()` and CLI loudness commands re-apply volume; `sp1_audio_atmos_selftest_cycles()` uses `static` scratch buffers; dead `sp1_audio_usb_rx_8ch_i16()` removed.
- **`fw/CMakeLists.txt`**: `-O3;-fno-math-errno;-fno-trapping-math;-ffp-contract=off;-fno-tree-loop-distribute-patterns` on all DSP hot units.

## 3. Requires Physical SP-1 Silicon Confirmation

- Exact `CS42L42` PLL lock latency and `FSYNC` phase against nRF52840 `I2S SWIDTH=24bit` LSB-aligned words (`0x2A02/0x2A05`).
- `TAS2505` adaptive swap (`P44/R1 = 0x05`) click-freedom under live audio and `+12 dB` Class-D headroom.
- `CYBT-353027-02` stock firmware exact `CYBT_EVT_AUDIO_CONNECTED` payload layout (`audio_handle` offset 0) and `0x0503/0x0504` events with Dyson Zone.
- `BQ24232` `CHG_ISET` (`P1.00`) polarity and `SYSTEM_OFF` wake current draw on `P0.27`.
- Live 64 MHz `DWT->CYCCNT` cycle counts via CDC `perf` and `atmos selftest`.
