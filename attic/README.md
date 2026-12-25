# attic

archived standalone bluetooth middleman, output codec (`SBC-XQ`, `AAC-LC`, `LHDC V5`, `LDAC`), hardware exploration, and dual-platform audit artifacts. none of the source kits here are integrated into `spfw` or safe to flash/volatile-boot as-is.

## status summary

- **current production firmware:** `spfw` `v5.3` (wired usb `2.0`/`5.1`/`5.1.2`/`7.1` + `slot0 9b` + loudness full verified on 64 mhz silicon at `<= 72.2%`, `0/0/0`).
- **dual-audit verdict on these kits:** **`NO-GO` for wholesale integration or live volatile boot** — see [`bt-dual-audit.md`](bt-dual-audit.md) for every blocker, byte/cycle calculation, and the live bluetoothd findings.
- **refocused go-forward path:** apple `AAC-LC 44.1 kHz` in (live macos `bluetoothd` logged `Bad48KHzCodecs` / `Disable48KHz=ffffffff` for non-allowlisted sinks) -> lean transparent `44.1 -> 48 kHz` resampler -> `15b` (`10b PEQ + 3b Tone + 2b Loudness FULL`) -> standard `CYW20706A2` ROM `SBC` / `SBC-XQ` out (after validating headset capabilities and starting with `SBC 48 kHz` first).

## reports

| file | status | contents |
| --- | --- | --- |
| [`bt-dual-audit.md`](bt-dual-audit.md) | **authoritative** | independent `gpt-6.3-astra` + `claude-opus-5-6` audit of all 5 reports & 3 zips against live `v5.3` `zephyr.elf`, live 64 mhz hil numbers, and live dyson zone `bluetoothd` capture |
| [`bt-middleman-cybt.md`](bt-middleman-cybt.md) | unintegrated / audited | `CYW20706A2` volatile `DIRECT_LOAD=1` ram-boot design, patch count notes, dual-role a2dp sketch |
| [`bt-middleman-nrf.md`](bt-middleman-nrf.md) | unintegrated / audited | `nRF52840` receiver, `libsbc` / `libhelix-aac` estimates (note: several numbers stale or unverified; see audit) |
| [`bt-middleman-e2e.md`](bt-middleman-e2e.md) | unintegrated / audited | host e2e harness report (note: wire headers differ from `cybt`, dual-ch test failed asan; see audit) |
| [`bt-codecs-lhdc-sbcxq.md`](bt-codecs-lhdc-sbcxq.md) | unintegrated / audited | `SBC-XQ`, `AAC-LC`, `LHDC`, and `LDAC` research and avdtp sdk limits (`AVDT_CODEC_SIZE == 10 B`) |
| [`bt-aac-hcd-and-lhdc-opt.md`](bt-aac-hcd-and-lhdc-opt.md) | unintegrated / audited | `vo-aacenc` hybrid build notes, rom trap exploration, `sp1_rtp_latm`, and `lhdcv5_m3_opt.patch` (note: capture path incomplete, patch has ub; see audit) |
| [`spatialthrottle.md`](spatialthrottle.md) | retired | the load guard that dropped `2.0` spatial during bt input, with its code and what replaced it |
| [`spatiallegacy.md`](spatiallegacy.md) | retired | the adaptive `2.0` dolby upmixer, its curves and what replaced it |
| [`hardware-superpowers.md`](hardware-superpowers.md) | reference | notes on unused/underused sp-1 hardware capabilities |

## source & benchmark kits

| archive | contents | reuse note |
| --- | --- | --- |
| [`bt-middleman-complete.zip`](bt-middleman-complete.zip) | standalone `cybt/`, `proto/`, diverged `dsp/`, `verify/` | do **not** copy `dsp/` over `v5.3`; `cybtload` encoders and `sbcdec` wrapper are candidates after fixing blockers listed in `bt-dual-audit.md` |
| [`bt-aac-lhdc-kit.zip`](bt-aac-lhdc-kit.zip) | `sp1_mid_aac/`, `sp1_rtp_latm.{h,c}`, `lhdcv5_m3_opt.patch`, `test_rtp_latm.py` | `sp1_rtp_latm` bit writer is reusable after adding caller-side mtu/au capping; `lhdcv5_m3_opt.patch` has confirmed signed-shift ub; `sp1_mid_aac` does not start i2s capture |
| [`bt-codec-bench.zip`](bt-codec-bench.zip) | unicorn cortex-m3 encoder benchmark scripts (`vo-aacenc`, `fdk-aac`, `ldac`, `lhdcv5`) | reference harnesses only (instruction-derived timing, no baseband/rtos load; check licenses before bundling any encoder) |
