# sp1 user reference

complete reference for the sp1 zephyr firmware, usb identity (`SP1`, manufacturer `SP1 Community`, `0x3302:0x43CC`), fennel configuration (`sp.fnl`), and `spcli`.

## physical controls

### face buttons and holds

| input | action |
| --- | --- |
| `T1` tap | 2.0 mode: cycle spatial `off -> apple -> dolby -> off` (`crossfeed` is set in `sp.fnl` or cdc). bed mode (`5.1`, `5.1.2`, `7.1`): cycle atmos `off -> near -> mid -> far -> off` (settled press after `1.8 s` resets to `off`) |
| `T2` tap | toggle loudness off/on, restoring the last active mode (`apple` by default, or `full`) |
| `T3` tap | within `1.8 s`: cycle `slot 0 -> 1 -> 2 -> 3 -> bypass -> slot 0`. settled press: toggle `slot 0` and `slot 1` (or jump to `slot 0` from `slot 2`, `slot 3`, or bypass) |
| `T4` tap | toggle capacitive faders (`F1..F4`) on/off; re-enabling requires `>= 4%` movement before a parked fader takes over |
| `T4` hold `3 s` | power off (system off); side leds count down top-to-bottom after `750 ms` |
| `T1+T4` hold `3 s` | enter stock uf2/dfu bootloader |
| `Play` tap | play/pause |
| `Play` hold `350 ms` | rewind scrub (usb consumer control) |
| `Next` / `Prev` tap | next / previous track |
| `Vol+` / `Vol-` | send usb media volume keys when connected; fall back after `120 ms` to local `62/16 = 3.875 dB` steps (`-62..0 dB`, step 0 mutes; repeat after `400 ms`, every `125 ms`) |
| `FN` hold `550 ms` | fast-forward scrub (usb consumer control) |

### `FN+` chords

| chord | action |
| --- | --- |
| `FN+T1` tap | cycle usb uac2 mode `2.0 -> 5.1 -> 5.1.2 -> 7.1` (saves to nvs and cold-reboots) |
| `FN+T2` tap | cycle dyson anc `off -> nc -> trans -> off` |
| `FN+T3` tap | cycle dyson eq `enh -> bass -> neut` (locked with flash while sp1 peq is active) |
| `FN+T4` tap | cycle dyson fan `off -> rest -> light -> mod` (requires visor; settled press resets to `off`) |
| `FN+Next` tap | cycle input mode `auto -> usb -> bt` (if no phone is bonded, `bt` opens pairing) |
| `FN+Next` hold `2 s` | open phone bt pairing window (`120 s`, needs `sp1-mid.hcd`) |
| `FN+Prev` tap | toggle output `auto <-> bt` |
| `FN+Play` hold `2 s` | pair bt headset (`bt source`), searches up to `30 s`, or exit bt tx if already active |

### capacitive faders (`F1..F4`)

all faders have a `4%` dead zone at the bottom (`<= 0.04` snaps to minimum).

| fader | function | range |
| --- | --- | --- |
| `F1` | spatial / atmos room strength | `0.0x..2.0x` (midpoint `0.50` = `1.0x`) |
| `F2` | low-shelf tone `140 Hz`, `Q 0.70` | `0.0..+9.0 dB` (unipolar boost) |
| `F3` | peaking tone `1000 Hz`, `Q 0.70` | `0.0..+9.0 dB` (unipolar boost) |
| `F4` | high-shelf tone `9000 Hz`, `Q 0.707` | `0.0..+9.0 dB` (unipolar boost) |

## leds

### top row (left to right: `0..3`)

- **steady mode:** `0` spatial (`0%` off, `32%` crossfeed/apple, `100%` dolby/atmos), `1` loudness (`100%` on), `2` peq active (`100%` when not bypassed), `3` faders enabled (`100%` on).
- **slot overlay (`1.8 s`):** single lit led `0..3` for active slot (all dark when bypassed).
- **selector overlay (`1.8 s`):** 1-based dot for `FN+Next` (`1` auto, `2` usb, `3` bt), `FN+Prev` (`1` auto, `2` bt), atmos mode, dyson anc/eq, and `FN+T1` usb mode.
- **bar overlay (`1.8 s`):** left-to-right count for dyson fan (`0..3`).
- **flash (`360 ms`, `90 ms` half):** all 4 blink for ack, phone pairing started, locked dyson eq, or unavailable visor fan.
- **alert (`900 ms`, `150 ms` half):** all 4 blink on failure (e.g. missing controller image `sp1-mid.hcd`, failed bt input or failed phone/headset pair request).

### side column (top to bottom: `4..7`, bar fills bottom-to-top)

priority order:
1. `T4` power-off countdown (top-to-bottom drop, then bottom led pulses).
2. volume bar (`1.5 s`, `-62..0 dB`) or fader bar (`0.9 s`), most recent wins.
3. bt status: bidirectional sweep = headset scan/connect or phone pairing; single `1.2 s` pulse = bt audio up.
4. idle battery bar (`15%`, top led breathes while charging). dark during active playback.

## bluetooth pairing

- **name and class:** phones and computers see `SP1 (Bluetooth)`, class `0x24041C` (portable audio).
- **headset codec:** `bt codec` defaults to `js51` on the v2 controller image, applies on the next headset negotiation, and prints both the requested mode and active mode (`js51`, `xq`, `stock`, `pending`, or `none`).
- **phone:** with `sp1-mid.hcd` loaded and no phone bonded, every bt start opens the `120 s` pairing window on its own. once a phone is bonded only `FN+Next` hold `2 s` or `spcli bt sink pair` opens it. pairing alone does not route audio, pick the bt input (`FN+Next` tap or `spcli bt sink connect`) to hear the phone.
- **headset:** put it in its own bluetooth pairing mode first, a ble advert alone is ignored. the bonded headset is tried first, then a dyson zone, then the strongest other headset or speaker. tvs, displays, set-top boxes and microphones are never picked.
- **retries:** a headset that refuses is skipped for the rest of the `30 s` search and the next one is tried.
- **`bt status`:** `last_st=` is the status of the last failed headset connection since bt start (`-1` none, `0` no usable audio service, `1` and up failed, `255` no status sent).
- **`bt list`:** `cod=` is the bluetooth class, `sink=1` a headset or speaker, `zone=1` a dyson zone.
- after an update load the matching `sp1-mid.hcd` too, older images send the class byte-swapped and headphones are then skipped.

## fennel config (`sp.fnl`)

empty-nvs firmware defaults are completely flat (`0 dB`, zero bands). all user presets and preferences live in `sp.fnl`, evaluated offline by `spcli eval sp.fnl` and pushed by `spcli apply sp.fnl`.

### `sp1` dsl helpers

| helper | signature | notes / bounds |
| --- | --- | --- |
| `pk` | `(pk freq gain q)` | peaking band (`freq 20..16000 Hz`, `gain -10..+10 dB`, `q 102/256..8.0`) |
| `ls` | `(ls freq gain q)` | low shelf |
| `hs` | `(hs freq gain q)` | high shelf |
| `lp` | `(lp freq q)` | low-pass (`gain = 0`) |
| `hp` | `(hp freq q)` | high-pass (`gain = 0`) |
| `band` | `(band kind freq gain q)` | generic band constructor (`kind`: `pk`, `lsq`, `hsq`, `lp`, `hp`, `bypass`) |
| `shelf` | `(shelf kind freq gain q)` | shelf-only constructor (`lsq` or `hsq`) |
| `tilt` | `(tilt db)` | returns matched low/high shelf tilt pair |
| `peq` | `(peq preamp-db [bands...])` | profile (`preamp-db -24..+12`, up to `10` bands) |
| `compose` | `(compose base [extra-bands...])` | appends bands onto `base` (max `10` total) |
| `headroom` | `(headroom profile)` | returns worst-case biquad peak in dB |
| `auto-preamp` | `(auto-preamp profile ceiling-db)` | sets `preamp-db` so `peak + preamp <= ceiling-db` |
| `flat` | `flat` | empty profile (`0 dB`, `0` bands) |

### top-level schema

| key | values / range | default |
| --- | --- | --- |
| `:slot` | `0..3` | `0` |
| `:output` | `:auto`, `:hp`, `:spk`, `:bt` | `:auto` |
| `:gain` | `:low`, `:high` | `:low` |
| `:class-h` | `:auto`, `:fixed` | `:auto` |
| `:bypass` | `true`, `false` | `false` |
| `:spatial` | `:off`, `:crossfeed`, `:apple`, `:dolby` | `:off` |
| `:loudness` | `{:mode :off\|:apple\|:full :ref-spl 65..120 :adaptive bool}` | `{:mode :off :ref-spl 80 :adaptive false}` |
| `:atmos` | `{:mode :off\|:near\|:mid\|:far :target :dolby\|:apple :layout :5.1\|:5.1.2\|:7.1 :dist {:front :side :aux :fc}}` | `:off`, `:dolby`, `:5.1.2`, all `:mid` |
| `:bt` | `{:input :auto\|:usb\|:bt :hcd "path/to/sp1-mid.hcd"}` | unset (`:hcd` is preflighted during `apply`; store with `spcli bt load-hcd`) |
| `:routes` | `{:hp\|:spk\|:bt {:slot 0..3 :bypass bool :ref-spl 65..120}}` | unset (per-route defaults: `slot 0`, `bypass true`, `ref-spl 80`) |
| `:hil` | `{:soak-secs u64 :max-underruns u64 :max-overruns u64}` | `30`, `0`, `0` |
| `:slots` | `{:0 profile :1 profile :2 profile :3 profile}` | `{}` |

headroom note: the firmware moves the least-attenuated negative preamp across the 4 loaded slots (clamped to `0..24 dB`) into the shared input reserve so bypass stays loudness-matched with that floor. any extra per-slot preamp stays in the wet bank, and the reserve discounts it to avoid double attenuation.

## `spcli` subcommands

```sh
spcli eval <file.fnl> [--json] [--usb-mode 2.0|5.1|5.1.2|7.1]
spcli apply <file.fnl> [--port <dev>] [--dry-run [--usb-mode ...]]
spcli pull [--slot 0..3] [--json]
spcli bypass on|off
spcli probe
spcli status [--port <dev>]
spcli perf [--port <dev>]
spcli pincheck [--port <dev>]
spcli usb-mode [2.0|5.1|5.1.2|7.1] [--port <dev>]
spcli hil [--port <dev>] [--soak <secs>] [--config <file.fnl>]
spcli atmos status [--port <dev>]
spcli atmos target dolby|apple [--port <dev>]
spcli dyson scan
spcli dyson status [--port <dev>]
spcli bt status|caps [--port <dev>]
spcli bt source pair|connect|off [--port <dev>]
spcli bt sink pair|connect|off [--port <dev>]
spcli bt codec [auto|js51|xq] [--port <dev>]
spcli bt load-hcd <file.hcd> [--preflight-only] [--port <dev>]
spcli bt load-hcd --erase [--port <dev>]
spcli loudness adaptive on|off [--port <dev>]
spcli loudness ref <65..120> [--port <dev>]
```

## raw cdc commands

connect to the usb cdc acm serial port (newline-terminated):

```text
status
perf [reset]
stacks
selftest
pincheck
peq
vol <dB>
bypass on|off
slot <0..3>
out auto|hp|spk|bt
route hp|spk|bt <0..3> on|off <65..120>
usb mode [2.0|5.1|5.1.2|7.1]
spatial off|crossfeed|apple|dolby|status
loudness off|apple|full|adaptive on|off|ref <spl>|status
atmos off|near|mid|far|target dolby|apple|dist front|side|aux|fc off|near|mid|far|layout 51|71|512|selftest|status
bt status|on|probe|caps|scan|list|pair|connect|disconnect|stream start|stop|off
bt source pair|connect|off
bt sink pair|connect|off
bt codec [auto|js51|xq]
bt input auto|usb|bt
bt load-hcd <begin|chunk|commit|erase ...>
bt avrcp caps|play|pause|next|prev|vol <0..100>
dyson status|anc nc|trans|off|eq enh|bass|neut|fan off|rest|light|mod|visor 0|1
dfu
```

## quick flash and `BT <- SP1 -> BT` workflow

1. verify staged firmware checksums: `(cd dist && shasum -a 256 -c SHA256SUMS.txt)` (or build `fw/`).
2. hold `T1+T4` for `3 s` (or run `dfu` over cdc) to enter the stock bootloader.
3. flash `zephyr.bin` via `https://solderless.engineering/`.
4. confirm usb enumerates as `SP1` (`0x3302:0x43CC`).
5. stop audio and load the controller image (once per device; survives reboots):
   ```sh
   spcli bt load-hcd /path/to/sp1-mid.hcd --preflight-only
   spcli bt load-hcd /path/to/sp1-mid.hcd
   ```
6. apply your presets and preferences:
   ```sh
   spcli eval sp.fnl
   spcli apply sp.fnl
   ```
7. put the headset in pairing mode and pair it first (`FN+Play` hold `2 s`, or `spcli bt source pair`), then pair the phone with `SP1 (Bluetooth)` (`FN+Next` hold `2 s`, or `spcli bt sink pair`).
8. check live link health with `spcli bt status` (`codec=`, `rate=`, `buffer=`, `ppm=`, `losses=`, `rest=`, `spatial_held=`, `last_st=`, `hcd=runs`).
