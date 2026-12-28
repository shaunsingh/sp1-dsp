# sp1 user reference

complete reference for the sp1 zephyr firmware, usb identity (`SP1`, manufacturer `SP1 Community`, `0x3302:0x43CC`), fennel configuration (`sp.fnl`), and `spcli`.

## physical controls

### face buttons and holds

| input | action |
| --- | --- |
| `T1` tap | stereo (2.0, or whenever a phone is heard): cycle spatial `off -> apple -> dolby -> off`, every tap is one step. `crossfeed` is only set in `sp.fnl` or cdc |
| `T1` tap | surround: cycle the four slots `1 -> 2 -> 3 -> 4 -> 1`, see [surround](#surround). it also takes back an `atmos off`, `near` or `far` set over cdc |
| `T2` tap | toggle loudness off/on, restoring the last active mode (`apple` by default, or `full`) |
| `T3` tap | within `1.8 s`: cycle `slot 0 -> 1 -> 2 -> 3 -> bypass -> slot 0`. settled press: toggle `slot 0` and `slot 1` (or jump to `slot 0` from `slot 2`, `slot 3`, or bypass) |
| `T4` tap | toggle tone faders (`F2..F4`) on/off; re-enabling requires `>= 4%` movement before a parked fader takes over. `F1` always stays active |
| `T4` hold `3 s` | power off (system off); side leds count down top-to-bottom after `750 ms` |
| `T1+T4` hold `3 s` | enter stock uf2/dfu bootloader |
| `Play` tap | play/pause |
| `Play` hold `350 ms` | rewind scrub (usb consumer control) |
| `Next` / `Prev` tap | next / previous track |
| `Vol+` / `Vol-` | send usb media volume keys when connected; fall back after `120 ms` to local `62/16 = 3.875 dB` steps (`-62..0 dB`, step 0 mutes; repeat after `400 ms`, every `125 ms`) |
| `FN` tap (under `550 ms`, no other key) | light saver on/off: the side leds glow dim for `120 ms`, then every led goes dark. audio, volume, buttons and bluetooth stay as they are, the faders do nothing until it is off again and then have to travel `>= 4%`. off after every start |
| `FN` hold `550 ms` | fast-forward scrub (usb consumer control) |

### `FN+` chords

| chord | action |
| --- | --- |
| `FN+T1` tap | toggle stereo and surround. surround comes back in the slot it was left in (slot `2` on a new device), saved to nvs |
| `FN+T2` tap | cycle dyson anc `off -> nc -> trans -> off` |
| `FN+T3` tap | cycle dyson eq `enh -> bass -> neut` (with `dyson eq-lock on` it stays on `enh` and flashes while sp1 peq is active) |
| `FN+T4` tap | cycle dyson fan `off -> rest -> light -> mod` (requires visor; settled press resets to `off`) |
| `FN+Next` tap | cycle input mode `auto -> usb -> bt` (if no phone is bonded, `bt` opens pairing) |
| `FN+Next` hold `2 s` | open phone bt pairing window (`45 s`, needs `sp1-mid.hcd`) |
| `FN+Prev` tap | toggle output `auto <-> bt` |
| `FN+Play` hold `2 s` | pair bt headset (`bt source`), searches up to `30 s`, or exit bt tx if already active |

### capacitive faders (`F1..F4`)

all faders have a `4%` dead zone at the bottom (`<= 0.04` snaps to minimum). after a boot each one takes over once moved `>= 4%`.

| fader | function | range |
| --- | --- | --- |
| `F1` | stereo: virtual monitor strength. surround slots `1..3`: distance of all channels `close -> mid -> far`. slot `4` keeps its own distances and ignores it. it moves whichever is heard, each keeps its own | stereo: `0.0x..2.0x` (midpoint `1.0x`). surround: `0%` close, `50%` mid, `100%` far |
| `F2` | low-shelf tone `140 Hz`, `Q 0.70` | `0.0..+9.0 dB` (unipolar boost) |
| `F3` | peaking tone `1000 Hz`, `Q 0.70` | `0.0..+9.0 dB` (unipolar boost) |
| `F4` | high-shelf tone `9000 Hz`, `Q 0.707` | `0.0..+9.0 dB` (unipolar boost) |

## surround

| slot | usb layout | distance |
| --- | --- | --- |
| `1` | 5.1 | all channels alike, `F1` |
| `2` | 5.1.2 | all channels alike, `F1` |
| `3` | 7.1 | all channels alike, `F1` |
| `4` | 5.1.2 | one for each pair from `:surround :custom`, by default front and center near, sides and tops mid |

- **without a restart:** another usb layout is a new descriptor, so the SP1 leaves the usb bus for about a quarter of a second and comes back with it. the change starts `0.4 s` after the last press, so quick taps only reconnect once. the bluetooth links stay up. a phone that plays is silent for about `0.1 s`, over a bt headset for about `0.4 s`, because the headset first plays out what it already has.
- **between `2` and `4`** only the sound changes, usb stays connected.
- **the computer** sees the audio device, the hid interface and the serial port go and come back. an open serial port has to be opened again, and a player may have to be started again.
- **target:** surround uses the `apple` room when the spatial choice of stereo is `apple`, else the `dolby` one. the choice is shared, so it is set in stereo, with `:spatial` or with `spcli atmos target`.
- **what a distance changes:** the level of a pair in the room reverb, `off` leaves it dry. the lfe always stays dry. the length and tone of the room are common to all pairs and stay at mid in slot `4`.

## leds

### top row (left to right: `0..3`)

- **steady mode:** `0` spatial or surround target, whichever is heard (`0%` off, `32%` crossfeed/apple, `100%` dolby), `1` loudness (`100%` on), `2` peq active (`100%` when not bypassed), `3` tone faders `F2..F4` enabled (`100%` on).
- **slot overlay (`1.8 s`):** single lit led `0..3` for active slot (all dark when bypassed).
- **selector overlay (`1.8 s`):** 1-based dot for `FN+Next` (`1` auto, `2` usb, `3` bt), `FN+Prev` (`1` auto, `2` bt), dyson anc/eq, `FN+T1` (`1` stereo, `2` surround) and `T1` in surround (slot `1..4`).
- **bar overlay (`1.8 s`):** left-to-right count for dyson fan (`0..3`).
- **flash (`360 ms`, `90 ms` half):** all 4 blink for ack, phone pairing started, locked dyson eq, or unavailable visor fan.
- **alert (`900 ms`, `150 ms` half):** all 4 blink on failure (e.g. missing controller image `sp1-mid.hcd`, failed bt input or failed phone/headset pair request).

### side column (top to bottom: `4..7`, bar fills bottom-to-top)

priority order:
1. `T4` power-off countdown (top-to-bottom drop, then bottom led pulses).
2. volume bar (`1.5 s`, `-62..0 dB`) or fader bar (`0.9 s`), most recent wins.
3. bt status: `P1` steady at `32%` = a pairing was asked for and waits for the controller to start; bidirectional sweep = headset scan/connect or phone pairing really runs; single `1.2 s` pulse = bt audio up.
4. idle battery bar (`15%`, top led breathes while charging) when neither the computer nor a phone streams.
5. visualizer while something plays: four bands from bass to treble, the strongest one on `P4` at the bottom and the weakest on `P1`. a beat shows at once and fades over `0.35 s`, at most `36%` duty. it follows the music before volume and eq, so it looks the same at any volume. it is dark after `1 s` below about `-60 dbfs`. anything above it in this list, and any overlay of the top row, takes over at once, and the visualizer fades back in over `0.4 s`. `spcli visualizer off` or `:visualizer false` turns it off.

## bluetooth pairing

- **name and class:** phones and computers see `SP1 (Bluetooth)`, class `0x240418` (headphones), which is what seats and cars look for. older ones that ask for a pin get `0000`, only while the pairing window is open or from the headset itself.
- **headset codec:** `bt codec auto` (default, v2 controller image) plays sbc-xq (`xq`, dual channel bitpool `35`, `456 kbps`) while no phone is streaming and the headset takes it, else joint stereo: bitpool `35` (`js35`, `249 kbps`) next to a phone stream, so that four frames take `349` of the `367` bytes in a 3-slot 2-dh3 packet and both links fit the radio, or `51` (`js51`, `345 kbps`) without one. when a phone starts or packets back up for `3 s`, the open stream is suspended, reconfigured to `js35` and started again: the connection stays up, there is a short gap, and it stays there until the next connect. a headset that takes no other codec on an open stream goes on with the one it has. a headset that refused xq is remembered until the controller restarts and gets joint stereo. `bt codec js51` and `bt codec xq` are strict: with `xq` a headset that cannot take it stays without audio until the mode changes. a change applies on the next headset negotiation, and `bt codec` alone prints both the requested mode and active mode (`xq`, `js` and its bitpool as in `js35`, `stock`, `pending`, or `none`).
- **idle phone:** a phone that sends no audio for `1.5 s` counts as paused even when it keeps the stream open, so its radio time goes to the headset. the next packet brings it back.
- **phone:** with `sp1-mid.hcd` loaded and no phone bonded, every bt start opens the `45 s` pairing window on its own. once a phone is bonded only `FN+Next` hold `2 s` or `spcli bt sink pair` opens it, which also lets go of the phone that is connected and works while a phone plays to the headset. the `auto` input plays the phone as soon as it streams and goes back to the computer when that plays, `bt input usb` or `spcli bt sink off` turns the phone away.
- **from off:** both pairing chords (`FN+Play` and `FN+Next`, hold `2 s`) also work while bluetooth is off or still starting. they turn it on and the pairing starts once the controller runs, until then `P1` on the side is lit dim. a controller that does not start within `5 s` of its load ends the wait.
- **headset:** put it in its own bluetooth pairing mode first, a ble advert alone is ignored. the bonded headset is tried first, then a dyson zone, then the strongest other headset or speaker. tvs, displays, set-top boxes and microphones are never picked.
- **retries:** a headset that refuses is skipped for the rest of the `30 s` search and the next one is tried.
- **`bt status`:** `last_st=` is the status of the last failed headset connection since bt start (`-1` none, `0` no usable audio service, `1` and up failed, `255` no status sent).
- **`bt list`:** `cod=` is the bluetooth class, `sink=1` a headset or speaker, `zone=1` a dyson zone.
- after an update load the matching `sp1-mid.hcd` too, older images send the class byte-swapped and headphones are then skipped.

### dyson zone control link

the anc, eq and fan controls reach a dyson zone over bluetooth le once its secrets are stored. it needs the v2 controller image from this tree and is not tried on a headset yet.

1. `spcli dyson login` signs in to your mydyson account, fetches both secrets, stores them on the sp1 and opens the link. it asks for the email, the `6` digit code dyson mails you and the password. the password and the session are not kept, and the key is not shown.
   - `--email <email>` skips the email prompt, `--country <cc>` is the two letter country of the account (default `US`).
   - `--serial <serial>` picks the headset when the account has more than one dyson zone.
   - `--from-file <path>` reads a json file with `accountId` (or `account`) and `ltk` instead of signing in.
   - `--print-only` prints the two `set-` commands and leaves the sp1 alone. the output holds the secret key. `--no-connect` stores the secrets without opening the link.
2. to enter them by hand, `spcli dyson set-ltk <32 hex>` stores the `16` byte pairing key of your headset, `spcli dyson set-account <32 hex>` the `16` byte account id it is registered to, as they go on the air. neither is ever printed, `dyson status` only says `ltk=1 account=1`. a secret typed on a command line stays in the shell history.
3. take the headset out of its phone app, then `spcli dyson connect`, or press any of the chords. without a key nothing goes on the air.
4. `dyson status` shows `ble=` `off`, `scanning`, `link` (connecting), `find` (reading its services), `auth` or `ready`, and `last=` how the last try ended: `ok`, `not-found` (`15 s` without an advert, or an older controller image), `link-lost`, `no-service`, or `key-refused` (wrong key or account). `disc=` is the bluetooth reason of a lost link: `0x08` out of range, `0x13` closed by the headset, `0x3e` never answered, `0xff` never started, `0x00` when the sp1 ended it.

there is no retry on its own. while the link is up, what the headset reports shows in `anc=`, `eq=` and `fan=`, and the eq can be switched freely next to an active sp1 peq. `spcli dyson eq-lock on` keeps it on `enh` whenever the sp1 peq is active, so only one equalizer shapes the sound. the lock is off by default and survives a restart. `dyson status` shows the setting as `eq_lock=` and whether it holds right now as `eq_locked=`. `clear-ltk` and `clear-account` remove the secrets, the old bytes stay in the flash until the store reuses that page.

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

### tune the treble to your own ears

the presets in `sp.fnl` use at most `6` of the `10` bands, so at least `4` stay free. above `5.5 kHz` they only hold one broad shelf, because the narrow peaks there depend on your ears and on how the headset sits. two minutes with a tone generator find yours:

1. put the headset on as usual, start your slot with loudness and spatial off, and set a quiet level.
2. play a sine and sweep it slowly from `4 kHz` to `12 kHz`. note where it suddenly gets louder or sharper.
3. move around each spot in `100 Hz` steps to find the center. seat the headset again and repeat, keep only peaks that stay in place.
4. add one `pk` for each, `1` to `3` in total, with `-1` to `-3 dB` and `q 2..4`. only cut, do not fill dips. the commented `tuned` block in `sp.fnl` shows how with `compose`.
5. run `spcli eval sp.fnl` and `spcli apply sp.fnl`, sweep again and halve any cut that now sounds like a hole.

keep the preamp at `-4`. the two example cuts make the slot up to `0.3 LU` quieter, so compared with bypass it can end up about `0.5 LU` softer.

### top-level schema

| key | values / range | default |
| --- | --- | --- |
| `:slot` | `0..3` | `0` |
| `:output` | `:auto`, `:hp`, `:spk`, `:bt` | unset (`apply` leaves the output as it is, so a playing headset stays on) |
| `:gain` | `:low`, `:high` | `:low` |
| `:class-h` | `:auto`, `:fixed` | `:auto` |
| `:bypass` | `true`, `false` | `false` |
| `:spatial` | `:off`, `:crossfeed`, `:apple`, `:dolby` | `:off` |
| `:loudness` | `{:mode :off\|:apple\|:full :ref-spl 65..120 :adaptive bool}` | `{:mode :off :ref-spl 80 :adaptive false}` |
| `:atmos` | `{:mode :off\|:near\|:mid\|:far}` | `:mid` (`:off` is a plain downmix, `:near` and `:far` fix the distance until `F1` or `T1`) |
| `:surround` | `{:slot 1..4 :custom {:front :fc :side :aux}}`, each `:off\|:near\|:mid\|:far` | unset (`apply` leaves the slot and its distances as they are). `:aux` is the top pair in 5.1.2 |
| `:visualizer` | `true`, `false` | unset (left as it is, on for a new device) |
| `:bt` | `{:input :auto\|:usb\|:bt :hcd "path/to/sp1-mid.hcd"}` | unset (`:hcd` is preflighted during `apply`; store with `spcli bt load-hcd`) |
| `:dyson` | `{:eq-lock bool}` | unset (`apply` leaves the lock as it is, the firmware starts with it off) |
| `:routes` | `{:hp\|:spk\|:bt {:slot 0..3 :bypass bool :ref-spl 65..120}}` | unset (per-route defaults: `slot 0`, `bypass true`, `ref-spl 80`) |
| `:hil` | `{:soak-secs u64 :max-underruns u64 :max-overruns u64}` | `30`, `0`, `0` |
| `:slots` | `{:0 profile :1 profile :2 profile :3 profile}` | `{}` |

loudness note: `:ref-spl` is the level in db spl at which full volume plays on that output, the loudness curve follows from it. bt headsets with their own dac reach about `98` at full scale, so `sp.fnl` sets that for `:bt` and the curve stays nearly flat (`<= 0.4 dB`) from `70 %` up. an empty store starts at `80` until `spcli apply sp.fnl` or `route bt` changes it. the level given up for headroom is only what the curve really boosts, so the toggle causes no sudden drop near full volume.

spatial note: `:dolby` in 2.0 is a pair of near monitors at `30` degrees with six quiet early reflections (about `-25 dB`) and no tail, the bass below `120 Hz` stays in the middle. `:apple` is the wider virtual room.

the usb layout decides the channels and `:spatial` the target, so `:atmos` has neither `:layout` nor `:target` any more, and `:dist` moved to `:surround :custom`. a config that still has one of the three is refused. `:slot` picks the layout only while the device is in surround, in stereo it is the slot `FN+T1` goes to. `apply` sends it last because the serial port may leave after it.

bed note: both targets are kept close to the downmix, level matched within about `1.5 dB` per band up to `6 kHz` and `2 dB` above it. the reverb gets nothing below `200 hz` and lasts `0.07 / 0.12 / 0.20 s` for `:dolby` and `0.04 / 0.08 / 0.14 s` for `:apple` at close, mid and far. the lfe plays at `0 dB`.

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
spcli atmos slot 1..4 [--port <dev>]
spcli atmos target dolby|apple [--port <dev>]
spcli visualizer on|off|status [--port <dev>]
spcli dyson scan
spcli dyson login [--email <email>] [--country <cc>] [--serial <serial>] [--from-file <path>] [--print-only] [--no-connect] [--port <dev>]
spcli dyson status|connect|disconnect [--port <dev>]
spcli dyson eq-lock on|off [--port <dev>]
spcli dyson set-ltk <32 hex> [--port <dev>]
spcli dyson set-account <32 hex> [--port <dev>]
spcli dyson clear-ltk|clear-account [--port <dev>]
spcli bt status|caps [--port <dev>]
spcli bt source pair|connect|off [--port <dev>]
spcli bt sink pair|connect|off [--port <dev>]
spcli bt codec [auto|xq|js51] [--port <dev>]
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
atmos off|near|mid|far|target dolby|apple|slot <1..4>|dist front|side|aux|fc off|near|mid|far|layout 51|71|512|selftest|status
visualizer on|off|status
saver [on|off]
bt status|on|diag|probe|caps|scan|list|pair|connect|disconnect|stream start|stop|off
bt source pair|connect|off
bt sink pair|connect|off
bt codec [auto|xq|js51]
bt input auto|usb|bt
bt load-hcd <begin|chunk|commit|erase ...>
bt avrcp caps|play|pause|next|prev|vol <0..100>
dyson status|connect|disconnect|ltk <32 hex>|clear|status|account <32 hex>|clear|status|anc nc|trans|off|eq enh|bass|neut|eq-lock on|off|fan off|rest|light|mod|visor 0|1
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
8. check live link health with `spcli bt status` (`codec=`, `rate=`, `buffer=`, `ppm=`, `losses=`, `rest=`, `abs_vol=`, `pct=`, `boot_dl=`, `last_st=`, `hcd=runs`). `pct=` is the level of the headset, `255` until one is known. the cdc command `bt diag` adds `con=`, the frames made up for lost or damaged phone packets, and `role=` for the headset and then the phone: `c` central, `p` peripheral, `-` no link, each with the result of the last role switch (`00` is fine), and the volume of the headset: `vtx=` levels sent, `vrx=` answers, `vst=` the last one (`0` taken, `7` refused or replaced, `254` no answer, `-1` none yet) and `ct=1` while its control channel is up. the line ends with the waits of the phone stream: `sgap=` the longest one between two packets on the air in ms, as the controller sees it, `stall=` the same at our end of the uart, `loop=` the longest one between two turns of the decoder thread while playing, all three from zero with every stream start (`sgap=` with every stop too), and since power on `late=` packets that came too late and were bridged, a pause counts as one, and `trim=` frames dropped because a stream began with more than `300 ms`.
9. `FN+T1` and `T1` leave bluetooth alone. a restart always starts on the automatic output and caps the level like a lost headset does (`-20 dB`). the volume follows both ways: the dial of the headset moves the computer or the phone, a headset that commands an exact level sets the SP1 and the phone to it and leaves the slider of the computer alone, and the level of the SP1 moves the slider of the phone. this needs the controller image from this tree.

## macos

`SP1.app` sits in the menu bar and starts switched off. The first time it is switched on macOS asks to let it record system audio, that is how it gets the sound of other apps. Quit it, or switch it off, and macOS plays them directly again.

| control | what it does |
| --- | --- |
| equalizer | slot `1..4`, or off. each output remembers its own |
| bands | the ten bands of that slot: a gain slider each, double click to reset it. click a frequency to change its kind, frequency and q. save keeps the slot as a named preset for any slot. the preset name opens the list: click one to load it, right click to rename or delete it. import reads parametric EQ text files from AutoEq, squig.link or Equalizer APO |
| spatial | same modes as the SP1, headphones only. strength at `100%` is the tuned amount |
| tone | low, mid and high, `0..9 dB`. double click a name to reset it |
| loudness | follows the volume of the Mac. it makes room for its boost first, so it plays quieter |
| even out levels | same as `:adaptive` |
| options, open config | reads an `sp.fnl` through `spcli`, or the output of `spcli eval sp.fnl --json` |

- the `:hp`, `:spk` and `:bt` routes follow the output: Bluetooth is `:bt`, built-in speakers, HDMI, DisplayPort and AirPlay are `:spk`, the rest is `:hp`
- `:gain`, `:class-h`, `:usb-mode` and `:atmos` belong to the device and are ignored
- input is stereo, apps mix surround and Atmos down before SP1 gets it
- a Multi-Output Device cannot be used, pick one of the outputs in it
- outputs that do not run at 48 kHz are converted, which adds about 17 ms
