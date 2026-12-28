# spfw

Zephyr CFW w/ DSP effects for TE Stem Player

Currently offers:
- Acts as a USB HQ dac/amp dongle w/ BT out
- Loudness compensation
- Reference* Stereo upmixing & on-device multichannel atmos rendering, `F1` moves the room `close -> mid -> far`
- BT middleman: phone -> SP1 dsp -> headset (sbc + aac in, sbc out: xq alone, js35 with a phone), needs a controller image, see below
- The same chain on everything a Mac plays, as a menu bar app, see below
- PEQ w/ profiles & support for directly pulling from https://graph.hangout.audio 

## layout

```text
dsp/      pure c11 dsp + dsp/data/ luts + dsp/m4f/ asm
proto/    walkplay schemeno16, wiced hci, avrcp, zone enums
fw/       zephyr app, board, usb patches, drivers, etc.
cybt/     cyw20706 controller app for bt middleman
mac/      menu bar app for macos, runs dsp/ on the system audio
cli/      rust + luajit/fennel host (sp)cli
verify/   arbitrary not very good verification 
reports/  m4f disassembly and datasheet audit notes
plots/    plots 
dist/     zephyr distribution(s)
third_party/  libsbc and helix aac
sp.fnl    build config
```

## dev & verify

use `nix develop` or install rust, clang, and python3 (`numpy`, `scipy`, `hypothesis`)

```sh
# audit, host c asan/ubsan tests, py_compile
bash verify/run.sh

# same, plus unicorn boot and arm kernel checks on the firmware you just built
bash verify/run.sh build/zephyr/zephyr.elf

# host cli
cargo test --manifest-path cli/Cargo.toml
cargo clippy --manifest-path cli/Cargo.toml --all-targets -- -D warnings
cargo run --manifest-path cli/Cargo.toml -- probe

# zephyr firmware, apply the patches to a clean zephyr v4.5.1 first
for p in fw/patches/*.patch; do git -C "$ZEPHYR_BASE" apply "$PWD/$p"; done
west build -p always -b sp1/nrf52840 fw  # writes build/zephyr/zephyr.bin
```

kconfig: `CONFIG_SP1_BT_SINK=n` drops phone input, `CONFIG_SP1_BT_AAC=n` keeps it sbc only

## macos

`mac/` runs the chain from `dsp/` on whatever the Mac plays: EQ, spatial, tone, loudness and leveling. No driver, it needs macOS 15 and a Swift 6.2 toolchain

```sh
bash mac/bundle.sh   # writes build/SP1.app, with spcli inside if cargo is there
open build/SP1.app
swift test
```

`dsp/chain.c` is the one place that orders the stages, `fw/src/audio.c` and `mac/host/host.c` only bring samples and a volume to it. A change to the sound goes there and reaches both.
With only the command line tools installed `swift test` also needs `-Xswiftc -plugin-path -Xswiftc /Library/Developer/CommandLineTools/usr/lib/swift/host/plugins/testing`

see [guide.md](guide.md#macos) for how to use it

## bt middleman

two ways to use the SP1 here, first is as a USB dac, second is as a BT middleman. 
this allows us to fully wirelessly drive stereo processing but needs a bit of work as to build on the stock systems

```sh
BUILD_DIR=/tmp/hcd BTSDK_ROOT=... CROSS_COMPILE=arm-none-eabi- sh cybt/build-direct.sh
SP1_HCD=/tmp/hcd/sp1-mid.hcd bash verify/run.sh
spcli bt load-hcd /tmp/hcd/sp1-mid.hcd
```

| buttons | |
|---|---|
| `fn+next` tap | input: auto, usb, bt |
| `fn+prev` tap | output: auto, bt |
| `fn+next` 2 s | pair phone, open for 45s |
| `fn+play` 2 s | pair headset, or bt off |
| `fn` tap | light saver: leds off, everything else keeps running |

- `SP1 (Bluetooth)`.
- decoding shares cpu w/ dsp, spatial always stays on

## install

`dist/` holds the last staged release package and can lag behind the source, check it against `dist/SHA256SUMS.txt`;
for the current source flash your own `build/zephyr/zephyr.bin`

enter the stock bootloader (`t1+t4`) and flash the chosen `zephyr.bin` via `https://solderless.engineering/`

see [guide.md](guide.md) for a more complete reference

## disclaimer

flash at your own risk; provided at no warranty
