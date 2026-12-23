# spfw

Zephyr CFW w/ DSP effects for TE Stem Player

Currently offers:
- Acts as a USB HQ dac/amp dongle w/ BT out
- Loudness compensation
- Reference* Stereo upmixing & on-device multichannel atmos rendering
- PEQ w/ profiles & support for directly pulling from https://graph.hangout.audio 

## layout

```text
dsp/      pure c11 dsp + dsp/data/ luts + dsp/m4f/ asm
proto/    walkplay schemeno16, wiced hci, avrcp, zone enums
fw/       zephyr app, board, usb patches, drivers, etc.
cli/      rust + luajit/fennel host (sp)cli
verify/   arbitrary not very good verification 
reports/  m4f disassembly and datasheet audit notes
plots/    plots 
dist/     zephyr distribution(s)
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

## install

`dist/` holds the last staged release package and can lag behind the source, check it against `dist/SHA256SUMS.txt`;
for the current source flash your own `build/zephyr/zephyr.bin`

enter the stock bootloader (`t1+t4`) and flash the chosen `zephyr.bin` via `https://solderless.engineering/`

## disclaimer

flash at your own risk; provided at no warranty
