# spfw

custom zephyr firmware, allocation-free c11 dsp, and rust/fennel host cli for the teenage engineering sp-1 (`nrf52840` + `cs42l42` + `tas2505` + `cybt-353027-02`)

## layout

```text
data/     kaiser asrc, dyson zone peq, apple hrtfhq, iso 226 luts
dsp/      pure c11 dsp + dsp/inline/ hot kernels
proto/    walkplay schemeno16, cybt wiced hci, avrcp, dyson attr
fw/       zephyr v4.3.1 app, board, usb patches, drivers, src/
cli/      rust + luajit/fennel host cli (spcli)
verify/   style audit, asan/ubsan c tests, scipy/hypothesis oracles
reports/  m4f disassembly and datasheet audit notes
plots/    oxocarbon png outputs
dist/     zephyr.bin, zephyr.elf, zephyr.hex
sp.fnl    example programmable fennel config
```

## dev & verify

use `nix develop` or install rust, gcc, and python3 (`numpy`, `scipy`, `hypothesis`)

```sh
# audit, host c asan/ubsan tests, py_compile (and unicorn boot if installed)
bash verify/run.sh

# host cli
cargo test --manifest-path cli/Cargo.toml
cargo clippy --manifest-path cli/Cargo.toml --all-targets -- -D warnings
cargo run --manifest-path cli/Cargo.toml -- probe

# zephyr firmware (apply fw/patches/*.patch to zephyr v4.3.1 first)
west build -p always -b sp1/nrf52840 fw
```

## install

enter the stock bootloader (`t1+t4`) and flash `dist/zephyr.bin` via `https://solderless.engineering/` — `< 0x20000` stays untouched

## disclaimer

flash at your own risk; while the stock bootloader remains untouched and recovery is `t1+t4`, no warranty is given
