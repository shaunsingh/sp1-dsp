# sp1-dsp (Pre-sp1fw C v4 Snapshot)

Archive snapshot of the pre-replacement local C firmware and DSP codebase from `shauryas-air` prior to consolidating into `sp1fw`.

## Layout

- **Repository root** (`firmware/`, `dsp/`, `proto/`, `patches/`, `tests/`, `tools/`, `dist/`, `west.yml`): Full copy of `sp1-zephyr-dac` (v4 unified C firmware + DSP + protocol + built `dist/zephyr.bin` and `dist/zephyr.elf`).
- **`legacy-suites/`**: Standalone DSP/protocol verification suites, research notes, reports, and unit tests preserved from the sibling directories:
  - `legacy-suites/sp1-dsp-factory/`
  - `legacy-suites/sp1-spatial-upmix/`
  - `legacy-suites/sp1-atmos-binaural/`
  - `legacy-suites/sp1-loudness-iso226/`
  - `legacy-suites/sp1-dyson-bt-ctrl/`
