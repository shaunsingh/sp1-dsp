# SP-1 ARM Cortex-M4F Disassembly & Cycle Hotspot Profile

Target: `sp1/nrf52840` (64 MHz Cortex-M4F, `fpv4-sp-d16`, `-mfloat-abi=hard`, `FPSCR.FZ=1`)
Artifact: `spfw/dist/zephyr.elf` (Zephyr v4.3.1, SDK 0.17.4 `arm-zephyr-eabi-gcc 12.2.0`)
Budget: **85,333 cycles / 64-frame stereo block** @ 48 kHz (1.333 ms)
Build Flags: DSP units compiled `-O3 -fno-math-errno -fno-trapping-math -ffp-contract=fast`

## 1. Binary & Verification Summary

- `FLASH`: `163,116 B / 756 KB (21.07%)` (`0x00020000`–`0x00047D2C`; NVS `0xDD000–0xDEFFF`; bootloader `0xFF000` untouched)
- `RAM`: `60,784 B / 256 KB (23.19%)` (zero heap; static `g_dsp=1264B`, `g_atmos=12032B`, `g_spatial=11876B`, `g_loudness=144B`)
- `Unicorn M4F boot`: `SP=0x2000C660`, `Reset=0x0002D07D`, `faults=[]`, all 8 WDT channels `[0..7]` fed (`8,328` writes)
- `Style audit`: `0` underscores in source/script filenames, `0` `__cplusplus`, `0` `TASK-XX`, `0` per-file SPDX headers
- `Host GCC ASan/UBSan (-std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion)`:
  - `peq/asrc/codec/emmc`: 7/7 PASS
  - `atmos`: 5/5 PASS (`int16` vs `float` `max_diff=0.00e+00`)
  - `loudness`: 5/5 PASS (`inplace` vs `outofplace` `max_diff=0.000e+00`)
  - `spatial`: 6/6 PASS (impulse decay `2.92e-19`)
  - `cybt` HCI fuzz + `avrcp` + `dyson`: PASS
- `Hardware introspectability`: `CoreDebug->DEMCR.TRCENA` + `DWT->CTRL.CYCCNTENA` enabled at boot (`fw/src/safety.c`); zero-overhead boundary `DWT->CYCCNT` tracking (last / EMA / peak) for `asrc`, `atmos`, `spatial`, `loudness`, `peq`, `total` in `fw/src/audio.c`, exposed via CDC `perf` / `perf reset` and `status`.

## 2. Real `arm-zephyr-eabi-objdump -d` Hotspot Table

| Symbol | Addr | Insns | FMA | `vmul` | `vadd/sub` | `vpush/pop` | `vldr/str[sp]` | `ldr/str[sp]` | `vldm/stm` | Branches | `bl` | `vcvt` | `vcmp/abs` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `sp1_asrc_process_stereo` | `0x000272f4` | 318 | **0** | **84** | **84** | 4 | 0 | 9 | 28 | 13 | 0 | 1 | 4 |
| `sp1_dsp_process_stereo_block` | `0x0002a438` | 811 | 39 | 42 | 28 | 2 | 0 | 4 | 4 | **102** | 0 | 11 | **81** |
| `sp1_spatial_process_stereo_block` | `0x0002be1c` | 513 | 33 | 4 | 25 | 4 | 0 | 13 | 0 | 72 | 2 | 2 | 23 |
| `sp1_stage_fdn_chunk` | `0x0002af70` | 319 | 24 | 4 | 32 | 2 | 0 | 22 | 8 | 23 | 0 | 0 | 8 |
| `sp1_atmos_process_i16_to_stereo` | `0x00028618` | **919** | 63 | 64 | 26 | 3 | **32** | **122** | 25 | 69 | **4** | **32** | 4 |
| `sp1_hrtf_pair_fast` | `0x00027ac4` | 219 | 20 | 14 | 17 | 0 | 0 | **41** | 16 | 11 | 0 | 0 | 0 |
| `sp1_atmos_fdn_chunk` | `0x00027784` | 238 | 20 | 12 | 32 | 2 | 0 | 20 | 12 | 7 | 0 | 0 | 0 |
| `sp1_loudness_process_f32` | `0x0002997c` | 660 | 35 | 10 | 50 | 3 | **36** | 0 | 0 | 58 | 0 | 1 | 23 |

## 3. Verbatim Disassembly Smoking Guns

### A. `sp1_asrc_process_stereo` (`0x0002740c`) — 0 FMAs, 84 `vmul` + 84 `vadd`
In `dsp/inline/asrc.h`, `SP1_ASRC_GROUP4` emits separate `vmul.f32` + `vadd.f32` pairs for every tap (6 ALU ops/tap instead of 3):
```asm
   2740c: ecbe 2a04  vldmia    lr!, {s4-s7}
   27410: ecba 4a04  vldmia    sl!, {s8-s11}
   27414: ecb4 6a04  vldmia    r4!, {s12-s15}
   27418: ecbb 8a04  vldmia    fp!, {s16-s19}
   2741c: ee24 4a00  vmul.f32  s8, s8, s0
   27420: ee32 2a04  vadd.f32  s4, s4, s8
   27424: ee26 6a02  vmul.f32  s12, s12, s4
   27428: ee70 0a86  vadd.f32  s1, s1, s12
   2742c: ee28 8a02  vmul.f32  s16, s16, s4
   27430: ee3a aa08  vadd.f32  s20, s20, s16
```
Note: on Cortex-M4F (`fpv4-sp-d16`), `vmul.f32` (1 cyc) + `vadd.f32` (1 cyc) = 2 cyc; `vfma.f32` = **3 cyc** on Cortex-M4F! Wait — **benchmark on DWT->CYCCNT before blindly switching!** `vfma.f32` reduces code size & I-cache fetch pressure (168 -> 84 instructions = 336 B saved), and **interleaving independent `s4..s7` accumulators** eliminates the immediate read-after-write stall on `s4 -> s12 -> s1` (1-cycle load-use/forwarding latency on M4F)!
Also note at `0x2737a`, `sp1_asrc_push_stereo` emits `vabs.f32` + `vcmpe.f32` + `vmrs` per sample just to check `isfinite(l)` — a single integer exponent mask check `(u & 0x7F800000) == 0x7F800000` avoids FPSCR->APSR flag stalls.

### B. `sp1_atmos_process_i16_to_stereo` (`0x00028652`) — 154 Stack Reloads
```asm
   28652: f100 0358  add.w  r3, r0, #88   ; 0x58
   28656: 9310       str    r3, [sp, #64] ; 0x40
   ... (10+ consecutive struct field addresses spilled to stack) ...
   2868c: 9319       str    r3, [sp, #100]
```
The 16-frame scratch arrays (`ch_fl[16]..ch_aux_r[16]`) plus calling `sp1_hrtf_pair_fast` (16 arguments!) force `sp1_atmos_process_i16_to_stereo` to spill **32 FP values + 122 integer pointers** to stack, and `sp1_hrtf_pair_fast` spills **41 integer pointers** on entry (`0x27ace..0x27b00`).

### C. `sp1_loudness_process_f32` (`0x000299f6`) — 36 FP Stack Spills
The cold ramp path (`s->ramping != 0`) lives in the same function as the steady-state hot loop, pushing 28+ live floats (`d_ls_*`, `d_hs_*`, `l_*`, `h_*`, 8 delay states) and causing **36 `vldr/str[sp]` spills**. Extracting the ramp branch to `__attribute__((noinline))` eliminates all spills from the hot path.
Also `sp1_loud_flush` (`0x29a04..0x29a1e`) generates `vmov r, s` + `and` + `cmp` + branch for every delay state at block entry; since `FPSCR.FZ=1` is already enabled in hardware at boot (`safety.c`), denormal flushing in software is redundant on M4F!

## 4. Top Ranked Cortex-M4F Optimization Targets (Astra Wave 2)

1. **ASRC inner loop scheduling (`dsp/inline/asrc.h`)**: Replace 2-op `vmul`/`vadd` with properly interleaved `vfma.f32` / dual-accumulator `s1/s2` (test both `vmul+vadd` scheduled vs `vfma.f32` via real `DWT->CYCCNT` — remember M4F `vfma` latency vs throughput!). Also replace `isfinite()` `vabs/vcmpe/vmrs` in `sp1_asrc_push_stereo` with integer bit test. **Est. saving: ~3,000–5,500 cyc/block (3.5–6.5% CPU).**
2. **Atmos stack/arg-spill elimination (`dsp/atmos.c`, `dsp/inline/atmos.h`)**: Shrink `sp1_hrtf_pair_fast` arg list from 16 args to a compact struct pointer (eliminates 41 `ldr/str[sp]` reloads per call x 3 pairs x 4 chunks!). Also process `ch_aux_l/r` directly without extra zero-fill/stack buffers in 5.1 mode, and use `vldmia`/`vstmia` for contiguous 4-sample `int16_t -> float` scaling. **Est. saving: ~4,000–7,000 cyc/block (5–8% CPU).**
3. **PEQ fast-path sanitize/soft-clip hoisting (`dsp/peq.c`, `dsp/inline/peq.h`)**: Eliminate `vabs/vcmpe/vmrs` per sample inside `sp1_dsp_process_stereo_block` (81 `vcmp/abs` + 102 branches!). When `FPSCR.FZ=1`, sanitize NaN/Inf via fast block-OR reduction or bitmask, and only invoke `sp1_soft_ceiling` when block peak exceeds `0.95f`. **Est. saving: ~1,500–2,500 cyc/block (2–3% CPU).**
4. **Loudness cold-path split (`dsp/loudness.c`, `dsp/inline/loudness.h`)**: Mark the ramp branch `__attribute__((noinline))` so steady-state `sp1_loud_process_steady` has **0 `vldr/str[sp]` spills** (down from 36). Drop redundant software denormal flush on M4F when `FPSCR.FZ=1`. **Est. saving: ~400–900 cyc/block.**
5. **Spatial/Atmos FDN `no_wrap` dual-step (`dsp/spatial.c`, `dsp/atmos.c`)**: Use `vldmia` / `vstmia` 4-float bursts on the `no_wrap` FDN path and hoist `fd0..fd3` pointers into `r0-r3` to eliminate 20–22 `ldr/str[sp]` spills inside `sp1_stage_fdn_chunk` and `sp1_atmos_fdn_chunk`. **Est. saving: ~1,200–2,200 cyc/block.**
6. **Hardware verification**: Flash `spfw/dist/zephyr.bin`, run CDC `perf` and `atmos selftest` to replace estimates with exact 64 MHz silicon `DWT->CYCCNT` numbers, targeting **7.1/5.1.2 Atmos + ASRC + Loudness + 10-band PEQ comfortably under 80% CPU (`<68,266` cyc/block)**.
