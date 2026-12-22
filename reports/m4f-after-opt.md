# SP-1 Cortex-M4F Post-Astra Disassembly & `-ffp-contract` A/B Report

Target: `sp1/nrf52840` (64 MHz ARM Cortex-M4F, `fpv4-sp-d16`, `-mfloat-abi=hard`, `FPSCR.FZ=1`)
Budget: **64,000 cycles / 1 ms** (`48` frames @ 48 kHz; `85,333` cycles / 64-frame block)
Toolchain: Zephyr SDK 0.17.4 (`arm-zephyr-eabi-gcc 12.2.0`), `-O3 -fno-math-errno -fno-trapping-math`

## 1. Winner: `-ffp-contract=off` (Saves `-6,860 cyc/ms` = `-10.7%` CPU)

On ARM Cortex-M4F (`fpv4-sp-d16`), `vfma.f32`/`vfms.f32` costs **3 cycles**, whereas unfused `vmul.f32` (1) + `vadd.f32`/`vsub.f32` (1) costs **2 cycles**. Disabling FP contraction turns every multiply-add in the hot DSP loops from 3 cycles to 2 cycles with only `5.960e-08` max float32 delta (`< 1` ULP).

### Dynamic Bare-Metal Unicorn M4F Benchmark (`48` frames = `1 ms` @ 48 kHz)

| Stage (48 fr = 1 ms) | FAST insns | FAST cyc | FAST CPU% | FAST FMA | OFF insns | **OFF cyc** | **OFF CPU%** | Delta (`OFF - FAST`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `run_peq` (10-band stereo) | 12,251 | 21,176 | 33.1% | 2,976 | 15,227 | **18,200** | **28.4%** | **-2,976 (-14.1%)** |
| `run_asrc` (28-tap 48k→48k) | 12,296 | 18,705 | 29.2% | 0 | 12,296 | **18,705** | **29.2%** | 0 |
| `run_loudness` (steady 2-bq) | 2,299 | 3,794 | 5.9% | 576 | 2,587 | **2,934** | **4.6%** | **-860 (-22.7%)** |
| `run_spatial_stage` (FDN+M/S) | 9,110 | 15,334 | 24.0% | 1,815 | 11,008 | **13,786** | **21.5%** | **-1,548 (-10.1%)** |
| `run_spatial_hall` (Concert) | 9,237 | 15,507 | 24.2% | 1,815 | 11,135 | **13,955** | **21.8%** | **-1,552 (-10.0%)** |
| `run_atmos` (8-ch 5.1.2) | 13,364 | 22,048 | 34.5% | 2,400 | 15,140 | **19,024** | **29.7%** | **-3,024 (-13.7%)** |
| **Atmos + ASRC + Loud + PEQ** | — | **65,723** | **102.7%** | — | — | **58,863** | **92.0%** | **-6,860 (-10.7%)** |

Real-time pipeline totals at 64 MHz (`-ffp-contract=off`):
- `ASRC + PEQ`: **36,905 cyc/ms (57.7% CPU)**
- `ASRC + Loudness + PEQ`: **39,839 cyc/ms (62.2% CPU)**
- `ASRC + Spatial Hall + Loudness + PEQ`: **53,794 cyc/ms (84.1% CPU)**
- `Atmos 5.1.2 + ASRC + Loudness + PEQ`: **58,863 cyc/ms (92.0% CPU)**

`fw/CMakeLists.txt` updated to `-ffp-contract=off`.

*Latency model:* TRM Cortex-M4F `fpv4-sp-d16`: `vfma/vfms=3`, `vmul/vadd/vsub/vcvt/vmov=1`, `vdiv/vsqrt=14`, `vldr/vstr/ldr/str=2`, `vldm/vstm=1+N`, taken branch=2, integer ALU=1. `A/B max |fast - off| = 5.960e-08`.

## 2. Static `arm-zephyr-eabi-objdump -d` Before vs After Astra

| Function | Baseline Insns | Baseline `vsp/isp` | Baseline `vcmp` | Astra (`off`) Bytes | Astra (`off`) Insns | Astra (`off`) `stk` | Astra (`off`) `vsp/isp` | Astra (`off`) `vcmp` | Astra (`off`) `br` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `sp1_asrc_process_stereo` | 318 | 0 / 9 | 4 | 1,140 | 312 | 20 | **0 / 11** | **0** | 13 |
| `sp1_dsp_process_stereo_block` | 811 | 0 / 4 | 81 | 2,500 | 711 | 0 | **0 / 8** | **6** | 84 |
| `sp1_spatial_process_stereo_block` | 513 | 0 / 13 | 23 | 1,376 | 405 | 44 | **0 / 13** | **4** | 35 |
| `sp1_stage_fdn_chunk` | 319 | 0 / 22 | 8 | 596 | 170 | 0 | **0 / 0** | **0** | 2 |
| `sp1_atmos_process_i16_to_stereo` | 919 | **32 / 122** | 4 | 1,148 | **348** | 36 | **0 / 8** | **0** | 21 |
| `sp1_hrtf_pair_fast` | 219 | **0 / 41** | 0 | 372 | **103** | 0 | **0 / 0** | **0** | 2 |
| `sp1_atmos_fdn_chunk` | 238 | **0 / 20** | 0 | 540 | **153** | 0 | **0 / 0** | **0** | 2 |
| `sp1_loudness_process_f32` | 660 | **36 / 0** | 23 | 620 | **176** | 0 | **0 / 0** | **0** | 19 |
| `sp1_loud_process_ramp` *(cold)* | *(inlined)* | — | — | 1,564 | 420 | 0 | 37 / 0 | 23 | 14 |

Key wins:
- `sp1_atmos_process_i16_to_stereo`: `919 -> 348` insns (**-62%**), stack spills **`154 -> 8` (-95%)**.
- `sp1_hrtf_pair_fast`: `219 -> 103` insns (**-53%**), stack spills **`41 -> 0` (-100%)**.
- `sp1_loudness_process_f32` (steady-state): `660 -> 176` insns (**-73%**), FP spills **`36 -> 0` (-100%)**.
- `sp1_stage_fdn_chunk` & `sp1_atmos_fdn_chunk`: stack spills **`42 -> 0` (-100%)**.
- `sp1_dsp_process_stereo_block`: `vcmp` cut **`81 -> 6` (-93%)**.
