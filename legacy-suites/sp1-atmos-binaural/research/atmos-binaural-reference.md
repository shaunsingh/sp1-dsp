# SP-1 8-Channel Atmos (`7.1` & `5.1.2`) Binaural Renderer — Reference Research

**Task:** `TASK-12`  
**Date:** 2026-12-21  
**Target:** Teenage Engineering SP-1 (`64 MHz` ARM Cortex-M4F `fpv4-sp-d16`, `48 kHz`, `64-frame` block = `85,333` cycles)

---

## 1. Honest Verdict: Open Reference vs. Proprietary Dolby Atmos Renderer

**Can we "port" Dolby's proprietary Atmos Binaural Renderer bit-for-bit?**  
**No.** Dolby's production **Dolby Atmos Renderer** (and its **PHRTF** filter bank, proprietary Near/Mid/Far distance room impulse models, and AC-4 IMS consumer binauralizer) are **closed-source, patented, and licensed binaries**. Neither Dolby nor Apple publishes the raw PHRTF filter taps or room-reflection tables.

**What we CAN build and verify right now from open, reproducible ground truth:**
1. **Real measured human-anthropometry HRTF dataset:** MIT Media Lab **KEMAR diffuse-field equalized HRIRs** (Bill Gardner & Keith Martin, May 1994, `diffuse.zip`, 44.1 kHz, 128-tap, freely usable with attribution).
2. **Published speaker geometry & binaural render mode metadata:** **ITU-R BS.2051** (System B `5.1`, System C `5.1.2` / `7.1` azimuth/elevation coordinates), **Dolby Atmos Binaural Render Mode** semantics (`Off`, `Near`, `Mid`, `Far`), and **EBU ADM Renderer (EAR)** open reference principles.
3. **Standard UAC2 8-channel ordering:** SMPTE/WAVEFORMATEXTENSIBLE `7.1` (`FL, FR, FC, LFE, BL, BR, SL, SR`) and Apple CoreAudio / Audio MIDI Setup `5.1.2` Atmos bed (`FL, FR, FC, LFE, SL, SR, TFL, TFR`).

### Exactly How Logic Pro on macOS Would Upgrade This Later
If you install **Logic Pro for Mac** (which bundles the licensed **Dolby Atmos Renderer** with `Off / Near / Mid / Far` Binaural Render Mode metadata), you can generate exact proprietary `p_true` reference WAVs in under 5 minutes:
1. Create a 48 kHz / 24-bit Dolby Atmos project with a **7.1.2 bed** (or discrete objects placed at `FC 0°/0°`, `FL ±30°/0°`, `SL ±90°/0°`, `BL ±135°/0°`, `TFL ±30°/+35°`).
2. Feed a **10-second calibrated test track** into each channel one at a time (e.g., 1 s silence, Dirac impulse, 5 s logarithmic sine sweep 20 Hz–20 kHz, 2 s pink noise).
3. Bounce stereo binaural renders with Headphone Render Mode set to **Dolby Atmos** (not Apple Spatial Audio) for each bed mode: **`Off`**, **`Near`**, **`Mid`**, and **`Far`**.
4. Feed those 4 stereo WAVs into `verify/fit_kemar_iir.py` (swapping the MIT KEMAR target curves for the deconvolved Logic Pro impulse responses). That lets us refit our exact same Cortex-M4F IIR biquads, ITDs, early-reflection taps, and FDN RT60/damping parameters directly to Dolby's proprietary curves **with zero extra CPU cycles on the SP-1**.

---

## 2. USB 2.0 FS Bandwidth & Critical Architectural Placement

From [sp1-gate0-feasibility.md](document://research/sp1-gate0-feasibility.md), setting `ISOSPLIT = OneDir` on the `nRF52840` USBD raises the USB 2.0 Full-Speed isochronous OUT ceiling to **`1,023 B/ms`**:

| Format @ 48 kHz | Nominal B/ms | Peak B/ms (±1 fr) | Fits `OneDir` (1,023 B)? |
| --- | ---: | ---: | :---: |
| **`5.1` 16-bit (6 ch)** | 576 B | 588 B | **Yes** |
| **`5.1` 24-bit (6 ch)** | 864 B | 882 B | **Yes** |
| **`7.1` 16-bit (8 ch)** | 768 B | 784 B | **Yes** (proven on SP-1 by `sp-mix`) |
| **`5.1.2` 16-bit (8 ch)** | 768 B | 784 B | **Yes** |
| `7.1.4` 16-bit (12 ch) | 1,152 B | 1,176 B | **No** (exceeds FS limit) |

### Why 8-ch Binaural MUST Run BEFORE the 2-ch ASRC
- Running 8-ch ASRC at `26,631` cycles per stereo pair would cost **`4 × 26,631 = 106,524` cycles/block** (`124.8%` of `85,333`) — physically impossible on 64 MHz Cortex-M4F.
- Running **8-ch -> 2-ch Binaural BEFORE the 2-ch ASRC** exposes the HRTF filters to at most `±500 ppm` USB host clock drift (`< 0.05%` frequency shift, `< 0.008 dB` HRTF change — completely inaudible) while keeping ASRC at **2 channels (`26,631` cycles)**.
- Combined pipeline:
  `8-ch UAC2 int16 (768 B/ms) -> sp1_atmos_process_i16_to_stereo() -> sp1_asrc_process_stereo() -> sp1_dsp_process_stereo_block() (10-band PEQ)`

---

## 3. Real Measured Ground-Truth HRTF Dataset (MIT KEMAR Diffuse-Field)

- **Source:** Bill Gardner & Keith Martin, MIT Media Lab, May 1994
- **Archive:** `https://sound.media.mit.edu/resources/KEMAR/diffuse.zip` (44.1 kHz, 128-sample diffuse-field equalized HRIRs; resampled to 48 kHz via exact rational ratio `160 / 147`)
- **Why diffuse-field equalized:** Removes the measurement loudspeaker response (Optimus Pro 7) and ear-canal resonance while preserving true head-shadow, ITD, rear-pinna shadowing, and overhead elevation pinna cues — making it directly appropriate for headphone playback.

### Measured KEMAR vs. Spherical-Head Woodworth ITD (`a = 0.0875 m`, `c = 343 m/s`)

| Channel | Az / El | Woodworth ITD | KEMAR Measured ITD | Delta | KEMAR File(s) |
| --- | :---: | ---: | ---: | ---: | --- |
| `FC` | `0° / 0°` | `0.0 µs` | **`0.0 µs`** | `0.0 µs` | `elev0/H0e000a.wav` |
| `FL / FR` | `±30° / 0°` | `261.1 µs` | **`250.0 µs`** | `-11.1 µs` | `elev0/H0e030a.wav` |
| `SL / SR` | `±90° / 0°` | `655.8 µs` | **`722.7 µs`** | `+66.9 µs` | `elev0/H0e090a.wav` |
| `BL / BR` | `±135° / 0°` | `380.7 µs` | **`381.5 µs`** | `+0.8 µs` | `elev0/H0e135a.wav` |
| `TFL / TFR` | `±30° / +35°` | `212.1 µs` | **`208.3 µs`** | `-3.8 µs` | `elev30/H30e030a.wav` + `elev40/H40e032a.wav` |

### Key Measured Pinna & ILD Signatures (150 Hz–14 kHz)
- **Overhead Elevation Cue (`TFL - FL`):** **`+8.3 dB`** at 6–9 kHz (Blauert overhead boost band) and **`-4.8 dB`** at 9–12 kHz (pinna elevation notch shift).
- **Front-Back Rear Dimming (`BL - FL`):** **`-8.8 dB`** at 3.5–6 kHz (rear pinna shadowing).
- **Head-Shadow ILDs (`ipsi - contra`):**
  - `FL (±30°)`: `+0.9 dB` (200–500 Hz) → **`+12.4 dB`** (6–9 kHz)
  - `SL (±90°)`: `+1.2 dB` (200–500 Hz) → **`+19.6 dB`** (9–12 kHz)
  - `BL (±135°)`: `+1.2 dB` (200–500 Hz) → **`+10.9 dB`** (6–9 kHz)

### Fitted Compact Minimum-Phase IIR Biquad Bank (`verify/fit_kemar_iir.py`)

| Pair | Ear | Topology | Fitted Params (`f0`, `Q`, `Gain`) | RMS Fit Error (150 Hz–14 kHz) |
| --- | --- | --- | --- | ---: |
| `FC` | L & R | 1 × peak | `941.9 Hz, Q=0.400, +2.51 dB` | `3.08 dB` |
| `FL / FR` | Ipsi | 1 × highshelf | `600.0 Hz, Q=0.400, +4.17 dB` | `2.37 dB` |
| `FL / FR` | Contra | 1 × highshelf | `4679.1 Hz, Q=0.943, -9.93 dB` | `3.02 dB` |
| `SL / SR` | Ipsi | 1 × highshelf | `600.0 Hz, Q=0.400, +4.44 dB` | `2.26 dB` |
| `SL / SR` | Contra | 1 × highshelf | `4572.0 Hz, Q=0.683, -14.19 dB` | `1.29 dB` |
| `BL / BR` | Ipsi | 2 × biquad (peak + lowshelf) | `5803.7 Hz Q=4.22 -7.58 dB` + `3380.3 Hz Q=1.17 +3.32 dB` | `2.44 dB` |
| `BL / BR` | Contra | 1 × highshelf | `2837.7 Hz, Q=0.423, -10.97 dB` | `2.05 dB` |
| `TFL / TFR` | Ipsi | 2 × biquad (peak + highshelf) | `4164.2 Hz Q=0.45 +6.70 dB` + `9298.4 Hz Q=3.00 -2.12 dB` | `1.24 dB` |
| `TFL / TFR` | Contra | 1 × highshelf | `6000.0 Hz, Q=0.708, -8.13 dB` | `2.43 dB` |

---

## 4. Dolby Atmos Binaural Render Modes & Room Model

Per Dolby's published Binaural Render Mode documentation (`professionalsupport.dolby.com`):

| Mode | Purpose | Early Reflections | Shared 4-Line Hadamard FDN RT60 |
| --- | --- | --- | ---: |
| **`SP1_ATMOS_OFF`** | Clean ITU-R BS.775 stereo downmix (`-3 dB` center/surround fold) | None | `0.00 s` (bypassed) |
| **`SP1_ATMOS_NEAR`** | Intimate near-field studio monitor externalization | Short, dry wall reflections | `~0.16 s` |
| **`SP1_ATMOS_MID`** | Default Dolby Atmos reference room balance | Balanced room reflections | `~0.30 s` |
| **`SP1_ATMOS_FAR`** | Spacious cinema-distance listening room | Deeper, richer diffuse tail | `~0.48 s` |

**LFE Bass Management:** Coherent mono sum (`IACC = 1.0`) filtered through a **120 Hz 2nd-order Butterworth LPF** (`Q = 0.7071`), with configurable `lfe_gain_db` (`0.0 dB` music default, up to `+10.0 dB` cinema reference).

---

## 5. UAC2 8-Channel Ordering (`7.1` & `5.1.2`)

| Slot | `SP1_LAYOUT_5_1` (6 ch) | `SP1_LAYOUT_7_1` (8 ch, SMPTE/WAVE/`sp-mix`) | `SP1_LAYOUT_5_1_2` (8 ch, Atmos Bed) |
| ---: | --- | --- | --- |
| 0 | `FL` (Front Left, `-30°`) | `FL` (Front Left, `-30°`) | `FL` (Front Left, `-30°`) |
| 1 | `FR` (Front Right, `+30°`) | `FR` (Front Right, `+30°`) | `FR` (Front Right, `+30°`) |
| 2 | `FC` (Front Center, `0°`) | `FC` (Front Center, `0°`) | `FC` (Front Center, `0°`) |
| 3 | `LFE` (`120 Hz` LPF) | `LFE` (`120 Hz` LPF) | `LFE` (`120 Hz` LPF) |
| 4 | `SL` (Side Left, `-90°`) | `BL` (Back Left, `-135°`) | `SL` (Side Left, `-90°`) |
| 5 | `SR` (Side Right, `+90°`) | `BR` (Back Right, `+135°`) | `SR` (Side Right, `+90°`) |
| 6 | *(unused)* | `SL` (Side Left, `-90°`) | `TFL` (Top Front Left, `-30°/+35°`) |
| 7 | *(unused)* | `SR` (Side Right, `+90°`) | `TFR` (Top Front Right, `+30°/+35°`) |
