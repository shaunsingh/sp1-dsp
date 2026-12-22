# Cortex-M4F Stereo-to-Spatial Upmixing: SOTA Reference & Architecture Notes

**Task:** `TASK-11`  
**Target Platform:** Teenage Engineering SP-1 (`64 MHz` ARM Cortex-M4F `fpv4-sp-d16`, `48 kHz`, `64-frame` block = `85,333` cycles)  
**Budget Allocation:** `<= 16,000` cycles/block (`<= 18.8%` CPU) in widest `SPATIAL` mode, `<= 5,000` cycles in `CROSSFEED`, `0` cycles in `OFF`; `<= 24,576 B` caller-owned SRAM; `<= 1,024 B` worst-case stack; `.data = 0 B`, `.bss = 0 B`.

---

## 1. Real-Time System Context

From [dsp-factory-verification.md](document://reports/dsp-factory-verification.md):
- Combined Kaiser 28-tap ASRC (`26,631` cyc) + 10-band DF2T PEQ (`25,548` cyc) = **`52,183` cycles (`61.15%`)** per 64-frame block.
- Remaining budget: **`33,150` cycles (`38.85%`)** shared across Zephyr UAC2, I²S DMA, WebHID/UI, and this spatial upmixer.
- Keeping `SP1_SPATIAL_SPATIAL <= 16,000` cycles leaves at least **`17,150` cycles (`>= 20.1%`)** headroom at 64 MHz.

The upmixer sits immediately before `sp1_dsp_process_stereo_block()` in the signal chain so that headphone PEQ/compensation runs downstream on the binauralized stereo output and stays strictly aligned with the user's CrinEar / AutoEQ target.

---

## 2. Apple macOS / iOS CoreAudio Spatialize Stereo

Apple's headphone spatialization stack spans `AUSpatialMixer` / `AVAudioEnvironmentNode` (public CoreAudio / AVFoundation APIs) and the system *Spatialize Stereo* pipeline on AirPods/Beats:

1. **Spatialization algorithms:**
   - `kSpatializationAlgorithm_SoundField` / `kSpatializationAlgorithm_HRTFHQ`: projects stereo or multichannel beds into an externalized virtual speaker field rendered through per-ear HRIR/HRTF filtering.
   - **Fixed vs. Head-Tracked:** *Fixed* anchors virtual stereo speakers at roughly `±30°` relative to the listener's head (no IMU required, directly applicable to SP-1). *Head-Tracked* adds inertial yaw/pitch rotation to the virtual scene.
2. **Coherence & center integrity:** Phantom-center elements (vocals, snare, bass) are preserved as a stable forward anchor rather than pushed apart into diffuse phasey energy.
3. **Sub-bass coherence:** Low frequencies (`< 150–160 Hz`) carry negligible ITD/ILD localization cues in free-field listening and are kept coherent/mono-like to prevent bass thinning and ear-pressure asymmetry.
4. **Externalized room model:** Subtle short early reflections place the virtual loudspeakers "in front of the head" instead of inside the skull (*in-head localization*, IHL), without adding cavernous concert-hall reverb.

---

## 3. Dolby Reference Architecture

Two Dolby pillars inform our decomposition and mode hierarchy:

1. **Dolby Surround Upmixer (DSU) / Pro Logic II (PLII) Coherence Steering:**
   - Uses short-time energy and inter-channel cross-correlation between `L` and `R` to separate **direct, coherent sources** (`C` phantom center, `L_d`/`R_d` panned foreground) from **ambient, uncorrelated energy** (`A_L`, `A_R`).
   - Direct vocals and lead instruments stay anchored to the front stage (`±30°` virtual speakers + solid center), while reverberant tails and room ambience feed surround channels (`±110°`).
2. **Dolby Atmos Binaural Render Modes (`Off` / `Near` / `Mid` / `Far`):**
   - `Off`: dry bypass with zero spatial coloring.
   - `Near`: intimate control-room distance with tight, short early reflections and minimal diffuse tail (maps directly to **`SP1_SPATIAL_STUDIO`**).
   - `Mid` / `Far`: progressively wider virtual stage and longer diffuse decay for immersive externalization (maps to **`SP1_SPATIAL_SPATIAL`**).
3. **Bass Management:** Crosses over low-frequency energy below `~160 Hz` around the binaural/decorrelation matrix so sub-bass stays phase-coherent (`IACC >= 0.95`) and punchy.

---

## 4. Industry & Enthusiast SOTA

1. **Avendano & Jot (2004) / Gerzon / Vickers Ambient Extraction:**
   - Frequency- or energy-normalized similarity index derived from `E_L`, `E_R`, and cross-energy `E_LR` cleanly separates primary directional sources from diffuse ambience.
   - On a 64 MHz Cortex-M4F with `<= 250` cycles/sample, a full STFT/QMF phase-vocoder decomposition is too expensive; a **1-pole time-domain coherence estimator** (`~10 ms` smoothing) on the high-passed band (`>= 160 Hz`) captures the core psychoacoustic benefit with zero FFT latency and ~10 cycles/sample.
2. **Linkwitz / Jan Meier / Bauer / BS2B Headphone Crossfeed:**
   - Classical Bauer stereophonic-to-binaural (BS2B) crossfeed models a virtual loudspeaker pair at `±30°` using a contralateral **1st-order `700 Hz` low-pass head-shadow filter** and a **`~260 µs` interaural time delay (ITD)** (`~12.5` samples at 48 kHz), mixed at `-6 dB` to `-9.5 dB` depending on listener preference (`crossfeed_db`).
   - Exact energy-preserving **direct-path shelf compensation** keeps mono signals tonally flat (`<= 0.5 dB` coloration) with zero reverb and minimal compute (`<= 5,000` cycles/block).
3. **Brown & Duda (1998) Structural IIR HRTF & Woodworth Spherical-Head ITD:**
   - For spherical head radius `a = 0.0875 m` and speed of sound `c = 343 m/s` (`a/c = 255.1 µs`), Woodworth's ray-tracing formula gives:
     - `ITD(θ) = (a/c) * (sin|θ| + |θ|)` for `|θ| <= π/2` (front hemisphere),
     - `ITD(θ) = (a/c) * (sin|π - |θ|| + π - |θ|)` or rear-arc extension depending on convention; specifically for `±30°`: `ITD(30°) = 255.1 * (0.5 + π/6) ≈ 261 µs` (`12.5` samples @ 48 kHz), and for `±110°` surround: `ITD(110°) = 255.1 * (cos(20°) + 1.92)` ≈ `730 µs` (or practical headphone surround `~600 µs` = `28.8` samples to avoid slap/flange).
   - Brown-Duda's 1st-order head-shadow filter:
     `H_sh(s) = (α·s + ω0) / (s + ω0)` with `ω0 = c/a` and `α(θ) = 1 + 0.5*(1 - cos θ)` (or normalized ipsilateral boost / contralateral cut) gives smooth, minimum-phase ILD matching real KEMAR measurements below `6–8 kHz` at just **4–5 FLOPs/sample**.
4. **Jot / Schlecht-Habets Orthogonal Hadamard FDN:**
   - A 4-line Feedback Delay Network with **mutually prime delay lengths** (`~5–23 ms`, e.g., `241, 353, 521, 739` samples or slightly longer `~7–23 ms` totaling `< 10 KB` SRAM) achieves dense early reflections and smooth exponential decay with **zero matrix multiplications**: the normalized 4×4 Hadamard matrix `H4 = 0.5 * [[1,1,1,1],[1,-1,1,-1],[1,1,-1,-1],[1,-1,-1,1]]` uses only adds, subtracts, and a single `0.5f` multiply per line!
   - Per-line 1-pole HF wall damping (`y = (1 - d)*x + d*z^-1`) produces natural frequency-dependent RT60 (`~0.18 s` in `STUDIO`, `~0.35 s` in `SPATIAL`) without metallic ringing.
5. **Enthusiast Externalization (`HeSuVi`, `Impulcifer`, `AutoEQ`):**
   - Key empirical lessons: (a) never apply heavy comb-filtering delays to dry vocals; (b) match loudness precisely (`±0.5 dB` RMS) so "wider" isn't confused with "louder"; (c) apply headphone target EQ *after* spatialization, not before; (d) keep sub-bass dry and coherent so dynamic impact survives on both IEMs and open-back headphones.

---

## 5. Resulting 4-Mode SP-1 Architecture

| Mode | Inspiration | Key DSP Blocks | SRAM | Target RT60 | Cycle Budget |
| --- | --- | --- | ---: | ---: | ---: |
| `SP1_SPATIAL_OFF` | Bit-transparent bypass | Early return / `memcpy` | 0 active | — | **0** (or minimal call overhead) |
| `SP1_SPATIAL_CROSSFEED` | Linkwitz / Meier / BS2B | 160 Hz sub protection + `700 Hz` 1-pole LPF + `~260 µs` frac-delay + shelf comp | tiny | 0 (no reverb) | **`<= 5,000`** |
| `SP1_SPATIAL_STUDIO` | Dolby Near / Apple Fixed Studio | Coherence split + `±30°` Brown-Duda + tight 4-line Hadamard FDN | ~10 KB | `~0.18 s` | **`<= 16,000`** |
| `SP1_SPATIAL_SPATIAL` | Dolby DSU / Apple Spatialize Stereo | Coherence split + `±30°` direct + `±110°` ambient + pinna dip + 4-line Hadamard FDN | ~10 KB | `~0.35 s` | **`<= 16,000`** |

All mode transitions execute a **64-frame (1.333 ms) smooth crossfade** using a raised-cosine/linear ramp so rapid switching (`OFF -> CROSSFEED -> STUDIO -> SPATIAL -> OFF`) is click-free. All states are caller-owned, allocation-free, and strictly guarded against denormals and NaN/Inf inputs.

---

## 6. Key References

1. Brown, C. P., & Duda, R. O. (1998). *A Structural Model for Binaural Sound Synthesis.* IEEE Trans. Speech Audio Process., 6(5), 476–488.
2. Avendano, C., & Jot, J.-M. (2004). *A Frequency-Domain Approach to Multichannel Upmix.* J. Audio Eng. Soc., 52(7/8), 740–749.
3. Gerzon, M. A. (1992). *Optimal Reproduction Matrices for Multispeaker Stereo.* J. Audio Eng. Soc., 40(7/8), 571–589.
4. Bauer, B. B. (1961). *Stereophonic Earphones and Binaural Loudspeakers.* J. Audio Eng. Soc., 9(2), 148–151.
5. Linkwitz, S. *Improved Headphone Listening.* Linkwitz Lab Technical Notes.
6. Jot, J.-M., & Chaigne, A. (1991). *Digital Delay Networks for Designing Artificial Reverberators.* AES 90th Convention.
7. Schlecht, S. J., & Habets, E. A. P. (2017). *On Lossless Feedback Delay Networks.* IEEE Trans. Signal Process., 65(6), 1554–1564.
8. Apple Inc. *CoreAudio `AUSpatialMixer` / `AVAudioEnvironmentNode` Documentation.*
9. Dolby Laboratories. *Dolby Atmos Binaural Render Modes & Dolby Surround Upmixer Technical Overviews.*
