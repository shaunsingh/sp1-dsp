/*
 * SP-1 Pure Allocation-Free Cortex-M4F DSP Core Contract (specs/sp1_dsp_contract.h)
 *
 * Shared ABI between:
 *   - TASK-3: pure C11 DSP core + differential verification factory (dsp/, verify/)
 *   - TASK-4: thin audited Zephyr RTOS BSP & HAL drivers (firmware/)
 *
 * Silicon ground truth (research/codec-dsp-registers.md):
 *   - CS42L42 Page 0x24 EQ is MONO ADC/side-tone only -> ALL stereo HP PEQ runs on M4F.
 *   - CS42L42 real HP volume: MIXER_CHA_VOL (0x2301) / MIXER_CHB_VOL (0x2303),
 *     0..-62 dB in 1.0 dB steps (0x3F = mute), plus HP_CTL (0x2001) FULL_SCALE_VOL (0/-6 dB).
 *   - TAS2505 PRB_P3 (P0/R60=0x03): 6 biquads (BQ-A..F) + 1st-order IIR, Q1.23 format.
 *   - Fixed SP-1 audio clock: 3.072 MHz osc -> 48,000 Hz stereo I2S (MCU in SLAVE mode).
 */
#ifndef SP1_DSP_CONTRACT_H
#define SP1_DSP_CONTRACT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_SAMPLE_RATE_HZ     48000U
#define SP1_BLOCK_FRAMES       64U     /* 1.333 ms @ 48 kHz; 85,333 M4F cycles @ 64 MHz */
#define SP1_PEQ_MAX_BANDS      10U     /* CrinEar Protocol Max parity */
#define SP1_ASRC_MAX_CHANNELS  8U      /* Stereo 24-bit or 7.1 16-bit */
#define SP1_EMMC_SECTOR_BYTES  8192U
#define SP1_EMMC_SECTOR_FRAMES 340U

typedef enum {
    SP1_PEQ_BYPASS = 0,
    SP1_PEQ_PEAKING,
    SP1_PEQ_LOW_SHELF,
    SP1_PEQ_HIGH_SHELF,
    SP1_PEQ_LOW_PASS,
    SP1_PEQ_HIGH_PASS,
} sp1_peq_type_t;

typedef struct {
    sp1_peq_type_t type;
    float freq_hz;     /* [10.0f, 22000.0f] */
    float gain_db;     /* [-24.0f, +24.0f] */
    float q;           /* [0.1f, 20.0f] */
    bool enabled;
} sp1_peq_band_cfg_t;

typedef struct {
    float preamp_db;   /* [-24.0f, +12.0f] */
    bool global_bypass;
    sp1_peq_band_cfg_t bands[SP1_PEQ_MAX_BANDS];
} sp1_peq_profile_t;

/* Normalized DF2T biquad: y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 * Stored with CMSIS-DSP sign convention: a1_neg = -a1, a2_neg = -a2 so
 * y[n] = b0*x[n] + d1; d1 = b1*x[n] + a1_neg*y[n] + d2; d2 = b2*x[n] + a2_neg*y[n]; */
typedef struct {
    float b0, b1, b2, a1_neg, a2_neg;
} sp1_biquad_f32_t;

/* CS42L42 hybrid volume split: coarse 1.0 dB hardware mixer + fine [-0.99, 0.0] dB digital trim */
typedef struct {
    uint8_t mixer_vol_reg;     /* 0x00..0x3E (0..-62 dB) or 0x3F (mute) for 0x2301 / 0x2303 */
    bool hp_full_scale_minus6; /* HP_CTL (0x2001) bit 1 FULL_SCALE_VOL */
    bool analog_mute;          /* HP_CTL (0x2001) bits 3:2 ANA_MUTE_B/A */
    float digital_trim_lin;    /* [0.0f, 1.0f] applied in M4F DSP for 0.25 dB smooth steps */
} sp1_cs42l42_vol_split_t;

/* TAS2505 Q1.23 biquad packed per SLAU472D Eq. 2:
 * H(z) = (N0 + 2*N1*z^-1 + N2*z^-2) / (2^23 - 2*D1*z^-1 - D2*z^-2) */
typedef struct {
    int32_t n0, n1, n2, d1, d2; /* signed 24-bit values in [-8388608, +8388607] */
} sp1_tas2505_bq_q23_t;

/* Opaque, statically allocatable pipeline state (exact struct in dsp/sp1_dsp_state.h) */
typedef struct sp1_dsp_pipeline sp1_dsp_pipeline_t;

/* Volume & silicon register packers (pure, deterministic, allocation-free) */
void sp1_cs42l42_split_volume(float target_db, bool mute, bool low_z_headphone,
                              sp1_cs42l42_vol_split_t *out);
bool sp1_peq_design_biquad(const sp1_peq_band_cfg_t *cfg, float fs_hz,
                           sp1_biquad_f32_t *out);
bool sp1_tas2505_pack_biquad_q23(const sp1_biquad_f32_t *bq,
                                 sp1_tas2505_bq_q23_t *out);
void sp1_tas2505_encode_reg_bytes(const sp1_tas2505_bq_q23_t *q23,
                                  uint8_t out_bytes[15]);

/* Real-time pipeline control & block processing (zero heap allocation, ISR/thread-safe) */
void sp1_dsp_init(sp1_dsp_pipeline_t *p);
void sp1_dsp_set_peq_profile(sp1_dsp_pipeline_t *p, const sp1_peq_profile_t *prof);
void sp1_dsp_set_bypass(sp1_dsp_pipeline_t *p, bool bypass);
void sp1_dsp_set_digital_trim(sp1_dsp_pipeline_t *p, float linear_gain);

/* Process one 64-frame stereo block (interleaved L, R floats in [-1.0, +1.0])
 * to 24-bit-in-32-bit signed I2S stereo frames (L, R int32_t, left-justified or LSB-aligned). */
void sp1_dsp_process_stereo_block(sp1_dsp_pipeline_t *p,
                                  const float *in_lr,
                                  int32_t *out_i2s_lr,
                                  size_t frames);

/* Polyphase Kaiser ASRC (stereo): push host frames, pull exact 48 kHz device frames */
void sp1_asrc_reset(sp1_dsp_pipeline_t *p);
void sp1_asrc_set_ratio(sp1_dsp_pipeline_t *p, double ratio_in_over_out);
size_t sp1_asrc_process_stereo(sp1_dsp_pipeline_t *p,
                               const float *in_lr, size_t in_frames,
                               float *out_lr, size_t max_out_frames,
                               size_t *in_consumed);

/* Stock TE eMMC 8-ch 24-bit/48 kHz sector codec (8,192 B <-> 340 frames x 8 ch int32) */
bool sp1_emmc_decode_sector(const uint8_t sector[SP1_EMMC_SECTOR_BYTES],
                            int32_t out_pcm_8ch[SP1_EMMC_SECTOR_FRAMES * 8U],
                            uint8_t out_trailers[4][8]);
bool sp1_emmc_encode_sector(const int32_t in_pcm_8ch[SP1_EMMC_SECTOR_FRAMES * 8U],
                            const uint8_t in_trailers[4][8],
                            uint8_t out_sector[SP1_EMMC_SECTOR_BYTES]);

#ifdef __cplusplus
}
#endif
#endif /* SP1_DSP_CONTRACT_H */
