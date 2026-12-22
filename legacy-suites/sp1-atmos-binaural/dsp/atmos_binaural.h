/*
 * SP-1 Pure Allocation-Free Cortex-M4F 8-Channel Atmos Binaural Renderer
 *
 * Renders 5.1, 7.1 (SMPTE/WAVE/sp-mix), and 5.1.2 (Atmos height bed) PCM
 * directly to binaural stereo BEFORE the 2-ch ASRC, saving ~80,000 cycles/block
 * on the 64 MHz ARM Cortex-M4F (nRF52840).
 *
 * Default HRTF bank:
 *   - Empirically captured Apple macOS AVAudioEnvironmentNode HRTFHQ (48 kHz)
 *     2-biquad minimum-phase DF2T IIR fits from specs/apple_hrtf_iir_fit.h
 *     (1.16 dB mean RMSE across 200 Hz - 14 kHz, all poles |p| <= 0.955).
 *   - Per-angle exact sub-sample fractional ITD delay lines matching Apple HRTFHQ:
 *       FC:      0.000 samp (  0.00 us)
 *       FL/FR:  11.384 samp (237.17 us)
 *       SL/SR:  34.691 samp (722.74 us)
 *       BL/BR:  17.218 samp (358.70 us)
 *       TFL/TFR: 9.306 samp (193.87 us)
 *   - Coherent 120 Hz 2nd-order Butterworth LFE bass management (IACC = 1.0,
 *     bypasses FDN room to prevent sub-bass comb filtering)
 *   - Shared 4-line orthogonal Hadamard FDN room (Dolby Near/Mid/Far RT60)
 *   - Click-free 64-frame crossfade on mode or layout switches
 *
 * Constraints:
 *   - Pure C11, zero malloc, zero mutable globals (.data = 0 B, .bss = 0 B)
 *   - Caller-owned state <= 20,480 B SRAM; worst-case stack <= 1,024 B
 *   - Target: <= 22,000 est. Cortex-M4F cycles per 64-frame block
 */
#ifndef SP1_ATMOS_BINAURAL_H
#define SP1_ATMOS_BINAURAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_ATMOS_SAMPLE_RATE_HZ 48000U
#define SP1_ATMOS_BLOCK_FRAMES   64U
#define SP1_ATMOS_MAX_CHANNELS   8U
#define SP1_ATMOS_XFADE_FRAMES   64U   /* 1.333 ms click-free mode/layout crossfade */

/* Mutually prime 4-line Hadamard FDN delay lengths (2,670 floats = 10,680 B) */
#define SP1_ATMOS_FDN_D0         337U  /*  7.02 ms */
#define SP1_ATMOS_FDN_D1         509U  /* 10.60 ms */
#define SP1_ATMOS_FDN_D2         733U  /* 15.27 ms */
#define SP1_ATMOS_FDN_D3         1091U /* 22.73 ms */

/* Power-of-two fractional ITD ring buffers */
#define SP1_ATMOS_ITD_FL_LEN     32U   /* covers 11.384 samp (237.17 us) */
#define SP1_ATMOS_ITD_SL_LEN     64U   /* covers 34.691 samp (722.74 us) */
#define SP1_ATMOS_ITD_AUX_LEN    32U   /* covers BL 17.218 & TFL 9.306 samp */

typedef enum {
    SP1_LAYOUT_5_1 = 0,     /* FL, FR, FC, LFE, SL, SR (slots 6,7 ignored) */
    SP1_LAYOUT_7_1,         /* FL, FR, FC, LFE, BL, BR, SL, SR (SMPTE/sp-mix) */
    SP1_LAYOUT_5_1_2,       /* FL, FR, FC, LFE, SL, SR, TFL, TFR (Atmos bed) */
    SP1_LAYOUT_COUNT
} sp1_atmos_layout_t;

typedef enum {
    SP1_ATMOS_OFF = 0,      /* ITU-R BS.775 clean stereo downmix (lowest CPU) */
    SP1_ATMOS_NEAR,         /* Near-field studio externalization (RT60 ~0.16 s) */
    SP1_ATMOS_MID,          /* Dolby default reference room (RT60 ~0.30 s) */
    SP1_ATMOS_FAR,          /* Spacious cinema room (RT60 ~0.48 s) */
    SP1_ATMOS_MODE_COUNT
} sp1_atmos_binaural_mode_t;

typedef struct {
    float s1;
    float s2;
} sp1_atmos_bq_state_t;

typedef struct {
    /* Active configuration & crossfade state */
    sp1_atmos_layout_t layout;
    sp1_atmos_binaural_mode_t mode;
    uint32_t xfade_pos;
    bool xfade_arm;
    float last_l;
    float last_r;
    float xfade_off_l;
    float xfade_off_r;

    /* Configurable LFE gain (linear, from lfe_gain_db clamped [-12, +12] dB) */
    float lfe_gain_db;
    float lfe_gain_lin;

    /* Room model parameters derived from active mode */
    float fdn_g0;
    float fdn_g1;
    float fdn_g2;
    float fdn_g3;
    float fdn_damp_c;
    float room_wet;
    float dry_trim;

    /* LFE 1-biquad + FC 2-biquad DF2T states */
    sp1_atmos_bq_state_t bq_lfe;
    sp1_atmos_bq_state_t bq_fc[2];

    /* FL/FR 2-biquad ipsi & contra DF2T states */
    sp1_atmos_bq_state_t bq_fl_ipsi_l[2];
    sp1_atmos_bq_state_t bq_fl_ipsi_r[2];
    sp1_atmos_bq_state_t bq_fl_cnt_l[2];
    sp1_atmos_bq_state_t bq_fl_cnt_r[2];

    /* SL/SR 2-biquad ipsi & contra DF2T states */
    sp1_atmos_bq_state_t bq_sl_ipsi_l[2];
    sp1_atmos_bq_state_t bq_sl_ipsi_r[2];
    sp1_atmos_bq_state_t bq_sl_cnt_l[2];
    sp1_atmos_bq_state_t bq_sl_cnt_r[2];

    /* Auxiliary pair reused for BL/BR (7.1) or TFL/TFR (5.1.2) */
    sp1_atmos_bq_state_t bq_aux_ipsi_l[2];
    sp1_atmos_bq_state_t bq_aux_ipsi_r[2];
    sp1_atmos_bq_state_t bq_aux_cnt_l[2];
    sp1_atmos_bq_state_t bq_aux_cnt_r[2];

    /* Fractional ITD delay lines (contralateral paths) */
    uint32_t wr_fl;
    uint32_t wr_sl;
    uint32_t wr_aux;
    float itd_fl_l[SP1_ATMOS_ITD_FL_LEN];
    float itd_fl_r[SP1_ATMOS_ITD_FL_LEN];
    float itd_sl_l[SP1_ATMOS_ITD_SL_LEN];
    float itd_sl_r[SP1_ATMOS_ITD_SL_LEN];
    float itd_aux_l[SP1_ATMOS_ITD_AUX_LEN];
    float itd_aux_r[SP1_ATMOS_ITD_AUX_LEN];

    /* Shared 4-line orthogonal Hadamard FDN room (1 FDN for all 8 channels) */
    uint32_t fdn_p0;
    uint32_t fdn_p1;
    uint32_t fdn_p2;
    uint32_t fdn_p3;
    float fdn_d0[SP1_ATMOS_FDN_D0];
    float fdn_d1[SP1_ATMOS_FDN_D1];
    float fdn_d2[SP1_ATMOS_FDN_D2];
    float fdn_d3[SP1_ATMOS_FDN_D3];
    float fdn_damp0;
    float fdn_damp1;
    float fdn_damp2;
    float fdn_damp3;
} sp1_atmos_state_t;

/* Initialize state to 7.1 layout, SP1_ATMOS_MID mode, 0 dB LFE gain. */
void sp1_atmos_init(sp1_atmos_state_t *s);

/* Select channel layout (5.1, 7.1, 5.1.2) with click-free crossfade. */
void sp1_atmos_set_layout(sp1_atmos_state_t *s, sp1_atmos_layout_t layout);

/* Select Dolby Atmos Binaural Render Mode (OFF, NEAR, MID, FAR). */
void sp1_atmos_set_mode(sp1_atmos_state_t *s, sp1_atmos_binaural_mode_t mode);

/* Configure LFE bass-management gain in dB (clamped to [-12.0f, +12.0f]). */
void sp1_atmos_set_lfe_gain_db(sp1_atmos_state_t *s, float lfe_gain_db);

/* Process 8-ch interleaved float PCM [-1, +1] -> stereo interleaved float out_lr.
 * Safe with NULL pointers, arbitrary frames, NaN/Inf/subnormal inputs. */
void sp1_atmos_process_f32_to_stereo(sp1_atmos_state_t *s,
                                     const float *in_8ch,
                                     float *out_lr,
                                     size_t frames);

/* Process 8-ch interleaved int16_t UAC2 PCM (sp-mix 768 B/ms) -> stereo float out_lr. */
void sp1_atmos_process_i16_to_stereo(sp1_atmos_state_t *s,
                                     const int16_t *in_8ch,
                                     float *out_lr,
                                     size_t frames);

#ifdef __cplusplus
}
#endif
#endif /* SP1_ATMOS_BINAURAL_H */
