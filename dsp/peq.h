#ifndef SP1_PEQ_H
#define SP1_PEQ_H

#include "dsp.h"
#include "biquad.h"

#define SP1_ASRC_TAPS   28U
#define SP1_ASRC_PHASES 128U

#define SP1_XFADE_FRAMES 64U
#define SP1_LOW_DB 9.0f
#define SP1_TONE_DB 9.0f

struct sp1_loudness_state;
struct sp1_ahead;

static inline float sp1_tone_gain(uint8_t band, float position)
{
    float limit = (band == 0U) ? SP1_LOW_DB : SP1_TONE_DB;
    if (position <= 0.04f) return 0.0f;
    float g = ((position - 0.04f) / 0.96f) * limit;
    return g > limit ? limit : g;
}

struct sp1_dsp_pipeline {
    sp1_biquad_f32_t peq_bq[SP1_PEQ_MAX_BANDS];
    float peq_d1[SP1_PEQ_MAX_BANDS][2];
    float peq_d2[SP1_PEQ_MAX_BANDS][2];
    float peq_preamp_lin, peq_peak_db;
    uint8_t peq_active_mask[SP1_PEQ_MAX_BANDS];
    uint8_t peq_peak_idx[SP1_PEQ_MAX_BANDS];
    uint8_t peq_gen_idx[SP1_PEQ_MAX_BANDS];
    uint8_t peq_n_peak;
    uint8_t peq_n_gen;
    // schedule-order coefficients for the block kernels
    sp1_bq_peak_t peak_run[SP1_PEQ_MAX_BANDS];
    sp1_bq_gen_t gen_run[SP1_PEQ_MAX_BANDS];

    // 3-band tone eq (low/mid/high), skipped at 0 db
    sp1_biquad_f32_t tone_bq[3];
    float tone_d1[3][2];
    float tone_d2[3][2];
    float tone_db[3];
    uint8_t tone_active_mask[3];
    sp1_biquad_f32_t old_tone[3];
    float old_d1[3][2], old_d2[3][2];
    uint8_t old_mask[3];
    uint32_t tone_fade;
    float old_tone_peak_db;
    float target_tone_db[3];
    sp1_biquad_f32_t target_tone_bq[3];

    sp1_biquad_f32_t peq_bq_prev[SP1_PEQ_MAX_BANDS];
    float peq_d1_prev[SP1_PEQ_MAX_BANDS][2];
    float peq_d2_prev[SP1_PEQ_MAX_BANDS][2];
    float peq_preamp_prev_lin;
    uint8_t peq_prev_mask[SP1_PEQ_MAX_BANDS];
    uint8_t peq_prev_peak_idx[SP1_PEQ_MAX_BANDS];
    uint8_t peq_prev_gen_idx[SP1_PEQ_MAX_BANDS];
    uint8_t peq_prev_n_peak;
    uint8_t peq_prev_n_gen;
    uint32_t profile_xfade_pos;
    bool profile_xfading;
    bool has_profile, queued;
    sp1_peq_prepared_t next;
    float active_peak_db;

    bool bypass_target;
    bool bypass_ramping;
    uint32_t bypass_ramp_pos;
    float bypass_ramp_start;
    float bypass_ramp_end;
    float bypass_wet;

    float digital_trim_target;
    float digital_trim_cur;
    float digital_trim_step;
    uint32_t digital_trim_rem;

    uint32_t rng_state;
    uint32_t rng_prev;

    uint64_t asrc_phase_q32;
    uint64_t asrc_step_q32;

    float preamp_set;  // installed profile gain, restores a corrupt peq_preamp_lin
    struct sp1_ahead *ahead;  // one block lookahead before the output, null keeps the direct path
};

void sp1_dsp_set_tone_db(sp1_dsp_pipeline_t *p, uint8_t idx, float gain_db);
float sp1_dsp_get_tone_target_peak_db(const sp1_dsp_pipeline_t *p);
float sp1_dsp_get_tone_peak_db(const sp1_dsp_pipeline_t *p);
// unified steady-state runner combining peq + tone + optional loudness in one pass
void sp1_dsp_process_unified(sp1_dsp_pipeline_t *p,
                             struct sp1_loudness_state *loud,
                             const float *in_lr,
                             int32_t *out_i2s_lr,
                             size_t frames);
void sp1_asrc_set_ratio_q32(sp1_dsp_pipeline_t *p, uint64_t step_q32);
// input starts with the 28 frames immediately preceding the read cursor
size_t sp1_asrc_process_q31(sp1_dsp_pipeline_t *p,
                            const int32_t *in_lr_q31, size_t in_frames,
                            float *out_lr, size_t max_out_frames,
                            size_t *in_consumed);

#endif
