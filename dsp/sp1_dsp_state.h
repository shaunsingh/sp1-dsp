/*
 * SP-1 Pure Allocation-Free DSP Pipeline State (dsp/sp1_dsp_state.h)
 *
 * All mutable state lives inside caller-owned sp1_dsp_pipeline_t.
 * Zero heap allocation, zero global mutable singletons, zero RTOS headers.
 */
#ifndef SP1_DSP_STATE_H
#define SP1_DSP_STATE_H

#include "sp1_dsp_contract.h"
#include "asrc_table.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_XFADE_FRAMES 64U /* 1.333 ms raised-cosine crossfade @ 48 kHz */

struct sp1_dsp_pipeline {
    /* Active 10-band DF2T PEQ bank */
    sp1_biquad_f32_t peq_bq[SP1_PEQ_MAX_BANDS];
    float peq_d1[SP1_PEQ_MAX_BANDS][2];
    float peq_d2[SP1_PEQ_MAX_BANDS][2];
    float peq_preamp_lin;
    uint8_t peq_active_mask[SP1_PEQ_MAX_BANDS]; /* 1 if band is non-bypass */

    /* Shadow bank for click-free profile switching */
    sp1_biquad_f32_t peq_bq_prev[SP1_PEQ_MAX_BANDS];
    float peq_d1_prev[SP1_PEQ_MAX_BANDS][2];
    float peq_d2_prev[SP1_PEQ_MAX_BANDS][2];
    float peq_preamp_prev_lin;
    uint8_t peq_prev_mask[SP1_PEQ_MAX_BANDS];
    uint32_t profile_xfade_pos;
    bool profile_xfading;
    bool has_profile;

    /* Click-free global bypass crossfade (wet=1.0 -> PEQ, wet=0.0 -> dry) */
    bool bypass_target;
    bool bypass_ramping;
    uint32_t bypass_ramp_pos;
    float bypass_ramp_start;
    float bypass_ramp_end;
    float bypass_wet;

    /* Smooth digital fine volume trim (linear [0.0, 1.0]) */
    float digital_trim_target;
    float digital_trim_cur;
    float digital_trim_step;
    uint32_t digital_trim_rem;

    /* Deterministic xorshift32 PRNG for 24-bit TPDF dithering */
    uint32_t rng_state;

    /* Polyphase Kaiser ASRC (stereo, double-write ring for branchless dot) */
    float asrc_hist[2][SP1_ASRC_TAPS * 2U];
    uint32_t asrc_wr;
    uint64_t asrc_phase_q32;
    uint64_t asrc_step_q32;
};

/* Export TE's decoded 5-biquad AAC/Dirac speaker excursion protection EQ
 * (research/codec-dsp-registers.md §2.3, BQ-A through BQ-E @ 48 kHz). */
void sp1_tas2505_stock_speaker_eq(sp1_tas2505_bq_q23_t out_bqs[5]);

#ifdef __cplusplus
}
#endif
#endif /* SP1_DSP_STATE_H */
