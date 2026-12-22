#ifndef SP1_PEQ_H
#define SP1_PEQ_H

#include "dsp.h"
#include "../data/asrc.h"

#define SP1_XFADE_FRAMES 64U

struct sp1_dsp_pipeline {
    sp1_biquad_f32_t peq_bq[SP1_PEQ_MAX_BANDS];
    float peq_d1[SP1_PEQ_MAX_BANDS][2];
    float peq_d2[SP1_PEQ_MAX_BANDS][2];
    float peq_preamp_lin;
    uint8_t peq_active_mask[SP1_PEQ_MAX_BANDS];

    sp1_biquad_f32_t peq_bq_prev[SP1_PEQ_MAX_BANDS];
    float peq_d1_prev[SP1_PEQ_MAX_BANDS][2];
    float peq_d2_prev[SP1_PEQ_MAX_BANDS][2];
    float peq_preamp_prev_lin;
    uint8_t peq_prev_mask[SP1_PEQ_MAX_BANDS];
    uint32_t profile_xfade_pos;
    bool profile_xfading;
    bool has_profile;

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

    // double-write ring keeps fir dot product contiguous & branchless
    float asrc_hist[2][SP1_ASRC_TAPS * 2U];
    uint32_t asrc_wr;
    uint64_t asrc_phase_q32;
    uint64_t asrc_step_q32;
};

#endif
