#ifndef SP1_BIQUAD_H
#define SP1_BIQUAD_H

#include "dsp.h"

// unfactored standard df2t general biquad: matches legacy slow path state coordinates
typedef struct {
    float b0, b1, b2, a1n, a2n;
} sp1_bq_gen_t;

typedef struct {
    float k, a1n, a2n;
} sp1_bq_peak_t;

typedef struct {
    float s1l, s2l, s1r, s2r;
} sp1_bq_st_t;

static inline sp1_bq_gen_t sp1_bq_prep_gen(sp1_biquad_f32_t bq)
{
    return (sp1_bq_gen_t){
        .b0  = bq.b0,
        .b1  = bq.b1,
        .b2  = bq.b2,
        .a1n = bq.a1_neg,
        .a2n = bq.a2_neg,
    };
}

static inline sp1_bq_peak_t sp1_bq_prep_peak(sp1_biquad_f32_t bq)
{
    return (sp1_bq_peak_t){
        .k   = bq.b0 - 1.0f,
        .a1n = bq.a1_neg,
        .a2n = bq.a2_neg,
    };
}

// m4f kernels unroll by two, frames must be even
void sp1_bq_gen_stereo(const sp1_bq_gen_t *c, sp1_bq_st_t *st, uint32_t n,
                       const float *in_lr, float *out_lr, size_t frames);

void sp1_bq_peak_stereo(const sp1_bq_peak_t *c, sp1_bq_st_t *st, uint32_t n,
                        const float *in_lr, float *out_lr, size_t frames);

void sp1_emit_i24_stereo(const float *in_lr, int32_t *out_i2s_lr,
                         size_t frames, float gain, uint32_t dither_flag,
                         uint32_t *rng_io, uint32_t *rng_prev_io);
void sp1_scale_stereo_f32(float *lr, size_t frames, float gain);
void sp1_cvt_f32_q28(int32_t *dst, const float *src, size_t samples);

#endif
