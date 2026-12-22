#ifndef SP1_INLINE_PEQ_H
#define SP1_INLINE_PEQ_H

#include "../peq.h"
#include <math.h>

#define SP1_I2S_FULL_SCALE_POS 8388607.0f
#define SP1_I2S_FULL_SCALE_NEG (-8388608.0f)
#define SP1_SOFT_KNEE_START    0.95f
#define SP1_DENORMAL_THRESH    1.0e-20f

static inline uint32_t sp1_peq_magnitude(float x)
{
    const union { float f; uint32_t u; } v = { .f = x };
    return v.u & 0x7fffffffU;
}

static inline float sp1_sanitize_sample(float x)
{
    const uint32_t mag = sp1_peq_magnitude(x);
    if (mag <= sp1_peq_magnitude(4.0f)) return x;
    if (mag >= 0x7f800000U) return 0.0f;
    return copysignf(4.0f, x);
}

static inline float sp1_flush_denormal(float x)
{
#if !defined(__ARM_ARCH_7EM__)
    return (fabsf(x) < SP1_DENORMAL_THRESH) ? 0.0f : x;
#else
    return x;
#endif
}

static inline float sp1_soft_ceiling(float x)
{
    if (sp1_peq_magnitude(x) <= sp1_peq_magnitude(SP1_SOFT_KNEE_START)) return x;
    const float over = fabsf(x) - SP1_SOFT_KNEE_START;
    const float head = 1.0f - SP1_SOFT_KNEE_START;
    const float y = SP1_SOFT_KNEE_START + (head * over) / (head + over);
    return copysignf(y, x);
}

// the top bit records any magnitude above the limit, including nan and inf
static inline uint32_t sp1_peq_over(float l, float r, float limit)
{
    const uint32_t bound = sp1_peq_magnitude(limit);
    return (bound - sp1_peq_magnitude(l)) | (bound - sp1_peq_magnitude(r));
}

static inline uint32_t sp1_xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static inline float sp1_tpdf_lsb(uint32_t *rng_state)
{
    const uint32_t r1 = sp1_xorshift32(rng_state) >> 8;
    const uint32_t r2 = sp1_xorshift32(rng_state) >> 8;
    const int32_t diff = (int32_t)r1 - (int32_t)r2;
    return (float)diff * (1.0f / 16777216.0f);
}

static inline float sp1_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline double sp1_clampd(double x, double lo, double hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline int32_t sp1_float_to_i24(float x, bool apply_dither, uint32_t *rng_state)
{
    float scaled = x * SP1_I2S_FULL_SCALE_POS;
    if (apply_dither) scaled += sp1_tpdf_lsb(rng_state);
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    int32_t r;
    __asm__ volatile("vcvtr.s32.f32 %0, %1" : "=t"(r) : "t"(scaled));
    __asm__("ssat %0, #24, %1" : "=r"(r) : "r"(r) : "cc");
    return r;
#else
    if (scaled >= SP1_I2S_FULL_SCALE_POS) return 8388607;
    if (scaled <= SP1_I2S_FULL_SCALE_NEG) return -8388608;
    return (int32_t)lrintf(scaled);
#endif
}

static inline float sp1_process_peq_bank(const sp1_biquad_f32_t bq[SP1_PEQ_MAX_BANDS],
                                         float d1[SP1_PEQ_MAX_BANDS][2],
                                         float d2[SP1_PEQ_MAX_BANDS][2],
                                         const uint8_t mask[SP1_PEQ_MAX_BANDS],
                                         float preamp_lin,
                                         float x,
                                         uint32_t ch)
{
    float acc = x * preamp_lin;
    // avoid four unrolled banks in the profile xfade
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        if (mask[b] == 0U) continue;
        const float b0 = bq[b].b0;
        const float b1 = bq[b].b1;
        const float b2 = bq[b].b2;
        const float a1_neg = bq[b].a1_neg;
        const float a2_neg = bq[b].a2_neg;
        float s1 = d1[b][ch];
        float s2 = d2[b][ch];

        const float y = b0 * acc + s1;
        s1 = sp1_flush_denormal(b1 * acc + a1_neg * y + s2);
        s2 = sp1_flush_denormal(b2 * acc + a2_neg * y);

        d1[b][ch] = s1;
        d2[b][ch] = s2;
        acc = y;
    }
    return acc;
}

static inline void sp1_peq_band_block_2x(const sp1_biquad_f32_t *bq,
                                         float *buf_l, float *buf_r,
                                         float *d1l, float *d2l,
                                         float *d1r, float *d2r,
                                         size_t frames)
{
    const float b0 = bq->b0;
    const float b1 = bq->b1;
    const float b2 = bq->b2;
    const float a1_neg = bq->a1_neg;
    const float a2_neg = bq->a2_neg;

    float s1l = *d1l, s2l = *d2l;
    float s1r = *d1r, s2r = *d2r;

    for (size_t i = 0U; i + 1U < frames; i += 2U) {
        const float xl0 = buf_l[i];
        const float yl0 = b0 * xl0 + s1l;
        s1l = b1 * xl0 + a1_neg * yl0 + s2l;
        s2l = b2 * xl0 + a2_neg * yl0;
        buf_l[i] = yl0;

        const float xl1 = buf_l[i + 1U];
        const float yl1 = b0 * xl1 + s1l;
        s1l = b1 * xl1 + a1_neg * yl1 + s2l;
        s2l = b2 * xl1 + a2_neg * yl1;
        buf_l[i + 1U] = yl1;

        const float xr0 = buf_r[i];
        const float yr0 = b0 * xr0 + s1r;
        s1r = b1 * xr0 + a1_neg * yr0 + s2r;
        s2r = b2 * xr0 + a2_neg * yr0;
        buf_r[i] = yr0;

        const float xr1 = buf_r[i + 1U];
        const float yr1 = b0 * xr1 + s1r;
        s1r = b1 * xr1 + a1_neg * yr1 + s2r;
        s2r = b2 * xr1 + a2_neg * yr1;
        buf_r[i + 1U] = yr1;
    }
    if ((frames & 1U) != 0U) {
        const size_t i = frames - 1U;
        const float xl = buf_l[i];
        const float yl = b0 * xl + s1l;
        s1l = b1 * xl + a1_neg * yl + s2l;
        s2l = b2 * xl + a2_neg * yl;
        buf_l[i] = yl;

        const float xr = buf_r[i];
        const float yr = b0 * xr + s1r;
        s1r = b1 * xr + a1_neg * yr + s2r;
        s2r = b2 * xr + a2_neg * yr;
        buf_r[i] = yr;
    }

    *d1l = sp1_flush_denormal(s1l);
    *d2l = sp1_flush_denormal(s2l);
    *d1r = sp1_flush_denormal(s1r);
    *d2r = sp1_flush_denormal(s2r);
}

#endif
