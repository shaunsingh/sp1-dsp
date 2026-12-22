#ifndef SP1_INLINE_ATMOS_H
#define SP1_INLINE_ATMOS_H

#include "../atmos.h"
#include "../dsp.h"
#include <math.h>
#include <string.h>

#define SP1_ATMOS_DENORM 1.0e-20f

static inline float sp1_at_sanitize(float x)
{
    uint32_t u;
    memcpy(&u, &x, sizeof(u));
    const uint32_t exp = u & 0x7F800000U;
    if (exp == 0x7F800000U) return 0.0f;
#if !defined(__ARM_ARCH_7EM__)
    if (exp == 0U) return 0.0f;
#endif
    return x;
}

static inline float sp1_at_flush(float x)
{
#if !defined(__ARM_ARCH_7EM__)
    if (fabsf(x) < SP1_ATMOS_DENORM) return 0.0f;
#endif
    return x;
}

static inline float sp1_at_sample(const void *in, size_t i, bool pcm)
{
    if (!pcm) return sp1_at_sanitize(((const float *)in)[i]);
    const int16_t v = ((const int16_t *)in)[i];
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    float x;
    __asm__("vmov %0, %1\n\tvcvt.f32.s16 %0, %0, #15" : "=t"(x) : "r"((uint16_t)v));
    return x;
#else
    return (float)v * (1.0f / 32768.0f);
#endif
}

typedef struct {
    const sp1_biquad_f32_t *ipsi;
    float gain, pole, gh, gl;
    uint32_t delay;
} sp1_hrtf_cfg_t;

typedef struct {
    float *lr;
    uint32_t wr, n;
} sp1_at_bin_t;

static inline float sp1_at_bq(sp1_atmos_bq_state_t *st, const sp1_biquad_f32_t *c, float x)
{
    const float y = c->b0 * x + st->s1;
    st->s1 = c->b1 * x + c->a1_neg * y + st->s2;
    st->s2 = c->b2 * x + c->a2_neg * y;
    return y;
}

static inline void sp1_hrtf_pair(sp1_atmos_pair_t *p, const sp1_hrtf_cfg_t *cfg,
                                 const void *in, const sp1_at_bin_t *bin, bool pcm)
{
    sp1_atmos_bq_state_t l = p->left, r = p->right;
    const sp1_biquad_f32_t ipsi = *cfg->ipsi;
    const float gain = cfg->gain, pole = cfg->pole, gh = cfg->gh, gl = cfg->gl;
    float ml = p->lp_l, mr = p->lp_r;
    float (*wr)[2] = p->itd + bin->wr;
    // stop at the write boundary so the delayed read can cross into the mirror
    float (*rd)[2] = wr + (SP1_ATMOS_ITD_LEN - cfg->delay);
    float *lr = bin->lr;
    for (uint32_t i = 0; i < bin->n; i++) {
        const float xl = sp1_at_sample(in, i * SP1_ATMOS_MAX_CHANNELS, pcm) * gain;
        const float xr = sp1_at_sample(in, i * SP1_ATMOS_MAX_CHANNELS + 1U, pcm) * gain;
        const float yl = sp1_at_bq(&l, &ipsi, xl);
        const float yr = sp1_at_bq(&r, &ipsi, xr);
        ml += pole * (xl - ml);
        mr += pole * (xr - mr);
        wr[i][0] = wr[i + SP1_ATMOS_ITD_LEN][0] = xl * gh + ml * gl;
        wr[i][1] = wr[i + SP1_ATMOS_ITD_LEN][1] = xr * gh + mr * gl;
        lr[2U * i] = (lr[2U * i] + yl) + rd[i][1];
        lr[2U * i + 1U] = (lr[2U * i + 1U] + rd[i][0]) + yr;
    }
    p->left = l;
    p->right = r;
    p->lp_l = ml;
    p->lp_r = mr;
}

static inline void sp1_at_apply_xfade(sp1_atmos_state_t *s, float *lr, size_t n)
{
    if (s->xfade_arm) {
        s->xfade_off_l = s->last_l - lr[0];
        s->xfade_off_r = s->last_r - lr[1];
        s->xfade_arm = false;
        s->xfade_pos = SP1_ATMOS_XFADE_FRAMES;
    }
    const size_t fade = s->xfade_pos < n ? s->xfade_pos : n;
    for (size_t i = 0; i < fade; i++) {
        const float w = (float)s->xfade_pos * (1.0f / (float)SP1_ATMOS_XFADE_FRAMES);
        lr[2U * i] += s->xfade_off_l * w;
        lr[2U * i + 1U] += s->xfade_off_r * w;
        s->xfade_pos--;
    }
    s->last_l = lr[2U * n - 2U];
    s->last_r = lr[2U * n - 1U];
}

#endif
