#ifndef SP1_INLINE_LOUDNESS_H
#define SP1_INLINE_LOUDNESS_H

#include "../loudness.h"

#define SP1_AUDIO_CLAMP 16.0f

static inline float sp1_loud_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float sp1_loud_absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static inline int sp1_loud_is_finitef(float x)
{
    union { float f; uint32_t u; } v = { .f = x };
    return (v.u & 0x7F800000u) != 0x7F800000u;
}

// ieee-754 exponent check: finite & |x| < 16.0f (exp < 131)
static inline float sp1_loud_sanitize(float x)
{
    union { float f; uint32_t u; } v = { .f = x };
    if ((v.u & 0x7F800000u) < 0x41800000u) return x;
    if ((v.u & 0x7F800000u) == 0x7F800000u) return 0.0f;
    return (v.u & 0x80000000u) ? -SP1_AUDIO_CLAMP : SP1_AUDIO_CLAMP;
}

static inline float sp1_loud_flush(float x)
{
#if !defined(__ARM_ARCH_7EM__)
    union { float f; uint32_t u; } v = { .f = x };
    if ((v.u & 0x7F800000u) < 0x21800000u) return 0.0f;
#endif
    return sp1_loud_is_finitef(x) ? x : 0.0f;
}

static inline float sp1_loud_lerpf(float a, float b, float t)
{
    return a + (b - a) * t;
}

// specialize the df2t loop at each call site so steady blocks need no ramp deltas
static inline __attribute__((always_inline)) void sp1_loud_filter(
    sp1_loudness_state_t *s, const float *in, float *out, size_t num_frames,
    const sp1_loudness_biquad_t *ls_step, const sp1_loudness_biquad_t *hs_step)
{
    float lb0 = s->ls.b0, lb1 = s->ls.b1, lb2 = s->ls.b2, la1 = s->ls.a1, la2 = s->ls.a2;
    float hb0 = s->hs.b0, hb1 = s->hs.b1, hb2 = s->hs.b2, ha1 = s->hs.a1, ha2 = s->hs.a2;
    // state is sanitized on writeback
    float a1 = s->z1_ls[0], a2 = s->z2_ls[0];
    float b1 = s->z1_ls[1], b2 = s->z2_ls[1];
    float c1 = s->z1_hs[0], c2 = s->z2_hs[0];
    float d1 = s->z1_hs[1], d2 = s->z2_hs[1];

    for (size_t i = 0u; i < num_frames; ++i) {
        if (ls_step != NULL) {
            lb0 += ls_step->b0; lb1 += ls_step->b1; lb2 += ls_step->b2;
            la1 += ls_step->a1; la2 += ls_step->a2;
            hb0 += hs_step->b0; hb1 += hs_step->b1; hb2 += hs_step->b2;
            ha1 += hs_step->a1; ha2 += hs_step->a2;
        }
        const float xl = sp1_loud_sanitize(in[i * 2u]);
        const float xr = sp1_loud_sanitize(in[i * 2u + 1u]);

        const float ml = lb0 * xl + a1;
        a1 = lb1 * xl - la1 * ml + a2;
        a2 = lb2 * xl - la2 * ml;

        const float mr = lb0 * xr + b1;
        b1 = lb1 * xr - la1 * mr + b2;
        b2 = lb2 * xr - la2 * mr;

        const float yl = hb0 * ml + c1;
        c1 = hb1 * ml - ha1 * yl + c2;
        c2 = hb2 * ml - ha2 * yl;

        const float yr = hb0 * mr + d1;
        d1 = hb1 * mr - ha1 * yr + d2;
        d2 = hb2 * mr - ha2 * yr;

        out[i * 2u] = yl;
        out[i * 2u + 1u] = yr;
    }

    s->z1_ls[0] = sp1_loud_flush(a1); s->z2_ls[0] = sp1_loud_flush(a2);
    s->z1_ls[1] = sp1_loud_flush(b1); s->z2_ls[1] = sp1_loud_flush(b2);
    s->z1_hs[0] = sp1_loud_flush(c1); s->z2_hs[0] = sp1_loud_flush(c2);
    s->z1_hs[1] = sp1_loud_flush(d1); s->z2_hs[1] = sp1_loud_flush(d2);
}

#endif
