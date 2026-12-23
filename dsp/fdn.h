#ifndef SP1_INLINE_FDN_H
#define SP1_INLINE_FDN_H

#include "hot.h"
#include <stdint.h>

// balanced mutually prime 48 khz hadamard fdn delays (2646 floats = 10584b)
// 353 * 1051 = 371003 vs 509 * 733 = 373097 (0.024 db geometric balance)
#define SP1_FDN_D0 353U
#define SP1_FDN_D1 509U
#define SP1_FDN_D2 733U
#define SP1_FDN_D3 1051U

typedef struct {
    uint32_t p0, p1, p2, p3;
    float m0, m1, m2, m3;
    float d0[SP1_FDN_D0];
    float d1[SP1_FDN_D1];
    float d2[SP1_FDN_D2];
    float d3[SP1_FDN_D3];
} sp1_fdn_t;

// damping one-poles run unnormalized (m = keep * m + v), their gain and the 0.5f h4 scale sit in g0..g3
// lines hold the unscaled send, input scale is folded into wet
typedef struct {
    float g0, g1, g2, g3;
    float keep;
    float wet;
} sp1_fdn_cfg_t;

static inline sp1_fdn_cfg_t sp1_fdn_cfg(const float g[4], float damp, float in_scale, float wet)
{
    return (sp1_fdn_cfg_t){
        g[0] * damp, g[1] * damp, g[2] * damp, g[3] * damp, 1.0f - damp, in_scale * wet,
    };
}

static inline uint32_t sp1_fdn_run(uint32_t rem, uint32_t d0, uint32_t d1,
                                   uint32_t d2, uint32_t d3)
{
    if (rem > d0) rem = d0;
    if (rem > d1) rem = d1;
    if (rem > d2) rem = d2;
    if (rem > d3) rem = d3;
    return rem;
}

static inline uint32_t sp1_fdn_next(uint32_t pos, uint32_t n, uint32_t len)
{
    return pos + n == len ? 0U : pos + n;
}

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
extern void sp1_fdn_run_asm(sp1_fdn_t *st, const sp1_fdn_cfg_t *cfg,
                            const float *send, float *lr, uint32_t frames);
#endif

// 4x4 orthogonal hadamard (0.5 * h4) at 48 khz:
//   inject: in_l -> (d0, +d3), in_r -> (d1, -d2); readout: l = v0 + v3, r = v1 + v2
static inline void sp1_fdn_run_frames(sp1_fdn_t *st, const sp1_fdn_cfg_t *cfg,
                                      const float *send, float *lr, uint32_t frames)
{
    if (!frames) return;
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    SP1_ICODE(sp1_fdn_run_asm)(st, cfg, send, lr, frames);
#else
    const float g0 = cfg->g0, g1 = cfg->g1, g2 = cfg->g2, g3 = cfg->g3;
    const float keep = cfg->keep, wet = cfg->wet;
    float m0 = st->m0, m1 = st->m1, m2 = st->m2, m3 = st->m3;
    uint32_t rem = frames;
    while (rem) {
        const uint32_t p0 = st->p0, p1 = st->p1, p2 = st->p2, p3 = st->p3;
        const uint32_t nw = sp1_fdn_run(rem, SP1_FDN_D0 - p0, SP1_FDN_D1 - p1,
                                        SP1_FDN_D2 - p2, SP1_FDN_D3 - p3);
        float *d0 = st->d0 + p0, *d1 = st->d1 + p1;
        float *d2 = st->d2 + p2, *d3 = st->d3 + p3;
        st->p0 = sp1_fdn_next(p0, nw, SP1_FDN_D0);
        st->p1 = sp1_fdn_next(p1, nw, SP1_FDN_D1);
        st->p2 = sp1_fdn_next(p2, nw, SP1_FDN_D2);
        st->p3 = sp1_fdn_next(p3, nw, SP1_FDN_D3);
        for (uint32_t i = 0; i < nw; i++) {
            const float v0 = d0[i], v1 = d1[i], v2 = d2[i], v3 = d3[i];
            m0 = keep * m0 + v0;
            m1 = keep * m1 + v1;
            m2 = keep * m2 + v2;
            m3 = keep * m3 + v3;
            const float il = send[2U * i], ir = send[2U * i + 1U];
            const float t0 = m0 + m3, t3 = m0 - m3;
            const float t1 = m1 + m2, t2 = m1 - m2;
            d0[i] = (t0 + t1) * g0 + il;
            d1[i] = (t0 - t1) * g1 + ir;
            d2[i] = (t3 + t2) * g2 - ir;
            d3[i] = (t3 - t2) * g3 + il;
            lr[2U * i]      += (v0 + v3) * wet;
            lr[2U * i + 1U] += (v1 + v2) * wet;
        }
        send += 2U * nw;
        lr += 2U * nw;
        rem -= nw;
    }
    st->m0 = m0; st->m1 = m1; st->m2 = m2; st->m3 = m3;
#endif
}

#endif
