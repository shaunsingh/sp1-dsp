#ifndef SP1_INLINE_ASRC_H
#define SP1_INLINE_ASRC_H

#include "peq.h"
#include "hot.h"
#include <math.h>
#include <string.h>

static inline int32_t sp1_asrc_f32_to_q31(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    if ((bits & 0x7f800000U) == 0x7f800000U) return 0;
    if (x >= 1.0f) return 2147483647;
    if (x <= -1.0f) return -2147483647;
    return (int32_t)lrintf(x * 2147483647.0f);
}

static inline float sp1_asrc_q29_to_f32(int32_t q29)
{
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    float out;
    __asm__("vmov %0, %1\n\tvcvt.f32.s32 %0, %0, #29" : "=t"(out) : "r"(q29));
    return out;
#else
    return (float)q29 * (1.0f / 536870912.0f);
#endif
}

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FEATURE_DSP)
void sp1_asrc_dot_q31_asm(const int32_t *tp, const int32_t *xp,
                          int32_t f0, int32_t out2[2]);
uint32_t sp1_asrc_run_pairs_q31_asm(const int32_t *tp, const int32_t *xlr,
                                    float *out_lr, int32_t f0, int32_t df, uint32_t pairs);

static inline void sp1_asrc_dot_q31(const int32_t *tp, const int32_t *xp,
                                    int32_t f0, int32_t *out_l, int32_t *out_r)
{
    int32_t o[2];
    SP1_ICODE(sp1_asrc_dot_q31_asm)(tp, xp, f0, o);
    *out_l = o[0];
    *out_r = o[1];
}
#else
static inline int32_t sp1_smmlar(int32_t a, int32_t b, int32_t acc)
{
    int64_t prod = (int64_t)a * (int64_t)b;
    int64_t hi = (prod + 0x80000000LL) >> 32;
    return (int32_t)((int64_t)acc + hi);
}

static inline void sp1_asrc_dot_q31(const int32_t *tp, const int32_t *xp,
                                    int32_t f0, int32_t *out_l, int32_t *out_r)
{
    int32_t l0 = 0, r0 = 0;
    for (uint32_t k = 0U; k < SP1_ASRC_TAPS; k++) {
        int32_t c0 = sp1_smmlar(tp[2U * k + 1U], f0, tp[2U * k]);
        l0 = sp1_smmlar(xp[2U * k], c0, l0);
        r0 = sp1_smmlar(xp[2U * k + 1U], c0, r0);
    }
    *out_l = l0;
    *out_r = r0;
}

static inline void sp1_asrc_dot2_q31(const int32_t *tp, const int32_t *xp,
                                     int32_t f0, int32_t f1,
                                     int32_t *out_l0, int32_t *out_r0,
                                     int32_t *out_l1, int32_t *out_r1)
{
    int32_t l0 = 0, r0 = 0, l1 = 0, r1 = 0;
    for (uint32_t k = 0U; k < SP1_ASRC_TAPS; k++) {
        int32_t h0 = tp[2U * k];
        int32_t dh = tp[2U * k + 1U];
        int32_t c0 = sp1_smmlar(dh, f0, h0);
        int32_t c1 = sp1_smmlar(dh, f1, h0);
        l0 = sp1_smmlar(xp[2U * k], c0, l0);
        r0 = sp1_smmlar(xp[2U * k + 1U], c0, r0);
        l1 = sp1_smmlar(xp[2U * k + 2U], c1, l1);
        r1 = sp1_smmlar(xp[2U * k + 3U], c1, r1);
    }
    *out_l0 = l0;
    *out_r0 = r0;
    *out_l1 = l1;
    *out_r1 = r1;
}
#endif

#endif
