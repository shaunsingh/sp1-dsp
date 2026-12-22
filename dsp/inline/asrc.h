#ifndef SP1_INLINE_ASRC_H
#define SP1_INLINE_ASRC_H

#include "../peq.h"
#include <string.h>

static inline float sp1_asrc_finite(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7f800000U) == 0x7f800000U ? 0.0f : x;
}

static inline void sp1_asrc_push_stereo(sp1_dsp_pipeline_t *p, float l, float r)
{
    l = sp1_asrc_finite(l);
    r = sp1_asrc_finite(r);
    const uint32_t wr = p->asrc_wr;
    p->asrc_hist[0][wr] = l;
    p->asrc_hist[0][wr + SP1_ASRC_TAPS] = l;
    p->asrc_hist[1][wr] = r;
    p->asrc_hist[1][wr + SP1_ASRC_TAPS] = r;
    uint32_t next_wr = wr + 1U;
    if (next_wr >= SP1_ASRC_TAPS) next_wr = 0U;
    p->asrc_wr = next_wr;
}

static inline void sp1_asrc_dot(const float *h0, const float *dh,
                                const float *xl, const float *xr,
                                float frac, float *out_l, float *out_r)
{
    float acc_l = 0.0f;
    float acc_r = 0.0f;

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    // batch interpolation then alternate l/r accumulators to hide m4f raw latency
    // keep the expanded length visible to gcc for literal pool placement
#if defined(__clang__)
#pragma clang loop unroll(full)
#else
#pragma GCC unroll 7
#endif
    for (uint32_t k = 0U; k < SP1_ASRC_TAPS; k += 4U) {
        __asm__ volatile(
            "vldmia %[h0]!, {s4-s7}\n"
            "vldmia %[dh]!, {s8-s11}\n"
            "vldmia %[xl]!, {s12-s15}\n"
            "vldmia %[xr]!, {s16-s19}\n"
            "vmul.f32 s8,  s8,  %[frac]\n"
            "vmul.f32 s9,  s9,  %[frac]\n"
            "vmul.f32 s10, s10, %[frac]\n"
            "vmul.f32 s11, s11, %[frac]\n"
            "vadd.f32 s4, s4, s8\n"
            "vadd.f32 s5, s5, s9\n"
            "vadd.f32 s6, s6, s10\n"
            "vadd.f32 s7, s7, s11\n"
            "vmul.f32 s12, s12, s4\n"
            "vmul.f32 s16, s16, s4\n"
            "vmul.f32 s13, s13, s5\n"
            "vmul.f32 s17, s17, s5\n"
            "vadd.f32 %[l], %[l], s12\n"
            "vadd.f32 %[r], %[r], s16\n"
            "vadd.f32 %[l], %[l], s13\n"
            "vadd.f32 %[r], %[r], s17\n"
            "vmul.f32 s14, s14, s6\n"
            "vmul.f32 s18, s18, s6\n"
            "vmul.f32 s15, s15, s7\n"
            "vmul.f32 s19, s19, s7\n"
            "vadd.f32 %[l], %[l], s14\n"
            "vadd.f32 %[r], %[r], s18\n"
            "vadd.f32 %[l], %[l], s15\n"
            "vadd.f32 %[r], %[r], s19\n"
            : [h0] "+&r"(h0), [dh] "+&r"(dh), [xl] "+&r"(xl), [xr] "+&r"(xr),
              [l] "+&t"(acc_l), [r] "+&t"(acc_r)
            : [frac] "t"(frac)
            : "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11",
              "s12", "s13", "s14", "s15", "s16", "s17", "s18", "s19", "memory"
        );
    }
#else
    for (uint32_t k = 0U; k < SP1_ASRC_TAPS; k += 4U) {
        float c = h0[k] + frac * dh[k];
        acc_l += xl[k] * c;
        acc_r += xr[k] * c;
        c = h0[k + 1U] + frac * dh[k + 1U];
        acc_l += xl[k + 1U] * c;
        acc_r += xr[k + 1U] * c;
        c = h0[k + 2U] + frac * dh[k + 2U];
        acc_l += xl[k + 2U] * c;
        acc_r += xr[k + 2U] * c;
        c = h0[k + 3U] + frac * dh[k + 3U];
        acc_l += xl[k + 3U] * c;
        acc_r += xr[k + 3U] * c;
    }
#endif
    *out_l = acc_l;
    *out_r = acc_r;
}

#endif
