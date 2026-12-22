/*
 * SP-1 Polyphase Kaiser ASRC (dsp/asrc.c)
 *
 * Allocation-free stereo asynchronous sample-rate converter using a 32-tap
 * x 128-phase Kaiser-windowed sinc bank (beta=8.5, fc=0.97*Nyquist) with
 * linear phase interpolation. Double-write ring buffer keeps every inner
 * FIR dot product contiguous and branch-free for Cortex-M4F vfma.f32.
 */
#include "sp1_dsp_state.h"

#include <math.h>
#include <string.h>

#define SP1_ASRC_ONE_Q32   (1ULL << 32)
#define SP1_ASRC_PHASE_SH  (32U - 7U) /* 128 = 2^7 phases -> top 7 bits of Q0.32 */
#define SP1_ASRC_FRAC_MASK ((1U << SP1_ASRC_PHASE_SH) - 1U)
#define SP1_ASRC_FRAC_INV  (1.0f / 33554432.0f) /* 2^-25 */

void sp1_asrc_reset(sp1_dsp_pipeline_t *p)
{
    if (p == NULL) {
        return;
    }
    memset(p->asrc_hist, 0, sizeof(p->asrc_hist));
    p->asrc_wr = 0U;
    p->asrc_phase_q32 = 0ULL;
    p->asrc_step_q32 = SP1_ASRC_ONE_Q32;
}

void sp1_asrc_set_ratio(sp1_dsp_pipeline_t *p, double ratio_in_over_out)
{
    if (p == NULL || !isfinite(ratio_in_over_out)) {
        return;
    }
    /* Clamp safely around 1.0 to cover +/-2% drift well beyond +/-1000 ppm */
    if (ratio_in_over_out < 0.5) {
        ratio_in_over_out = 0.5;
    } else if (ratio_in_over_out > 2.0) {
        ratio_in_over_out = 2.0;
    }
    p->asrc_step_q32 = (uint64_t)llround(ratio_in_over_out * 4294967296.0);
}

static inline void sp1_asrc_push_stereo(sp1_dsp_pipeline_t *p, float l, float r)
{
    if (!isfinite(l)) {
        l = 0.0f;
    }
    if (!isfinite(r)) {
        r = 0.0f;
    }
    const uint32_t wr = p->asrc_wr;
    p->asrc_hist[0][wr] = l;
    p->asrc_hist[0][wr + SP1_ASRC_TAPS] = l;
    p->asrc_hist[1][wr] = r;
    p->asrc_hist[1][wr + SP1_ASRC_TAPS] = r;
    uint32_t next_wr = wr + 1U;
    if (next_wr >= SP1_ASRC_TAPS) {
        next_wr = 0U;
    }
    p->asrc_wr = next_wr;
}

size_t sp1_asrc_process_stereo(sp1_dsp_pipeline_t *p,
                               const float *in_lr, size_t in_frames,
                               float *out_lr, size_t max_out_frames,
                               size_t *in_consumed)
{
    if (in_consumed != NULL) {
        *in_consumed = 0U;
    }
    if (p == NULL || out_lr == NULL || max_out_frames == 0U) {
        return 0U;
    }
    if (in_frames > 0U && in_lr == NULL) {
        return 0U;
    }

    size_t consumed = 0U;
    size_t produced = 0U;
    uint64_t phase = p->asrc_phase_q32;
    const uint64_t step = p->asrc_step_q32;

    while (produced < max_out_frames) {
        /* Advance input ring until phase is in [0, 1.0) (Q32) */
        while (phase >= SP1_ASRC_ONE_Q32) {
            if (consumed >= in_frames) {
                goto done;
            }
            sp1_asrc_push_stereo(p, in_lr[2U * consumed], in_lr[2U * consumed + 1U]);
            consumed++;
            phase -= SP1_ASRC_ONE_Q32;
        }

        const uint32_t phase_u32 = (uint32_t)phase;
        const uint32_t idx = phase_u32 >> SP1_ASRC_PHASE_SH; /* 0..127 */
        const float frac = (float)(phase_u32 & SP1_ASRC_FRAC_MASK) * SP1_ASRC_FRAC_INV;

        const float *h0 = sp1_asrc_coeffs[idx];
        const float *dh = sp1_asrc_deltas[idx];
        const float *xl = &p->asrc_hist[0][p->asrc_wr];
        const float *xr = &p->asrc_hist[1][p->asrc_wr];

        float acc_l = 0.0f;
        float acc_r = 0.0f;

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
        {
            const float *ph0 = h0;
            const float *pdh = dh;
            const float *pxl = xl;
            const float *pxr = xr;
            uint32_t groups = SP1_ASRC_TAPS / 4U;
#define SP1_ASRC_GROUP4                                     \
    "vldmia %[ph0]!, {s4-s7}\n"                             \
    "vldmia %[pdh]!, {s8-s11}\n"                            \
    "vldmia %[pxl]!, {s12-s15}\n"                           \
    "vldmia %[pxr]!, {s16-s19}\n"                           \
    "vmul.f32 s8,  s8,  %[frac]\n"                          \
    "vadd.f32 s4,  s4,  s8\n"                               \
    "vmul.f32 s12, s12, s4\n"                               \
    "vadd.f32 %[accl], %[accl], s12\n"                      \
    "vmul.f32 s16, s16, s4\n"                               \
    "vadd.f32 %[accr], %[accr], s16\n"                      \
    "vmul.f32 s9,  s9,  %[frac]\n"                          \
    "vadd.f32 s5,  s5,  s9\n"                               \
    "vmul.f32 s13, s13, s5\n"                               \
    "vadd.f32 %[accl], %[accl], s13\n"                      \
    "vmul.f32 s17, s17, s5\n"                               \
    "vadd.f32 %[accr], %[accr], s17\n"                      \
    "vmul.f32 s10, s10, %[frac]\n"                          \
    "vadd.f32 s6,  s6,  s10\n"                              \
    "vmul.f32 s14, s14, s6\n"                               \
    "vadd.f32 %[accl], %[accl], s14\n"                      \
    "vmul.f32 s18, s18, s6\n"                               \
    "vadd.f32 %[accr], %[accr], s18\n"                      \
    "vmul.f32 s11, s11, %[frac]\n"                          \
    "vadd.f32 s7,  s7,  s11\n"                              \
    "vmul.f32 s15, s15, s7\n"                               \
    "vadd.f32 %[accl], %[accl], s15\n"                      \
    "vmul.f32 s19, s19, s7\n"                               \
    "vadd.f32 %[accr], %[accr], s19\n"

#if SP1_ASRC_TAPS == 28U
            (void)groups;
            __asm__ volatile(
                SP1_ASRC_GROUP4
                SP1_ASRC_GROUP4
                SP1_ASRC_GROUP4
                SP1_ASRC_GROUP4
                SP1_ASRC_GROUP4
                SP1_ASRC_GROUP4
                SP1_ASRC_GROUP4
                : [ph0] "+r"(ph0), [pdh] "+r"(pdh),
                  [pxl] "+r"(pxl), [pxr] "+r"(pxr),
                  [accl] "+t"(acc_l), [accr] "+t"(acc_r)
                : [frac] "t"(frac)
                : "s4", "s5", "s6", "s7",
                  "s8", "s9", "s10", "s11", "s12", "s13",
                  "s14", "s15", "s16", "s17", "s18", "s19"
            );
#else
            __asm__ volatile(
                "1:\n"
                SP1_ASRC_GROUP4
                "subs %[cnt], %[cnt], #1\n"
                "bne 1b\n"
                : [ph0] "+r"(ph0), [pdh] "+r"(pdh),
                  [pxl] "+r"(pxl), [pxr] "+r"(pxr),
                  [cnt] "+r"(groups),
                  [accl] "+t"(acc_l), [accr] "+t"(acc_r)
                : [frac] "t"(frac)
                : "s4", "s5", "s6", "s7",
                  "s8", "s9", "s10", "s11", "s12", "s13",
                  "s14", "s15", "s16", "s17", "s18", "s19", "cc"
            );
#endif
#undef SP1_ASRC_GROUP4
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

        out_lr[2U * produced] = acc_l;
        out_lr[2U * produced + 1U] = acc_r;
        produced++;
        phase += step;
    }

done:
    p->asrc_phase_q32 = phase;
    if (in_consumed != NULL) {
        *in_consumed = consumed;
    }
    return produced;
}
