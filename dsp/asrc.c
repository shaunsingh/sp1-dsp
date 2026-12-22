#include "peq.h"
#include "inline/asrc.h"

#include <math.h>
#include <string.h>

#define SP1_ASRC_ONE_Q32   (1ULL << 32)
#define SP1_ASRC_PHASE_SH  (32U - 7U)
#define SP1_ASRC_FRAC_MASK ((1U << SP1_ASRC_PHASE_SH) - 1U)
#define SP1_ASRC_FRAC_INV  (1.0f / 33554432.0f)

_Static_assert(SP1_ASRC_PHASES == 128U, "q32 phase split requires 128 phases");
_Static_assert(SP1_ASRC_TAPS % 4U == 0U, "fir processes four taps per group");

void sp1_asrc_reset(sp1_dsp_pipeline_t *p)
{
    if (!p) return;
    memset(p->asrc_hist, 0, sizeof(p->asrc_hist));
    p->asrc_wr = 0U;
    p->asrc_phase_q32 = 0ULL;
    p->asrc_step_q32 = SP1_ASRC_ONE_Q32;
}

void sp1_asrc_set_ratio(sp1_dsp_pipeline_t *p, double ratio_in_over_out)
{
    if (!p || !isfinite(ratio_in_over_out)) return;
    if (ratio_in_over_out < 0.5) ratio_in_over_out = 0.5;
    else if (ratio_in_over_out > 2.0) ratio_in_over_out = 2.0;
    p->asrc_step_q32 = (uint64_t)llround(ratio_in_over_out * 4294967296.0);
}

size_t sp1_asrc_process_stereo(sp1_dsp_pipeline_t *p,
                               const float *in_lr, size_t in_frames,
                               float *out_lr, size_t max_out_frames,
                               size_t *in_consumed)
{
    if (in_consumed != NULL) *in_consumed = 0U;
    if (p == NULL || out_lr == NULL || max_out_frames == 0U) return 0U;
    if (in_frames > 0U && in_lr == NULL) return 0U;

    size_t consumed = 0U;
    size_t produced = 0U;
    uint64_t phase = p->asrc_phase_q32;
    const uint64_t step = p->asrc_step_q32;

    while (produced < max_out_frames) {
        while (phase >= SP1_ASRC_ONE_Q32) {
            if (consumed >= in_frames) goto done;
            sp1_asrc_push_stereo(p, in_lr[2U * consumed], in_lr[2U * consumed + 1U]);
            consumed++;
            phase -= SP1_ASRC_ONE_Q32;
        }

        const uint32_t phase_u32 = (uint32_t)phase;
        const uint32_t idx = phase_u32 >> SP1_ASRC_PHASE_SH;
        const float frac = (float)(phase_u32 & SP1_ASRC_FRAC_MASK) * SP1_ASRC_FRAC_INV;

        float acc_l, acc_r;
        sp1_asrc_dot(sp1_asrc_coeffs[idx], sp1_asrc_deltas[idx],
                     &p->asrc_hist[0][p->asrc_wr], &p->asrc_hist[1][p->asrc_wr],
                     frac, &acc_l, &acc_r);

        out_lr[2U * produced] = acc_l;
        out_lr[2U * produced + 1U] = acc_r;
        produced++;
        phase += step;
    }

done:
    p->asrc_phase_q32 = phase;
    if (in_consumed != NULL) *in_consumed = consumed;
    return produced;
}
