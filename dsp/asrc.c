#include "peq.h"
#include "resample.h"
#include "data/polyphase.h"

#include <math.h>
#include <string.h>

#define SP1_ASRC_ONE_Q32   (1ULL << 32)
#define SP1_ASRC_PHASE_SH  (32U - 7U)
#define SP1_ASRC_FRAC_MASK ((1U << SP1_ASRC_PHASE_SH) - 1U)

_Static_assert(SP1_ASRC_PHASES == 128U, "q32 phase split requires 128 phases");
_Static_assert(SP1_ASRC_TAPS == 28U, "smmlar kernel expects 28 taps");

// 2-row (448 b) sram phase-row cache, 32 b alignment is part of the pair kernel contract
#if defined(__ZEPHYR__) || (defined(__ARM_ARCH_7EM__) && defined(__ARM_FEATURE_DSP))
__attribute__((aligned(32)))
static int32_t g_asrc_cache[2][SP1_ASRC_TAPS][2];
static uint8_t g_asrc_tag[2] = { 0xffU, 0xffU };
static uint8_t g_asrc_next;

static void sp1_asrc_cache_reset(void)
{
    g_asrc_tag[0] = 0xffU;
    g_asrc_tag[1] = 0xffU;
    g_asrc_next = 0U;
}

static inline const int32_t *sp1_asrc_row(uint32_t idx)
{
    if (g_asrc_tag[0] == idx) return &g_asrc_cache[0][0][0];
    if (g_asrc_tag[1] == idx) return &g_asrc_cache[1][0][0];
    const uint32_t slot = g_asrc_next;
    g_asrc_next ^= 1U;
    SP1_COPY(g_asrc_cache[slot], sp1_asrc_q30[idx], sizeof(g_asrc_cache[slot]));
    g_asrc_tag[slot] = (uint8_t)idx;
    return &g_asrc_cache[slot][0][0];
}
#else
static inline void sp1_asrc_cache_reset(void) {}
static inline const int32_t *sp1_asrc_row(uint32_t idx)
{
    return &sp1_asrc_q30[idx][0][0];
}
#endif

void sp1_asrc_reset(sp1_dsp_pipeline_t *p)
{
    sp1_asrc_cache_reset();
    if (!p) return;
    p->asrc_phase_q32 = 0ULL;
    p->asrc_step_q32 = SP1_ASRC_ONE_Q32;
}

void sp1_asrc_set_ratio_q32(sp1_dsp_pipeline_t *p, uint64_t step_q32)
{
    if (!p) return;
    if (step_q32 < (SP1_ASRC_ONE_Q32 >> 1)) step_q32 = SP1_ASRC_ONE_Q32 >> 1;
    else if (step_q32 > (SP1_ASRC_ONE_Q32 << 1)) step_q32 = SP1_ASRC_ONE_Q32 << 1;
    p->asrc_step_q32 = step_q32;
}

void sp1_asrc_set_ratio(sp1_dsp_pipeline_t *p, double ratio_in_over_out)
{
    if (!p || !isfinite(ratio_in_over_out)) return;
    if (ratio_in_over_out < 0.5) ratio_in_over_out = 0.5;
    else if (ratio_in_over_out > 2.0) ratio_in_over_out = 2.0;
    p->asrc_step_q32 = (uint64_t)llround(ratio_in_over_out * 4294967296.0);
}

SP1_RAMFUNC size_t sp1_asrc_process_q31(sp1_dsp_pipeline_t *p, const int32_t *xlr, size_t chunk,
                                        float *out_lr, size_t max_out_frames, size_t *in_consumed)
{
    if (in_consumed) *in_consumed = 0;
    if (!p || !xlr || !out_lr) return 0;
    const uint64_t step = p->asrc_step_q32;
    uint64_t phase = p->asrc_phase_q32;
    size_t produced = 0;
    size_t pos = 0U;

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FEATURE_DSP)
    // drift per output frame, pairs only exist while it stays inside one phase bin
    const int64_t drift = (int64_t)(step - SP1_ASRC_ONE_Q32);
    const bool pair_ok = drift > -(int64_t)SP1_ASRC_FRAC_MASK && drift < (int64_t)SP1_ASRC_FRAC_MASK;
#endif

    while (produced < max_out_frames) {
        while (phase >= SP1_ASRC_ONE_Q32) {
            if (pos >= chunk) goto done;
            pos++;
            phase -= SP1_ASRC_ONE_Q32;
        }

        const uint32_t phase0 = (uint32_t)phase;
        const uint32_t idx0 = phase0 >> SP1_ASRC_PHASE_SH;
        const int32_t *row = sp1_asrc_row(idx0);

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FEATURE_DSP)
        if (pair_ok && produced + 1U < max_out_frames && pos < chunk) {
            const uint32_t rem_out = (uint32_t)((max_out_frames - produced) >> 1);
            const uint32_t rem_in = (uint32_t)((chunk - pos) >> 1);
            const uint32_t max_pairs = rem_out < rem_in ? rem_out : rem_in;
            const uint32_t pairs = SP1_ICODE(sp1_asrc_run_pairs_q31_asm)(
                row, xlr + 2U * pos, out_lr + 2U * produced,
                (int32_t)((phase0 & SP1_ASRC_FRAC_MASK) << 6), (int32_t)((uint32_t)drift << 6), max_pairs);
            if (pairs > 0U) {
                produced += 2U * (size_t)pairs;
                phase += 2ULL * pairs * step;
                uint32_t used = (uint32_t)(phase >> 32);
                if (used > 2U * pairs) used = 2U * pairs;
                pos += used;
                phase -= (uint64_t)used << 32;
                continue;
            }
        }
#else
        if (produced + 1U < max_out_frames && pos < chunk) {
            const uint64_t p_next = phase + step;
            if (p_next >= SP1_ASRC_ONE_Q32 && p_next < (2ULL * SP1_ASRC_ONE_Q32)) {
                const uint32_t phase1 = (uint32_t)(p_next - SP1_ASRC_ONE_Q32);
                const uint32_t idx1 = phase1 >> SP1_ASRC_PHASE_SH;
                if (idx1 == idx0) {
                    const int32_t f0 = (int32_t)((phase0 & SP1_ASRC_FRAC_MASK) << 6);
                    const int32_t f1 = (int32_t)((phase1 & SP1_ASRC_FRAC_MASK) << 6);
                    int32_t l0, r0, l1, r1;
                    sp1_asrc_dot2_q31(row, xlr + 2U * pos, f0, f1, &l0, &r0, &l1, &r1);
                    out_lr[2U * produced] = sp1_asrc_q29_to_f32(l0);
                    out_lr[2U * produced + 1U] = sp1_asrc_q29_to_f32(r0);
                    out_lr[2U * produced + 2U] = sp1_asrc_q29_to_f32(l1);
                    out_lr[2U * produced + 3U] = sp1_asrc_q29_to_f32(r1);
                    produced += 2U;
                    pos++;
                    phase = (uint64_t)phase1 + step;
                    continue;
                }
            }
        }
#endif

        const int32_t f0 = (int32_t)((phase0 & SP1_ASRC_FRAC_MASK) << 6);
        int32_t l0, r0;
        sp1_asrc_dot_q31(row, xlr + 2U * pos, f0, &l0, &r0);
        out_lr[2U * produced] = sp1_asrc_q29_to_f32(l0);
        out_lr[2U * produced + 1U] = sp1_asrc_q29_to_f32(r0);
        produced++;
        phase += step;
    }

done:
    p->asrc_phase_q32 = phase;
    if (in_consumed) *in_consumed = pos;
    return produced;
}
