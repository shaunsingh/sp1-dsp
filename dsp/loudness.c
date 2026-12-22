#include "loudness.h"
#include "inline/loudness.h"
#include "../data/loudness.h"

#define SP1_DEFAULT_BLOCK_ALPHA 0.12f // tau ~= 10.4ms @ 64-frame/48khz blocks
#define SP1_RAMP_SETTLE_EPS     1e-4f

static void sp1_lerp_biquad(const sp1_loudness_biquad_t *a,
                            const sp1_loudness_biquad_t *b,
                            float t, sp1_loudness_biquad_t *out)
{
    out->b0 = sp1_loud_lerpf(a->b0, b->b0, t);
    out->b1 = sp1_loud_lerpf(a->b1, b->b1, t);
    out->b2 = sp1_loud_lerpf(a->b2, b->b2, t);
    out->a1 = sp1_loud_lerpf(a->a1, b->a1, t);
    out->a2 = sp1_loud_lerpf(a->a2, b->a2, t);
}

static void sp1_eval_lut(uint8_t mode, float att_db,
                         sp1_loudness_biquad_t *out_ls,
                         sp1_loudness_biquad_t *out_hs,
                         float *out_peak_db)
{
    const sp1_loudness_lut_entry_t *lut =
        (mode == (uint8_t)SP1_LOUDNESS_APPLE) ? k_lut_apple : k_lut_full;

    if (mode == (uint8_t)SP1_LOUDNESS_OFF || att_db <= 0.0f) {
        *out_ls = lut[0].ls;
        *out_hs = lut[0].hs;
        *out_peak_db = 0.0f;
        return;
    }

    float pos = sp1_loud_clampf(att_db, 0.0f, SP1_LOUDNESS_MAX_ATT_DB) * SP1_LUT_INV_STEP;
    uint32_t idx = (uint32_t)pos;
    if (idx >= SP1_LUT_SIZE - 1u) {
        *out_ls = lut[SP1_LUT_SIZE - 1u].ls;
        *out_hs = lut[SP1_LUT_SIZE - 1u].hs;
        *out_peak_db = lut[SP1_LUT_SIZE - 1u].peak_boost_db;
        return;
    }

    float frac = pos - (float)idx;
    sp1_lerp_biquad(&lut[idx].ls, &lut[idx + 1u].ls, frac, out_ls);
    sp1_lerp_biquad(&lut[idx].hs, &lut[idx + 1u].hs, frac, out_hs);
    *out_peak_db = sp1_loud_lerpf(lut[idx].peak_boost_db, lut[idx + 1u].peak_boost_db, frac);
}

static float sp1_max_biquad_delta(const sp1_loudness_biquad_t *a,
                                  const sp1_loudness_biquad_t *b)
{
    float m = sp1_loud_absf(a->b0 - b->b0);
    float d;
    if ((d = sp1_loud_absf(a->b1 - b->b1)) > m) m = d;
    if ((d = sp1_loud_absf(a->b2 - b->b2)) > m) m = d;
    if ((d = sp1_loud_absf(a->a1 - b->a1)) > m) m = d;
    if ((d = sp1_loud_absf(a->a2 - b->a2)) > m) m = d;
    return m;
}

static uint8_t sp1_sanitize_mode(sp1_loudness_mode_t mode)
{
    return (mode == SP1_LOUDNESS_APPLE || mode == SP1_LOUDNESS_FULL)
        ? (uint8_t)mode : (uint8_t)SP1_LOUDNESS_OFF;
}

static void sp1_recompute_targets(sp1_loudness_state_t *s, int immediate)
{
    float eff_att_db = 0.0f;
    if (s->mode != (uint8_t)SP1_LOUDNESS_OFF && s->volume_db < 0.0f) {
        float eff_vol_db = s->volume_db + (s->ref_spl_db - SP1_LOUDNESS_DEFAULT_REF_SPL_DB);
        if (eff_vol_db < 0.0f) eff_att_db = sp1_loud_clampf(-eff_vol_db, 0.0f, SP1_LOUDNESS_MAX_ATT_DB);
    }

    s->target_att_db = eff_att_db;
    sp1_eval_lut(s->mode, eff_att_db, &s->ls_target, &s->hs_target, &s->peak_boost_db);

    // zero-clip invariant: volume_db + makeup_preamp_db + peak_boost_db <= 0
    float excess = s->volume_db + s->peak_boost_db;
    s->makeup_preamp_db = (s->volume_db <= 0.0f && excess > 0.0f) ? -excess : 0.0f;

    if (immediate) {
        s->current_att_db = eff_att_db;
        s->ls = s->ls_target;
        s->hs = s->hs_target;
        s->ramping = 0u;
        s->bypass_active = (s->mode == (uint8_t)SP1_LOUDNESS_OFF || eff_att_db <= 0.0f) ? 1u : 0u;
    } else if (sp1_max_biquad_delta(&s->ls, &s->ls_target) > SP1_RAMP_SETTLE_EPS ||
               sp1_max_biquad_delta(&s->hs, &s->hs_target) > SP1_RAMP_SETTLE_EPS ||
               sp1_loud_absf(s->current_att_db - s->target_att_db) > 0.01f) {
        s->ramping = 1u;
        s->bypass_active = 0u;
    }
}

void sp1_loudness_init(sp1_loudness_state_t *s, sp1_loudness_mode_t mode, float ref_spl_db)
{
    if (s == NULL) return;
    s->z1_ls[0] = s->z2_ls[0] = s->z1_ls[1] = s->z2_ls[1] = 0.0f;
    s->z1_hs[0] = s->z2_hs[0] = s->z1_hs[1] = s->z2_hs[1] = 0.0f;
    s->mode = sp1_sanitize_mode(mode);
    s->ref_spl_db = sp1_loud_is_finitef(ref_spl_db)
        ? sp1_loud_clampf(ref_spl_db, SP1_LOUDNESS_MIN_REF_SPL_DB, SP1_LOUDNESS_MAX_REF_SPL_DB)
        : SP1_LOUDNESS_DEFAULT_REF_SPL_DB;
    s->volume_db = 0.0f;
    s->coeff_alpha = SP1_DEFAULT_BLOCK_ALPHA;
    s->reserved = 0u;
    sp1_recompute_targets(s, 1);
}

void sp1_loudness_reset(sp1_loudness_state_t *s)
{
    if (s == NULL) return;
    s->z1_ls[0] = s->z2_ls[0] = s->z1_ls[1] = s->z2_ls[1] = 0.0f;
    s->z1_hs[0] = s->z2_hs[0] = s->z1_hs[1] = s->z2_hs[1] = 0.0f;
    sp1_recompute_targets(s, 1);
}

void sp1_loudness_set_mode(sp1_loudness_state_t *s, sp1_loudness_mode_t mode)
{
    if (s == NULL) return;
    uint8_t next = sp1_sanitize_mode(mode);
    if (next == s->mode) return;
    s->mode = next;
    sp1_recompute_targets(s, 0);
}

void sp1_loudness_set_ref_spl(sp1_loudness_state_t *s, float ref_spl_db)
{
    if (s == NULL || !sp1_loud_is_finitef(ref_spl_db)) return;
    s->ref_spl_db = sp1_loud_clampf(ref_spl_db, SP1_LOUDNESS_MIN_REF_SPL_DB, SP1_LOUDNESS_MAX_REF_SPL_DB);
    sp1_recompute_targets(s, 0);
}

void sp1_loudness_update(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db)
{
    if (s == NULL) {
        if (out_makeup_preamp_db != NULL) *out_makeup_preamp_db = 0.0f;
        return;
    }
    if (sp1_loud_is_finitef(volume_db)) s->volume_db = sp1_loud_clampf(volume_db, -120.0f, 12.0f);
    sp1_recompute_targets(s, 0);
    if (out_makeup_preamp_db != NULL) *out_makeup_preamp_db = s->makeup_preamp_db;
}

void sp1_loudness_update_immediate(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db)
{
    if (s == NULL) {
        if (out_makeup_preamp_db != NULL) *out_makeup_preamp_db = 0.0f;
        return;
    }
    if (sp1_loud_is_finitef(volume_db)) s->volume_db = sp1_loud_clampf(volume_db, -120.0f, 12.0f);
    sp1_recompute_targets(s, 1);
    if (out_makeup_preamp_db != NULL) *out_makeup_preamp_db = s->makeup_preamp_db;
}

float sp1_loudness_get_peak_boost_db(const sp1_loudness_state_t *s) { return s ? s->peak_boost_db : 0.0f; }
float sp1_loudness_get_current_att_db(const sp1_loudness_state_t *s) { return s ? s->current_att_db : 0.0f; }
float sp1_loudness_get_makeup_preamp_db(const sp1_loudness_state_t *s) { return s ? s->makeup_preamp_db : 0.0f; }

void sp1_loudness_get_coeffs(const sp1_loudness_state_t *s,
                             sp1_loudness_biquad_t *out_ls,
                             sp1_loudness_biquad_t *out_hs)
{
    if (s == NULL) return;
    if (out_ls != NULL) *out_ls = s->ls;
    if (out_hs != NULL) *out_hs = s->hs;
}

static sp1_loudness_biquad_t sp1_ramp_step(const sp1_loudness_biquad_t *start,
                                            const sp1_loudness_biquad_t *end,
                                            float inv_n)
{
    return (sp1_loudness_biquad_t){
        (end->b0 - start->b0) * inv_n,
        (end->b1 - start->b1) * inv_n,
        (end->b2 - start->b2) * inv_n,
        (end->a1 - start->a1) * inv_n,
        (end->a2 - start->a2) * inv_n,
    };
}

static __attribute__((noinline)) void sp1_loud_process_ramp(
    sp1_loudness_state_t *s, const float *in, float *out, size_t num_frames)
{
    const float alpha = s->coeff_alpha;
    sp1_loudness_biquad_t ls_end, hs_end;
    sp1_lerp_biquad(&s->ls, &s->ls_target, alpha, &ls_end);
    sp1_lerp_biquad(&s->hs, &s->hs_target, alpha, &hs_end);
    s->current_att_db = sp1_loud_lerpf(s->current_att_db, s->target_att_db, alpha);

    const float inv_n = 1.0f / (float)num_frames;
    const sp1_loudness_biquad_t ls_step = sp1_ramp_step(&s->ls, &ls_end, inv_n);
    const sp1_loudness_biquad_t hs_step = sp1_ramp_step(&s->hs, &hs_end, inv_n);
    sp1_loud_filter(s, in, out, num_frames, &ls_step, &hs_step);
    s->ls = ls_end;
    s->hs = hs_end;

    if (sp1_max_biquad_delta(&s->ls, &s->ls_target) <= SP1_RAMP_SETTLE_EPS &&
        sp1_max_biquad_delta(&s->hs, &s->hs_target) <= SP1_RAMP_SETTLE_EPS &&
        sp1_loud_absf(s->current_att_db - s->target_att_db) <= 0.01f) {
        s->ls = s->ls_target;
        s->hs = s->hs_target;
        s->current_att_db = s->target_att_db;
        s->ramping = 0u;
        if (s->mode == (uint8_t)SP1_LOUDNESS_OFF || s->target_att_db <= 0.0f) {
            s->bypass_active = 1u;
            s->z1_ls[0] = s->z2_ls[0] = s->z1_ls[1] = s->z2_ls[1] = 0.0f;
            s->z1_hs[0] = s->z2_hs[0] = s->z1_hs[1] = s->z2_hs[1] = 0.0f;
        }
    }
}

void sp1_loudness_process_f32(sp1_loudness_state_t *s,
                              const float *in, float *out, size_t num_frames)
{
    if (s == NULL || in == NULL || out == NULL || num_frames == 0u) return;

    if (s->ramping != 0u) {
        sp1_loud_process_ramp(s, in, out, num_frames);
        return;
    }
    if (s->bypass_active != 0u) {
        if (in != out) {
            const size_t n = num_frames * 2u;
            for (size_t i = 0u; i < n; ++i) out[i] = in[i];
        }
        return;
    }

    sp1_loud_filter(s, in, out, num_frames, NULL, NULL);
}
