#include "atmos.h"
#include "inline/atmos.h"
#include "inline/fdn.h"
#include "../data/apple.h"

#include <math.h>
#include <string.h>

#define SP1_NOINLINE      __attribute__((noinline))
#define SP1_SQRT_HALF     0.70710678118f

#define SP1_PAIR(ipsi, c, gain, delay) \
    { &(ipsi), gain, (c).b, (c).hf * (c).g, (1.0f - (c).hf) * (c).g, delay }

static const sp1_hrtf_cfg_t front = SP1_PAIR(K_FL_IPSI_1BQ, K_FL_CNT_1P, 0.80f, 11U);
static const sp1_hrtf_cfg_t side = SP1_PAIR(K_SL_IPSI_1BQ, K_SL_CNT_1P, 0.60f, 34U);
static const sp1_hrtf_cfg_t rear = SP1_PAIR(K_BL_IPSI_1BQ, K_BL_CNT_1P, 0.62f, 17U);
static const sp1_hrtf_cfg_t height = SP1_PAIR(K_TFL_IPSI_1BQ, K_TFL_CNT_1P, 0.66f, 9U);

SP1_NOINLINE static void sp1_hrtf_pair_fast(sp1_atmos_pair_t *p, const sp1_hrtf_cfg_t *cfg,
                                           const int16_t *in, const sp1_at_bin_t *bin)
{
    sp1_hrtf_pair(p, cfg, in, bin, true);
}

SP1_NOINLINE static void sp1_hrtf_pair_f32(sp1_atmos_pair_t *p, const sp1_hrtf_cfg_t *cfg,
                                          const float *in, const sp1_at_bin_t *bin)
{
    sp1_hrtf_pair(p, cfg, in, bin, false);
}

static void sp1_flush_bq1(sp1_atmos_bq_state_t *st)
{
    st->s1 = sp1_at_flush(sp1_at_sanitize(st->s1));
    st->s2 = sp1_at_flush(sp1_at_sanitize(st->s2));
}

static void sp1_flush_pair(sp1_atmos_pair_t *p)
{
    sp1_flush_bq1(&p->left);
    sp1_flush_bq1(&p->right);
    p->lp_l = sp1_at_flush(sp1_at_sanitize(p->lp_l));
    p->lp_r = sp1_at_flush(sp1_at_sanitize(p->lp_r));
}

static void sp1_flush_all_states(sp1_atmos_state_t *s)
{
    sp1_flush_bq1(&s->bq_lfe);
    sp1_flush_bq1(&s->bq_fc);
    sp1_flush_pair(&s->front);
    sp1_flush_pair(&s->side);
    if (s->layout != SP1_LAYOUT_5_1) sp1_flush_pair(&s->aux);
    s->fdn_damp0 = sp1_at_flush(sp1_at_sanitize(s->fdn_damp0));
    s->fdn_damp1 = sp1_at_flush(sp1_at_sanitize(s->fdn_damp1));
    s->fdn_damp2 = sp1_at_flush(sp1_at_sanitize(s->fdn_damp2));
    s->fdn_damp3 = sp1_at_flush(sp1_at_sanitize(s->fdn_damp3));
}

static void sp1_apply_mode_params(sp1_atmos_state_t *s)
{
    float rt60_s = 0.30f, damp_c = 0.76f, wet = 0.25f, dry = 0.955f;
    switch (s->mode) {
    case SP1_ATMOS_OFF:  rt60_s = 0.0f;  wet = 0.0f;  dry = 1.0f;   break;
    case SP1_ATMOS_NEAR: rt60_s = 0.16f; damp_c = 0.85f; wet = 0.16f; dry = 0.985f; break;
    case SP1_ATMOS_FAR:  rt60_s = 0.48f; damp_c = 0.68f; wet = 0.35f; dry = 0.915f; break;
    default: break;
    }

    if (rt60_s > 0.01f) {
        const float k = -3.0f / (48000.0f * rt60_s);
        s->fdn_g0 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D0);
        s->fdn_g1 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D1);
        s->fdn_g2 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D2);
        s->fdn_g3 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D3);
    } else {
        s->fdn_g0 = s->fdn_g1 = s->fdn_g2 = s->fdn_g3 = 0.0f;
    }
    s->fdn_damp_c = damp_c;
    s->room_wet = wet;
    s->dry_trim = dry;
}

void sp1_atmos_init(sp1_atmos_state_t *s)
{
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->layout = SP1_LAYOUT_7_1;
    s->mode = SP1_ATMOS_MID;
    s->lfe_gain_db = 0.0f;
    s->lfe_gain_lin = 1.0f;
    sp1_apply_mode_params(s);
}

void sp1_atmos_set_layout(sp1_atmos_state_t *s, sp1_atmos_layout_t layout)
{
    if (!s || layout >= SP1_LAYOUT_COUNT || s->layout == layout) return;
    s->layout = layout;
    memset(&s->aux, 0, sizeof(s->aux));
    s->xfade_arm = true;
    s->xfade_pos = 0U;
}

void sp1_atmos_set_mode(sp1_atmos_state_t *s, sp1_atmos_binaural_mode_t mode)
{
    if (!s || mode >= SP1_ATMOS_MODE_COUNT || s->mode == mode) return;
    s->mode = mode;
    sp1_apply_mode_params(s);
    s->xfade_arm = true;
    s->xfade_pos = 0U;
}

void sp1_atmos_set_lfe_gain_db(sp1_atmos_state_t *s, float lfe_gain_db)
{
    if (!s) return;
    float g = sp1_at_sanitize(lfe_gain_db);
    if (g < -12.0f) g = -12.0f;
    else if (g > 12.0f) g = 12.0f;
    s->lfe_gain_db = g;
    s->lfe_gain_lin = powf(10.0f, g * (1.0f / 20.0f));
}

SP1_NOINLINE static uint32_t sp1_atmos_fdn_chunk(sp1_atmos_state_t *s, float *lr, uint32_t rem)
{
    const float g0 = s->fdn_g0, g1 = s->fdn_g1, g2 = s->fdn_g2, g3 = s->fdn_g3;
    const float damp = s->fdn_damp_c, wet = s->room_wet, dry = s->dry_trim;
    float m0 = s->fdn_damp0, m1 = s->fdn_damp1, m2 = s->fdn_damp2, m3 = s->fdn_damp3;
    const uint32_t p0 = s->fdn_p0, p1 = s->fdn_p1, p2 = s->fdn_p2, p3 = s->fdn_p3;
    const uint32_t no_wrap = sp1_fdn_run(rem, SP1_ATMOS_FDN_D0 - p0, SP1_ATMOS_FDN_D1 - p1,
                                         SP1_ATMOS_FDN_D2 - p2, SP1_ATMOS_FDN_D3 - p3);
    float *d0 = s->fdn_d0 + p0, *d1 = s->fdn_d1 + p1;
    float *d2 = s->fdn_d2 + p2, *d3 = s->fdn_d3 + p3;
    s->fdn_p0 = sp1_fdn_next(p0, no_wrap, SP1_ATMOS_FDN_D0);
    s->fdn_p1 = sp1_fdn_next(p1, no_wrap, SP1_ATMOS_FDN_D1);
    s->fdn_p2 = sp1_fdn_next(p2, no_wrap, SP1_ATMOS_FDN_D2);
    s->fdn_p3 = sp1_fdn_next(p3, no_wrap, SP1_ATMOS_FDN_D3);
    for (uint32_t i = 0; i < no_wrap; i++) {
        const float xl = lr[2U * i], xr = lr[2U * i + 1U];
        const float v0 = d0[i], v1 = d1[i], v2 = d2[i], v3 = d3[i];
        m0 += damp * (v0 - m0); m1 += damp * (v1 - m1);
        m2 += damp * (v2 - m2); m3 += damp * (v3 - m3);
        const float s01 = m0 + m1, d01 = m0 - m1, s23 = m2 + m3, d23 = m2 - m3;
        d0[i] = (s01 + s23) * g0 + xl * 0.50f;
        d1[i] = (d01 + d23) * g1 + xr * 0.50f;
        d2[i] = (s01 - s23) * g2 + (xl - xr) * 0.35f;
        d3[i] = (d01 - d23) * g3 + (xl + xr) * 0.32f;
        lr[2U * i] = xl * dry + (v0 + v2) * wet;
        lr[2U * i + 1U] = xr * dry + (v1 - v3) * wet;
    }
    s->fdn_damp0 = m0; s->fdn_damp1 = m1; s->fdn_damp2 = m2; s->fdn_damp3 = m3;
    return no_wrap;
}

static inline void sp1_atmos_downmix(sp1_atmos_state_t *s, const void *in,
                                     float *lr, size_t frames, bool pcm)
{
    sp1_atmos_bq_state_t lfe = s->bq_lfe;
    for (size_t i = 0; i < frames; i++) {
        const size_t k = i * SP1_ATMOS_MAX_CHANNELS;
        const float fc = sp1_at_sample(in, k + 2U, pcm) * SP1_SQRT_HALF;
        const float lf = sp1_at_bq(&lfe, &K_LFE_LPF, sp1_at_sample(in, k + 3U, pcm)) * s->lfe_gain_lin;
        float sl = sp1_at_sample(in, k + 4U, pcm), sr = sp1_at_sample(in, k + 5U, pcm);
        if (s->layout != SP1_LAYOUT_5_1) {
            sl += sp1_at_sample(in, k + 6U, pcm);
            sr += sp1_at_sample(in, k + 7U, pcm);
        }
        lr[2U * i] = sp1_at_sample(in, k, pcm) + fc + lf + sl * SP1_SQRT_HALF;
        lr[2U * i + 1U] = sp1_at_sample(in, k + 1U, pcm) + fc + lf + sr * SP1_SQRT_HALF;
    }
    s->bq_lfe = lfe;
    sp1_flush_bq1(&s->bq_lfe);
    sp1_at_apply_xfade(s, lr, frames);
}

static inline void sp1_atmos_render_chunk(sp1_atmos_state_t *s, const void *in,
                                          float *lr, uint32_t n, bool pcm)
{
    const sp1_at_bin_t bin = {lr, s->itd_wr, n};
    sp1_atmos_bq_state_t fc = s->bq_fc;
    for (uint32_t i = 0; i < n; i++) {
        const float x = sp1_at_sample(in, i * SP1_ATMOS_MAX_CHANNELS + 2U, pcm) * 0.68f;
        lr[2U * i] = lr[2U * i + 1U] = sp1_at_bq(&fc, &K_FC_1BQ, x);
    }
    s->bq_fc = fc;

    const bool back = s->layout == SP1_LAYOUT_7_1;
    const uint32_t sl = back ? 6U : 4U, aux = back ? 4U : 6U;
    const sp1_hrtf_cfg_t *cfg = back ? &rear : &height;
    if (pcm) {
        const int16_t *src = in;
        sp1_hrtf_pair_fast(&s->front, &front, src, &bin);
        sp1_hrtf_pair_fast(&s->side, &side, src + sl, &bin);
        if (s->layout != SP1_LAYOUT_5_1) sp1_hrtf_pair_fast(&s->aux, cfg, src + aux, &bin);
    } else {
        const float *src = in;
        sp1_hrtf_pair_f32(&s->front, &front, src, &bin);
        sp1_hrtf_pair_f32(&s->side, &side, src + sl, &bin);
        if (s->layout != SP1_LAYOUT_5_1) sp1_hrtf_pair_f32(&s->aux, cfg, src + aux, &bin);
    }
    s->itd_wr = (bin.wr + n) & (SP1_ATMOS_ITD_LEN - 1U);
    for (uint32_t pos = 0; pos < n; ) {
        pos += sp1_atmos_fdn_chunk(s, lr + 2U * pos, n - pos);
    }

    // coherent lfe bypasses the fdn
    sp1_atmos_bq_state_t lfe = s->bq_lfe;
    for (uint32_t i = 0; i < n; i++) {
        const float x = sp1_at_sample(in, i * SP1_ATMOS_MAX_CHANNELS + 3U, pcm);
        const float lv = sp1_at_bq(&lfe, &K_LFE_LPF, x) * s->lfe_gain_lin;
        lr[2U * i] += lv;
        lr[2U * i + 1U] += lv;
    }
    s->bq_lfe = lfe;
    sp1_at_apply_xfade(s, lr, n);
}

void sp1_atmos_process_f32_to_stereo(sp1_atmos_state_t *s, const float *in_8ch,
                                     float *out_lr, size_t frames)
{
    if (!s || !in_8ch || !out_lr || !frames) return;
    if (s->mode == SP1_ATMOS_OFF) {
        sp1_atmos_downmix(s, in_8ch, out_lr, frames, false);
        for (size_t i = 0; i < 2U * frames; i++) out_lr[i] = sp1_at_sanitize(out_lr[i]);
        return;
    }
    // float input may alias the stereo destination
    float lr[2U * SP1_ATMOS_ITD_LEN];
    while (frames != 0U) {
        const uint32_t room = SP1_ATMOS_ITD_LEN - s->itd_wr;
        const uint32_t n = frames < room ? (uint32_t)frames : room;
        sp1_atmos_render_chunk(s, in_8ch, lr, n, false);
        for (uint32_t i = 0; i < 2U * n; i++) out_lr[i] = sp1_at_sanitize(lr[i]);
        in_8ch += n * SP1_ATMOS_MAX_CHANNELS;
        out_lr += 2U * n;
        frames -= n;
    }
    sp1_flush_all_states(s);
}

void sp1_atmos_process_i16_to_stereo(sp1_atmos_state_t *s, const int16_t *in_8ch,
                                     float *out_lr, size_t frames)
{
    if (!s || !in_8ch || !out_lr || !frames) return;
    if (s->mode == SP1_ATMOS_OFF) {
        sp1_atmos_downmix(s, in_8ch, out_lr, frames, true);
        return;
    }
    while (frames != 0U) {
        const uint32_t room = SP1_ATMOS_ITD_LEN - s->itd_wr;
        const uint32_t n = frames < room ? (uint32_t)frames : room;
        sp1_atmos_render_chunk(s, in_8ch, out_lr, n, true);
        in_8ch += n * SP1_ATMOS_MAX_CHANNELS;
        out_lr += 2U * n;
        frames -= n;
    }
    sp1_flush_all_states(s);
}
