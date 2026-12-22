/*
 * SP-1 Pure Allocation-Free Cortex-M4F 8-Channel Atmos Binaural Renderer
 *
 * Default HRTF bank: Compact Cortex-M4F IIR filters (1-biquad ipsi + 1-pole
 * delta contra head-shadow) fitted directly to empirically captured Apple macOS
 * AVAudioEnvironmentNode HRTFHQ (48 kHz) from specs/apple_hrtf_iir_fit.h
 * (TASK-14):
 *   - TFL/TFR ipsi: 1.11 dB RMSE   SL/SR ipsi: 1.91 dB RMSE
 *   - FL/FR ipsi:   2.05 dB RMSE   BL/BR ipsi: 2.17 dB RMSE
 *   - FC:           2.38 dB RMSE   Contra 1-poles: 2.19 - 3.11 dB RMSE
 *
 * Full 2-biquad Apple HRTFHQ table remains bundled in dsp/apple_hrtf_iir_fit.h
 * (1.16 dB mean RMSE, ~42.4k cyc/block when CS42L42 HW EQ offloads SW PEQ).
 *
 * Architecture:
 *   - Runs 8-ch -> 2-ch binaural BEFORE the 2-ch ASRC, saving ~80,000 cyc/block.
 *   - Coherent 120 Hz 2nd-order Butterworth LFE LPF (bypasses FDN, IACC = 1.0).
 *   - Shared 4-line orthogonal Hadamard FDN room (Dolby Near/Mid/Far RT60).
 */
#include "atmos_binaural.h"
#include "apple_hrtf_iir_fit.h"

#include <math.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define SP1_NOINLINE __attribute__((noinline))
#define SP1_INLINE   static inline __attribute__((always_inline))
#else
#define SP1_NOINLINE
#define SP1_INLINE   static inline
#endif

#define SP1_ATMOS_CHUNK        16U
#define SP1_INV_I16_SCALE      (1.0f / 32768.0f)
#define SP1_SQRT_HALF          0.70710678118f
#define SP1_DENORM_TINY        1.0e-20f

/* 120 Hz 2nd-order Butterworth LFE LPF @ 48 kHz (-24.81 dB @ 500 Hz) */
static const sp1_biquad_f32_t K_LFE_LPF = {
    0.0000610062f, 0.0001220124f, 0.0000610062f, +1.9777864838f, -0.9780305085f
};

/* Compact Apple HRTFHQ-fitted 1-biquad ipsilateral filters (negated feedback) */
static const sp1_biquad_f32_t K_FC_1BQ = {
    0.6949847f, -1.1254649f, 0.5653520f, 1.6775764f, -0.8786113f
};
static const sp1_biquad_f32_t K_FL_IPSI_1BQ = {
    1.2087524f, -0.3635703f, 0.7685680f, -0.0824301f, -0.6310706f
};
static const sp1_biquad_f32_t K_SL_IPSI_1BQ = {
    1.1040770f, -1.8375092f, 0.9159649f, 1.6481301f, -0.8245386f
};
static const sp1_biquad_f32_t K_BL_IPSI_1BQ = {
    0.8365095f, -1.4794515f, 0.7553492f, 1.7881239f, -0.9080399f
};
static const sp1_biquad_f32_t K_TFL_IPSI_1BQ = {
    0.8617904f, -0.8179683f, 0.1692310f, 1.1724136f, -0.4777877f
};

/* Compact Apple HRTFHQ-fitted 1-pole delta contralateral head-shadow filters */
typedef struct {
    float g;   /* broadband scale */
    float b;   /* 1-pole delta LPF coeff (y += b*(x - y)) */
    float hf;  /* high-frequency shelf blend [0..1] */
} sp1_1pole_hs_t;

static const sp1_1pole_hs_t K_FL_CNT_1P  = { 0.5516648f, 0.3106730f, 0.3511290f };
static const sp1_1pole_hs_t K_SL_CNT_1P  = { 0.7592238f, 0.0936162f, 0.0054630f };
static const sp1_1pole_hs_t K_BL_CNT_1P  = { 0.5092159f, 0.1774235f, 0.0000000f };
static const sp1_1pole_hs_t K_TFL_CNT_1P = { 0.5147564f, 0.4248813f, 0.1248837f };

/* Per-channel broadband loudness normalization weights */
#define K_G_FL       0.80f
#define K_G_SL       0.60f
#define K_G_BL       0.62f
#define K_G_TFL      0.66f
#define K_G_FC       0.68f

/* Integer-sample ITD delay taps calibrated against Apple macOS HRTFHQ @ 48 kHz
 * (compensating each channel's minimum-phase group delay; max quantization
 * error is +-0.5 sample = +-10.4 us, well below the ~20-30 us human ITD JND). */
#define K_ITD_FL_I   11U
#define K_ITD_SL_I   34U
#define K_ITD_BL_I   17U
#define K_ITD_TFL_I  9U

/* --------------------------------------------------------------------------
 * Fast inline helpers (IEEE-754 exponent check avoids libc isnan/isinf calls)
 * -------------------------------------------------------------------------- */
SP1_INLINE float sp1_sanitize(float x)
{
    uint32_t u;
    memcpy(&u, &x, sizeof(u));
    if ((u & 0x7F800000U) == 0x7F800000U) {
        return 0.0f;
    }
    if ((u & 0x7F800000U) == 0U) {
        return 0.0f;
    }
    return x;
}

SP1_INLINE float sp1_flush_tiny(float x)
{
    return (fabsf(x) < SP1_DENORM_TINY) ? 0.0f : x;
}

/* Zero-spill single-channel 1-biquad ipsi + 1-pole delta contra + ITD.
 * Splitting L and R keeps live floats <= 10 inside Cortex-M4F s0-s15. */
SP1_INLINE void sp1_hrtf_chan_fast(sp1_atmos_bq_state_t *ipsi,
                                   float *cnt_lp,
                                   float b0, float b1, float b2,
                                   float a1, float a2,
                                   float cg, float cb, float chf, float clp_w,
                                   const float *in,
                                   float *itd_buf,
                                   uint32_t wr,
                                   uint32_t mask,
                                   uint32_t itd_i,
                                   float *bin_ipsi,
                                   float *bin_cnt,
                                   uint32_t n)
{
    float s1 = ipsi->s1, s2 = ipsi->s2;
    float m = *cnt_lp;
    const float gh = chf * cg;
    const float gl = clp_w * cg;
    uint32_t rd = (wr - itd_i) & mask;

    if (wr + n <= (mask + 1U) && rd + n <= (mask + 1U)) {
        for (uint32_t i = 0U; i < n; i++) {
            const float x = in[i];
            const float y = b0 * x + s1;
            s1 = b1 * x + a1 * y + s2;
            s2 = b2 * x + a2 * y;
            bin_ipsi[i] += y;

            m += cb * (x - m);
            itd_buf[wr++] = x * gh + m * gl;
            bin_cnt[i] += itd_buf[rd++];
        }
    } else {
        for (uint32_t i = 0U; i < n; i++) {
            const float x = in[i];
            const float y = b0 * x + s1;
            s1 = b1 * x + a1 * y + s2;
            s2 = b2 * x + a2 * y;
            bin_ipsi[i] += y;

            m += cb * (x - m);
            itd_buf[wr] = x * gh + m * gl;
            bin_cnt[i] += itd_buf[rd];
            wr = (wr + 1U) & mask;
            rd = (rd + 1U) & mask;
        }
    }

    ipsi->s1 = s1;
    ipsi->s2 = s2;
    *cnt_lp = m;
}

SP1_NOINLINE static void sp1_hrtf_pair_fast(sp1_atmos_bq_state_t *ipsi_l,
                                            sp1_atmos_bq_state_t *ipsi_r,
                                            float *cnt_lp_l,
                                            float *cnt_lp_r,
                                            const sp1_biquad_f32_t *ci,
                                            const sp1_1pole_hs_t *cc,
                                            const float *in_l,
                                            const float *in_r,
                                            float *itd_l,
                                            float *itd_r,
                                            uint32_t *wr_ptr,
                                            uint32_t mask,
                                            uint32_t itd_i,
                                            float *bin_l,
                                            float *bin_r,
                                            uint32_t n)
{
    const float b0 = ci->b0, b1 = ci->b1, b2 = ci->b2;
    const float a1 = ci->a1_neg, a2 = ci->a2_neg;
    const float cg = cc->g, cb = cc->b, chf = cc->hf;
    const float clp_w = 1.0f - chf;
    const uint32_t wr = *wr_ptr;

    sp1_hrtf_chan_fast(ipsi_l, cnt_lp_l, b0, b1, b2, a1, a2, cg, cb, chf, clp_w,
                       in_l, itd_l, wr, mask, itd_i, bin_l, bin_r, n);
    sp1_hrtf_chan_fast(ipsi_r, cnt_lp_r, b0, b1, b2, a1, a2, cg, cb, chf, clp_w,
                       in_r, itd_r, wr, mask, itd_i, bin_r, bin_l, n);

    *wr_ptr = (wr + n) & mask;
}

static void sp1_flush_bq1(sp1_atmos_bq_state_t *st)
{
    st->s1 = sp1_flush_tiny(sp1_sanitize(st->s1));
    st->s2 = sp1_flush_tiny(sp1_sanitize(st->s2));
}

static void sp1_flush_all_states(sp1_atmos_state_t *s)
{
    sp1_flush_bq1(&s->bq_lfe);
    sp1_flush_bq1(&s->bq_fc[0]);
    sp1_flush_bq1(&s->bq_fl_ipsi_l[0]);
    sp1_flush_bq1(&s->bq_fl_ipsi_r[0]);
    sp1_flush_bq1(&s->bq_sl_ipsi_l[0]);
    sp1_flush_bq1(&s->bq_sl_ipsi_r[0]);
    sp1_flush_bq1(&s->bq_aux_ipsi_l[0]);
    sp1_flush_bq1(&s->bq_aux_ipsi_r[0]);
    s->bq_fl_cnt_l[0].s1  = sp1_flush_tiny(sp1_sanitize(s->bq_fl_cnt_l[0].s1));
    s->bq_fl_cnt_r[0].s1  = sp1_flush_tiny(sp1_sanitize(s->bq_fl_cnt_r[0].s1));
    s->bq_sl_cnt_l[0].s1  = sp1_flush_tiny(sp1_sanitize(s->bq_sl_cnt_l[0].s1));
    s->bq_sl_cnt_r[0].s1  = sp1_flush_tiny(sp1_sanitize(s->bq_sl_cnt_r[0].s1));
    s->bq_aux_cnt_l[0].s1 = sp1_flush_tiny(sp1_sanitize(s->bq_aux_cnt_l[0].s1));
    s->bq_aux_cnt_r[0].s1 = sp1_flush_tiny(sp1_sanitize(s->bq_aux_cnt_r[0].s1));
    s->fdn_damp0 = sp1_flush_tiny(sp1_sanitize(s->fdn_damp0));
    s->fdn_damp1 = sp1_flush_tiny(sp1_sanitize(s->fdn_damp1));
    s->fdn_damp2 = sp1_flush_tiny(sp1_sanitize(s->fdn_damp2));
    s->fdn_damp3 = sp1_flush_tiny(sp1_sanitize(s->fdn_damp3));
}

static void sp1_clear_aux_states(sp1_atmos_state_t *s)
{
    memset(s->bq_aux_ipsi_l, 0, sizeof(s->bq_aux_ipsi_l));
    memset(s->bq_aux_ipsi_r, 0, sizeof(s->bq_aux_ipsi_r));
    memset(s->bq_aux_cnt_l, 0, sizeof(s->bq_aux_cnt_l));
    memset(s->bq_aux_cnt_r, 0, sizeof(s->bq_aux_cnt_r));
    memset(s->itd_aux_l, 0, sizeof(s->itd_aux_l));
    memset(s->itd_aux_r, 0, sizeof(s->itd_aux_r));
}

/* Compute exact orthogonal Hadamard pre-scaled gains g_i = 0.5 * 10^(-3 * D_i / (fs * RT60)).
 * Note: delta-form damping m += damp*(v - m): larger damp = brighter / longer HF tail. */
static void sp1_apply_mode_params(sp1_atmos_state_t *s)
{
    float rt60_s = 0.0f;
    float damp_c = 0.72f;
    float wet = 0.0f;
    float dry = 1.0f;

    switch (s->mode) {
        case SP1_ATMOS_OFF:
            rt60_s = 0.0f;
            wet = 0.0f;
            dry = 1.0f;
            break;
        case SP1_ATMOS_NEAR:
            rt60_s = 0.16f;
            damp_c = 0.85f;
            wet = 0.16f;
            dry = 0.985f;
            break;
        case SP1_ATMOS_MID:
            rt60_s = 0.30f;
            damp_c = 0.76f;
            wet = 0.25f;
            dry = 0.955f;
            break;
        case SP1_ATMOS_FAR:
            rt60_s = 0.48f;
            damp_c = 0.68f;
            wet = 0.35f;
            dry = 0.915f;
            break;
        default:
            rt60_s = 0.30f;
            damp_c = 0.76f;
            wet = 0.25f;
            dry = 0.955f;
            break;
    }

    if (rt60_s > 0.01f) {
        const float k = -3.0f / (48000.0f * rt60_s);
        s->fdn_g0 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D0);
        s->fdn_g1 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D1);
        s->fdn_g2 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D2);
        s->fdn_g3 = 0.5f * powf(10.0f, k * (float)SP1_ATMOS_FDN_D3);
    } else {
        s->fdn_g0 = 0.0f;
        s->fdn_g1 = 0.0f;
        s->fdn_g2 = 0.0f;
        s->fdn_g3 = 0.0f;
    }
    s->fdn_damp_c = damp_c;
    s->room_wet = wet;
    s->dry_trim = dry;
}

/* --------------------------------------------------------------------------
 * Public control API
 * -------------------------------------------------------------------------- */
void sp1_atmos_init(sp1_atmos_state_t *s)
{
    if (s == NULL) {
        return;
    }
    memset(s, 0, sizeof(*s));
    s->layout = SP1_LAYOUT_7_1;
    s->mode = SP1_ATMOS_MID;
    s->lfe_gain_db = 0.0f;
    s->lfe_gain_lin = 1.0f;
    sp1_apply_mode_params(s);
}

void sp1_atmos_set_layout(sp1_atmos_state_t *s, sp1_atmos_layout_t layout)
{
    if (s == NULL || layout >= SP1_LAYOUT_COUNT) {
        return;
    }
    if (s->layout != layout) {
        s->layout = layout;
        sp1_clear_aux_states(s);
        s->xfade_arm = true;
        s->xfade_pos = 0U;
    }
}

void sp1_atmos_set_mode(sp1_atmos_state_t *s, sp1_atmos_binaural_mode_t mode)
{
    if (s == NULL || mode >= SP1_ATMOS_MODE_COUNT) {
        return;
    }
    if (s->mode != mode) {
        s->mode = mode;
        sp1_apply_mode_params(s);
        s->xfade_arm = true;
        s->xfade_pos = 0U;
    }
}

void sp1_atmos_set_lfe_gain_db(sp1_atmos_state_t *s, float lfe_gain_db)
{
    if (s == NULL) {
        return;
    }
    float g = sp1_sanitize(lfe_gain_db);
    if (g < -12.0f) {
        g = -12.0f;
    } else if (g > 12.0f) {
        g = 12.0f;
    }
    s->lfe_gain_db = g;
    s->lfe_gain_lin = powf(10.0f, g * (1.0f / 20.0f));
}

/* --------------------------------------------------------------------------
 * Stage 2: Shared 4-line orthogonal Hadamard FDN (no-wrap chunk fast path)
 * -------------------------------------------------------------------------- */
SP1_NOINLINE static void sp1_atmos_fdn_chunk(sp1_atmos_state_t *s,
                                             const float *in_l,
                                             const float *in_r,
                                             float *out_l,
                                             float *out_r,
                                             uint32_t n)
{
    const float g0 = s->fdn_g0;
    const float g1 = s->fdn_g1;
    const float g2 = s->fdn_g2;
    const float g3 = s->fdn_g3;
    const float damp = s->fdn_damp_c;
    const float wet = s->room_wet;
    const float dry = s->dry_trim;

    float m0 = s->fdn_damp0;
    float m1 = s->fdn_damp1;
    float m2 = s->fdn_damp2;
    float m3 = s->fdn_damp3;

    uint32_t p0 = s->fdn_p0;
    uint32_t p1 = s->fdn_p1;
    uint32_t p2 = s->fdn_p2;
    uint32_t p3 = s->fdn_p3;

    float *d0 = s->fdn_d0;
    float *d1 = s->fdn_d1;
    float *d2 = s->fdn_d2;
    float *d3 = s->fdn_d3;

    if ((p0 + n <= SP1_ATMOS_FDN_D0) &&
        (p1 + n <= SP1_ATMOS_FDN_D1) &&
        (p2 + n <= SP1_ATMOS_FDN_D2) &&
        (p3 + n <= SP1_ATMOS_FDN_D3)) {
        for (uint32_t i = 0U; i < n; i++) {
            const float xl = in_l[i];
            const float xr = in_r[i];

            const float v0 = d0[p0];
            const float v1 = d1[p1];
            const float v2 = d2[p2];
            const float v3 = d3[p3];

            m0 += damp * (v0 - m0);
            m1 += damp * (v1 - m1);
            m2 += damp * (v2 - m2);
            m3 += damp * (v3 - m3);

            const float s01 = m0 + m1;
            const float d01 = m0 - m1;
            const float s23 = m2 + m3;
            const float d23 = m2 - m3;

            d0[p0++] = (s01 + s23) * g0 + xl * 0.50f;
            d1[p1++] = (d01 + d23) * g1 + xr * 0.50f;
            d2[p2++] = (s01 - s23) * g2 + (xl - xr) * 0.35f;
            d3[p3++] = (d01 - d23) * g3 + (xl + xr) * 0.32f;

            out_l[i] = xl * dry + (v0 + v2) * wet;
            out_r[i] = xr * dry + (v1 - v3) * wet;
        }
        if (p0 == SP1_ATMOS_FDN_D0) p0 = 0U;
        if (p1 == SP1_ATMOS_FDN_D1) p1 = 0U;
        if (p2 == SP1_ATMOS_FDN_D2) p2 = 0U;
        if (p3 == SP1_ATMOS_FDN_D3) p3 = 0U;
    } else {
        for (uint32_t i = 0U; i < n; i++) {
            const float xl = in_l[i];
            const float xr = in_r[i];

            const float v0 = d0[p0];
            const float v1 = d1[p1];
            const float v2 = d2[p2];
            const float v3 = d3[p3];

            m0 += damp * (v0 - m0);
            m1 += damp * (v1 - m1);
            m2 += damp * (v2 - m2);
            m3 += damp * (v3 - m3);

            const float s01 = m0 + m1;
            const float d01 = m0 - m1;
            const float s23 = m2 + m3;
            const float d23 = m2 - m3;

            d0[p0] = (s01 + s23) * g0 + xl * 0.50f;
            d1[p1] = (d01 + d23) * g1 + xr * 0.50f;
            d2[p2] = (s01 - s23) * g2 + (xl - xr) * 0.35f;
            d3[p3] = (d01 - d23) * g3 + (xl + xr) * 0.32f;

            if (++p0 == SP1_ATMOS_FDN_D0) p0 = 0U;
            if (++p1 == SP1_ATMOS_FDN_D1) p1 = 0U;
            if (++p2 == SP1_ATMOS_FDN_D2) p2 = 0U;
            if (++p3 == SP1_ATMOS_FDN_D3) p3 = 0U;

            out_l[i] = xl * dry + (v0 + v2) * wet;
            out_r[i] = xr * dry + (v1 - v3) * wet;
        }
    }

    s->fdn_p0 = p0;
    s->fdn_p1 = p1;
    s->fdn_p2 = p2;
    s->fdn_p3 = p3;
    s->fdn_damp0 = m0;
    s->fdn_damp1 = m1;
    s->fdn_damp2 = m2;
    s->fdn_damp3 = m3;
}

/* Click-free linear-ramp offset crossfade applied across 64 frames on switches */
SP1_INLINE void sp1_apply_xfade(sp1_atmos_state_t *s, float *out_l, float *out_r, uint32_t n)
{
    if (!s->xfade_arm && s->xfade_pos == 0U) {
        s->last_l = out_l[n - 1U];
        s->last_r = out_r[n - 1U];
        return;
    }
    for (uint32_t i = 0U; i < n; i++) {
        if (s->xfade_arm) {
            s->xfade_off_l = s->last_l - out_l[i];
            s->xfade_off_r = s->last_r - out_r[i];
            s->xfade_arm = false;
            s->xfade_pos = SP1_ATMOS_XFADE_FRAMES;
        }
        if (s->xfade_pos > 0U) {
            const float w = (float)s->xfade_pos * (1.0f / (float)SP1_ATMOS_XFADE_FRAMES);
            out_l[i] += s->xfade_off_l * w;
            out_r[i] += s->xfade_off_r * w;
            s->xfade_pos--;
        }
    }
    s->last_l = out_l[n - 1U];
    s->last_r = out_r[n - 1U];
}

/* Core chunked renderer (Apple HRTFHQ-fitted fast bank). */
static void sp1_atmos_render_binaural_chunk(sp1_atmos_state_t *s,
                                            const float *ch_fl,
                                            const float *ch_fr,
                                            const float *ch_fc,
                                            const float *ch_lfe,
                                            const float *ch_sl,
                                            const float *ch_sr,
                                            const float *ch_aux_l,
                                            const float *ch_aux_r,
                                            float *out_lr,
                                            uint32_t n,
                                            bool sanitize_out)
{
    float bin_l[SP1_ATMOS_CHUNK];
    float bin_r[SP1_ATMOS_CHUNK];

    /* 1. FC (0 deg, 0 deg) — symmetric 1-biquad Apple HRTFHQ fit */
    {
        const float b0 = K_FC_1BQ.b0, b1 = K_FC_1BQ.b1, b2 = K_FC_1BQ.b2;
        const float a1 = K_FC_1BQ.a1_neg, a2 = K_FC_1BQ.a2_neg;
        float s1 = s->bq_fc[0].s1, s2 = s->bq_fc[0].s2;
        for (uint32_t i = 0U; i < n; i++) {
            const float x = ch_fc[i];
            const float y = b0 * x + s1;
            s1 = b1 * x + a1 * y + s2;
            s2 = b2 * x + a2 * y;
            bin_l[i] = y;
            bin_r[i] = y;
        }
        s->bq_fc[0].s1 = s1;
        s->bq_fc[0].s2 = s2;
    }

    /* 2. FL/FR (+-30 deg, 0 deg) */
    sp1_hrtf_pair_fast(&s->bq_fl_ipsi_l[0], &s->bq_fl_ipsi_r[0],
                       &s->bq_fl_cnt_l[0].s1, &s->bq_fl_cnt_r[0].s1,
                       &K_FL_IPSI_1BQ, &K_FL_CNT_1P,
                       ch_fl, ch_fr,
                       s->itd_fl_l, s->itd_fl_r, &s->wr_fl,
                       SP1_ATMOS_ITD_FL_LEN - 1U, K_ITD_FL_I,
                       bin_l, bin_r, n);

    /* 3. SL/SR (+-90 deg, 0 deg) */
    sp1_hrtf_pair_fast(&s->bq_sl_ipsi_l[0], &s->bq_sl_ipsi_r[0],
                       &s->bq_sl_cnt_l[0].s1, &s->bq_sl_cnt_r[0].s1,
                       &K_SL_IPSI_1BQ, &K_SL_CNT_1P,
                       ch_sl, ch_sr,
                       s->itd_sl_l, s->itd_sl_r, &s->wr_sl,
                       SP1_ATMOS_ITD_SL_LEN - 1U, K_ITD_SL_I,
                       bin_l, bin_r, n);

    /* 4. Auxiliary pair: BL/BR (7.1) OR TFL/TFR (5.1.2). Skipped in 5.1. */
    if (s->layout == SP1_LAYOUT_7_1) {
        sp1_hrtf_pair_fast(&s->bq_aux_ipsi_l[0], &s->bq_aux_ipsi_r[0],
                           &s->bq_aux_cnt_l[0].s1, &s->bq_aux_cnt_r[0].s1,
                           &K_BL_IPSI_1BQ, &K_BL_CNT_1P,
                           ch_aux_l, ch_aux_r,
                           s->itd_aux_l, s->itd_aux_r, &s->wr_aux,
                           SP1_ATMOS_ITD_AUX_LEN - 1U, K_ITD_BL_I,
                           bin_l, bin_r, n);
    } else if (s->layout == SP1_LAYOUT_5_1_2) {
        sp1_hrtf_pair_fast(&s->bq_aux_ipsi_l[0], &s->bq_aux_ipsi_r[0],
                           &s->bq_aux_cnt_l[0].s1, &s->bq_aux_cnt_r[0].s1,
                           &K_TFL_IPSI_1BQ, &K_TFL_CNT_1P,
                           ch_aux_l, ch_aux_r,
                           s->itd_aux_l, s->itd_aux_r, &s->wr_aux,
                           SP1_ATMOS_ITD_AUX_LEN - 1U, K_ITD_TFL_I,
                           bin_l, bin_r, n);
    }

    /* 5. Shared 4-line orthogonal Hadamard FDN room (in-place onto bin_l/bin_r) */
    sp1_atmos_fdn_chunk(s, bin_l, bin_r, bin_l, bin_r, n);

    /* 6. Coherent 120 Hz LFE LPF summed directly to stereo bus (bypasses FDN!) */
    {
        const float b0 = K_LFE_LPF.b0, b1 = K_LFE_LPF.b1, b2 = K_LFE_LPF.b2;
        const float a1 = K_LFE_LPF.a1_neg, a2 = K_LFE_LPF.a2_neg;
        const float lfe_g = s->lfe_gain_lin;
        float s1 = s->bq_lfe.s1, s2 = s->bq_lfe.s2;
        for (uint32_t i = 0U; i < n; i++) {
            const float x = ch_lfe[i];
            const float y = b0 * x + s1;
            s1 = b1 * x + a1 * y + s2;
            s2 = b2 * x + a2 * y;
            const float lv = y * lfe_g;
            bin_l[i] += lv;
            bin_r[i] += lv;
        }
        s->bq_lfe.s1 = s1;
        s->bq_lfe.s2 = s2;
    }

    sp1_apply_xfade(s, bin_l, bin_r, n);

    if (sanitize_out) {
        for (uint32_t i = 0U; i < n; i++) {
            out_lr[2U * i]      = sp1_sanitize(bin_l[i]);
            out_lr[2U * i + 1U] = sp1_sanitize(bin_r[i]);
        }
    } else {
        for (uint32_t i = 0U; i < n; i++) {
            out_lr[2U * i]      = bin_l[i];
            out_lr[2U * i + 1U] = bin_r[i];
        }
    }
}

void sp1_atmos_process_f32_to_stereo(sp1_atmos_state_t *s,
                                     const float *in_8ch,
                                     float *out_lr,
                                     size_t frames)
{
    if (s == NULL || in_8ch == NULL || out_lr == NULL || frames == 0U) {
        return;
    }

    if (s->mode == SP1_ATMOS_OFF) {
        const float lfe_g = s->lfe_gain_lin;
        const bool is_71 = (s->layout == SP1_LAYOUT_7_1);
        const bool is_512 = (s->layout == SP1_LAYOUT_5_1_2);
        const float b0 = K_LFE_LPF.b0, b1 = K_LFE_LPF.b1, b2 = K_LFE_LPF.b2;
        const float a1 = K_LFE_LPF.a1_neg, a2 = K_LFE_LPF.a2_neg;
        float s1 = s->bq_lfe.s1, s2 = s->bq_lfe.s2;
        for (size_t i = 0U; i < frames; i++) {
            const float *f = in_8ch + i * SP1_ATMOS_MAX_CHANNELS;
            const float fl = sp1_sanitize(f[0]);
            const float fr = sp1_sanitize(f[1]);
            const float fc = sp1_sanitize(f[2]);
            const float lf = sp1_sanitize(f[3]);
            const float y = b0 * lf + s1;
            s1 = b1 * lf + a1 * y + s2;
            s2 = b2 * lf + a2 * y;
            float l = fl + fc * SP1_SQRT_HALF + y * lfe_g;
            float r = fr + fc * SP1_SQRT_HALF + y * lfe_g;
            if (is_71 || is_512) {
                l += (sp1_sanitize(f[4]) + sp1_sanitize(f[6])) * SP1_SQRT_HALF;
                r += (sp1_sanitize(f[5]) + sp1_sanitize(f[7])) * SP1_SQRT_HALF;
            } else {
                l += sp1_sanitize(f[4]) * SP1_SQRT_HALF;
                r += sp1_sanitize(f[5]) * SP1_SQRT_HALF;
            }
            sp1_apply_xfade(s, &l, &r, 1U);
            out_lr[2U * i]      = sp1_sanitize(l);
            out_lr[2U * i + 1U] = sp1_sanitize(r);
        }
        s->bq_lfe.s1 = sp1_flush_tiny(sp1_sanitize(s1));
        s->bq_lfe.s2 = sp1_flush_tiny(sp1_sanitize(s2));
        return;
    }

    float ch_fl[SP1_ATMOS_CHUNK], ch_fr[SP1_ATMOS_CHUNK];
    float ch_fc[SP1_ATMOS_CHUNK], ch_lfe[SP1_ATMOS_CHUNK];
    float ch_sl[SP1_ATMOS_CHUNK], ch_sr[SP1_ATMOS_CHUNK];
    float ch_aux_l[SP1_ATMOS_CHUNK], ch_aux_r[SP1_ATMOS_CHUNK];

    const bool is_71 = (s->layout == SP1_LAYOUT_7_1);
    const bool is_512 = (s->layout == SP1_LAYOUT_5_1_2);
    const float g_aux = is_71 ? K_G_BL : K_G_TFL;

    size_t pos = 0U;
    while (pos < frames) {
        uint32_t n = (uint32_t)(frames - pos);
        if (n > SP1_ATMOS_CHUNK) {
            n = SP1_ATMOS_CHUNK;
        }
        const float *src = in_8ch + pos * SP1_ATMOS_MAX_CHANNELS;
        for (uint32_t i = 0U; i < n; i++) {
            const float *f = src + i * SP1_ATMOS_MAX_CHANNELS;
            ch_fl[i]  = sp1_sanitize(f[0]) * K_G_FL;
            ch_fr[i]  = sp1_sanitize(f[1]) * K_G_FL;
            ch_fc[i]  = sp1_sanitize(f[2]) * K_G_FC;
            ch_lfe[i] = sp1_sanitize(f[3]);
            if (is_71) {
                ch_aux_l[i] = sp1_sanitize(f[4]) * g_aux;
                ch_aux_r[i] = sp1_sanitize(f[5]) * g_aux;
                ch_sl[i]    = sp1_sanitize(f[6]) * K_G_SL;
                ch_sr[i]    = sp1_sanitize(f[7]) * K_G_SL;
            } else if (is_512) {
                ch_sl[i]    = sp1_sanitize(f[4]) * K_G_SL;
                ch_sr[i]    = sp1_sanitize(f[5]) * K_G_SL;
                ch_aux_l[i] = sp1_sanitize(f[6]) * g_aux;
                ch_aux_r[i] = sp1_sanitize(f[7]) * g_aux;
            } else {
                ch_sl[i]    = sp1_sanitize(f[4]) * K_G_SL;
                ch_sr[i]    = sp1_sanitize(f[5]) * K_G_SL;
                ch_aux_l[i] = 0.0f;
                ch_aux_r[i] = 0.0f;
            }
        }
        sp1_atmos_render_binaural_chunk(s, ch_fl, ch_fr, ch_fc, ch_lfe,
                                        ch_sl, ch_sr, ch_aux_l, ch_aux_r,
                                        out_lr + pos * 2U, n, true);
        pos += n;
    }
    sp1_flush_all_states(s);
}

void sp1_atmos_process_i16_to_stereo(sp1_atmos_state_t *s,
                                     const int16_t *in_8ch,
                                     float *out_lr,
                                     size_t frames)
{
    if (s == NULL || in_8ch == NULL || out_lr == NULL || frames == 0U) {
        return;
    }

    if (s->mode == SP1_ATMOS_OFF) {
        const float lfe_g = s->lfe_gain_lin * SP1_INV_I16_SCALE;
        const float sc_dir = SP1_INV_I16_SCALE;
        const float sc_sur = SP1_INV_I16_SCALE * SP1_SQRT_HALF;
        const bool is_71 = (s->layout == SP1_LAYOUT_7_1);
        const bool is_512 = (s->layout == SP1_LAYOUT_5_1_2);
        const float b0 = K_LFE_LPF.b0, b1 = K_LFE_LPF.b1, b2 = K_LFE_LPF.b2;
        const float a1 = K_LFE_LPF.a1_neg, a2 = K_LFE_LPF.a2_neg;
        float s1 = s->bq_lfe.s1, s2 = s->bq_lfe.s2;
        for (size_t i = 0U; i < frames; i++) {
            const int16_t *f = in_8ch + i * SP1_ATMOS_MAX_CHANNELS;
            const float lf = (float)f[3];
            const float y = b0 * lf + s1;
            s1 = b1 * lf + a1 * y + s2;
            s2 = b2 * lf + a2 * y;
            const float mono = (float)f[2] * sc_sur + y * lfe_g;
            float l = (float)f[0] * sc_dir + mono + (float)f[4] * sc_sur;
            float r = (float)f[1] * sc_dir + mono + (float)f[5] * sc_sur;
            if (is_71 || is_512) {
                l += (float)f[6] * sc_sur;
                r += (float)f[7] * sc_sur;
            }
            sp1_apply_xfade(s, &l, &r, 1U);
            out_lr[2U * i]      = l;
            out_lr[2U * i + 1U] = r;
        }
        s->bq_lfe.s1 = sp1_flush_tiny(sp1_sanitize(s1));
        s->bq_lfe.s2 = sp1_flush_tiny(sp1_sanitize(s2));
        return;
    }

    float ch_fl[SP1_ATMOS_CHUNK], ch_fr[SP1_ATMOS_CHUNK];
    float ch_fc[SP1_ATMOS_CHUNK], ch_lfe[SP1_ATMOS_CHUNK];
    float ch_sl[SP1_ATMOS_CHUNK], ch_sr[SP1_ATMOS_CHUNK];
    float ch_aux_l[SP1_ATMOS_CHUNK], ch_aux_r[SP1_ATMOS_CHUNK];

    const bool is_71 = (s->layout == SP1_LAYOUT_7_1);
    const bool is_512 = (s->layout == SP1_LAYOUT_5_1_2);
    const float sc_fl  = SP1_INV_I16_SCALE * K_G_FL;
    const float sc_fc  = SP1_INV_I16_SCALE * K_G_FC;
    const float sc_sl  = SP1_INV_I16_SCALE * K_G_SL;
    const float sc_aux = SP1_INV_I16_SCALE * (is_71 ? K_G_BL : K_G_TFL);

    size_t pos = 0U;
    while (pos < frames) {
        uint32_t n = (uint32_t)(frames - pos);
        if (n > SP1_ATMOS_CHUNK) {
            n = SP1_ATMOS_CHUNK;
        }
        const int16_t *src = in_8ch + pos * SP1_ATMOS_MAX_CHANNELS;
        if (is_71) {
            for (uint32_t i = 0U; i < n; i++) {
                const int16_t *f = src + i * SP1_ATMOS_MAX_CHANNELS;
                ch_fl[i]    = (float)f[0] * sc_fl;
                ch_fr[i]    = (float)f[1] * sc_fl;
                ch_fc[i]    = (float)f[2] * sc_fc;
                ch_lfe[i]   = (float)f[3] * SP1_INV_I16_SCALE;
                ch_aux_l[i] = (float)f[4] * sc_aux;
                ch_aux_r[i] = (float)f[5] * sc_aux;
                ch_sl[i]    = (float)f[6] * sc_sl;
                ch_sr[i]    = (float)f[7] * sc_sl;
            }
        } else if (is_512) {
            for (uint32_t i = 0U; i < n; i++) {
                const int16_t *f = src + i * SP1_ATMOS_MAX_CHANNELS;
                ch_fl[i]    = (float)f[0] * sc_fl;
                ch_fr[i]    = (float)f[1] * sc_fl;
                ch_fc[i]    = (float)f[2] * sc_fc;
                ch_lfe[i]   = (float)f[3] * SP1_INV_I16_SCALE;
                ch_sl[i]    = (float)f[4] * sc_sl;
                ch_sr[i]    = (float)f[5] * sc_sl;
                ch_aux_l[i] = (float)f[6] * sc_aux;
                ch_aux_r[i] = (float)f[7] * sc_aux;
            }
        } else {
            for (uint32_t i = 0U; i < n; i++) {
                const int16_t *f = src + i * SP1_ATMOS_MAX_CHANNELS;
                ch_fl[i]    = (float)f[0] * sc_fl;
                ch_fr[i]    = (float)f[1] * sc_fl;
                ch_fc[i]    = (float)f[2] * sc_fc;
                ch_lfe[i]   = (float)f[3] * SP1_INV_I16_SCALE;
                ch_sl[i]    = (float)f[4] * sc_sl;
                ch_sr[i]    = (float)f[5] * sc_sl;
            }
        }
        sp1_atmos_render_binaural_chunk(s, ch_fl, ch_fr, ch_fc, ch_lfe,
                                        ch_sl, ch_sr, ch_aux_l, ch_aux_r,
                                        out_lr + pos * 2U, n, false);
        pos += n;
    }
    sp1_flush_all_states(s);
}
