/*
 * SP-1 Pure Allocation-Free Cortex-M4F Stereo-to-Spatial Upmixer
 *
 * Pure C11 implementation:
 *   - Zero heap allocation (malloc/free)
 *   - Zero mutable globals (.data = 0 B, .bss = 0 B)
 *   - Zero double-precision soft-float calls in audio path
 *   - Fast combined NaN/Inf sanitization (hardware FPSCR.FZ + end-of-block flush)
 *   - Register-friendly two-stage 16-frame processing (noinline FDN stage)
 *   - Smooth 64-frame (1.333 ms) click-free mode transitions
 */
#include "spatial.h"

#include <math.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define SP1_NOINLINE __attribute__((noinline))
#else
#define SP1_NOINLINE
#endif

/* -------------------------------------------------------------------------- */
/* Fixed DSP constants @ 48 kHz (exact float32 precomputed values)            */
/* -------------------------------------------------------------------------- */

/* 340 Hz 1st-order complementary sub-bass crossover (keeps 20-150 Hz IACC >= 0.95) */
#define SP1_SUB_LP_B         (1.0f - 0.9564741f)

/* 700 Hz BS2B / Linkwitz 1st-order head-shadow LPF */
#define SP1_CF_LP_B          (1.0f - 0.9124429f)

/* Brown-Duda head-shadow pole: omega0 = c/a = 343/0.0875 = 3920 rad/s */
#define SP1_BD_B             (1.0f - 0.9215791f)

/* Subtle pinna rear-presence shelf pole (~3.2 kHz) */
#define SP1_PIN_B            (1.0f - 0.6577838f)

/* Coherence / pan smoothing (~10 ms @ 48 kHz, updated every 16 samples = 3 kHz) */
#define SP1_ENV16_A          0.9672201f  /* (0.9979188)^16 */
#define SP1_ENV16_B          (1.0f - SP1_ENV16_A)

/* Sub-bass power-conservation smoothing (~15 ms @ 48 kHz, updated every 16 samples) */
#define SP1_SUB_E16_A        0.9780197f  /* (0.9986121)^16 */
#define SP1_SUB_E16_B        (1.0f - SP1_SUB_E16_A)

/* Precomputed integer + fractional ITD delays @ 48 kHz */
#define SP1_ITD_CF_INT       12U
#define SP1_ITD_CF_FRAC      0.48f   /* 12.48 samp = ~260 us (+-30 deg BS2B) */
#define SP1_ITD_DIR_INT      11U
#define SP1_ITD_DIR_FRAC     0.52f   /* 11.52 samp = ~240 us (+-30 deg speaker) */
#define SP1_ITD_AMB_INT      28U
#define SP1_ITD_AMB_FRAC     0.80f   /* 28.80 samp = ~600 us (+-110 deg surround) */

/* Contralateral Brown-Duda HF shelf gains (DC = 1.0, HF = g_hf) */
#define SP1_DIR_CONTRA_HF    0.35f   /* ~-9.1 dB HF shadow at +-30 deg */
#define SP1_DIR_CONTRA_LF    (1.0f - SP1_DIR_CONTRA_HF)
#define SP1_AMB_CONTRA_HF    0.22f   /* ~-13.2 dB HF shadow at +-110 deg */
#define SP1_AMB_CONTRA_LF    (1.0f - SP1_AMB_CONTRA_HF)
#define SP1_AMB_PINNA_HF     0.72f   /* ~-2.9 dB gentle rear presence dip */
#define SP1_AMB_PINNA_LF     (1.0f - SP1_AMB_PINNA_HF)

/* 4-line Hadamard FDN feedback gains pre-scaled by 0.5 (normalized H4) */
#define SP1_STUDIO_G0_H      (0.5f * 0.763811f)  /* RT60 = 0.18 s */
#define SP1_STUDIO_G1_H      (0.5f * 0.665678f)
#define SP1_STUDIO_G2_H      (0.5f * 0.556527f)
#define SP1_STUDIO_G3_H      (0.5f * 0.418004f)
#define SP1_STUDIO_DAMP_B    (1.0f - 0.35f)

#define SP1_SPATIAL_G0_H     (0.5f * 0.870606f)  /* RT60 = 0.35 s */
#define SP1_SPATIAL_G1_H     (0.5f * 0.811161f)
#define SP1_SPATIAL_G2_H     (0.5f * 0.739788f)
#define SP1_SPATIAL_G3_H     (0.5f * 0.638526f)
#define SP1_SPATIAL_DAMP_B   (1.0f - 0.42f)

/* Chunk size for register-pressure-free Cortex-M4F processing */
#define SP1_CHUNK            16U

/* Epsilon & denormal guard thresholds */
#define SP1_EPS              1.0e-12f
#define SP1_DENORM_THRESH    1.0e-20f

/* -------------------------------------------------------------------------- */
/* Fast IEEE-754 helpers                                                      */
/* -------------------------------------------------------------------------- */

static inline float sp1_clampf(float x, float lo, float hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline void sp1_sanitize_pair(const float *p, float *xl, float *xr)
{
    uint32_t bl, br;
    (void)memcpy(&bl, &p[0], sizeof(bl));
    (void)memcpy(&br, &p[1], sizeof(br));
    *xl = ((bl & 0x7F800000U) == 0x7F800000U) ? 0.0f : p[0];
    *xr = ((br & 0x7F800000U) == 0x7F800000U) ? 0.0f : p[1];
}

static inline float sp1_flush_denorm(float x)
{
    uint32_t bits;
    (void)memcpy(&bits, &x, sizeof(bits));
    if ((bits & 0x7F800000U) == 0U || (x > -SP1_DENORM_THRESH && x < SP1_DENORM_THRESH)) {
        return 0.0f;
    }
    return x;
}

static inline void sp1_update_cf_coeffs(sp1_spatial_state_t *s)
{
    float c = powf(10.0f, s->crossfeed_db * 0.05f);
    c = sp1_clampf(c, 0.0f, 0.70710678f);
    float k_sh = 1.0f - sqrtf(1.0f - c * c);
    s->cf_gain = c;
    s->cf_shelf = k_sh;
    s->cf_norm = 1.0f;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void sp1_spatial_init(sp1_spatial_state_t *s)
{
    if (s == NULL) {
        return;
    }
    (void)memset(s, 0, sizeof(*s));
    s->mode = SP1_SPATIAL_OFF;
    s->prev_mode = SP1_SPATIAL_OFF;
    s->xfade_pos = SP1_SPATIAL_XFADE_FRAMES;
    s->width = 0.8f;
    s->room_mix = 0.35f;
    s->crossfeed_db = -6.5f;
    s->sub_gain_smooth = 1.0f;
    s->coh_r = 1.0f;
    sp1_update_cf_coeffs(s);
}

void sp1_spatial_set_mode(sp1_spatial_state_t *s, sp1_spatial_mode_t mode)
{
    if (s == NULL) {
        return;
    }
    if ((uint32_t)mode >= (uint32_t)SP1_SPATIAL_MODE_COUNT) {
        mode = SP1_SPATIAL_OFF;
    }
    if (mode != s->mode) {
        s->prev_mode = s->mode;
        s->mode = mode;
        s->xfade_pos = 0U;
        s->xfade_arm = true;
    }
}

void sp1_spatial_set_params(sp1_spatial_state_t *s,
                            float width,
                            float room_mix,
                            float crossfeed_db)
{
    if (s == NULL) {
        return;
    }
    float pair[2] = {width, room_mix};
    float wc, rc;
    sp1_sanitize_pair(pair, &wc, &rc);
    s->width = sp1_clampf(wc, 0.0f, 1.0f);
    s->room_mix = sp1_clampf(rc, 0.0f, 1.0f);
    if (!(crossfeed_db > -100.0f && crossfeed_db < 100.0f)) {
        crossfeed_db = -6.5f;
    }
    s->crossfeed_db = sp1_clampf(crossfeed_db, -12.0f, -3.0f);
    sp1_update_cf_coeffs(s);
}

/* -------------------------------------------------------------------------- */
/* Transition de-click helper (runs only for 64 frames after mode change)     */
/* -------------------------------------------------------------------------- */

static void sp1_apply_xfade(sp1_spatial_state_t *s, float *out_lr, size_t frames)
{
    const float inv_xfade = 1.0f / (float)SP1_SPATIAL_XFADE_FRAMES;
    uint32_t xfade = s->xfade_pos;
    bool arm = s->xfade_arm;
    float off_l = s->xfade_off_l;
    float off_r = s->xfade_off_r;

    for (size_t i = 0; i < frames && xfade < SP1_SPATIAL_XFADE_FRAMES; i++) {
        float yl = out_lr[2U * i];
        float yr = out_lr[2U * i + 1U];
        if (arm) {
            off_l = s->last_l - yl;
            off_r = s->last_r - yr;
            arm = false;
        }
        float w_fade = 1.0f - (float)(xfade + 1U) * inv_xfade;
        out_lr[2U * i] = yl + w_fade * off_l;
        out_lr[2U * i + 1U] = yr + w_fade * off_r;
        xfade++;
    }
    s->xfade_pos = xfade;
    s->xfade_arm = arm;
    s->xfade_off_l = off_l;
    s->xfade_off_r = off_r;
}

/* -------------------------------------------------------------------------- */
/* CROSSFEED kernel (Linkwitz / Meier / BS2B, zero reverb)                    */
/* -------------------------------------------------------------------------- */

static void sp1_process_crossfeed(sp1_spatial_state_t *s,
                                  const float *in_lr,
                                  float *out_lr,
                                  size_t frames,
                                  bool use_xfade)
{
    float sub_lp_l = s->sub_lp_l;
    float sub_lp_r = s->sub_lp_r;
    float sub_e_in = s->sub_e_in;
    float sub_e_out = s->sub_e_out;

    float env_l = s->env_l;
    float env_r = s->env_r;
    float env_lr = s->env_lr;

    float cf_lp_l = s->cf_lp_l;
    float cf_lp_r = s->cf_lp_r;
    uint32_t cf_wr = s->cf_wr;
    float *const cf_buf_l = s->cf_buf_l;
    float *const cf_buf_r = s->cf_buf_r;
    const uint32_t cf_mask = SP1_SPATIAL_ITD_CF_LEN - 1U;

    const float stereo_w = 1.0f - s->coh_r;
    const float c_eff = s->cf_gain * stereo_w;
    const float k_eff = s->cf_shelf * stereo_w;
    const float g_sub_h = 0.5f * s->sub_gain_smooth;

    size_t done = 0U;
    while (done < frames) {
        size_t n = frames - done;
        if (n > SP1_CHUNK) {
            n = SP1_CHUNK;
        }
        const float *src = &in_lr[2U * done];
        float *dst = &out_lr[2U * done];

        /* Update 10-15 ms envelopes once per 16-frame chunk (3 kHz rate) */
        {
            float xl0, xr0;
            sp1_sanitize_pair(src, &xl0, &xr0);
            float lp_l0 = sub_lp_l + SP1_SUB_LP_B * (xl0 - sub_lp_l);
            float lp_r0 = sub_lp_r + SP1_SUB_LP_B * (xr0 - sub_lp_r);
            float hp_l0 = xl0 - lp_l0;
            float hp_r0 = xr0 - lp_r0;
            float sub_sum = lp_l0 + lp_r0;
            sub_e_in += SP1_SUB_E16_B * ((lp_l0 * lp_l0 + lp_r0 * lp_r0) - sub_e_in);
            sub_e_out += SP1_SUB_E16_B * (0.5f * (sub_sum * sub_sum) - sub_e_out);
            env_l += SP1_ENV16_B * (hp_l0 * hp_l0 - env_l);
            env_r += SP1_ENV16_B * (hp_r0 * hp_r0 - env_r);
            env_lr += SP1_ENV16_B * (hp_l0 * hp_r0 - env_lr);
        }

        for (size_t i = 0U; i < n; i++) {
            float xl = src[2U * i];
            float xr = src[2U * i + 1U];
            float chk = xl + xr;
            uint32_t bc;
            (void)memcpy(&bc, &chk, sizeof(bc));
            if ((bc & 0x7F800000U) == 0x7F800000U) {
                sp1_sanitize_pair(&src[2U * i], &xl, &xr);
            }

            sub_lp_l += SP1_SUB_LP_B * (xl - sub_lp_l);
            sub_lp_r += SP1_SUB_LP_B * (xr - sub_lp_r);
            float hp_l = xl - sub_lp_l;
            float hp_r = xr - sub_lp_r;

            cf_lp_l += SP1_CF_LP_B * (hp_l - cf_lp_l);
            cf_lp_r += SP1_CF_LP_B * (hp_r - cf_lp_r);

            cf_buf_l[cf_wr] = cf_lp_l;
            cf_buf_r[cf_wr] = cf_lp_r;
            uint32_t i0 = (cf_wr - SP1_ITD_CF_INT) & cf_mask;
            uint32_t i1 = (i0 - 1U) & cf_mask;
            float d_l = cf_buf_l[i0] + SP1_ITD_CF_FRAC * (cf_buf_l[i1] - cf_buf_l[i0]);
            float d_r = cf_buf_r[i0] + SP1_ITD_CF_FRAC * (cf_buf_r[i1] - cf_buf_r[i0]);
            cf_wr = (cf_wr + 1U) & cf_mask;

            float sub_out = g_sub_h * (sub_lp_l + sub_lp_r);
            dst[2U * i] = sub_out + (hp_l - k_eff * cf_lp_l) + c_eff * d_r;
            dst[2U * i + 1U] = sub_out + (hp_r - k_eff * cf_lp_r) + c_eff * d_l;
        }
        done += n;
    }

    float r_target = sp1_clampf(fabsf(env_lr) / sqrtf(env_l * env_r + SP1_EPS), 0.0f, 1.0f);
    float gs_target = sp1_clampf(sqrtf((sub_e_in + SP1_EPS) / (sub_e_out + SP1_EPS)), 1.0f, 1.41421356f);
    s->coh_r += 0.25f * (r_target - s->coh_r);
    s->sub_gain_smooth += 0.25f * (gs_target - s->sub_gain_smooth);

    if (use_xfade) {
        sp1_apply_xfade(s, out_lr, frames);
    }

    s->sub_lp_l = sp1_flush_denorm(sub_lp_l);
    s->sub_lp_r = sp1_flush_denorm(sub_lp_r);
    s->sub_e_in = sp1_flush_denorm(sub_e_in);
    s->sub_e_out = sp1_flush_denorm(sub_e_out);

    s->env_l = sp1_flush_denorm(env_l);
    s->env_r = sp1_flush_denorm(env_r);
    s->env_lr = sp1_flush_denorm(env_lr);

    s->cf_lp_l = sp1_flush_denorm(cf_lp_l);
    s->cf_lp_r = sp1_flush_denorm(cf_lp_r);
    s->cf_wr = cf_wr;
    s->last_l = out_lr[2U * (frames - 1U)];
    s->last_r = out_lr[2U * (frames - 1U) + 1U];
}

/* -------------------------------------------------------------------------- */
/* STUDIO & SPATIAL kernel — split into tight zero-spill stages               */
/* -------------------------------------------------------------------------- */

static SP1_NOINLINE void sp1_stage_fdn_chunk(sp1_spatial_state_t *s,
                                             const float *send_l,
                                             const float *send_r,
                                             float *out_lr,
                                             size_t n,
                                             bool is_full_spatial,
                                             float fdn_wet)
{
    const float g0 = is_full_spatial ? SP1_SPATIAL_G0_H : SP1_STUDIO_G0_H;
    const float g1 = is_full_spatial ? SP1_SPATIAL_G1_H : SP1_STUDIO_G1_H;
    const float g2 = is_full_spatial ? SP1_SPATIAL_G2_H : SP1_STUDIO_G2_H;
    const float g3 = is_full_spatial ? SP1_SPATIAL_G3_H : SP1_STUDIO_G3_H;
    const float damp_b = is_full_spatial ? SP1_SPATIAL_DAMP_B : SP1_STUDIO_DAMP_B;

    uint32_t p0 = s->fdn_p0;
    uint32_t p1 = s->fdn_p1;
    uint32_t p2 = s->fdn_p2;
    uint32_t p3 = s->fdn_p3;
    float *const fd0 = s->fdn_d0;
    float *const fd1 = s->fdn_d1;
    float *const fd2 = s->fdn_d2;
    float *const fd3 = s->fdn_d3;
    float dmp0 = s->fdn_damp0;
    float dmp1 = s->fdn_damp1;
    float dmp2 = s->fdn_damp2;
    float dmp3 = s->fdn_damp3;

    const bool no_wrap = (p0 + n <= SP1_SPATIAL_FDN_D0) &&
                         (p1 + n <= SP1_SPATIAL_FDN_D1) &&
                         (p2 + n <= SP1_SPATIAL_FDN_D2) &&
                         (p3 + n <= SP1_SPATIAL_FDN_D3);
    if (no_wrap) {
        for (size_t i = 0; i < n; i++) {
            float y0 = fd0[p0 + i];
            float y1 = fd1[p1 + i];
            float y2 = fd2[p2 + i];
            float y3 = fd3[p3 + i];

            dmp0 += damp_b * (y0 - dmp0);
            dmp1 += damp_b * (y1 - dmp1);
            dmp2 += damp_b * (y2 - dmp2);
            dmp3 += damp_b * (y3 - dmp3);

            float t0 = dmp0 + dmp1;
            float t1 = dmp0 - dmp1;
            float t2 = dmp2 + dmp3;
            float t3 = dmp2 - dmp3;

            float sl = send_l[i];
            float sr = send_r[i];

            fd0[p0 + i] = g0 * (t0 + t2) + sl;
            fd1[p1 + i] = g1 * (t1 + t3) + sr;
            fd2[p2 + i] = g2 * (t0 - t2) + 0.5f * (sl + sr);
            fd3[p3 + i] = g3 * (t1 - t3) + 0.5f * (sl - sr);

            float diff02 = y0 - y2;
            float diff13 = y1 - y3;
            out_lr[2U * i] += fdn_wet * (diff02 + 0.7f * diff13);
            out_lr[2U * i + 1U] += fdn_wet * (diff13 - 0.7f * diff02);
        }
        p0 += (uint32_t)n;
        p1 += (uint32_t)n;
        p2 += (uint32_t)n;
        p3 += (uint32_t)n;
        if (p0 == SP1_SPATIAL_FDN_D0) { p0 = 0U; }
        if (p1 == SP1_SPATIAL_FDN_D1) { p1 = 0U; }
        if (p2 == SP1_SPATIAL_FDN_D2) { p2 = 0U; }
        if (p3 == SP1_SPATIAL_FDN_D3) { p3 = 0U; }
    } else {
        for (size_t i = 0; i < n; i++) {
            float y0 = fd0[p0];
            float y1 = fd1[p1];
            float y2 = fd2[p2];
            float y3 = fd3[p3];

            dmp0 += damp_b * (y0 - dmp0);
            dmp1 += damp_b * (y1 - dmp1);
            dmp2 += damp_b * (y2 - dmp2);
            dmp3 += damp_b * (y3 - dmp3);

            float t0 = dmp0 + dmp1;
            float t1 = dmp0 - dmp1;
            float t2 = dmp2 + dmp3;
            float t3 = dmp2 - dmp3;

            float sl = send_l[i];
            float sr = send_r[i];

            fd0[p0] = g0 * (t0 + t2) + sl;
            fd1[p1] = g1 * (t1 + t3) + sr;
            fd2[p2] = g2 * (t0 - t2) + 0.5f * (sl + sr);
            fd3[p3] = g3 * (t1 - t3) + 0.5f * (sl - sr);

            if (++p0 == SP1_SPATIAL_FDN_D0) { p0 = 0U; }
            if (++p1 == SP1_SPATIAL_FDN_D1) { p1 = 0U; }
            if (++p2 == SP1_SPATIAL_FDN_D2) { p2 = 0U; }
            if (++p3 == SP1_SPATIAL_FDN_D3) { p3 = 0U; }

            float diff02 = y0 - y2;
            float diff13 = y1 - y3;
            out_lr[2U * i] += fdn_wet * (diff02 + 0.7f * diff13);
            out_lr[2U * i + 1U] += fdn_wet * (diff13 - 0.7f * diff02);
        }
    }

    s->fdn_p0 = p0;
    s->fdn_p1 = p1;
    s->fdn_p2 = p2;
    s->fdn_p3 = p3;
    s->fdn_damp0 = sp1_flush_denorm(dmp0);
    s->fdn_damp1 = sp1_flush_denorm(dmp1);
    s->fdn_damp2 = sp1_flush_denorm(dmp2);
    s->fdn_damp3 = sp1_flush_denorm(dmp3);
}

static void sp1_process_spatial_engine(sp1_spatial_state_t *s,
                                       const float *in_lr,
                                       float *out_lr,
                                       size_t frames,
                                       bool is_full_spatial,
                                       bool use_xfade)
{
    const float w = s->width;
    const float rmix = s->room_mix;
    const float dir_x_gain = (is_full_spatial ? 0.34f : 0.24f) * (0.4f + 0.6f * w);
    const float dir_d_gain = sqrtf(1.0f - dir_x_gain * dir_x_gain);
    const float amb_x_gain = (is_full_spatial ? 0.42f : 0.18f) * (0.3f + 0.7f * w);
    const float amb_d_gain = sqrtf(1.0f - amb_x_gain * amb_x_gain);
    const float fdn_send_base = is_full_spatial ? 0.38f : 0.24f;
    const float fdn_wet = fdn_send_base * (0.25f + 0.75f * rmix) * 0.42f;
    const float dry_amb_trim = is_full_spatial ? 1.13f : 1.12f;
    const float amb_d_eff = dry_amb_trim * amb_d_gain;
    const float amb_x_eff = dry_amb_trim * amb_x_gain;
    const float pan_fdn_send = is_full_spatial ? 0.35f : 0.22f;

    const float coh_r = s->coh_r;
    const float pan_abs = s->pan_abs;
    const float one_m_p = 1.0f - pan_abs;
    const float w_center_h = 0.5f * coh_r * one_m_p;
    const float w_amb = (1.0f - coh_r) * one_m_p;
    const float w_pan = pan_abs;
    const float g_sub_h = 0.5f * s->sub_gain_smooth;

    float sub_lp_l = s->sub_lp_l;
    float sub_lp_r = s->sub_lp_r;
    float sub_e_in = s->sub_e_in;
    float sub_e_out = s->sub_e_out;

    float env_l = s->env_l;
    float env_r = s->env_r;
    float env_lr = s->env_lr;

    float dir_sh_l = s->dir_sh_l;
    float dir_sh_r = s->dir_sh_r;
    uint32_t dir_wr = s->dir_wr;
    float *const dir_buf_l = s->dir_buf_l;
    float *const dir_buf_r = s->dir_buf_r;

    float amb_sh_l = s->amb_sh_l;
    float amb_sh_r = s->amb_sh_r;
    float amb_pin_l = s->amb_pin_l;
    float amb_pin_r = s->amb_pin_r;
    uint32_t amb_wr = s->amb_wr;
    float *const amb_buf_l = s->amb_buf_l;
    float *const amb_buf_r = s->amb_buf_r;

    const uint32_t dir_mask = SP1_SPATIAL_ITD_DIR_LEN - 1U;
    const uint32_t amb_mask = SP1_SPATIAL_ITD_AMB_LEN - 1U;

    float send_l_buf[SP1_CHUNK];
    float send_r_buf[SP1_CHUNK];

    size_t done = 0U;
    while (done < frames) {
        size_t n = frames - done;
        if (n > SP1_CHUNK) {
            n = SP1_CHUNK;
        }
        const float *src = &in_lr[2U * done];
        float *dst = &out_lr[2U * done];

        for (size_t i = 0; i < n; i++) {
            float xl = src[2U * i];
            float xr = src[2U * i + 1U];
            float chk = xl + xr;
            uint32_t bc;
            (void)memcpy(&bc, &chk, sizeof(bc));
            if ((bc & 0x7F800000U) == 0x7F800000U) {
                sp1_sanitize_pair(&src[2U * i], &xl, &xr);
            }

            sub_lp_l += SP1_SUB_LP_B * (xl - sub_lp_l);
            sub_lp_r += SP1_SUB_LP_B * (xr - sub_lp_r);
            float hp_l = xl - sub_lp_l;
            float hp_r = xr - sub_lp_r;

            if (i == 0U) {
                float sub_sum = sub_lp_l + sub_lp_r;
                sub_e_in += SP1_SUB_E16_B * ((sub_lp_l * sub_lp_l + sub_lp_r * sub_lp_r) - sub_e_in);
                sub_e_out += SP1_SUB_E16_B * (0.5f * (sub_sum * sub_sum) - sub_e_out);
                env_l += SP1_ENV16_B * (hp_l * hp_l - env_l);
                env_r += SP1_ENV16_B * (hp_r * hp_r - env_r);
                env_lr += SP1_ENV16_B * (hp_l * hp_r - env_lr);
            }

            float c_plus_sub = g_sub_h * (sub_lp_l + sub_lp_r) + w_center_h * (hp_l + hp_r);

            float dl_in = w_pan * hp_l;
            float dr_in = w_pan * hp_r;
            dir_sh_l += SP1_BD_B * (dl_in - dir_sh_l);
            dir_sh_r += SP1_BD_B * (dr_in - dir_sh_r);
            dir_buf_l[dir_wr] = SP1_DIR_CONTRA_HF * dl_in + SP1_DIR_CONTRA_LF * dir_sh_l;
            dir_buf_r[dir_wr] = SP1_DIR_CONTRA_HF * dr_in + SP1_DIR_CONTRA_LF * dir_sh_r;

            uint32_t d0_i = (dir_wr - SP1_ITD_DIR_INT) & dir_mask;
            uint32_t d1_i = (d0_i - 1U) & dir_mask;
            float dl_del = dir_buf_l[d0_i] + SP1_ITD_DIR_FRAC * (dir_buf_l[d1_i] - dir_buf_l[d0_i]);
            float dr_del = dir_buf_r[d0_i] + SP1_ITD_DIR_FRAC * (dir_buf_r[d1_i] - dir_buf_r[d0_i]);
            dir_wr = (dir_wr + 1U) & dir_mask;

            float al_in = w_amb * hp_l;
            float ar_in = w_amb * hp_r;
            amb_pin_l += SP1_PIN_B * (al_in - amb_pin_l);
            amb_pin_r += SP1_PIN_B * (ar_in - amb_pin_r);
            float al_p = SP1_AMB_PINNA_HF * al_in + SP1_AMB_PINNA_LF * amb_pin_l;
            float ar_p = SP1_AMB_PINNA_HF * ar_in + SP1_AMB_PINNA_LF * amb_pin_r;

            amb_sh_l += SP1_BD_B * (al_p - amb_sh_l);
            amb_sh_r += SP1_BD_B * (ar_p - amb_sh_r);
            amb_buf_l[amb_wr] = SP1_AMB_CONTRA_HF * al_p + SP1_AMB_CONTRA_LF * amb_sh_l;
            amb_buf_r[amb_wr] = SP1_AMB_CONTRA_HF * ar_p + SP1_AMB_CONTRA_LF * amb_sh_r;

            uint32_t a0_i = (amb_wr - SP1_ITD_AMB_INT) & amb_mask;
            uint32_t a1_i = (a0_i - 1U) & amb_mask;
            float al_del = amb_buf_l[a0_i] + SP1_ITD_AMB_FRAC * (amb_buf_l[a1_i] - amb_buf_l[a0_i]);
            float ar_del = amb_buf_r[a0_i] + SP1_ITD_AMB_FRAC * (amb_buf_r[a1_i] - amb_buf_r[a0_i]);
            amb_wr = (amb_wr + 1U) & amb_mask;

            send_l_buf[i] = al_in + pan_fdn_send * dl_in;
            send_r_buf[i] = ar_in + pan_fdn_send * dr_in;

            dst[2U * i] = c_plus_sub + (dir_d_gain * dl_in + dir_x_gain * dr_del) +
                          (amb_d_eff * al_p + amb_x_eff * ar_del);
            dst[2U * i + 1U] = c_plus_sub + (dir_d_gain * dr_in + dir_x_gain * dl_del) +
                               (amb_d_eff * ar_p + amb_x_eff * al_del);
        }

        sp1_stage_fdn_chunk(s, send_l_buf, send_r_buf, dst, n, is_full_spatial, fdn_wet);
        done += n;
    }

    float r_target = sp1_clampf(fabsf(env_lr) / sqrtf(env_l * env_r + SP1_EPS), 0.0f, 1.0f);
    float p_target = sp1_clampf(fabsf(env_l - env_r) / (env_l + env_r + SP1_EPS), 0.0f, 1.0f);
    float gs_target = sp1_clampf(sqrtf((sub_e_in + SP1_EPS) / (sub_e_out + SP1_EPS)), 1.0f, 1.41421356f);
    s->coh_r += 0.25f * (r_target - s->coh_r);
    s->pan_abs += 0.25f * (p_target - s->pan_abs);
    s->sub_gain_smooth += 0.25f * (gs_target - s->sub_gain_smooth);

    if (use_xfade) {
        sp1_apply_xfade(s, out_lr, frames);
    }

    s->sub_lp_l = sp1_flush_denorm(sub_lp_l);
    s->sub_lp_r = sp1_flush_denorm(sub_lp_r);
    s->sub_e_in = sp1_flush_denorm(sub_e_in);
    s->sub_e_out = sp1_flush_denorm(sub_e_out);

    s->env_l = sp1_flush_denorm(env_l);
    s->env_r = sp1_flush_denorm(env_r);
    s->env_lr = sp1_flush_denorm(env_lr);

    s->dir_sh_l = sp1_flush_denorm(dir_sh_l);
    s->dir_sh_r = sp1_flush_denorm(dir_sh_r);
    s->dir_wr = dir_wr;

    s->amb_sh_l = sp1_flush_denorm(amb_sh_l);
    s->amb_sh_r = sp1_flush_denorm(amb_sh_r);
    s->amb_pin_l = sp1_flush_denorm(amb_pin_l);
    s->amb_pin_r = sp1_flush_denorm(amb_pin_r);
    s->amb_wr = amb_wr;
    s->last_l = out_lr[2U * (frames - 1U)];
    s->last_r = out_lr[2U * (frames - 1U) + 1U];
}

void sp1_spatial_process_stereo_block(sp1_spatial_state_t *s,
                                      const float *in_lr,
                                      float *out_lr,
                                      size_t frames)
{
    if (s == NULL || in_lr == NULL || out_lr == NULL || frames == 0U) {
        return;
    }

    bool use_xfade = (s->xfade_pos < SP1_SPATIAL_XFADE_FRAMES);

    switch (s->mode) {
    case SP1_SPATIAL_OFF:
        if (out_lr != in_lr) {
            (void)memmove(out_lr, in_lr, frames * 2U * sizeof(float));
        }
        if (use_xfade) {
            sp1_apply_xfade(s, out_lr, frames);
        }
        s->last_l = out_lr[2U * (frames - 1U)];
        s->last_r = out_lr[2U * (frames - 1U) + 1U];
        break;

    case SP1_SPATIAL_CROSSFEED:
        sp1_process_crossfeed(s, in_lr, out_lr, frames, use_xfade);
        break;

    case SP1_SPATIAL_STUDIO:
        sp1_process_spatial_engine(s, in_lr, out_lr, frames, false, use_xfade);
        break;

    case SP1_SPATIAL_SPATIAL:
        sp1_process_spatial_engine(s, in_lr, out_lr, frames, true, use_xfade);
        break;

    default:
        if (out_lr != in_lr) {
            (void)memmove(out_lr, in_lr, frames * 2U * sizeof(float));
        }
        break;
    }
}
