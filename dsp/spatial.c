#include "spatial.h"
#include "inline/spatial.h"
#include "inline/fdn.h"

#include <math.h>
#include <string.h>

#define SP1_NOINLINE __attribute__((noinline))

#define SP1_SUB_LP_B       (1.0f - 0.9564741f) // 340hz 1st-order xover (20-150hz iacc>=0.95)
#define SP1_CF_LP_B        (1.0f - 0.9124429f) // 700hz bs2b head-shadow
#define SP1_BD_B           (1.0f - 0.9215791f) // brown-duda pole w0=3920 rad/s
#define SP1_PIN_B          (1.0f - 0.6577838f) // ~3.2khz rear pinna shelf

#define SP1_ENV16_A        0.9672201f
#define SP1_ENV16_B        (1.0f - SP1_ENV16_A)
#define SP1_SUB_E16_A      0.9780197f
#define SP1_SUB_E16_B      (1.0f - SP1_SUB_E16_A)

#define SP1_ITD_CF_INT     12U
#define SP1_ITD_CF_FRAC    0.48f
#define SP1_ITD_DIR_INT    11U
#define SP1_ITD_DIR_FRAC   0.52f
#define SP1_ITD_AMB_INT    28U
#define SP1_ITD_AMB_FRAC   0.80f

#define SP1_DIR_CONTRA_HF  0.35f
#define SP1_DIR_CONTRA_LF  (1.0f - SP1_DIR_CONTRA_HF)
#define SP1_AMB_CONTRA_HF  0.22f
#define SP1_AMB_CONTRA_LF  (1.0f - SP1_AMB_CONTRA_HF)
#define SP1_AMB_PINNA_HF   0.72f
#define SP1_AMB_PINNA_LF   (1.0f - SP1_AMB_PINNA_HF)

// h4-normalized fdn gains pre-scaled by 0.5
#define SP1_STUDIO_G0_H    (0.5f * 0.763811f)
#define SP1_STUDIO_G1_H    (0.5f * 0.665678f)
#define SP1_STUDIO_G2_H    (0.5f * 0.556527f)
#define SP1_STUDIO_G3_H    (0.5f * 0.418004f)
#define SP1_STUDIO_DAMP_B  (1.0f - 0.35f)

#define SP1_SPATIAL_G0_H   (0.5f * 0.870606f)
#define SP1_SPATIAL_G1_H   (0.5f * 0.811161f)
#define SP1_SPATIAL_G2_H   (0.5f * 0.739788f)
#define SP1_SPATIAL_G3_H   (0.5f * 0.638526f)
#define SP1_SPATIAL_DAMP_B (1.0f - 0.42f)

#define SP1_CHUNK          16U
#define SP1_EPS            1.0e-12f

static inline void sp1_update_cf_coeffs(sp1_spatial_state_t *s)
{
    float c = sp1_sp_clampf(powf(10.0f, s->crossfeed_db * 0.05f), 0.0f, 0.70710678f);
    s->cf_gain = c;
    s->cf_shelf = 1.0f - sqrtf(1.0f - c * c);
    s->cf_norm = 1.0f;
}

void sp1_spatial_init(sp1_spatial_state_t *s)
{
    if (!s) return;
    memset(s, 0, sizeof(*s));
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
    if (!s) return;
    if ((uint32_t)mode >= (uint32_t)SP1_SPATIAL_MODE_COUNT) mode = SP1_SPATIAL_OFF;
    if (mode != s->mode) {
        s->prev_mode = s->mode;
        s->mode = mode;
        s->xfade_pos = 0U;
        s->xfade_arm = true;
    }
}

void sp1_spatial_set_params(sp1_spatial_state_t *s, float width, float room_mix, float crossfeed_db)
{
    if (!s) return;
    float pair[2] = { width, room_mix }, wc, rc;
    sp1_sp_sanitize_pair(pair, &wc, &rc);
    s->width = sp1_sp_clampf(wc, 0.0f, 1.0f);
    s->room_mix = sp1_sp_clampf(rc, 0.0f, 1.0f);
    if (!(crossfeed_db > -100.0f && crossfeed_db < 100.0f)) crossfeed_db = -6.5f;
    s->crossfeed_db = sp1_sp_clampf(crossfeed_db, -12.0f, -3.0f);
    sp1_update_cf_coeffs(s);
}

static void sp1_apply_xfade(sp1_spatial_state_t *s, float *out_lr, size_t frames)
{
    const float inv_xfade = 1.0f / (float)SP1_SPATIAL_XFADE_FRAMES;
    uint32_t xfade = s->xfade_pos;
    bool arm = s->xfade_arm;
    float off_l = s->xfade_off_l, off_r = s->xfade_off_r;

    for (size_t i = 0; i < frames && xfade < SP1_SPATIAL_XFADE_FRAMES; i++) {
        float yl = out_lr[2U * i], yr = out_lr[2U * i + 1U];
        if (arm) {
            off_l = s->last_l - yl;
            off_r = s->last_r - yr;
            arm = false;
        }
        float w = 1.0f - (float)(xfade + 1U) * inv_xfade;
        out_lr[2U * i] = yl + w * off_l;
        out_lr[2U * i + 1U] = yr + w * off_r;
        xfade++;
    }
    s->xfade_pos = xfade;
    s->xfade_arm = arm;
    s->xfade_off_l = off_l;
    s->xfade_off_r = off_r;
}

static void sp1_process_crossfeed(sp1_spatial_state_t *s, const float *in_lr,
                                  float *out_lr, size_t frames, bool use_xfade)
{
    float sub_lp_l = s->sub_lp_l, sub_lp_r = s->sub_lp_r;
    float sub_e_in = s->sub_e_in, sub_e_out = s->sub_e_out;
    float env_l = s->env_l, env_r = s->env_r, env_lr = s->env_lr;
    float cf_lp_l = s->cf_lp_l, cf_lp_r = s->cf_lp_r;
    uint32_t cf_wr = s->cf_wr;
    float *const cf_buf_l = s->cf_buf_l, *const cf_buf_r = s->cf_buf_r;
    const uint32_t cf_mask = SP1_SPATIAL_ITD_CF_LEN - 1U;

    const float stereo_w = 1.0f - s->coh_r;
    const float c_eff = s->cf_gain * stereo_w;
    const float k_eff = s->cf_shelf * stereo_w;
    const float g_sub_h = 0.5f * s->sub_gain_smooth;

    size_t done = 0U;
    while (done < frames) {
        size_t n = frames - done;
        if (n > SP1_CHUNK) n = SP1_CHUNK;
        const float *src = &in_lr[2U * done];
        float *dst = &out_lr[2U * done];

        float xl0, xr0;
        sp1_sp_sanitize_pair(src, &xl0, &xr0);
        float lp_l0 = sub_lp_l + SP1_SUB_LP_B * (xl0 - sub_lp_l);
        float lp_r0 = sub_lp_r + SP1_SUB_LP_B * (xr0 - sub_lp_r);
        float hp_l0 = xl0 - lp_l0, hp_r0 = xr0 - lp_r0;
        float sub_sum = lp_l0 + lp_r0;
        sub_e_in += SP1_SUB_E16_B * ((lp_l0 * lp_l0 + lp_r0 * lp_r0) - sub_e_in);
        sub_e_out += SP1_SUB_E16_B * (0.5f * (sub_sum * sub_sum) - sub_e_out);
        env_l += SP1_ENV16_B * (hp_l0 * hp_l0 - env_l);
        env_r += SP1_ENV16_B * (hp_r0 * hp_r0 - env_r);
        env_lr += SP1_ENV16_B * (hp_l0 * hp_r0 - env_lr);

        for (size_t i = 0U; i < n; i++) {
            float xl = src[2U * i], xr = src[2U * i + 1U];
            float chk = xl + xr;
            uint32_t bc;
            memcpy(&bc, &chk, sizeof(bc));
            if ((bc & 0x7F800000U) == 0x7F800000U) sp1_sp_sanitize_pair(&src[2U * i], &xl, &xr);

            sub_lp_l += SP1_SUB_LP_B * (xl - sub_lp_l);
            sub_lp_r += SP1_SUB_LP_B * (xr - sub_lp_r);
            float hp_l = xl - sub_lp_l, hp_r = xr - sub_lp_r;

            cf_lp_l += SP1_CF_LP_B * (hp_l - cf_lp_l);
            cf_lp_r += SP1_CF_LP_B * (hp_r - cf_lp_r);
            cf_buf_l[cf_wr] = cf_lp_l;
            cf_buf_r[cf_wr] = cf_lp_r;
            float d_l = sp1_sp_frac_delay(cf_buf_l, cf_wr, cf_mask, SP1_ITD_CF_INT, SP1_ITD_CF_FRAC);
            float d_r = sp1_sp_frac_delay(cf_buf_r, cf_wr, cf_mask, SP1_ITD_CF_INT, SP1_ITD_CF_FRAC);
            cf_wr = (cf_wr + 1U) & cf_mask;

            float sub_out = g_sub_h * (sub_lp_l + sub_lp_r);
            dst[2U * i] = sub_out + (hp_l - k_eff * cf_lp_l) + c_eff * d_r;
            dst[2U * i + 1U] = sub_out + (hp_r - k_eff * cf_lp_r) + c_eff * d_l;
        }
        done += n;
    }

    float r_t = sp1_sp_clampf(fabsf(env_lr) / sqrtf(env_l * env_r + SP1_EPS), 0.0f, 1.0f);
    float gs_t = sp1_sp_clampf(sqrtf((sub_e_in + SP1_EPS) / (sub_e_out + SP1_EPS)), 1.0f, 1.41421356f);
    s->coh_r += 0.25f * (r_t - s->coh_r);
    s->sub_gain_smooth += 0.25f * (gs_t - s->sub_gain_smooth);

    if (use_xfade) sp1_apply_xfade(s, out_lr, frames);

    s->sub_lp_l = sp1_sp_flush(sub_lp_l);
    s->sub_lp_r = sp1_sp_flush(sub_lp_r);
    s->sub_e_in = sp1_sp_flush(sub_e_in);
    s->sub_e_out = sp1_sp_flush(sub_e_out);
    s->env_l = sp1_sp_flush(env_l);
    s->env_r = sp1_sp_flush(env_r);
    s->env_lr = sp1_sp_flush(env_lr);
    s->cf_lp_l = sp1_sp_flush(cf_lp_l);
    s->cf_lp_r = sp1_sp_flush(cf_lp_r);
    s->cf_wr = cf_wr;
    s->last_l = out_lr[2U * (frames - 1U)];
    s->last_r = out_lr[2U * (frames - 1U) + 1U];
}

static SP1_NOINLINE uint32_t sp1_stage_fdn_chunk(sp1_spatial_state_t *s,
                                                const float *send, float *out_lr,
                                                uint32_t rem, float fdn_wet)
{
    const bool is_full_spatial = s->mode == SP1_SPATIAL_SPATIAL;
    const float g0 = is_full_spatial ? SP1_SPATIAL_G0_H : SP1_STUDIO_G0_H;
    const float g1 = is_full_spatial ? SP1_SPATIAL_G1_H : SP1_STUDIO_G1_H;
    const float g2 = is_full_spatial ? SP1_SPATIAL_G2_H : SP1_STUDIO_G2_H;
    const float g3 = is_full_spatial ? SP1_SPATIAL_G3_H : SP1_STUDIO_G3_H;
    const float damp_b = is_full_spatial ? SP1_SPATIAL_DAMP_B : SP1_STUDIO_DAMP_B;

    float dmp0 = s->fdn_damp0, dmp1 = s->fdn_damp1, dmp2 = s->fdn_damp2, dmp3 = s->fdn_damp3;
    const uint32_t p0 = s->fdn_p0, p1 = s->fdn_p1, p2 = s->fdn_p2, p3 = s->fdn_p3;
    const uint32_t no_wrap = sp1_fdn_run(rem, SP1_SPATIAL_FDN_D0 - p0, SP1_SPATIAL_FDN_D1 - p1,
                                         SP1_SPATIAL_FDN_D2 - p2, SP1_SPATIAL_FDN_D3 - p3);
    float *fd0 = s->fdn_d0 + p0, *fd1 = s->fdn_d1 + p1;
    float *fd2 = s->fdn_d2 + p2, *fd3 = s->fdn_d3 + p3;
    s->fdn_p0 = sp1_fdn_next(p0, no_wrap, SP1_SPATIAL_FDN_D0);
    s->fdn_p1 = sp1_fdn_next(p1, no_wrap, SP1_SPATIAL_FDN_D1);
    s->fdn_p2 = sp1_fdn_next(p2, no_wrap, SP1_SPATIAL_FDN_D2);
    s->fdn_p3 = sp1_fdn_next(p3, no_wrap, SP1_SPATIAL_FDN_D3);
    for (uint32_t i = 0; i < no_wrap; i++) {
        float y0 = fd0[i], y1 = fd1[i], y2 = fd2[i], y3 = fd3[i];
        dmp0 += damp_b * (y0 - dmp0);
        dmp1 += damp_b * (y1 - dmp1);
        dmp2 += damp_b * (y2 - dmp2);
        dmp3 += damp_b * (y3 - dmp3);
        float t0 = dmp0 + dmp1, t1 = dmp0 - dmp1, t2 = dmp2 + dmp3, t3 = dmp2 - dmp3;
        float sl = send[2U * i], sr = send[2U * i + 1U];
        fd0[i] = g0 * (t0 + t2) + sl;
        fd1[i] = g1 * (t1 + t3) + sr;
        fd2[i] = g2 * (t0 - t2) + 0.5f * (sl + sr);
        fd3[i] = g3 * (t1 - t3) + 0.5f * (sl - sr);
        float d02 = y0 - y2, d13 = y1 - y3;
        out_lr[2U * i] += fdn_wet * (d02 + 0.7f * d13);
        out_lr[2U * i + 1U] += fdn_wet * (d13 - 0.7f * d02);
    }
    if (no_wrap == rem) {
        dmp0 = sp1_sp_flush(dmp0); dmp1 = sp1_sp_flush(dmp1);
        dmp2 = sp1_sp_flush(dmp2); dmp3 = sp1_sp_flush(dmp3);
    }
    s->fdn_damp0 = dmp0; s->fdn_damp1 = dmp1;
    s->fdn_damp2 = dmp2; s->fdn_damp3 = dmp3;
    return no_wrap;
}

static void sp1_process_spatial_engine(sp1_spatial_state_t *s, const float *in_lr,
                                       float *out_lr, size_t frames,
                                       bool is_full_spatial, bool use_xfade)
{
    const float w = s->width, rmix = s->room_mix;
    const float dir_x_gain = (is_full_spatial ? 0.34f : 0.24f) * (0.4f + 0.6f * w);
    const float dir_d_gain = sqrtf(1.0f - dir_x_gain * dir_x_gain);
    const float amb_x_gain = (is_full_spatial ? 0.42f : 0.18f) * (0.3f + 0.7f * w);
    const float amb_d_gain = sqrtf(1.0f - amb_x_gain * amb_x_gain);
    const float fdn_wet = (is_full_spatial ? 0.38f : 0.24f) * (0.25f + 0.75f * rmix) * 0.42f;
    const float dry_amb_trim = is_full_spatial ? 1.13f : 1.12f;
    const float amb_d_eff = dry_amb_trim * amb_d_gain;
    const float amb_x_eff = dry_amb_trim * amb_x_gain;
    const float pan_fdn_send = is_full_spatial ? 0.35f : 0.22f;

    const float coh_r = s->coh_r, pan_abs = s->pan_abs;
    const float one_m_p = 1.0f - pan_abs;
    const float w_center_h = 0.5f * coh_r * one_m_p;
    const float w_amb = (1.0f - coh_r) * one_m_p;
    const float w_pan = pan_abs;
    const float g_sub_h = 0.5f * s->sub_gain_smooth;

    float sub_lp_l = s->sub_lp_l, sub_lp_r = s->sub_lp_r;
    float sub_e_in = s->sub_e_in, sub_e_out = s->sub_e_out;
    float env_l = s->env_l, env_r = s->env_r, env_lr = s->env_lr;
    float dir_sh_l = s->dir_sh_l, dir_sh_r = s->dir_sh_r;
    uint32_t dir_wr = s->dir_wr;
    float *const dir_buf_l = s->dir_buf_l, *const dir_buf_r = s->dir_buf_r;
    float amb_sh_l = s->amb_sh_l, amb_sh_r = s->amb_sh_r;
    float amb_pin_l = s->amb_pin_l, amb_pin_r = s->amb_pin_r;
    uint32_t amb_wr = s->amb_wr;
    float *const amb_buf_l = s->amb_buf_l, *const amb_buf_r = s->amb_buf_r;
    const uint32_t dir_mask = SP1_SPATIAL_ITD_DIR_LEN - 1U;
    const uint32_t amb_mask = SP1_SPATIAL_ITD_AMB_LEN - 1U;

    float send[2U * SP1_CHUNK];
    size_t done = 0U;
    while (done < frames) {
        size_t n = frames - done;
        if (n > SP1_CHUNK) n = SP1_CHUNK;
        const float *src = &in_lr[2U * done];
        float *dst = &out_lr[2U * done];

        for (size_t i = 0; i < n; i++) {
            float xl = src[2U * i], xr = src[2U * i + 1U];
            float chk = xl + xr;
            uint32_t bc;
            memcpy(&bc, &chk, sizeof(bc));
            if ((bc & 0x7F800000U) == 0x7F800000U) sp1_sp_sanitize_pair(&src[2U * i], &xl, &xr);

            sub_lp_l += SP1_SUB_LP_B * (xl - sub_lp_l);
            sub_lp_r += SP1_SUB_LP_B * (xr - sub_lp_r);
            float hp_l = xl - sub_lp_l, hp_r = xr - sub_lp_r;

            if (i == 0U) {
                float sub_sum = sub_lp_l + sub_lp_r;
                sub_e_in += SP1_SUB_E16_B * ((sub_lp_l * sub_lp_l + sub_lp_r * sub_lp_r) - sub_e_in);
                sub_e_out += SP1_SUB_E16_B * (0.5f * (sub_sum * sub_sum) - sub_e_out);
                env_l += SP1_ENV16_B * (hp_l * hp_l - env_l);
                env_r += SP1_ENV16_B * (hp_r * hp_r - env_r);
                env_lr += SP1_ENV16_B * (hp_l * hp_r - env_lr);
            }

            float c_sub = g_sub_h * (sub_lp_l + sub_lp_r) + w_center_h * (hp_l + hp_r);
            float dl_in = w_pan * hp_l, dr_in = w_pan * hp_r;
            dir_sh_l += SP1_BD_B * (dl_in - dir_sh_l);
            dir_sh_r += SP1_BD_B * (dr_in - dir_sh_r);
            dir_buf_l[dir_wr] = SP1_DIR_CONTRA_HF * dl_in + SP1_DIR_CONTRA_LF * dir_sh_l;
            dir_buf_r[dir_wr] = SP1_DIR_CONTRA_HF * dr_in + SP1_DIR_CONTRA_LF * dir_sh_r;
            float dl_del = sp1_sp_frac_delay(dir_buf_l, dir_wr, dir_mask, SP1_ITD_DIR_INT, SP1_ITD_DIR_FRAC);
            float dr_del = sp1_sp_frac_delay(dir_buf_r, dir_wr, dir_mask, SP1_ITD_DIR_INT, SP1_ITD_DIR_FRAC);
            dir_wr = (dir_wr + 1U) & dir_mask;

            float al_in = w_amb * hp_l, ar_in = w_amb * hp_r;
            amb_pin_l += SP1_PIN_B * (al_in - amb_pin_l);
            amb_pin_r += SP1_PIN_B * (ar_in - amb_pin_r);
            float al_p = SP1_AMB_PINNA_HF * al_in + SP1_AMB_PINNA_LF * amb_pin_l;
            float ar_p = SP1_AMB_PINNA_HF * ar_in + SP1_AMB_PINNA_LF * amb_pin_r;
            amb_sh_l += SP1_BD_B * (al_p - amb_sh_l);
            amb_sh_r += SP1_BD_B * (ar_p - amb_sh_r);
            amb_buf_l[amb_wr] = SP1_AMB_CONTRA_HF * al_p + SP1_AMB_CONTRA_LF * amb_sh_l;
            amb_buf_r[amb_wr] = SP1_AMB_CONTRA_HF * ar_p + SP1_AMB_CONTRA_LF * amb_sh_r;
            float al_del = sp1_sp_frac_delay(amb_buf_l, amb_wr, amb_mask, SP1_ITD_AMB_INT, SP1_ITD_AMB_FRAC);
            float ar_del = sp1_sp_frac_delay(amb_buf_r, amb_wr, amb_mask, SP1_ITD_AMB_INT, SP1_ITD_AMB_FRAC);
            amb_wr = (amb_wr + 1U) & amb_mask;

            send[2U * i] = al_in + pan_fdn_send * dl_in;
            send[2U * i + 1U] = ar_in + pan_fdn_send * dr_in;
            dst[2U * i] = c_sub + (dir_d_gain * dl_in + dir_x_gain * dr_del) +
                          (amb_d_eff * al_p + amb_x_eff * ar_del);
            dst[2U * i + 1U] = c_sub + (dir_d_gain * dr_in + dir_x_gain * dl_del) +
                               (amb_d_eff * ar_p + amb_x_eff * al_del);
        }

        for (uint32_t pos = 0; pos < n; ) {
            pos += sp1_stage_fdn_chunk(s, send + 2U * pos, dst + 2U * pos, (uint32_t)n - pos, fdn_wet);
        }
        done += n;
    }

    float r_t = sp1_sp_clampf(fabsf(env_lr) / sqrtf(env_l * env_r + SP1_EPS), 0.0f, 1.0f);
    float p_t = sp1_sp_clampf(fabsf(env_l - env_r) / (env_l + env_r + SP1_EPS), 0.0f, 1.0f);
    float gs_t = sp1_sp_clampf(sqrtf((sub_e_in + SP1_EPS) / (sub_e_out + SP1_EPS)), 1.0f, 1.41421356f);
    s->coh_r += 0.25f * (r_t - s->coh_r);
    s->pan_abs += 0.25f * (p_t - s->pan_abs);
    s->sub_gain_smooth += 0.25f * (gs_t - s->sub_gain_smooth);

    if (use_xfade) sp1_apply_xfade(s, out_lr, frames);

    s->sub_lp_l = sp1_sp_flush(sub_lp_l); s->sub_lp_r = sp1_sp_flush(sub_lp_r);
    s->sub_e_in = sp1_sp_flush(sub_e_in); s->sub_e_out = sp1_sp_flush(sub_e_out);
    s->env_l = sp1_sp_flush(env_l); s->env_r = sp1_sp_flush(env_r); s->env_lr = sp1_sp_flush(env_lr);
    s->dir_sh_l = sp1_sp_flush(dir_sh_l); s->dir_sh_r = sp1_sp_flush(dir_sh_r);
    s->dir_wr = dir_wr;
    s->amb_sh_l = sp1_sp_flush(amb_sh_l); s->amb_sh_r = sp1_sp_flush(amb_sh_r);
    s->amb_pin_l = sp1_sp_flush(amb_pin_l); s->amb_pin_r = sp1_sp_flush(amb_pin_r);
    s->amb_wr = amb_wr;
    s->last_l = out_lr[2U * (frames - 1U)];
    s->last_r = out_lr[2U * (frames - 1U) + 1U];
}

void sp1_spatial_process_stereo_block(sp1_spatial_state_t *s, const float *in_lr,
                                      float *out_lr, size_t frames)
{
    if (s == NULL || in_lr == NULL || out_lr == NULL || frames == 0U) return;
    bool use_xfade = (s->xfade_pos < SP1_SPATIAL_XFADE_FRAMES);

    switch (s->mode) {
    case SP1_SPATIAL_OFF:
        if (out_lr != in_lr) memmove(out_lr, in_lr, frames * 2U * sizeof(float));
        if (use_xfade) sp1_apply_xfade(s, out_lr, frames);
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
        if (out_lr != in_lr) memmove(out_lr, in_lr, frames * 2U * sizeof(float));
        break;
    }
}
