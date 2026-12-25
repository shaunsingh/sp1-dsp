#include "spatial.h"
#include "dsp.h"
#include "hot.h"
#include "data/hrtflut.h"
#include <math.h>
#include <string.h>



#define SP1_SPATIAL_DENORM 1.0e-20f

static inline float sp1_sp_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline void sp1_sp_sanitize_pair(const float *p, float *xl, float *xr)
{
    uint32_t bl, br;
    memcpy(&bl, &p[0], sizeof(bl));
    memcpy(&br, &p[1], sizeof(br));
    *xl = ((bl & 0x7F800000U) == 0x7F800000U) ? 0.0f : p[0];
    *xr = ((br & 0x7F800000U) == 0x7F800000U) ? 0.0f : p[1];
}

static inline float sp1_sp_flush(float x)
{
#if !defined(__ARM_ARCH_7EM__)
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    if ((bits & 0x7F800000U) == 0U || (x > -SP1_SPATIAL_DENORM && x < SP1_SPATIAL_DENORM)) return 0.0f;
#endif
    return x;
}

static inline float sp1_sp_frac_delay(const float *buf, uint32_t wr,
                                      uint32_t mask, uint32_t itd_i, float itd_f)
{
    uint32_t i0 = (wr - itd_i) & mask;
    uint32_t i1 = (i0 - 1U) & mask;
    return buf[i0] + itd_f * (buf[i1] - buf[i0]);
}

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
extern void sp1_spatial_front_asm(float *states, const float *cfg, const float *src, float *sub_buf,
                                  float *lr_buf, float *amb48, float *ap_l, float *ap_r,
                                  uint32_t *ap_p_io, float *env_raw, uint32_t e_ph);
extern void sp1_spatial_er_asm(float *er_st, const float *amb48, float *lr_buf,
                               float *er_l, float *er_r, uint32_t *er_wr_io, float er_w);
extern void sp1_spatial_pinna_asm(float *pq_st, const float *pq_k, const float *lr_buf,
                                  const float *sub_buf, float *dst, uint32_t pairs);
#endif

#define SP1_NOINLINE __attribute__((noinline))

#define SP1_SUB_LP_B       (1.0f - 0.9564741f) // 340hz 1st-order xover for crossfeed
#define SP1_CF_LP_B        (1.0f - 0.9124429f) // 700hz head-shadow
#define SP1_ENV_B          0.0005207f          // 40 ms tracking coeff @ 48 khz
#define SP1_ENV_BLK_B      0.0327844f          // 1 - (1 - SP1_ENV_B)^64 (block-rate 750 hz)
#define SP1_ER_DAMP_B      0.325f              // ~3 khz @ 48 khz
#define SP1_EPS            1.0e-12f

// 160 hz 2nd-order linkwitz-riley (b0 + r1 == allpass) + matched 1st-order 850/3800 hz
#define SP1_XO_160_A       (-0.9792724f)
#define SP1_XO_160_K       ( 0.0103638f)
#define SP1_XO_850_A       (-0.8944958f)
#define SP1_XO_850_K       ( 0.0527521f)
#define SP1_XO_3800_A      (-0.5949375f)
#define SP1_XO_3800_K      ( 0.2025313f)

#define SP1_ITD_CF_INT     12U
#define SP1_ITD_CF_FRAC    0.48f
#define SP1_ER_TAP1        137U                // ~2.85 ms @ 48 khz
#define SP1_ER_TAP2        227U                // ~4.73 ms @ 48 khz

typedef struct {
    float side_gain[3];
    float mid_gain[3];
    float ap_g;
    float er_wet;
    float fdn_wet;
    float fdn_g[4]; // includes 0.5f orthogonal h4 normalization
    float fdn_damp_b;
    float out_trim;
    float pinna_g;
    float sub_gain;
    sp1_biquad_f32_t pinna[2]; // b0 == 1.0f factored into pinna_g
} sp1_spatial_cfg_t;

// native 48 khz true 4x4 orthogonal h4 fdn gains (zero aliasing)
static const sp1_spatial_cfg_t SP1_CFG_APPLE = {
    .side_gain  = { 2.02f, 0.30f, 0.62f },
    .mid_gain   = { 0.76f, 1.18f, 1.00f },
    .ap_g       = 0.16f,
    .er_wet     = 0.022f,
    .fdn_wet    = 0.028f,
    .fdn_g      = { 0.5f * 0.80f, 0.5f * 0.72f, 0.5f * 0.62f, 0.5f * 0.50f },
    .fdn_damp_b = 0.58f,
    .out_trim   = 1.012f,
    .pinna_g    = 0.9402278f,
    .sub_gain   = 1.12f,
    // 6.3/8 khz notch, then a q 2 air lift at 12.5 khz, +2.09 db at 1/3 oct like the baked personalized renders
    .pinna = {
        { 1.0f, -1.4908250f, 0.9216000f, 1.5209768f, -0.9146117f },
        { 1.0f, 0.1001597f, 0.5314205f, -0.1086982f, -0.6619717f },
    },
};

static inline void reset_engine_state(sp1_spatial_state_t *s)
{
    size_t start = offsetof(sp1_spatial_state_t, lp0_l);
    sp1_zero((unsigned char *)s + start, sizeof(*s) - start);
    s->sub_gs = 1.0f;
    s->coh[0] = s->coh[1] = s->coh[2] = 1.0f;
}

static inline void update_cf_coeffs(sp1_spatial_state_t *s)
{
    float c = sp1_sp_clampf(powf(10.0f, s->crossfeed_db * 0.05f), 0.0f, 0.70710678f);
    s->cf_gain = c;
    s->cf_shelf = 1.0f - sqrtf(1.0f - c * c);
}

void sp1_spatial_init(sp1_spatial_state_t *s)
{
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->mode = SP1_SPATIAL_OFF;
    s->xfade_pos = SP1_SPATIAL_XFADE_FRAMES;
    s->strength = s->mix = 1.0f;
    s->width = 0.8f;
    s->room_mix = 0.35f;
    s->crossfeed_db = -6.5f;
    s->sub_gs = 1.0f;
    s->coh[0] = s->coh[1] = s->coh[2] = 1.0f;
    update_cf_coeffs(s);
}

void sp1_spatial_set_mode(sp1_spatial_state_t *s, sp1_spatial_mode_t mode)
{
    if (!s) return;
    if ((uint32_t)mode >= (uint32_t)SP1_SPATIAL_MODE_COUNT) mode = SP1_SPATIAL_OFF;
    if (mode != s->mode) {
        reset_engine_state(s);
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
    update_cf_coeffs(s);
}

// bridges a mode change from the last emitted frame, so it runs after the dry/wet blend
static void finish_block(sp1_spatial_state_t *s, float *out_lr, size_t frames)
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
    s->last_l = out_lr[2U * (frames - 1U)];
    s->last_r = out_lr[2U * (frames - 1U) + 1U];
}

static void process_crossfeed(sp1_spatial_state_t *s, const float *in_lr,
                              float *out_lr, size_t frames)
{
    float sub_lp_l = s->lp0_l, sub_lp_r = s->lp0_r;
    float sub_e_in = s->sub_e_in, sub_e_out = s->sub_e_out;
    float env_l = s->env_l[0], env_r = s->env_r[0], env_lr = s->env_lr[0];
    float cf_lp_l = s->cf_lp_l, cf_lp_r = s->cf_lp_r;
    uint32_t cf_wr = s->cf_wr;
    const uint32_t cf_mask = SP1_SPATIAL_ITD_CF_LEN - 1U;

    const float stereo_w = 1.0f - s->coh[0];
    const float c_eff = s->cf_gain * stereo_w;
    const float k_eff = s->cf_shelf * stereo_w;
    const float g_sub_h = 0.5f * s->sub_gs;
    const float sub_env_b = 0.0003471619f;

    for (size_t i = 0U; i < frames; i++) {
        float xl = in_lr[2U * i], xr = in_lr[2U * i + 1U];
        float chk = xl + xr;
        uint32_t bc;
        memcpy(&bc, &chk, sizeof(bc));
        if ((bc & 0x7F800000U) == 0x7F800000U) sp1_sp_sanitize_pair(&in_lr[2U * i], &xl, &xr);

        sub_lp_l += SP1_SUB_LP_B * (xl - sub_lp_l);
        sub_lp_r += SP1_SUB_LP_B * (xr - sub_lp_r);
        float hp_l = xl - sub_lp_l, hp_r = xr - sub_lp_r;
        float sum = sub_lp_l + sub_lp_r;
        env_l += SP1_ENV_B * (hp_l * hp_l - env_l);
        env_r += SP1_ENV_B * (hp_r * hp_r - env_r);
        env_lr += SP1_ENV_B * (hp_l * hp_r - env_lr);
        sub_e_in += sub_env_b * (sub_lp_l * sub_lp_l + sub_lp_r * sub_lp_r - sub_e_in);
        sub_e_out += sub_env_b * (0.5f * sum * sum - sub_e_out);

        cf_lp_l += SP1_CF_LP_B * (hp_l - cf_lp_l);
        cf_lp_r += SP1_CF_LP_B * (hp_r - cf_lp_r);
        s->cf_buf_l[cf_wr] = cf_lp_l;
        s->cf_buf_r[cf_wr] = cf_lp_r;
        float d_l = sp1_sp_frac_delay(s->cf_buf_l, cf_wr, cf_mask, SP1_ITD_CF_INT, SP1_ITD_CF_FRAC);
        float d_r = sp1_sp_frac_delay(s->cf_buf_r, cf_wr, cf_mask, SP1_ITD_CF_INT, SP1_ITD_CF_FRAC);
        cf_wr = (cf_wr + 1U) & cf_mask;

        float sub_out = g_sub_h * sum;
        out_lr[2U * i] = sub_out + (hp_l - k_eff * cf_lp_l) + c_eff * d_r;
        out_lr[2U * i + 1U] = sub_out + (hp_r - k_eff * cf_lp_r) + c_eff * d_l;
    }

    float coh_num = (env_lr > 0.0f) ? env_lr : 0.0f;
    float r_t = sp1_sp_clampf(coh_num / sqrtf(env_l * env_r + SP1_EPS), 0.0f, 1.0f);
    float gs_t = sp1_sp_clampf(sqrtf((sub_e_in + SP1_EPS) / (sub_e_out + SP1_EPS)), 1.0f, 1.41421356f);
    s->coh[0] += 0.25f * (r_t - s->coh[0]);
    s->sub_gs += 0.25f * (gs_t - s->sub_gs);

    s->lp0_l = sp1_sp_flush(sub_lp_l);
    s->lp0_r = sp1_sp_flush(sub_lp_r);
    s->sub_e_in = sp1_sp_flush(sub_e_in);
    s->sub_e_out = sp1_sp_flush(sub_e_out);
    s->env_l[0] = sp1_sp_flush(env_l);
    s->env_r[0] = sp1_sp_flush(env_r);
    s->env_lr[0] = sp1_sp_flush(env_lr);
    s->cf_lp_l = sp1_sp_flush(cf_lp_l);
    s->cf_lp_r = sp1_sp_flush(cf_lp_r);
    s->cf_wr = cf_wr;
}

// single pass detects any nan/inf in stereo block (bit 31 set iff exp == 0xff)
static inline bool block_has_nonfinite(const float *src, size_t n)
{
    const uint32_t *w = (const uint32_t *)src;
    const uint32_t cnt = (uint32_t)(2U * n);
    uint32_t bad = 0U;
    uint32_t i = 0U;
    const uint32_t mask = 0x7FFFFFFFU, inc = 0x00800000U;
    for (; i + 3U < cnt; i += 4U, w += 4U) {
        const uint32_t a = w[0], b = w[1], c = w[2], d = w[3];
        bad |= ((a & mask) + inc) | ((b & mask) + inc) |
               ((c & mask) + inc) | ((d & mask) + inc);
    }
    for (; i < cnt; i++, w++) {
        bad |= (w[0] & mask) + inc;
    }
    return (bad & 0x80000000U) != 0U;
}

static SP1_NOINLINE void process_spatial_engine(sp1_spatial_state_t *s,
                                                const float *in_lr,
                                                float *out_lr, size_t frames)
{
    const sp1_spatial_cfg_t *cfg = &SP1_CFG_APPLE;
    const float str = s->mix;
    const float lo = str < 1.0f ? str : 1.0f;
    const float hi = str > 1.0f ? (str - 1.0f) : 0.0f;
    const float side_mul = 1.0f + 0.35f * hi;
    const float ap_mul = 1.0f + 0.50f * hi;
    const float w_scale = 0.4f + 0.6f * s->width;
    const bool full_wet = (lo == 1.0f);
#ifndef SP1_SPATIAL_NO_REVERB
    const float room_mul = 1.0f + 1.40f * hi;
    const float r_scale = 0.25f + 0.75f * s->room_mix;
    const uint32_t er_mask = SP1_SPATIAL_ER_LEN - 1U;
    float er_lp_l = s->er_lp_l, er_lp_r = s->er_lp_r;
    uint32_t er_wr = s->er_wr;
    float *const er_l = s->er_l, *const er_r = s->er_r;
#endif

    float lp0_l = s->lp0_l, lp0_r = s->lp0_r;
    float lp0b_l = s->lp0b_l, lp0b_r = s->lp0b_r;
    float lp1_l = s->lp1_l, lp1_r = s->lp1_r;
    float lp2_l = s->lp2_l, lp2_r = s->lp2_r;
    uint32_t ap_p = s->ap_p;
    sp1_spatial_bq_st_t pq_l0 = s->pq_l[0], pq_l1 = s->pq_l[1];
    sp1_spatial_bq_st_t pq_r0 = s->pq_r[0], pq_r1 = s->pq_r[1];
    float *const ap_l = s->ap_l, *const ap_r = s->ap_r;

    const float ad1 = cfg->pinna[0].b1 + cfg->pinna[0].a1_neg;
    const float ad2 = cfg->pinna[0].b2 + cfg->pinna[0].a2_neg;
    const float aa1 = cfg->pinna[0].a1_neg, aa2 = cfg->pinna[0].a2_neg;
    const float bd1 = cfg->pinna[1].b1 + cfg->pinna[1].a1_neg;
    const float bd2 = cfg->pinna[1].b2 + cfg->pinna[1].a2_neg;
    const float ba1 = cfg->pinna[1].a1_neg, ba2 = cfg->pinna[1].a2_neg;
    const float pinna_g = cfg->pinna_g;

    size_t done = 0U;
    while (done < frames) {
        size_t n = frames - done;
        if (n > SP1_SPATIAL_BLOCK_FRAMES) n = SP1_SPATIAL_BLOCK_FRAMES;
        const float *src = in_lr + 2U * done;
        float *dst = out_lr + 2U * done;

        float clean_in[2U * SP1_SPATIAL_BLOCK_FRAMES];
        if (block_has_nonfinite(src, n)) {
            for (size_t i = 0; i < n; i++) {
                sp1_sp_sanitize_pair(&src[2U * i], &clean_in[2U * i], &clean_in[2U * i + 1U]);
            }
            src = clean_in;
        }

        const float sub_g = 1.0f + lo * (s->sub_gs * cfg->sub_gain - 1.0f);
        const float g_sub_h = 0.5f * sub_g;
#ifndef SP1_SPATIAL_NO_REVERB
        const float er_w = lo * cfg->er_wet * r_scale * room_mul;
        const float fdn_w = lo * cfg->fdn_wet * r_scale * room_mul;
#endif
        const float trim = 1.0f + lo * (cfg->out_trim - 1.0f);

        float sg[3], mg[3], rs[3];
        float diffuse_avg = 0.0f;
        for (int b = 0; b < 3; b++) {
            float diff = 1.0f - s->coh[b];
            float side_mod = 1.0f - 0.30f * s->pan[b];
            float sg_t = 1.0f + (cfg->side_gain[b] - 1.0f) * side_mod * w_scale * side_mul;
            sg[b] = 1.0f + lo * (sg_t - 1.0f);
            mg[b] = 1.0f + lo * (cfg->mid_gain[b] - 1.0f);
            rs[b] = 0.15f * (0.25f + 0.75f * diff);
            diffuse_avg += diff;
        }
        diffuse_avg *= (1.0f / 3.0f);
        const float gap = sp1_sp_clampf(lo * cfg->ap_g * ap_mul * w_scale * (0.20f + 0.80f * diffuse_avg),
                                        0.0f, 0.60f);

        // collapsed 3-band m/s + send scalars via telescoping sum b1 + b2 + b3 == r1
        const float m_base = 0.5f * mg[2], dm0 = 0.5f * (mg[0] - mg[2]), dm1 = 0.5f * (mg[1] - mg[2]);
        const float s_base = 0.5f * sg[2], ds0 = 0.5f * (sg[0] - sg[2]), ds1 = 0.5f * (sg[1] - sg[2]);
        const float rs_base = rs[2], drs0 = rs[0] - rs[2], drs1 = rs[1] - rs[2];

        float sub_buf[SP1_SPATIAL_BLOCK_FRAMES];
        float lr_buf[2U * SP1_SPATIAL_BLOCK_FRAMES];
        float amb48[2U * SP1_SPATIAL_BLOCK_FRAMES];

        bool ap_prime = (s->xfade_arm && done == 0U && ap_p == 0U &&
                         (s->last_l != 0.0f || s->last_r != 0.0f));

        const uint32_t e_ph = s->env_phase & 7U;
        s->env_phase += 3U;
        float se_in = 0.0f, se_out = 0.0f;
        float el_a[3] = { 0.0f, 0.0f, 0.0f };
        float er_a[3] = { 0.0f, 0.0f, 0.0f };
        float elr_a[3] = { 0.0f, 0.0f, 0.0f };
        uint32_t e_cnt = 0U;

        bool used_asm = false;
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
        if (!ap_prime && n == SP1_SPATIAL_BLOCK_FRAMES) {
            used_asm = true;
            float st8[8] = { lp0_l, lp0_r, lp0b_l, lp0b_r, lp1_l, lp1_r, lp2_l, lp2_r };
            const float fcfg_asm[17] = {
                SP1_XO_160_K, -SP1_XO_160_A, SP1_XO_850_K, -SP1_XO_850_A,
                SP1_XO_3800_K, -SP1_XO_3800_A, g_sub_h, gap,
                m_base, dm0, dm1, s_base, ds0, ds1,
                rs_base, drs0, drs1,
            };
            float env_raw[64];
            SP1_ICODE(sp1_spatial_front_asm)(st8, fcfg_asm, src, sub_buf, lr_buf, amb48,
                                             ap_l, ap_r, &ap_p, env_raw, e_ph);
            lp0_l = st8[0]; lp0_r = st8[1]; lp0b_l = st8[2]; lp0b_r = st8[3];
            lp1_l = st8[4]; lp1_r = st8[5]; lp2_l = st8[6]; lp2_r = st8[7];
            for (uint32_t k = 0; k < 8U; k++) {
                const float *ev = env_raw + k * 8U;
                const float b0l = ev[0], b0r = ev[1], b1l = ev[2], b1r = ev[3];
                const float b2l = ev[4], b2r = ev[5], b3l = ev[6], b3r = ev[7];
                const float sub_sum = b0l + b0r;
                se_in += b0l * b0l + b0r * b0r;
                se_out += 0.5f * sub_sum * sub_sum;
                el_a[0] += b1l * b1l; er_a[0] += b1r * b1r; elr_a[0] += b1l * b1r;
                el_a[1] += b2l * b2l; er_a[1] += b2r * b2r; elr_a[1] += b2l * b2r;
                el_a[2] += b3l * b3l; er_a[2] += b3r * b3r; elr_a[2] += b3l * b3r;
            }
            e_cnt = 8U;
#ifndef SP1_SPATIAL_NO_REVERB
            float er_st[2] = { er_lp_l, er_lp_r };
            SP1_ICODE(sp1_spatial_er_asm)(er_st, amb48, lr_buf, er_l, er_r, &er_wr, er_w);
            er_lp_l = er_st[0]; er_lp_r = er_st[1];

            const sp1_fdn_cfg_t fcfg = sp1_fdn_cfg(cfg->fdn_g, cfg->fdn_damp_b, 0.5f, fdn_w);
            sp1_fdn_run_frames(&s->fdn, &fcfg, amb48, lr_buf, 64U);
#endif

            float pq_st[8] = {
                pq_l0.s1, pq_l0.s2, pq_l1.s1, pq_l1.s2,
                pq_r0.s1, pq_r0.s2, pq_r1.s1, pq_r1.s2,
            };
            const float pq_k[10] = { ad1, ad2, aa1, aa2, bd1, bd2, ba1, ba2, trim, trim * pinna_g * lo };
            SP1_ICODE(sp1_spatial_pinna_asm)(pq_st, pq_k, lr_buf, sub_buf, dst, 32U);
            pq_l0.s1 = pq_st[0]; pq_l0.s2 = pq_st[1]; pq_l1.s1 = pq_st[2]; pq_l1.s2 = pq_st[3];
            pq_r0.s1 = pq_st[4]; pq_r0.s2 = pq_st[5]; pq_r1.s1 = pq_st[6]; pq_r1.s2 = pq_st[7];
            // a partial mix blends the dry pre-pinna bus back in, the kernel only scales the cascade
            if (!full_wet) {
                const float dry = trim * (1.0f - lo);
                for (size_t i = 0; i < 2U * SP1_SPATIAL_BLOCK_FRAMES; i++) dst[i] += dry * lr_buf[i];
            }
        }
#endif
        if (!used_asm) {
        size_t pos = 0U;
        while (pos < n) {
            size_t seg = SP1_SPATIAL_AP_LEN - ap_p;
            if (seg > n - pos) seg = n - pos;
            float *apl = ap_l + ap_p, *apr = ap_r + ap_p;
            for (size_t k = 0; k < seg; k++) {
                const size_t i = pos + k;
                const float xl = src[2U * i], xr = src[2U * i + 1U];

                // 160 hz lr2 (b0 = lp1^2, r1 = 2*lp1 - lp1^2 - x == -hp1^2) + 850/3800 hz
                const float l0a = SP1_XO_160_K * xl + lp0_l;
                lp0_l = SP1_XO_160_K * xl - SP1_XO_160_A * l0a;
                const float b0l = SP1_XO_160_K * l0a + lp0b_l;
                lp0b_l = SP1_XO_160_K * l0a - SP1_XO_160_A * b0l;
                const float r1l = (l0a + l0a) - b0l - xl;

                const float r0a = SP1_XO_160_K * xr + lp0_r;
                lp0_r = SP1_XO_160_K * xr - SP1_XO_160_A * r0a;
                const float b0r = SP1_XO_160_K * r0a + lp0b_r;
                lp0b_r = SP1_XO_160_K * r0a - SP1_XO_160_A * b0r;
                const float r1r = (r0a + r0a) - b0r - xr;

                const float b1l = SP1_XO_850_K * r1l + lp1_l;
                lp1_l = SP1_XO_850_K * r1l - SP1_XO_850_A * b1l;
                const float b1r = SP1_XO_850_K * r1r + lp1_r;
                lp1_r = SP1_XO_850_K * r1r - SP1_XO_850_A * b1r;
                const float r2l = r1l - b1l, r2r = r1r - b1r;

                const float b2l = SP1_XO_3800_K * r2l + lp2_l;
                lp2_l = SP1_XO_3800_K * r2l - SP1_XO_3800_A * b2l;
                const float b2r = SP1_XO_3800_K * r2r + lp2_r;
                lp2_r = SP1_XO_3800_K * r2r - SP1_XO_3800_A * b2r;

                const float sub_sum = b0l + b0r;
                sub_buf[i] = g_sub_h * sub_sum;

                if (((uint32_t)i & 7U) == e_ph) {
                    const float b3l = r2l - b2l, b3r = r2r - b2r;
                    se_in += b0l * b0l + b0r * b0r;
                    se_out += 0.5f * sub_sum * sub_sum;
                    el_a[0] += b1l * b1l; er_a[0] += b1r * b1r; elr_a[0] += b1l * b1r;
                    el_a[1] += b2l * b2l; er_a[1] += b2r * b2r; elr_a[1] += b2l * b2r;
                    el_a[2] += b3l * b3l; er_a[2] += b3r * b3r; elr_a[2] += b3l * b3r;
                    e_cnt++;
                }

                const float rm = r1l + r1r, rs_d = r1l - r1r;
                const float b1m = b1l + b1r, b1s = b1l - b1r;
                const float b2m = b2l + b2r, b2s = b2l - b2r;
                const float m_s = m_base * rm + dm0 * b1m + dm1 * b2m;
                const float s_s = s_base * rs_d + ds0 * b1s + ds1 * b2s;
                const float out_hl = m_s + s_s;
                const float out_hr = m_s - s_s;

                if (__builtin_expect(ap_prime, 0)) {
                    const float pl = (1.0f + gap) * out_hl;
                    const float pr = (1.0f - gap) * out_hr;
                    for (uint32_t j = 0U; j < SP1_SPATIAL_AP_LEN; j++) {
                        ap_l[j] = pl;
                        ap_r[j] = pr;
                    }
                    ap_prime = false;
                }
                const float dl = apl[k], dr = apr[k];
                const float yl = dl - gap * out_hl;
                const float yr = dr + gap * out_hr;
                apl[k] = out_hl + gap * yl;
                apr[k] = out_hr - gap * yr;
                lr_buf[2U * i] = yl;
                lr_buf[2U * i + 1U] = yr;

                const float sd = 0.5f * (r1l - r1r);
                const float al = sd + rs_base * r1l + drs0 * b1l + drs1 * b2l;
                const float ar = -sd + rs_base * r1r + drs0 * b1r + drs1 * b2r;
                amb48[2U * i] = al;
                amb48[2U * i + 1U] = ar;
#ifndef SP1_SPATIAL_NO_REVERB
                er_lp_l += SP1_ER_DAMP_B * (al - er_lp_l);
                er_lp_r += SP1_ER_DAMP_B * (ar - er_lp_r);
                const float ecl = er_w * (0.65f * er_r[(er_wr - SP1_ER_TAP1) & er_mask] -
                                          0.35f * er_l[(er_wr - SP1_ER_TAP2) & er_mask]);
                const float ecr = er_w * (0.65f * er_l[(er_wr - SP1_ER_TAP1) & er_mask] -
                                          0.35f * er_r[(er_wr - SP1_ER_TAP2) & er_mask]);
                er_l[er_wr] = er_lp_l;
                er_r[er_wr] = er_lp_r;
                er_wr = (er_wr + 1U) & er_mask;
                lr_buf[2U * i] += ecl;
                lr_buf[2U * i + 1U] += ecr;
#endif
            }
            pos += seg;
            ap_p += (uint32_t)seg;
            if (ap_p >= SP1_SPATIAL_AP_LEN) ap_p = 0U;
        }

#ifndef SP1_SPATIAL_NO_REVERB
        const sp1_fdn_cfg_t fcfg = sp1_fdn_cfg(cfg->fdn_g, cfg->fdn_damp_b, 0.5f, fdn_w);
        sp1_fdn_run_frames(&s->fdn, &fcfg, amb48, lr_buf, (uint32_t)n);
#endif

        // b0 == 1.0f pinna cascade (gain factored into trim_p)
        const float trim_p = trim * pinna_g;
        if (full_wet) {
            for (size_t i = 0; i < n; i++) {
                const float yl_d = lr_buf[2U * i];
                const float yr_d = lr_buf[2U * i + 1U];
                const float ml = yl_d + pq_l0.s1;
                const float mr = yr_d + pq_r0.s1;
                const float el0 = pq_l0.s1, er0 = pq_r0.s1;
                pq_l0.s1 = aa1 * el0 + ad1 * yl_d + pq_l0.s2;
                pq_r0.s1 = aa1 * er0 + ad1 * yr_d + pq_r0.s2;
                const float yl_p = ml + pq_l1.s1;
                const float yr_p = mr + pq_r1.s1;
                pq_l0.s2 = aa2 * el0 + ad2 * yl_d;
                pq_r0.s2 = aa2 * er0 + ad2 * yr_d;
                const float el1 = pq_l1.s1, er1 = pq_r1.s1;
                pq_l1.s1 = ba1 * el1 + bd1 * ml + pq_l1.s2;
                pq_r1.s1 = ba1 * er1 + bd1 * mr + pq_r1.s2;
                pq_l1.s2 = ba2 * el1 + bd2 * ml;
                pq_r1.s2 = ba2 * er1 + bd2 * mr;
                dst[2U * i] = sub_buf[i] * trim + yl_p * trim_p;
                dst[2U * i + 1U] = sub_buf[i] * trim + yr_p * trim_p;
            }
        } else {
            for (size_t i = 0; i < n; i++) {
                const float yl_d = lr_buf[2U * i];
                const float yr_d = lr_buf[2U * i + 1U];
                const float ml = yl_d + pq_l0.s1;
                const float mr = yr_d + pq_r0.s1;
                const float el0 = pq_l0.s1, er0 = pq_r0.s1;
                pq_l0.s1 = aa1 * el0 + ad1 * yl_d + pq_l0.s2;
                pq_r0.s1 = aa1 * er0 + ad1 * yr_d + pq_r0.s2;
                const float yl_p = (ml + pq_l1.s1) * pinna_g;
                const float yr_p = (mr + pq_r1.s1) * pinna_g;
                pq_l0.s2 = aa2 * el0 + ad2 * yl_d;
                pq_r0.s2 = aa2 * er0 + ad2 * yr_d;
                const float el1 = pq_l1.s1, er1 = pq_r1.s1;
                pq_l1.s1 = ba1 * el1 + bd1 * ml + pq_l1.s2;
                pq_r1.s1 = ba1 * er1 + bd1 * mr + pq_r1.s2;
                pq_l1.s2 = ba2 * el1 + bd2 * ml;
                pq_r1.s2 = ba2 * er1 + bd2 * mr;
                const float yl = yl_d + lo * (yl_p - yl_d);
                const float yr = yr_d + lo * (yr_p - yr_d);
                dst[2U * i] = (sub_buf[i] + yl) * trim;
                dst[2U * i + 1U] = (sub_buf[i] + yr) * trim;
            }
        }
        }

        if (e_cnt) {
            const float inv_c = 1.0f / (float)e_cnt;
            const float alpha = (n == SP1_SPATIAL_BLOCK_FRAMES) ?
                SP1_ENV_BLK_B : (SP1_ENV_BLK_B * ((float)n / (float)SP1_SPATIAL_BLOCK_FRAMES));
            s->sub_e_in += alpha * (se_in * inv_c - s->sub_e_in);
            s->sub_e_out += alpha * (se_out * inv_c - s->sub_e_out);
            float gs_t = sp1_sp_clampf(sqrtf((s->sub_e_in + SP1_EPS) / (s->sub_e_out + SP1_EPS)),
                                       1.0f, 1.41421356f);
            s->sub_gs += 0.25f * (gs_t - s->sub_gs);
            for (int b = 0; b < 3; b++) {
                s->env_l[b] += alpha * (el_a[b] * inv_c - s->env_l[b]);
                s->env_r[b] += alpha * (er_a[b] * inv_c - s->env_r[b]);
                s->env_lr[b] += alpha * (elr_a[b] * inv_c - s->env_lr[b]);
                float cn = s->env_lr[b] > 0.0f ? s->env_lr[b] : 0.0f;
                float rt = sp1_sp_clampf(cn / sqrtf(s->env_l[b] * s->env_r[b] + SP1_EPS), 0.0f, 1.0f);
                float pt = sp1_sp_clampf(fabsf(s->env_l[b] - s->env_r[b]) /
                                         (s->env_l[b] + s->env_r[b] + SP1_EPS), 0.0f, 1.0f);
                s->coh[b] += 0.25f * (rt - s->coh[b]);
                s->pan[b] += 0.25f * (pt - s->pan[b]);
            }
        }
        done += n;
    }

    s->lp0_l = sp1_sp_flush(lp0_l); s->lp0_r = sp1_sp_flush(lp0_r);
    s->lp0b_l = sp1_sp_flush(lp0b_l); s->lp0b_r = sp1_sp_flush(lp0b_r);
    s->lp1_l = sp1_sp_flush(lp1_l); s->lp1_r = sp1_sp_flush(lp1_r);
    s->lp2_l = sp1_sp_flush(lp2_l); s->lp2_r = sp1_sp_flush(lp2_r);
    s->ap_p = ap_p;
#ifndef SP1_SPATIAL_NO_REVERB
    s->er_lp_l = sp1_sp_flush(er_lp_l); s->er_lp_r = sp1_sp_flush(er_lp_r);
    s->er_wr = er_wr;
#endif
    pq_l0.s1 = sp1_sp_flush(pq_l0.s1); pq_l0.s2 = sp1_sp_flush(pq_l0.s2);
    pq_l1.s1 = sp1_sp_flush(pq_l1.s1); pq_l1.s2 = sp1_sp_flush(pq_l1.s2);
    pq_r0.s1 = sp1_sp_flush(pq_r0.s1); pq_r0.s2 = sp1_sp_flush(pq_r0.s2);
    pq_r1.s1 = sp1_sp_flush(pq_r1.s1); pq_r1.s2 = sp1_sp_flush(pq_r1.s2);
    s->pq_l[0] = pq_l0; s->pq_l[1] = pq_l1;
    s->pq_r[0] = pq_r0; s->pq_r[1] = pq_r1;
}

static inline float sp1_sp_biquad(sp1_spatial_bq_st_t *st, const sp1_biquad_f32_t *k, float x)
{
    const float y = k->b0 * x + st->s1;
    st->s1 = k->b1 * x + k->a1_neg * y + st->s2;
    st->s2 = k->b2 * x + k->a2_neg * y;
    return y;
}

static inline void sp1_sp_flush_biquad(sp1_spatial_bq_st_t *st)
{
    st->s1 = sp1_sp_flush(st->s1);
    st->s2 = sp1_sp_flush(st->s2);
}

// adds the reflections of one chunk, every tap is longer than it so the ring is only read behind the write
static void add_reflections(sp1_spatial_state_t *s, float *out_lr, size_t n, float gain)
{
    const sp1_monitor_cfg_t *cfg = &K_MONITOR_30;
    const float *t[SP1_MONITOR_TAPS];
    float g[SP1_MONITOR_TAPS];
    uint32_t rd[SP1_MONITOR_TAPS];

    for (uint32_t j = 0U; j < SP1_MONITOR_TAPS; j++) {
        rd[j] = (s->room_wr + SP1_SPATIAL_ROOM_LEN - cfg->tap[j]) % SP1_SPATIAL_ROOM_LEN;
        g[j] = gain * cfg->tap_g[j];
    }
    for (size_t done = 0U; done < n;) {
        size_t seg = n - done;
        for (uint32_t j = 0U; j < SP1_MONITOR_TAPS; j++) {
            if (seg > SP1_SPATIAL_ROOM_LEN - rd[j]) seg = SP1_SPATIAL_ROOM_LEN - rd[j];
            t[j] = s->room + 2U * rd[j];
        }
        for (size_t i = 0U; i < 2U * seg; i += 2U) {
            // even taps bounce off the wall of their own speaker, odd ones off the far side
            out_lr[i] += g[0] * t[0][i] + g[1] * t[1][i + 1U] + g[2] * t[2][i] +
                         g[3] * t[3][i + 1U] + g[4] * t[4][i] + g[5] * t[5][i + 1U];
            out_lr[i + 1U] += g[0] * t[0][i + 1U] + g[1] * t[1][i] + g[2] * t[2][i + 1U] +
                              g[3] * t[3][i] + g[4] * t[4][i + 1U] + g[5] * t[5][i];
        }
        for (uint32_t j = 0U; j < SP1_MONITOR_TAPS; j++) {
            rd[j] += (uint32_t)seg;
            if (rd[j] == SP1_SPATIAL_ROOM_LEN) rd[j] = 0U;
        }
        out_lr += 2U * seg;
        done += seg;
    }
}

// two speakers at 30 degrees in a dry control room
// with r the far ear over the near one, the sum passes flat and the difference takes (1 - r) / (1 + r)
// so the centre keeps its tone while a panned source gets the delay and the shadow of the head
static SP1_NOINLINE void process_monitor(sp1_spatial_state_t *s, const float *in_lr,
                                         float *out_lr, size_t frames)
{
    const sp1_monitor_cfg_t *cfg = &K_MONITOR_30;
    const uint32_t mask = SP1_SPATIAL_ITD_CF_LEN - 1U;
    const float lo = s->mix < 1.0f ? s->mix : 1.0f;
    const float room = s->mix * (0.25f + 0.75f * s->room_mix) * (1.0f / 0.5125f);
    const float wet = lo * cfg->trim, dry = 1.0f - lo;
    float shadow = s->cf_lp_l, damp_l = s->room_lp_l, damp_r = s->room_lp_r;
    uint32_t wr = s->cf_wr;
    sp1_spatial_bq_st_t side = s->pq_l[1], ear_m = s->pq_l[0], ear_s = s->pq_r[0];

    while (frames) {
        const size_t n = frames > SP1_SPATIAL_BLOCK_FRAMES ? SP1_SPATIAL_BLOCK_FRAMES : frames;
        float clean[2U * SP1_SPATIAL_BLOCK_FRAMES];
        const float *src = in_lr;
        float *ring = s->room + 2U * s->room_wr;
        size_t left = SP1_SPATIAL_ROOM_LEN - s->room_wr;

        if (block_has_nonfinite(src, n)) {
            for (size_t i = 0U; i < n; i++) sp1_sp_sanitize_pair(&src[2U * i], &clean[2U * i], &clean[2U * i + 1U]);
            src = clean;
        }
        for (size_t i = 0U; i < n; i++) {
            const float xl = src[2U * i], xr = src[2U * i + 1U];
            const float m = 0.5f * (xl + xr), d = 0.5f * (xl - xr);
            const float far = sp1_sp_frac_delay(s->cf_buf_l, wr, mask, SP1_ITD_CF_INT, SP1_ITD_CF_FRAC);
            const float near = d - far;

            shadow += cfg->shadow_b * (near - shadow);
            s->cf_buf_l[wr] = cfg->far_hf * near + cfg->far_lf * shadow;
            wr = (wr + 1U) & mask;

            const float ym = sp1_sp_biquad(&ear_m, &cfg->pinna, m);
            const float ys = sp1_sp_biquad(&ear_s, &cfg->pinna, sp1_sp_biquad(&side, &cfg->side, near - far));
            const float send = cfg->centre_send * m;

            damp_l += cfg->damp_b * (send + d - damp_l);
            damp_r += cfg->damp_b * (send - d - damp_r);
            ring[0] = damp_l;
            ring[1] = damp_r;
            ring += 2U;
            if (--left == 0U) ring = s->room;
            out_lr[2U * i] = dry * xl + wet * (ym + ys);
            out_lr[2U * i + 1U] = dry * xr + wet * (ym - ys);
        }
        add_reflections(s, out_lr, n, room);
        s->room_wr = (s->room_wr + (uint32_t)n) % SP1_SPATIAL_ROOM_LEN;
        in_lr += 2U * n;
        out_lr += 2U * n;
        frames -= n;
    }
    sp1_sp_flush_biquad(&side);
    sp1_sp_flush_biquad(&ear_m);
    sp1_sp_flush_biquad(&ear_s);
    s->pq_l[1] = side;
    s->pq_l[0] = ear_m;
    s->pq_r[0] = ear_s;
    s->cf_lp_l = sp1_sp_flush(shadow);
    s->room_lp_l = sp1_sp_flush(damp_l);
    s->room_lp_r = sp1_sp_flush(damp_r);
    s->cf_wr = wr;
}

static void process_wet(sp1_spatial_state_t *s, const float *in_lr,
                        float *out_lr, size_t frames)
{
    switch (s->mode) {
    case SP1_SPATIAL_CROSSFEED:
        process_crossfeed(s, in_lr, out_lr, frames);
        break;
    case SP1_SPATIAL_APPLE:
        process_spatial_engine(s, in_lr, out_lr, frames);
        break;
    case SP1_SPATIAL_DOLBY:
        process_monitor(s, in_lr, out_lr, frames);
        break;
    default:
        if (out_lr != in_lr) memmove(out_lr, in_lr, frames * 2U * sizeof(float));
        break;
    }
}

void sp1_spatial_set_strength(sp1_spatial_state_t *s, float strength)
{
    if (s) s->strength = strength >= 0.0f ? fminf(2.0f, strength) : 0.0f;
}

void sp1_spatial_process_stereo_block(sp1_spatial_state_t *s, const float *in,
                                      float *out, size_t frames)
{
    if (!s || !in || !out || !frames) return;
    if (s->strength == 0.0f && s->mix == 0.0f) {
        if (out != in) memmove(out, in, frames * 2U * sizeof(float));
        s->xfade_pos = SP1_SPATIAL_XFADE_FRAMES;
        s->xfade_arm = false;
        s->xfade_off_l = s->xfade_off_r = 0.0f;
        s->last_l = out[2U * frames - 2U];
        s->last_r = out[2U * frames - 1U];
        return;
    }
    if (s->strength == 1.0f && s->mix == 1.0f) {
        process_wet(s, in, out, frames);
        finish_block(s, out, frames);
        return;
    }
    if (s->mode == SP1_SPATIAL_APPLE || s->mode == SP1_SPATIAL_DOLBY) {
        // parameter-morph spatial modes to avoid phase notches during drags
        while (frames) {
            size_t n = frames > SP1_SPATIAL_BLOCK_FRAMES ? SP1_SPATIAL_BLOCK_FRAMES : frames;
            float step = (float)n / (float)SP1_SPATIAL_XFADE_FRAMES;
            s->mix += sp1_sp_clampf(s->strength - s->mix, -step, step);
            if (s->mix == 0.0f) {
                if (out != in) memmove(out, in, n * 2U * sizeof(float));
                reset_engine_state(s);
            } else {
                process_wet(s, in, out, n);
            }
            finish_block(s, out, n);
            in += n * 2U;
            out += n * 2U;
            frames -= n;
        }
        return;
    }
    while (frames) {
        float wet[2U * SP1_SPATIAL_BLOCK_FRAMES];
        size_t n = frames > SP1_SPATIAL_BLOCK_FRAMES ? SP1_SPATIAL_BLOCK_FRAMES : frames;
        process_wet(s, in, wet, n);
        for (size_t i = 0; i < n; ++i) {
            float step = 1.0f / (float)SP1_SPATIAL_XFADE_FRAMES;
            s->mix += sp1_sp_clampf(s->strength - s->mix, -step, step);
            float mix_cf = s->mix > 1.0f ? 1.0f : s->mix;
            for (size_t j = 2U * i; j < 2U * i + 2U; ++j)
                out[j] = in[j] + mix_cf * (wet[j] - in[j]);
        }
        finish_block(s, out, n);
        if (s->mix == 0.0f) reset_engine_state(s);
        in += n * 2U;
        out += n * 2U;
        frames -= n;
    }
}
