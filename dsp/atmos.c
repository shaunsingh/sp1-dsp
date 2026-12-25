#include "atmos.h"
#include "hot.h"
#include "unpack.h"
#include "data/hrtflut.h"
#include <math.h>
#include <string.h>

#define SP1_NOINLINE  __attribute__((noinline))
#if defined(__GNUC__) && !defined(__clang__)
#define SP1_NOCLONE   __attribute__((noinline, noclone))
#else
#define SP1_NOCLONE   __attribute__((noinline))
#endif
#define SP1_SQRT_HALF 0.70710678118f



#define SP1_ATMOS_DENORM 1.0e-20f

static inline float sp1_at_sanitize(float x)
{
    uint32_t u;
    memcpy(&u, &x, sizeof(u));
    const uint32_t exp = u & 0x7F800000U;
    if (exp == 0x7F800000U) return 0.0f;
#if !defined(__ARM_ARCH_7EM__)
    if (exp == 0U) return 0.0f;
#endif
    return x;
}

static inline float sp1_at_flush(float x)
{
#if !defined(__ARM_ARCH_7EM__)
    if (fabsf(x) < SP1_ATMOS_DENORM) return 0.0f;
#endif
    return x;
}

// fmt: 0=f32, 1=i16, 2=i24 (frame_off = byte offset of frame, ch_off = channel index)
static inline float sp1_at_sample(const void *in, size_t frame, unsigned ch,
                                  unsigned stride_ch, unsigned fmt)
{
    if (fmt == 0U) return sp1_at_sanitize(((const float *)in)[frame * stride_ch + ch]);
    if (fmt == 1U) {
        const int16_t v = ((const int16_t *)in)[frame * stride_ch + ch];
        return (float)v * (1.0f / 32768.0f);
    }
    const uint8_t *p = (const uint8_t *)in + (frame * stride_ch + ch) * 3U;
    return (float)sp1_unpack1(p) * 0x1p-31f;
}

typedef struct {
    float *lr;
    float *send;
    uint32_t wr, n;
    uint32_t stride;
} sp1_at_bin_t;

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
extern void sp1_hrtf_pair_f32_asm(sp1_atmos_pair_t *p, const sp1_hrtf_cfg_t *cfg,
                                  const float *in, const sp1_at_bin_t *bin);
extern void sp1_hrtf_pair_i16_asm(sp1_atmos_pair_t *p, const sp1_hrtf_cfg_t *cfg,
                                  const int16_t *in, const sp1_at_bin_t *bin);
extern void sp1_hrtf_pair_i24_asm(sp1_atmos_pair_t *p, const sp1_hrtf_cfg_t *cfg,
                                  const uint8_t *in, const sp1_at_bin_t *bin);
extern void sp1_atmos_clfe_f32_asm(sp1_atmos_bq_state_t *bq_lfe, const sp1_at_pair_c_t *fc_k,
                                   const sp1_biquad_f32_t *lfe_k, const float *in,
                                   float *lr, float *send24, float *lf_buf,
                                   float send_fc, float lfe_cur, uint32_t pairs, uint32_t stride);
extern void sp1_atmos_clfe_i16_asm(sp1_atmos_bq_state_t *bq_lfe, const sp1_at_pair_c_t *fc_k,
                                   const sp1_biquad_f32_t *lfe_k, const int16_t *in,
                                   float *lr, float *send24, float *lf_buf,
                                   float send_fc, float lfe_cur, uint32_t pairs, uint32_t stride);
extern void sp1_atmos_clfe_i24_asm(sp1_atmos_bq_state_t *bq_lfe, const sp1_at_pair_c_t *fc_k,
                                   const sp1_biquad_f32_t *lfe_k, const uint8_t *in,
                                   float *lr, float *send24, float *lf_buf,
                                   float send_fc, float lfe_cur, uint32_t pairs, uint32_t stride);
extern void sp1_atmos_post_asm(sp1_atmos_bq_state_t *pres_st, const sp1_at_pair_c_t *pres_k,
                               float *lr, const float *lf_buf, uint32_t n);
#endif

static inline float sp1_at_bq(sp1_atmos_bq_state_t *st, const sp1_biquad_f32_t *c, float x)
{
    const float y = c->b0 * x + st->s1;
    st->s1 = c->b1 * x + c->a1_neg * y + st->s2;
    st->s2 = c->b2 * x + c->a2_neg * y;
    return y;
}

static inline sp1_at_pair_c_t sp1_at_prep_pair(const sp1_biquad_f32_t *c, float gain0)
{
    return (sp1_at_pair_c_t){
        c[0].b0 * gain0,
        (c[0].b1 + c[0].b0 * c[0].a1_neg) * gain0,
        (c[0].b2 + c[0].b0 * c[0].a2_neg) * gain0,
        c[0].a1_neg, c[0].a2_neg,
        c[1].b0,
        c[1].b1 + c[1].b0 * c[1].a1_neg,
        c[1].b2 + c[1].b0 * c[1].a2_neg,
        c[1].a1_neg, c[1].a2_neg,
    };
}

static inline sp1_hrtf_cfg_t sp1_at_prep_hrtf(const sp1_biquad_f32_t *c, sp1_1pole_hs_t hs,
                                              float gain, uint32_t delay, float send_w)
{
    return (sp1_hrtf_cfg_t){
        c[0].b0 * gain,
        (c[0].b1 + c[0].b0 * c[0].a1_neg) * gain,
        (c[0].b2 + c[0].b0 * c[0].a2_neg) * gain,
        c[0].a1_neg, c[0].a2_neg,
        c[1].b0,
        c[1].b1 + c[1].b0 * c[1].a1_neg,
        c[1].b2 + c[1].b0 * c[1].a2_neg,
        c[1].a1_neg, c[1].a2_neg,
        1.0f - hs.b,
        hs.b * (1.0f - hs.hf) * hs.g * gain,
        hs.hf * hs.g * gain,
        send_w,
        delay,
    };
}

static inline void sp1_at_bq_pair_2x(const sp1_at_pair_c_t *k,
                                     sp1_atmos_bq_state_t *l0, sp1_atmos_bq_state_t *l1,
                                     sp1_atmos_bq_state_t *r0, sp1_atmos_bq_state_t *r1,
                                     float xl, float xr, float *out_l, float *out_r)
{
    const float ml = k->ab0 * xl + l0->s1;
    const float mr = k->ab0 * xr + r0->s1;
    const float t1al = k->ab1 * xl + l0->s2;
    const float t1ar = k->ab1 * xr + r0->s2;
    const float eal = l0->s1, ear = r0->s1;
    l0->s1 = k->aa1 * eal + t1al;
    r0->s1 = k->aa1 * ear + t1ar;
    const float yl = k->bb0 * ml + l1->s1;
    const float yr = k->bb0 * mr + r1->s1;
    l0->s2 = k->aa2 * eal + k->ab2 * xl;
    r0->s2 = k->aa2 * ear + k->ab2 * xr;

    const float t1bl = k->bb1 * ml + l1->s2;
    const float t1br = k->bb1 * mr + r1->s2;
    const float ebl = l1->s1, ebr = r1->s1;
    l1->s1 = k->ba1 * ebl + t1bl;
    r1->s1 = k->ba1 * ebr + t1br;
    l1->s2 = k->ba2 * ebl + k->bb2 * ml;
    r1->s2 = k->ba2 * ebr + k->bb2 * mr;
    *out_l = yl;
    *out_r = yr;
}

static inline void sp1_hrtf_pair_c(sp1_atmos_pair_t *p, const sp1_hrtf_cfg_t *cfg,
                                   const void *in, unsigned ch_off, unsigned stride_ch,
                                   const sp1_at_bin_t *bin, unsigned fmt)
{
    sp1_atmos_bq_state_t l0 = p->left[0], l1 = p->left[1];
    sp1_atmos_bq_state_t r0 = p->right[0], r1 = p->right[1];
    const sp1_at_pair_c_t k = {
        cfg->ab0, cfg->ab1, cfg->ab2, cfg->aa1, cfg->aa2,
        cfg->bb0, cfg->bb1, cfg->bb2, cfg->ba1, cfg->ba2,
    };
    const float lp_a = cfg->lp_a, lp_b = cfg->lp_b, gh = cfg->gh, send_w = cfg->send_w;
    const uint32_t wr0 = bin->wr, n = bin->n, delay = cfg->delay;
    float ml = p->lp_l, mr = p->lp_r;
    float *lr = bin->lr;
    float *send_lr = bin->send;
    const bool has_hf = (gh != 0.0f);
    for (uint32_t i = 0; i < n; i++) {
        const float xl = sp1_at_sample(in, i, ch_off, stride_ch, fmt);
        const float xr = sp1_at_sample(in, i, ch_off + 1U, stride_ch, fmt);
        float yl, yr;
        sp1_at_bq_pair_2x(&k, &l0, &l1, &r0, &r1, xl, xr, &yl, &yr);
        ml = lp_a * ml + lp_b * xl;
        mr = lp_a * mr + lp_b * xr;
        const float cl = has_hf ? (ml + xl * gh) : ml;
        const float cr = has_hf ? (mr + xr * gh) : mr;
        const uint32_t wi = (wr0 + i) & (SP1_ATMOS_ITD_LEN - 1U);
        const uint32_t ri = (wi - delay) & (SP1_ATMOS_ITD_LEN - 1U);
        p->itd[wi][0] = cl;
        p->itd[wi][1] = cr;
        const float ol = yl + p->itd[ri][1];
        const float or_ = yr + p->itd[ri][0];
        if (has_hf) {
            lr[2U * i] = ol;
            lr[2U * i + 1U] = or_;
            send_lr[2U * i] = send_w * ol;
            send_lr[2U * i + 1U] = send_w * or_;
        } else {
            lr[2U * i] += ol;
            lr[2U * i + 1U] += or_;
            send_lr[2U * i] += send_w * ol;
            send_lr[2U * i + 1U] += send_w * or_;
        }
    }
    p->left[0] = l0; p->left[1] = l1;
    p->right[0] = r0; p->right[1] = r1;
    p->lp_l = ml; p->lp_r = mr;
}

static inline void sp1_at_apply_xfade(sp1_atmos_state_t *s, float *lr, size_t n)
{
    if (s->xfade_arm) {
        s->xfade_off_l = s->last_l - lr[0];
        s->xfade_off_r = s->last_r - lr[1];
        s->xfade_arm = false;
        s->xfade_pos = SP1_ATMOS_XFADE_FRAMES;
    }
    const size_t fade = s->xfade_pos < n ? s->xfade_pos : n;
    for (size_t i = 0; i < fade; i++) {
        const float w = (float)s->xfade_pos * (1.0f / (float)SP1_ATMOS_XFADE_FRAMES);
        lr[2U * i] += s->xfade_off_l * w;
        lr[2U * i + 1U] += s->xfade_off_r * w;
        s->xfade_pos--;
    }
    s->last_l = lr[2U * n - 2U];
    s->last_r = lr[2U * n - 1U];
}

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
_Static_assert(offsetof(sp1_fdn_t, m0) == 16U, "fdn m0 offset");
_Static_assert(offsetof(sp1_fdn_t, d0) == 32U, "fdn d0 offset");
_Static_assert(offsetof(sp1_atmos_pair_t, itd) == 40U, "pair itd offset");
_Static_assert(offsetof(sp1_atmos_state_t, bq_fc) == offsetof(sp1_atmos_state_t, bq_lfe) + 8U, "fc contiguous");
_Static_assert(offsetof(sp1_atmos_state_t, pres_r) == offsetof(sp1_atmos_state_t, pres_l) + 16U, "pres contiguous");
#endif

static inline const sp1_atmos_prof_cfg_t *target_cfg(sp1_atmos_target_t target)
{
    return target == SP1_ATMOS_TARGET_APPLE ? &K_ATMOS_PROF_APPLE : &K_ATMOS_PROF_DOLBY;
}

static inline const sp1_atmos_prof_cfg_t *active_cfg(const sp1_atmos_state_t *s)
{
    return target_cfg(s->target);
}

static void flush_bq(sp1_atmos_bq_state_t *st)
{
    st->s1 = sp1_at_flush(sp1_at_sanitize(st->s1));
    st->s2 = sp1_at_flush(sp1_at_sanitize(st->s2));
}

SP1_NOINLINE static void flush_pair(sp1_atmos_pair_t *p)
{
    flush_bq(&p->left[0]);
    flush_bq(&p->left[1]);
    flush_bq(&p->right[0]);
    flush_bq(&p->right[1]);
    p->lp_l = sp1_at_flush(sp1_at_sanitize(p->lp_l));
    p->lp_r = sp1_at_flush(sp1_at_sanitize(p->lp_r));
}

static void flush_all_states(sp1_atmos_state_t *s)
{
    flush_bq(&s->bq_fc[0]);
    flush_bq(&s->bq_fc[1]);
    flush_bq(&s->pres_l[0]);
    flush_bq(&s->pres_l[1]);
    flush_bq(&s->pres_r[0]);
    flush_bq(&s->pres_r[1]);
    flush_bq(&s->send_hp[0]);
    flush_bq(&s->send_hp[1]);
    flush_pair(&s->front);
    flush_pair(&s->side);
    if (s->layout != SP1_LAYOUT_5_1) flush_pair(&s->aux);
    s->fdn.m0 = sp1_at_flush(sp1_at_sanitize(s->fdn.m0));
    s->fdn.m1 = sp1_at_flush(sp1_at_sanitize(s->fdn.m1));
    s->fdn.m2 = sp1_at_flush(sp1_at_sanitize(s->fdn.m2));
    s->fdn.m3 = sp1_at_flush(sp1_at_sanitize(s->fdn.m3));
}

static float clamp_distance(float d)
{
    d = sp1_at_sanitize(d);
    return d < 0.0f ? 0.0f : d > 2.0f ? 2.0f : d;
}

// exact at close, mid and far
static float along(const float k[3], float d)
{
    const unsigned i = d >= 1.0f;
    const float t = d - (float)i;
    return k[i] * (1.0f - t) + k[i + 1U] * t;
}

// native 48 khz true 4x4 orthogonal h4 fdn params (zero aliasing)
void sp1_atmos_design_room(sp1_atmos_room_t *r, sp1_atmos_target_t target, float distance,
                           const sp1_atmos_binaural_mode_t pair_dist[SP1_ATMOS_PAIR_COUNT])
{
    static const uint16_t delay[4] = { SP1_FDN_D0, SP1_FDN_D1, SP1_FDN_D2, SP1_FDN_D3 };
    if (!r || !pair_dist) return;
    const sp1_atmos_prof_cfg_t *cfg = target_cfg(target);
    const float d = clamp_distance(distance);
    const float k = -3.0f / (48000.0f * along(cfg->rt60_s, d));
    for (unsigned i = 0U; i < 4U; i++) r->g[i] = 0.5f * powf(10.0f, k * (float)delay[i]);
    // each ear feeds the other through one pair of lines, a short decay would leave them unequal by up to 4 db
    const float even = sqrtf((r->g[1] * r->g[1] + r->g[2] * r->g[2]) / (r->g[0] * r->g[0] + r->g[3] * r->g[3]));
    r->g[0] *= even;
    r->g[3] *= even;
    r->damp = along(cfg->damp, d);
    r->wet = along(cfg->wet, d);
    r->dry = along(cfg->dry, d);
    // the wet level already carries the distance, a send that follows it too tilts far bass to one ear by 4 db
    for (unsigned i = 0U; i < SP1_ATMOS_PAIR_COUNT; i++) r->send[i] = K_ATMOS_DIST_SCALE[pair_dist[i]];
}

void sp1_atmos_use_room(sp1_atmos_state_t *s, const sp1_atmos_room_t *r)
{
    if (!s || !r || memcmp(&s->room, r, sizeof(*r)) == 0) return;
    s->room = *r;
    s->cfg_key = 0U;
}

static void design_room(sp1_atmos_state_t *s)
{
    sp1_atmos_room_t r;
    sp1_atmos_design_room(&r, s->target, s->distance, s->pair_dist);
    sp1_atmos_use_room(s, &r);
}

void sp1_atmos_init(sp1_atmos_state_t *s)
{
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->layout = SP1_LAYOUT_7_1;
    s->mode = SP1_ATMOS_MID;
    s->target = SP1_ATMOS_TARGET_DOLBY;
    for (uint32_t i = 0U; i < SP1_ATMOS_PAIR_COUNT; i++) {
        s->pair_dist[i] = SP1_ATMOS_MID;
    }
    s->lfe_gain_db = K_ATMOS_PROF_DOLBY.lfe_default_db;
    s->lfe_current = s->lfe_gain_lin = powf(10.0f, s->lfe_gain_db * 0.05f);
    s->distance = 1.0f;
    design_room(s);
}

void sp1_atmos_set_distance(sp1_atmos_state_t *s, float distance)
{
    if (!s) return;
    s->distance = clamp_distance(distance);
    design_room(s);
}

void sp1_atmos_set_layout(sp1_atmos_state_t *s, sp1_atmos_layout_t layout)
{
    if (!s || (unsigned)layout >= SP1_LAYOUT_COUNT || s->layout == layout) return;
    s->layout = layout;
    memset((unsigned char *)s + offsetof(sp1_atmos_state_t, bq_lfe), 0,
           sizeof(*s) - offsetof(sp1_atmos_state_t, bq_lfe));
    s->xfade_arm = true;
    s->xfade_pos = 0U;
}

void sp1_atmos_set_mode(sp1_atmos_state_t *s, sp1_atmos_binaural_mode_t mode)
{
    if (!s || (unsigned)mode >= SP1_ATMOS_MODE_COUNT || s->mode == mode) return;
    if (mode == SP1_ATMOS_OFF) {
        memset((unsigned char *)s + offsetof(sp1_atmos_state_t, bq_lfe), 0,
               sizeof(*s) - offsetof(sp1_atmos_state_t, bq_lfe));
    }
    s->mode = mode;
    if (mode != SP1_ATMOS_OFF) sp1_atmos_set_distance(s, (float)mode - (float)SP1_ATMOS_NEAR);
    s->xfade_arm = true;
    s->xfade_pos = 0U;
}

void sp1_atmos_set_target(sp1_atmos_state_t *s, sp1_atmos_target_t target)
{
    if (!s || (unsigned)target >= SP1_ATMOS_TARGET_COUNT || s->target == target) return;
    s->target = target;
    sp1_atmos_set_lfe_gain_db(s, active_cfg(s)->lfe_default_db);
    design_room(s);
    s->xfade_arm = true;
    s->xfade_pos = 0U;
}

void sp1_atmos_set_pair_dist(sp1_atmos_state_t *s, sp1_atmos_pair_id_t pair,
                             sp1_atmos_binaural_mode_t dist)
{
    if (!s || (unsigned)pair >= SP1_ATMOS_PAIR_COUNT || (unsigned)dist >= SP1_ATMOS_MODE_COUNT) return;
    s->pair_dist[pair] = dist;
    design_room(s);
}

void sp1_atmos_set_lfe_gain_db(sp1_atmos_state_t *s, float lfe_gain_db)
{
    if (!s) return;
    float g = sp1_at_sanitize(lfe_gain_db);
    if (g < -12.0f) g = -12.0f;
    else if (g > 12.0f) g = 12.0f;
    if (g == s->lfe_gain_db) return;
    s->lfe_gain_db = g;
    s->lfe_gain_lin = powf(10.0f, g * (1.0f / 20.0f));
    s->lfe_step = (s->lfe_gain_lin - s->lfe_current) / (float)SP1_ATMOS_XFADE_FRAMES;
    s->lfe_remaining = SP1_ATMOS_XFADE_FRAMES;
}

static inline float lfe_gain(sp1_atmos_state_t *s)
{
    if (s->lfe_remaining) {
        if (--s->lfe_remaining) s->lfe_current += s->lfe_step;
        else s->lfe_current = s->lfe_gain_lin;
    }
    return s->lfe_current;
}

SP1_NOINLINE static void atmos_center_lfe_c(sp1_atmos_state_t *s,
                                            const void *in, unsigned stride_ch,
                                            float *lr, float *send, float *lf_buf,
                                            uint32_t n, unsigned fmt)
{
    const sp1_at_pair_c_t fc_k = s->fc_k;
    const float send_fc = s->send_fc;
    const sp1_biquad_f32_t lfe_c = K_ATMOS_LFE_150;
    sp1_atmos_bq_state_t fc0 = s->bq_fc[0], fc1 = s->bq_fc[1];
    sp1_atmos_bq_state_t lfe = s->bq_lfe;
    float lfe_cur = s->lfe_current;
    const float lfe_step = s->lfe_step, lfe_lin = s->lfe_gain_lin;
    uint32_t lfe_rem = s->lfe_remaining;

    for (uint32_t i = 0; i < n; i++) {
        const float xc = sp1_at_sample(in, i, 2U, stride_ch, fmt);
        const float xl = sp1_at_sample(in, i, 3U, stride_ch, fmt);
        const float mc = fc_k.ab0 * xc + fc0.s1;
        const float ec0 = fc0.s1;
        fc0.s1 = fc_k.aa1 * ec0 + fc_k.ab1 * xc + fc0.s2;
        const float c = mc + fc1.s1;
        fc0.s2 = fc_k.aa2 * ec0 + fc_k.ab2 * xc;
        const float ec1 = fc1.s1;
        fc1.s1 = fc_k.ba1 * ec1 + fc_k.bb1 * mc + fc1.s2;
        fc1.s2 = fc_k.ba2 * ec1 + fc_k.bb2 * mc;
        if (lfe_rem) {
            if (--lfe_rem) lfe_cur += lfe_step;
            else lfe_cur = lfe_lin;
        }
        lf_buf[i] = sp1_at_bq(&lfe, &lfe_c, xl) * lfe_cur;
        lr[2U * i] += c;
        lr[2U * i + 1U] += c;
        const float sc = send_fc * c;
        send[2U * i] += sc;
        send[2U * i + 1U] += sc;
    }
    s->bq_fc[0] = fc0;
    s->bq_fc[1] = fc1;
    s->bq_lfe = lfe;
    s->lfe_current = lfe_cur;
    s->lfe_remaining = lfe_rem;
}

// the room only gets what is above the low mids
SP1_NOINLINE static void atmos_send_hp(sp1_atmos_state_t *s, float *send, uint32_t n)
{
    const sp1_biquad_f32_t k = K_ATMOS_SEND_HP;
    sp1_atmos_bq_state_t l = s->send_hp[0], r = s->send_hp[1];
    for (uint32_t i = 0; i < n; i++) {
        send[2U * i] = sp1_at_bq(&l, &k, send[2U * i]);
        send[2U * i + 1U] = sp1_at_bq(&r, &k, send[2U * i + 1U]);
    }
    s->send_hp[0] = l;
    s->send_hp[1] = r;
}

SP1_NOINLINE static void atmos_post_c(sp1_atmos_state_t *s,
                                      float *lr, const float *lf_buf, uint32_t n)
{
    const sp1_at_pair_c_t k = s->pres_k;
    sp1_atmos_bq_state_t pl0 = s->pres_l[0], pl1 = s->pres_l[1];
    sp1_atmos_bq_state_t pr0 = s->pres_r[0], pr1 = s->pres_r[1];

    for (uint32_t i = 0; i < n; i++) {
        float ol, or_;
        sp1_at_bq_pair_2x(&k, &pl0, &pl1, &pr0, &pr1, lr[2U * i], lr[2U * i + 1U], &ol, &or_);
        const float bass = lf_buf[i];
        lr[2U * i] = ol + bass;
        lr[2U * i + 1U] = or_ + bass;
    }
    s->pres_l[0] = pl0; s->pres_l[1] = pl1;
    s->pres_r[0] = pr0; s->pres_r[1] = pr1;
}

SP1_NOINLINE static void atmos_downmix(sp1_atmos_state_t *s, const void *in,
                                       unsigned stride_ch, float *lr, size_t frames, unsigned fmt)
{
    for (size_t i = 0; i < frames; i++) {
        const float fc = sp1_at_sample(in, i, 2U, stride_ch, fmt) * SP1_SQRT_HALF;
        const float lf = sp1_at_bq(&s->bq_lfe, &K_ATMOS_LFE_150,
                                   sp1_at_sample(in, i, 3U, stride_ch, fmt)) * lfe_gain(s);
        float sl = sp1_at_sample(in, i, 4U, stride_ch, fmt);
        float sr = sp1_at_sample(in, i, 5U, stride_ch, fmt);
        if (s->layout != SP1_LAYOUT_5_1 && stride_ch >= 8U) {
            sl += sp1_at_sample(in, i, 6U, stride_ch, fmt);
            sr += sp1_at_sample(in, i, 7U, stride_ch, fmt);
        }
        lr[2U * i] = sp1_at_sample(in, i, 0U, stride_ch, fmt) + fc + sl * SP1_SQRT_HALF + lf;
        lr[2U * i + 1U] = sp1_at_sample(in, i, 1U, stride_ch, fmt) + fc + sr * SP1_SQRT_HALF + lf;
    }
    sp1_at_apply_xfade(s, lr, frames);
}

static inline uint32_t sp1_at_pair24(const uint8_t *p)
{
    uint32_t w;
    uint16_t h;
    memcpy(&w, p, 4);
    memcpy(&h, p + 4, 2);
    return w | h;
}

// returns pair activity bits (0..2); sets bit 31 if any f32 sample in ch 0..7 is nan/inf
SP1_NOINLINE static uint32_t scan_pair_activity(const void *in, uint32_t n, uint32_t sl_off,
                                                uint32_t aux_off, bool has_aux, unsigned fmt,
                                                unsigned stride_ch)
{
    uint32_t mask = 0U;
    if (fmt == 2U) {
        // exact zero, a skipped pair must render the same silence
        const uint8_t *p = (const uint8_t *)in;
        const uint32_t step = 3U * stride_ch, so = 3U * sl_off, ao = 3U * aux_off;
        uint32_t f = 0U, sv = 0U, a = 0U;
        for (uint32_t i = 0; i < n; i++, p += step) {
            f |= sp1_at_pair24(p);
            sv |= sp1_at_pair24(p + so);
            if (has_aux) a |= sp1_at_pair24(p + ao);
        }
        if (f) mask |= 1U;
        if (sv) mask |= 2U;
        if (a) mask |= 4U;
    } else if (fmt == 1U) {
        const uint32_t *w = (const uint32_t *)in;
        uint32_t f = 0U, sv = 0U, a = 0U;
        const uint32_t sw = sl_off >> 1U, aw = aux_off >> 1U;
        uint32_t i = 0U;
        if (has_aux) {
            for (; i + 3U < n; i += 4U, w += 16U) {
                f  |= w[0]  | w[4]  | w[8]  | w[12];
                sv |= w[sw] | w[sw + 4U] | w[sw + 8U] | w[sw + 12U];
                a  |= w[aw] | w[aw + 4U] | w[aw + 8U] | w[aw + 12U];
            }
            for (; i < n; i++, w += 4U) {
                f |= w[0]; sv |= w[sw]; a |= w[aw];
            }
        } else {
            for (; i + 3U < n; i += 4U, w += 16U) {
                f  |= w[0]  | w[4]  | w[8]  | w[12];
                sv |= w[sw] | w[sw + 4U] | w[sw + 8U] | w[sw + 12U];
            }
            for (; i < n; i++, w += 4U) {
                f |= w[0]; sv |= w[sw];
            }
        }
        if (f) mask |= 1U;
        if (sv) mask |= 2U;
        if (a) mask |= 4U;
    } else if (fmt == 0U) {
        const uint32_t *w = (const uint32_t *)in;
        uint32_t f = 0U, sv = 0U, a = 0U, bad = 0U;
        for (uint32_t i = 0; i < n; i++, w += 8U) {
            const uint32_t w0 = w[0], w1 = w[1], w2 = w[2], w3 = w[3];
            const uint32_t ws0 = w[sl_off], ws1 = w[sl_off + 1U];
            f |= w0 | w1;
            sv |= ws0 | ws1;
            bad |= ((w0 & 0x7FFFFFFFU) + 0x00800000U) | ((w1 & 0x7FFFFFFFU) + 0x00800000U) |
                   ((w2 & 0x7FFFFFFFU) + 0x00800000U) | ((w3 & 0x7FFFFFFFU) + 0x00800000U) |
                   ((ws0 & 0x7FFFFFFFU) + 0x00800000U) | ((ws1 & 0x7FFFFFFFU) + 0x00800000U);
            if (has_aux) {
                const uint32_t wa0 = w[aux_off], wa1 = w[aux_off + 1U];
                a |= wa0 | wa1;
                bad |= ((wa0 & 0x7FFFFFFFU) + 0x00800000U) | ((wa1 & 0x7FFFFFFFU) + 0x00800000U);
            }
        }
        if (f & 0x7FFFFFFFU) mask |= 1U;
        if (sv & 0x7FFFFFFFU) mask |= 2U;
        if (a & 0x7FFFFFFFU) mask |= 4U;
        if (bad & 0x80000000U) mask |= 0x80000000U;
    } else {
        mask = has_aux ? 7U : 3U;
    }
    return mask;
}

static inline bool pair_state_zero(const sp1_atmos_pair_t *p)
{
    return (p->left[0].s1 == 0.0f && p->left[0].s2 == 0.0f &&
            p->left[1].s1 == 0.0f && p->left[1].s2 == 0.0f &&
            p->right[0].s1 == 0.0f && p->right[0].s2 == 0.0f &&
            p->right[1].s1 == 0.0f && p->right[1].s2 == 0.0f &&
            p->lp_l == 0.0f && p->lp_r == 0.0f);
}

// the front pair opens the mix, without it the accumulators start from silence
static inline void sp1_at_clear(float *lr, float *send, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        lr[2U * i] = lr[2U * i + 1U] = 0.0f;
        send[2U * i] = send[2U * i + 1U] = 0.0f;
    }
}

SP1_NOINLINE static void atmos_render_chunk_c(sp1_atmos_state_t *s, const void *in,
                                              unsigned stride_ch, float *lr, uint32_t n, unsigned fmt,
                                              uint32_t sl_off, uint32_t aux_off,
                                              bool skip_fl, bool skip_sl, bool skip_ax)
{
    float lf_buf[SP1_ATMOS_ITD_LEN];
    float send[2U * SP1_ATMOS_ITD_LEN];
    const uint32_t wr = s->itd_wr;
    const sp1_at_bin_t bin = { lr, send, wr, n, 0U };
    if (skip_fl) sp1_at_clear(lr, send, n);
    else sp1_hrtf_pair_c(&s->front, &s->fl_cfg, in, 0U, stride_ch, &bin, fmt);
    if (!skip_sl) sp1_hrtf_pair_c(&s->side, &s->sl_cfg, in, sl_off, stride_ch, &bin, fmt);
    if (!skip_ax) sp1_hrtf_pair_c(&s->aux, &s->ax_cfg, in, aux_off, stride_ch, &bin, fmt);
    s->itd_wr = (wr + n) & (SP1_ATMOS_ITD_LEN - 1U);
    atmos_center_lfe_c(s, in, stride_ch, lr, send, lf_buf, n, fmt);
    atmos_send_hp(s, send, n);
    sp1_fdn_run_frames(&s->fdn, &s->fcfg, send, lr, n);
    atmos_post_c(s, lr, lf_buf, n);
    sp1_at_apply_xfade(s, lr, n);
}

static uint32_t atmos_cfg_key(const sp1_atmos_state_t *s)
{
    return (uint32_t)s->layout | ((uint32_t)s->target << 3) | 0x80000000U;
}

SP1_NOINLINE static void atmos_sync_cfg(sp1_atmos_state_t *s)
{
    const sp1_atmos_hrtf_core_t *core = &K_ATMOS_HRTF_CORE;
    const sp1_atmos_prof_cfg_t *cfg = active_cfg(s);
    const bool back = s->layout == SP1_LAYOUT_7_1;
    const sp1_atmos_room_t *room = &s->room;
    // dry trim rides on the source gains, sends divide it back out
    const float dry = room->dry, wsc = 1.0f / dry;
    const float send_fl = core->base_send_fl * wsc * room->send[SP1_ATMOS_PAIR_FRONT];
    const float send_sl = core->base_send_sl * wsc * room->send[SP1_ATMOS_PAIR_SIDE];
    const float send_ax = core->base_send_aux * wsc * room->send[SP1_ATMOS_PAIR_AUX];
    s->send_fc = core->base_send_fc * wsc * room->send[SP1_ATMOS_PAIR_FC];
    s->fl_cfg = sp1_at_prep_hrtf(core->fl, core->fl_c, cfg->g_fl * dry, core->itd_fl, send_fl);
    s->sl_cfg = sp1_at_prep_hrtf(core->sl, core->sl_c, cfg->g_sl * dry, core->itd_sl, send_sl);
    s->ax_cfg = back ?
        sp1_at_prep_hrtf(core->bl, core->bl_c, cfg->g_bl * dry, core->itd_bl, send_ax) :
        sp1_at_prep_hrtf(core->tfl, core->tfl_c, cfg->g_tfl * dry, core->itd_tfl, send_ax);
    s->fc_k = sp1_at_prep_pair(core->fc, cfg->g_fc * dry);
    s->pres_k = sp1_at_prep_pair(cfg->pres, 1.0f);
    // damping states carry the old one-pole gain, keep a ringing tail level across room changes
    const float ring = (1.0f - s->fcfg.keep) / room->damp;
    s->fdn.m0 *= ring; s->fdn.m1 *= ring; s->fdn.m2 *= ring; s->fdn.m3 *= ring;
    s->fcfg = sp1_fdn_cfg(room->g, room->damp, 0.35f, room->wet * SP1_SQRT_HALF);
    s->cfg_key = atmos_cfg_key(s);
}

static inline void atmos_ensure_cfg(sp1_atmos_state_t *s)
{
    if (__builtin_expect(s->cfg_key != atmos_cfg_key(s), 0)) atmos_sync_cfg(s);
}

SP1_RAMFUNC SP1_NOCLONE
static void atmos_render_chunk_int(sp1_atmos_state_t *s, const void *in,
                                   unsigned stride_ch, float *lr, uint32_t n, unsigned fmt)
{
    atmos_ensure_cfg(s);
    const bool has_aux = s->layout != SP1_LAYOUT_5_1;
    const bool back = s->layout == SP1_LAYOUT_7_1;
    const uint32_t sl_off = back ? 6U : 4U, aux_off = back ? 4U : 6U;
    const bool aligned = (fmt == 2U) || (((uintptr_t)in & 3U) == 0U);
    uint32_t qm = s->quiet_mask;
    // probe every eighth chunk while all pairs play, every chunk once one goes quiet
    const bool probe = aligned && (qm != 0U || (++s->quiet_probe & 7U) == 0U);
    const uint32_t act = probe ? scan_pair_activity(in, n, sl_off, aux_off, has_aux, fmt, stride_ch) :
                                 (has_aux ? 7U : 3U);

    const bool skip_fl = !(act & 1U) && ((qm & 0x0FU) == 0x0FU) && pair_state_zero(&s->front);
    const bool skip_sl = !(act & 2U) && (((qm >> 4) & 0x0FU) == 0x0FU) && pair_state_zero(&s->side);
    const bool skip_ax = !has_aux || (!(act & 4U) && (((qm >> 8) & 0x0FU) == 0x0FU) && pair_state_zero(&s->aux));
    qm = ((act & 1U) ? 0U : (((qm & 0x0FU) + 1U) > 0x0FU ? 0x0FU : ((qm & 0x0FU) + 1U))) |
         (((act & 2U) ? 0U : ((((qm >> 4) & 0x0FU) + 1U) > 0x0FU ? 0x0FU : (((qm >> 4) & 0x0FU) + 1U))) << 4) |
         (((act & 4U) ? 0U : ((((qm >> 8) & 0x0FU) + 1U) > 0x0FU ? 0x0FU : (((qm >> 8) & 0x0FU) + 1U))) << 8);
    s->quiet_mask = qm;

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    if (__builtin_expect(aligned && (s->lfe_remaining == 0U), 1)) {
        float lf_buf[SP1_ATMOS_ITD_LEN];
        float send[2U * SP1_ATMOS_ITD_LEN];
        const uint32_t wr = s->itd_wr;
        const uint32_t byte_stride = stride_ch * 3U;
        const uint32_t ch_bytes = (fmt == 1U) ? 2U : 3U;
        const uint8_t *p = (const uint8_t *)in;
        const sp1_at_bin_t bin = { lr, send, wr, n, byte_stride };
        if (fmt == 1U) {
            if (skip_fl) sp1_at_clear(lr, send, n);
            else SP1_ICODE(sp1_hrtf_pair_i16_asm)(&s->front, &s->fl_cfg, (const int16_t *)p, &bin);
            if (!skip_sl) SP1_ICODE(sp1_hrtf_pair_i16_asm)(&s->side, &s->sl_cfg, (const int16_t *)(p + sl_off * ch_bytes), &bin);
            if (!skip_ax) SP1_ICODE(sp1_hrtf_pair_i16_asm)(&s->aux, &s->ax_cfg, (const int16_t *)(p + aux_off * ch_bytes), &bin);
        } else {
            if (skip_fl) sp1_at_clear(lr, send, n);
            else SP1_ICODE(sp1_hrtf_pair_i24_asm)(&s->front, &s->fl_cfg, p, &bin);
            if (!skip_sl) SP1_ICODE(sp1_hrtf_pair_i24_asm)(&s->side, &s->sl_cfg, p + sl_off * ch_bytes, &bin);
            if (!skip_ax) SP1_ICODE(sp1_hrtf_pair_i24_asm)(&s->aux, &s->ax_cfg, p + aux_off * ch_bytes, &bin);
        }
        s->itd_wr = (wr + n) & (SP1_ATMOS_ITD_LEN - 1U);
        if (fmt == 1U) {
            SP1_ICODE(sp1_atmos_clfe_i16_asm)(&s->bq_lfe, &s->fc_k, &K_ATMOS_LFE_150, (const int16_t *)in,
                                              lr, send, lf_buf, s->send_fc, s->lfe_current, n, byte_stride);
        } else {
            SP1_ICODE(sp1_atmos_clfe_i24_asm)(&s->bq_lfe, &s->fc_k, &K_ATMOS_LFE_150, (const uint8_t *)in,
                                              lr, send, lf_buf, s->send_fc, s->lfe_current, n, byte_stride);
        }
        atmos_send_hp(s, send, n);
        SP1_ICODE(sp1_fdn_run_asm)(&s->fdn, &s->fcfg, send, lr, n);
        SP1_ICODE(sp1_atmos_post_asm)(s->pres_l, &s->pres_k, lr, lf_buf, n);
        sp1_at_apply_xfade(s, lr, n);
        return;
    }
#endif

    atmos_render_chunk_c(s, in, stride_ch, lr, n, fmt, sl_off, aux_off, skip_fl, skip_sl, skip_ax);
}

static void atmos_render_chunk(sp1_atmos_state_t *s, const void *in,
                               unsigned stride_ch, float *lr, uint32_t n, unsigned fmt)
{
    if (fmt != 0U) {
        atmos_render_chunk_int(s, in, stride_ch, lr, n, fmt);
        return;
    }
    atmos_ensure_cfg(s);
    const bool has_aux = s->layout != SP1_LAYOUT_5_1;
    const bool back = s->layout == SP1_LAYOUT_7_1;
    const uint32_t sl_off = back ? 6U : 4U, aux_off = back ? 4U : 6U;
    const bool aligned = ((uintptr_t)in & 3U) == 0U;
    const uint32_t act = aligned ? scan_pair_activity(in, n, sl_off, aux_off, has_aux, 0U, stride_ch) : 7U;
    uint32_t qm = s->quiet_mask;
    const bool skip_fl = !(act & 1U) && ((qm & 0x0FU) == 0x0FU) && pair_state_zero(&s->front);
    const bool skip_sl = !(act & 2U) && (((qm >> 4) & 0x0FU) == 0x0FU) && pair_state_zero(&s->side);
    const bool skip_ax = !has_aux || (!(act & 4U) && (((qm >> 8) & 0x0FU) == 0x0FU) && pair_state_zero(&s->aux));
    qm = ((act & 1U) ? 0U : (((qm & 0x0FU) + 1U) > 0x0FU ? 0x0FU : ((qm & 0x0FU) + 1U))) |
         (((act & 2U) ? 0U : ((((qm >> 4) & 0x0FU) + 1U) > 0x0FU ? 0x0FU : (((qm >> 4) & 0x0FU) + 1U))) << 4) |
         (((act & 4U) ? 0U : ((((qm >> 8) & 0x0FU) + 1U) > 0x0FU ? 0x0FU : (((qm >> 8) & 0x0FU) + 1U))) << 8);
    s->quiet_mask = qm;
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    if (aligned && !(act & 0x80000000U) && (s->lfe_remaining == 0U)) {
        float lf_buf[SP1_ATMOS_ITD_LEN];
        float send[2U * SP1_ATMOS_ITD_LEN];
        const uint32_t wr = s->itd_wr;
        const sp1_at_bin_t bin = { lr, send, wr, n, 0U };
        if (skip_fl) sp1_at_clear(lr, send, n);
        else sp1_hrtf_pair_f32_asm(&s->front, &s->fl_cfg, (const float *)in, &bin);
        if (!skip_sl) sp1_hrtf_pair_f32_asm(&s->side, &s->sl_cfg, (const float *)in + sl_off, &bin);
        if (!skip_ax) sp1_hrtf_pair_f32_asm(&s->aux, &s->ax_cfg, (const float *)in + aux_off, &bin);
        s->itd_wr = (wr + n) & (SP1_ATMOS_ITD_LEN - 1U);
        sp1_atmos_clfe_f32_asm(&s->bq_lfe, &s->fc_k, &K_ATMOS_LFE_150, (const float *)in,
                               lr, send, lf_buf, s->send_fc, s->lfe_current, n, 0U);
        atmos_send_hp(s, send, n);
        sp1_fdn_run_frames(&s->fdn, &s->fcfg, send, lr, n);
        SP1_ICODE(sp1_atmos_post_asm)(s->pres_l, &s->pres_k, lr, lf_buf, n);
        sp1_at_apply_xfade(s, lr, n);
        return;
    }
#endif
    atmos_render_chunk_c(s, in, stride_ch, lr, n, 0U, sl_off, aux_off, skip_fl, skip_sl, skip_ax);
}

// poison can sit in the 353..1051 frame delay lines long after the output looks clean, drop all of it
SP1_NOINLINE static void atmos_heal(sp1_atmos_state_t *s, float *lr, size_t frames)
{
    memset((unsigned char *)s + offsetof(sp1_atmos_state_t, bq_lfe), 0,
           sizeof(*s) - offsetof(sp1_atmos_state_t, bq_lfe));
    // the next chunk rebuilds the coefficients too
    s->fcfg = (sp1_fdn_cfg_t){0};
    s->cfg_key = 0U;
    for (size_t i = 0; i < 2U * frames; i++) lr[i] = sp1_at_sanitize(lr[i]);
    s->last_l = lr[2U * frames - 2U];
    s->last_r = lr[2U * frames - 1U];
    s->xfade_off_l = sp1_at_sanitize(s->xfade_off_l);
    s->xfade_off_r = sp1_at_sanitize(s->xfade_off_r);
}

static inline void atmos_process(sp1_atmos_state_t *s, const void *in,
                                 unsigned stride_ch, float *out_lr, size_t frames, unsigned fmt)
{
    if (!s || !in || !out_lr || !frames) return;
    float *const lr = out_lr;
    const size_t total = frames;
    if (s->mode == SP1_ATMOS_OFF) {
        atmos_downmix(s, in, stride_ch, out_lr, frames, fmt);
        if (!isfinite(lr[2U * total - 2U] + lr[2U * total - 1U])) atmos_heal(s, lr, total);
        else if (fmt == 0U) for (size_t i = 0; i < 2U * total; i++) lr[i] = sp1_at_sanitize(lr[i]);
        return;
    }
    const size_t frame_bytes = (fmt == 0U) ? (stride_ch * 4U) : (fmt == 1U) ? (stride_ch * 2U) : (stride_ch * 3U);
    const uint8_t *p = (const uint8_t *)in;
    while (frames != 0U) {
        const uint32_t n = frames < SP1_ATMOS_ITD_LEN ? (uint32_t)frames : SP1_ATMOS_ITD_LEN;
        if (fmt != 0U) SP1_ICODE(atmos_render_chunk_int)(s, p, stride_ch, out_lr, n, fmt);
        else atmos_render_chunk(s, p, stride_ch, out_lr, n, 0U);
        p += n * frame_bytes;
        out_lr += 2U * n;
        frames -= n;
    }
    // recursive filters show in the last frame, the reverb only in its damping states
    if (__builtin_expect(!isfinite(out_lr[-1] + out_lr[-2] + s->fdn.m0 + s->fdn.m1 + s->fdn.m2 + s->fdn.m3), 0)) {
        atmos_heal(s, lr, total);
        return;
    }
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    if (fmt != 0U) return;
#endif
    SP1_ICODE(flush_all_states)(s);
}

void sp1_atmos_process_f32_to_stereo(sp1_atmos_state_t *s, const float *in_8ch,
                                     float *out_lr, size_t frames)
{
    atmos_process(s, in_8ch, SP1_ATMOS_MAX_CHANNELS, out_lr, frames, 0U);
}

void sp1_atmos_process_i16_to_stereo(sp1_atmos_state_t *s, const int16_t *in_8ch,
                                     float *out_lr, size_t frames)
{
    atmos_process(s, in_8ch, SP1_ATMOS_MAX_CHANNELS, out_lr, frames, 1U);
}

void sp1_atmos_process_i24_to_stereo(sp1_atmos_state_t *s, const uint8_t *in_pcm,
                                     unsigned channels, float *out_lr, size_t frames)
{
    if (!s || (channels != 6U && channels != 8U)) return;
    if (channels == 6U && s->layout != SP1_LAYOUT_5_1) return;
    atmos_process(s, in_pcm, channels, out_lr, frames, 2U);
}
