#include "peq.h"
#include "ahead.h"
#include "hot.h"
#include "loudness.h"
#include <math.h>
#include <string.h>

#define SP1_I2S_FULL_SCALE_POS 8388607.0f
#define SP1_I2S_FULL_SCALE_NEG (-8388608.0f)
#define SP1_SOFT_KNEE_START    SP1_AHEAD_CEILING
#define SP1_DENORMAL_THRESH    1.0e-20f

static inline uint32_t sp1_peq_magnitude(float x)
{
    const union { float f; uint32_t u; } v = { .f = x };
    return v.u & 0x7fffffffU;
}

static inline float sp1_sanitize_finite(float x)
{
    return (sp1_peq_magnitude(x) >= 0x7f800000U) ? 0.0f : x;
}

static inline float sp1_clamp4(float x)
{
    return (sp1_peq_magnitude(x) <= sp1_peq_magnitude(4.0f)) ? x : copysignf(4.0f, x);
}

static inline float sp1_flush_denormal(float x)
{
#if !defined(__ARM_ARCH_7EM__)
    return (fabsf(x) < SP1_DENORMAL_THRESH) ? 0.0f : x;
#else
    return x;
#endif
}

// c2 quartic knee over [0.95, 1.0499]: exact y'=1/y''=0 at 0.95, 0.99995 cap leaves dither headroom
static inline float sp1_soft_ceiling(float x)
{
    const float ax = fabsf(x);
    if (ax <= SP1_SOFT_KNEE_START) return x;
    if (sp1_peq_magnitude(x) >= 0x7f800000U) return 0.0f;
    float u = (ax - SP1_SOFT_KNEE_START) * 10.010010f;
    if (u > 1.0f) u = 1.0f;
    const float u2 = u * u;
    const float u3 = u2 * u;
    const float p = u + u3 * (0.5f * u - 1.0f);
    return copysignf(SP1_SOFT_KNEE_START + 0.0999f * p, x);
}

// the top bit records any magnitude above the limit, including nan and inf
static inline uint32_t sp1_peq_over(float l, float r, float limit)
{
    const uint32_t bound = sp1_peq_magnitude(limit);
    return (bound - sp1_peq_magnitude(l)) | (bound - sp1_peq_magnitude(r));
}

static inline uint32_t sp1_xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

// 1 xorshift32/frame -> independent 16-bit l/r hp-shaped tpdf (rho_lr = 0)
static inline void sp1_tpdf_hp_pair(uint32_t *rng_state, uint32_t *rng_prev,
                                    float *dl, float *dr)
{
    const uint32_t u = sp1_xorshift32(rng_state);
    const uint32_t prev = *rng_prev;
    const int32_t rl = (int32_t)(int16_t)(u & 0xffffU);
    const int32_t rr = (int32_t)(int16_t)(u >> 16);
    const int32_t pl = (int32_t)(int16_t)(prev & 0xffffU);
    const int32_t pr = (int32_t)(int16_t)(prev >> 16);
    *rng_prev = u;
    *dl = (float)(rl - pl) * (1.0f / 65536.0f);
    *dr = (float)(rr - pr) * (1.0f / 65536.0f);
}

static inline float sp1_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline double sp1_clampd(double x, double lo, double hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline int32_t sp1_float_to_i24_d(float x, float dither_lsb)
{
    float scaled = x * SP1_I2S_FULL_SCALE_POS + dither_lsb;
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    int32_t r;
    __asm__ volatile("vcvtr.s32.f32 %0, %1" : "=t"(r) : "t"(scaled));
    __asm__("ssat %0, #24, %1" : "=r"(r) : "r"(r) : "cc");
    return r;
#else
    if (scaled >= SP1_I2S_FULL_SCALE_POS) return 8388607;
    if (scaled <= SP1_I2S_FULL_SCALE_NEG) return -8388608;
    return (int32_t)lrintf(scaled);
#endif
}

static inline void sp1_peq_peak_block_2x(const sp1_biquad_f32_t *bq,
                                         float *buf_l, float *buf_r,
                                         float *d1l, float *d2l,
                                         float *d1r, float *d2r,
                                         size_t frames)
{
    const float k = bq->b0 - 1.0f;
    const float a1_neg = bq->a1_neg;
    const float a2_neg = bq->a2_neg;
    float s1l = *d1l, s2l = *d2l;
    float s1r = *d1r, s2r = *d2r;

    for (size_t i = 0U; i < frames; i++) {
        const float xl = buf_l[i];
        const float xr = buf_r[i];
        const float gl = k * xl;
        const float gr = k * xr;
        const float el = gl + s1l;
        const float er = gr + s1r;
        const float yl = xl + el;
        const float yr = xr + er;
        s1l = a1_neg * el + s2l;
        s1r = a1_neg * er + s2r;
        s2l = a2_neg * el - gl;
        s2r = a2_neg * er - gr;
        buf_l[i] = yl;
        buf_r[i] = yr;
    }

    *d1l = sp1_flush_denormal(s1l); *d2l = sp1_flush_denormal(s2l);
    *d1r = sp1_flush_denormal(s1r); *d2r = sp1_flush_denormal(s2r);
}

static inline void sp1_peq_peak_pair(const sp1_biquad_f32_t *ba,
                                     const sp1_biquad_f32_t *bb,
                                     float *buf_l, float *buf_r,
                                     float *d1al, float *d2al, float *d1ar, float *d2ar,
                                     float *d1bl, float *d2bl, float *d1br, float *d2br,
                                     size_t frames)
{
    const float ka = ba->b0 - 1.0f, aa1 = ba->a1_neg, aa2 = ba->a2_neg;
    const float kb = bb->b0 - 1.0f, ba1 = bb->a1_neg, ba2 = bb->a2_neg;
    float s1al = *d1al, s2al = *d2al, s1ar = *d1ar, s2ar = *d2ar;
    float s1bl = *d1bl, s2bl = *d2bl, s1br = *d1br, s2br = *d2br;

    for (size_t i = 0U; i < frames; i++) {
        const float xl = buf_l[i];
        const float xr = buf_r[i];

        const float gal = ka * xl;
        const float gar = ka * xr;
        const float eal = gal + s1al;
        const float ear = gar + s1ar;
        const float ml = xl + eal;
        const float mr = xr + ear;
        s1al = aa1 * eal + s2al;
        s1ar = aa1 * ear + s2ar;
        s2al = aa2 * eal - gal;
        s2ar = aa2 * ear - gar;

        const float gbl = kb * ml;
        const float gbr = kb * mr;
        const float ebl = gbl + s1bl;
        const float ebr = gbr + s1br;
        const float yl = ml + ebl;
        const float yr = mr + ebr;
        s1bl = ba1 * ebl + s2bl;
        s1br = ba1 * ebr + s2br;
        s2bl = ba2 * ebl - gbl;
        s2br = ba2 * ebr - gbr;

        buf_l[i] = yl;
        buf_r[i] = yr;
    }

    *d1al = sp1_flush_denormal(s1al); *d2al = sp1_flush_denormal(s2al);
    *d1ar = sp1_flush_denormal(s1ar); *d2ar = sp1_flush_denormal(s2ar);
    *d1bl = sp1_flush_denormal(s1bl); *d2bl = sp1_flush_denormal(s2bl);
    *d1br = sp1_flush_denormal(s1br); *d2br = sp1_flush_denormal(s2br);
}

static inline void sp1_peq_band_block_2x(const sp1_biquad_f32_t *bq,
                                         float *buf_l, float *buf_r,
                                         float *d1l, float *d2l,
                                         float *d1r, float *d2r,
                                         size_t frames)
{
    const float b0 = bq->b0;
    const float b1 = bq->b1 + bq->b0 * bq->a1_neg;
    const float b2 = bq->b2 + bq->b0 * bq->a2_neg;
    const float a1_neg = bq->a1_neg;
    const float a2_neg = bq->a2_neg;

    float s1l = *d1l, s2l = *d2l;
    float s1r = *d1r, s2r = *d2r;

    // interleave l/r to hide fpu latency
    for (size_t i = 0U; i < frames; i++) {
        const float xl = buf_l[i];
        const float xr = buf_r[i];
        const float yl = b0 * xl + s1l;
        const float yr = b0 * xr + s1r;
        const float m1l = b1 * xl + s2l;
        const float m1r = b1 * xr + s2r;
        float el = s1l;
        s1l = a1_neg * el + m1l;
        float er = s1r;
        s1r = a1_neg * er + m1r;
        const float m2l = b2 * xl;
        const float m2r = b2 * xr;
        s2l = a2_neg * el + m2l;
        s2r = a2_neg * er + m2r;
        buf_l[i] = yl;
        buf_r[i] = yr;
    }

    *d1l = sp1_flush_denormal(s1l);
    *d2l = sp1_flush_denormal(s2l);
    *d1r = sp1_flush_denormal(s1r);
    *d2r = sp1_flush_denormal(s2r);
}

// fuse 2 bands in regs to halve buffer traffic
static inline void sp1_peq_band_pair(const sp1_biquad_f32_t *ba,
                                     const sp1_biquad_f32_t *bb,
                                     float *buf_l, float *buf_r,
                                     float *d1al, float *d2al, float *d1ar, float *d2ar,
                                     float *d1bl, float *d2bl, float *d1br, float *d2br,
                                     size_t frames)
{
    const float ab0 = ba->b0, ab1 = ba->b1 + ba->b0 * ba->a1_neg, ab2 = ba->b2 + ba->b0 * ba->a2_neg, aa1 = ba->a1_neg, aa2 = ba->a2_neg;
    const float bb0 = bb->b0, bb1 = bb->b1 + bb->b0 * bb->a1_neg, bb2 = bb->b2 + bb->b0 * bb->a2_neg, ba1 = bb->a1_neg, ba2 = bb->a2_neg;
    float s1al = *d1al, s2al = *d2al, s1ar = *d1ar, s2ar = *d2ar;
    float s1bl = *d1bl, s2bl = *d2bl, s1br = *d1br, s2br = *d2br;

    for (size_t i = 0U; i < frames; i++) {
        const float xl = buf_l[i];
        const float xr = buf_r[i];

        const float ml = ab0 * xl + s1al;
        const float mr = ab0 * xr + s1ar;
        const float t1al = ab1 * xl + s2al;
        const float t1ar = ab1 * xr + s2ar;
        float eal = s1al;
        s1al = aa1 * eal + t1al;
        float ear = s1ar;
        s1ar = aa1 * ear + t1ar;
        const float yl = bb0 * ml + s1bl;
        const float yr = bb0 * mr + s1br;
        const float t2al = ab2 * xl;
        const float t2ar = ab2 * xr;
        s2al = aa2 * eal + t2al;
        s2ar = aa2 * ear + t2ar;

        const float t1bl = bb1 * ml + s2bl;
        const float t1br = bb1 * mr + s2br;
        float ebl = s1bl;
        s1bl = ba1 * ebl + t1bl;
        float ebr = s1br;
        s1br = ba1 * ebr + t1br;
        const float t2bl = bb2 * ml;
        const float t2br = bb2 * mr;
        s2bl = ba2 * ebl + t2bl;
        s2br = ba2 * ebr + t2br;

        buf_l[i] = yl;
        buf_r[i] = yr;
    }

    *d1al = sp1_flush_denormal(s1al); *d2al = sp1_flush_denormal(s2al);
    *d1ar = sp1_flush_denormal(s1ar); *d2ar = sp1_flush_denormal(s2ar);
    *d1bl = sp1_flush_denormal(s1bl); *d2bl = sp1_flush_denormal(s2bl);
    *d1br = sp1_flush_denormal(s1br); *d2br = sp1_flush_denormal(s2br);
}

__attribute__((weak)) void sp1_loudness_process_f32(sp1_loudness_state_t *s,
                                                    const float *in, float *out,
                                                    size_t num_frames);


static inline bool sp1_peq_nonfinite(float x)
{
    return sp1_peq_magnitude(x) >= 0x7f800000U;
}

static __attribute__((noinline)) bool sp1_any_nonfinite(const float *x, size_t n)
{
    uint32_t bad = 0U;
    for (size_t i = 0U; i < n; i++) bad |= 0x7f7fffffU - sp1_peq_magnitude(x[i]);
    return (bad >> 31) != 0U;
}

// a corrupt section falls back to a wire
static void sp1_peq_repair(void *section)
{
    float c[5];
    _Static_assert(sizeof(c) == sizeof(sp1_biquad_f32_t) && sizeof(c) == sizeof(sp1_loudness_biquad_t), "section layout");
    memcpy(c, section, sizeof(c));
    if (sp1_peq_nonfinite(c[0] + c[1] + c[2] + c[3] + c[4])) {
        const float wire[5] = { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
        memcpy(section, wire, sizeof(wire));
    }
}

static void sp1_peq_prepare_runs(sp1_dsp_pipeline_t *p)
{
    for (uint32_t i = 0U; i < p->peq_n_peak; i++) p->peak_run[i] = sp1_bq_prep_peak(p->peq_bq[p->peq_peak_idx[i]]);
    for (uint32_t i = 0U; i < p->peq_n_gen; i++) p->gen_run[i] = sp1_bq_prep_gen(p->peq_bq[p->peq_gen_idx[i]]);
}

// the c loudness filter scrubs its own output, a corrupt section would stay silent for good
static bool sp1_loud_corrupt(const sp1_loudness_state_t *s)
{
    return sp1_peq_nonfinite(s->ls.b0 + s->ls.b1 + s->ls.b2 + s->ls.a1 + s->ls.a2 +
                             s->hs.b0 + s->hs.b1 + s->hs.b2 + s->hs.a1 + s->hs.a2);
}

static bool sp1_loud_poisoned(const sp1_loudness_state_t *s)
{
    return (!s->bypass_active || s->ramping) &&
           sp1_peq_nonfinite(s->z1_ls[0] + s->z1_ls[1] + s->z2_ls[0] + s->z2_ls[1] +
                             s->z1_hs[0] + s->z1_hs[1] + s->z2_hs[0] + s->z2_hs[1]);
}

// undithered pass-through, the only case where a bad sample is dropped without muting the block
static inline bool sp1_dry_unity(const sp1_dsp_pipeline_t *p, const sp1_loudness_state_t *loud, bool tone_any)
{
    return p->bypass_target && !p->bypass_ramping && !p->profile_xfading && !tone_any &&
           (!loud || (loud->bypass_active && !loud->ramping)) &&
           p->digital_trim_rem == 0U && p->digital_trim_cur == 1.0f;
}

// fault path only: drop every recursive state, replace corrupt coefficients, emit digital silence
static __attribute__((noinline)) void sp1_peq_heal(sp1_dsp_pipeline_t *p, sp1_loudness_state_t *loud,
                                                   int32_t *out_i2s_lr, size_t frames)
{
    memset(p->peq_d1, 0, sizeof(p->peq_d1));
    memset(p->peq_d2, 0, sizeof(p->peq_d2));
    memset(p->peq_d1_prev, 0, sizeof(p->peq_d1_prev));
    memset(p->peq_d2_prev, 0, sizeof(p->peq_d2_prev));
    memset(p->tone_d1, 0, sizeof(p->tone_d1));
    memset(p->tone_d2, 0, sizeof(p->tone_d2));
    memset(p->old_d1, 0, sizeof(p->old_d1));
    memset(p->old_d2, 0, sizeof(p->old_d2));
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        sp1_peq_repair(&p->peq_bq[b]);
        sp1_peq_repair(&p->peq_bq_prev[b]);
    }
    for (uint32_t t = 0U; t < 3U; t++) {
        sp1_peq_repair(&p->tone_bq[t]);
        sp1_peq_repair(&p->old_tone[t]);
        sp1_peq_repair(&p->target_tone_bq[t]);
    }
    sp1_peq_prepare_runs(p);
    if (sp1_peq_nonfinite(p->peq_preamp_lin))
        p->peq_preamp_lin = sp1_peq_nonfinite(p->preamp_set) ? 1.0f : p->preamp_set;
    if (sp1_peq_nonfinite(p->peq_preamp_prev_lin)) p->peq_preamp_prev_lin = 1.0f;
    if (sp1_peq_nonfinite(p->bypass_wet) || sp1_peq_nonfinite(p->bypass_ramp_start)) {
        p->bypass_wet = p->bypass_target ? 0.0f : 1.0f;
        p->bypass_ramping = false;
    }
    if (sp1_peq_nonfinite(p->digital_trim_target)) p->digital_trim_target = 0.0f;
    if (sp1_peq_nonfinite(p->digital_trim_cur) || sp1_peq_nonfinite(p->digital_trim_step)) {
        p->digital_trim_cur = p->digital_trim_target;
        p->digital_trim_step = 0.0f;
        p->digital_trim_rem = 0U;
    }
    if (loud) {
        memset(loud->z1_ls, 0, sizeof(loud->z1_ls));
        memset(loud->z2_ls, 0, sizeof(loud->z2_ls));
        memset(loud->z1_hs, 0, sizeof(loud->z1_hs));
        memset(loud->z2_hs, 0, sizeof(loud->z2_hs));
        sp1_peq_repair(&loud->ls_target);
        sp1_peq_repair(&loud->hs_target);
        if (sp1_loud_corrupt(loud)) {
            loud->ls = loud->ls_target;
            loud->hs = loud->hs_target;
        }
    }
    if (p->ahead) sp1_ahead_reset(p->ahead);
    memset(out_i2s_lr, 0, frames * 2U * sizeof(int32_t));
}

static void sp1_peq_rebuild_sched(const uint8_t mask[SP1_PEQ_MAX_BANDS],
                                  uint8_t peaks[SP1_PEQ_MAX_BANDS], uint8_t *n_peak,
                                  uint8_t gens[SP1_PEQ_MAX_BANDS], uint8_t *n_gen)
{
    uint8_t np = 0U, ng = 0U;
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        if (mask[b] == 2U) peaks[np++] = (uint8_t)b;
        else if (mask[b] == 1U) gens[ng++] = (uint8_t)b;
    }
    *n_peak = np;
    *n_gen = ng;
}

#ifndef SP1_PI
#define SP1_PI 3.14159265358979323846
#endif

// raised-cosine fade weights: 0.5 - 0.5*cos(pi*(i+1)/64)
static float sp1_xfade_weight(uint32_t step)
{
    static const float lut[SP1_XFADE_FRAMES] = {
        0.0006022719f, 0.0024076367f, 0.0054117450f, 0.0096073598f, 0.0149843734f, 0.0215298321f, 0.0292279674f, 0.0380602337f,
        0.0480053534f, 0.0590393678f, 0.0711356950f, 0.0842651938f, 0.0983962343f, 0.1134947733f, 0.1295244373f, 0.1464466094f,
        0.1642205226f, 0.1828033579f, 0.2021503478f, 0.2222148835f, 0.2429486279f, 0.2643016316f, 0.2862224533f, 0.3086582838f,
        0.3315550733f, 0.3548576614f, 0.3785099100f, 0.4024548390f, 0.4266347628f, 0.4509914298f, 0.4754661628f, 0.5000000000f,
        0.5245338372f, 0.5490085702f, 0.5733652372f, 0.5975451610f, 0.6214900900f, 0.6451423386f, 0.6684449267f, 0.6913417162f,
        0.7137775467f, 0.7356983684f, 0.7570513721f, 0.7777851165f, 0.7978496522f, 0.8171966421f, 0.8357794774f, 0.8535533906f,
        0.8704755627f, 0.8865052267f, 0.9016037657f, 0.9157348062f, 0.9288643050f, 0.9409606322f, 0.9519946466f, 0.9619397663f,
        0.9707720326f, 0.9784701679f, 0.9850156266f, 0.9903926402f, 0.9945882550f, 0.9975923633f, 0.9993977281f, 1.0000000000f,
    };
    return (step >= SP1_XFADE_FRAMES) ? 1.0f : lut[step];
}

bool sp1_peq_design_biquad(const sp1_peq_band_cfg_t *cfg, float fs_hz,
                           sp1_biquad_f32_t *out)
{
    if (cfg == NULL || out == NULL) return false;

    out->b0 = 1.0f;
    out->b1 = 0.0f;
    out->b2 = 0.0f;
    out->a1_neg = 0.0f;
    out->a2_neg = 0.0f;

    if (!isfinite(fs_hz) || fs_hz <= 0.0f) return false;
    if (!cfg->enabled || cfg->type == SP1_PEQ_BYPASS) return true;
    if (!isfinite(cfg->freq_hz) || !isfinite(cfg->gain_db) || !isfinite(cfg->q)) return false;
    if (cfg->q <= 0.0f || cfg->freq_hz <= 0.0f || cfg->freq_hz >= 0.5f * fs_hz) return false;

    const double fs = (double)fs_hz;
    const double fc = sp1_clampd((double)cfg->freq_hz, 10.0, 0.495 * fs);
    const double gain_db = sp1_clampd((double)cfg->gain_db, -24.0, 24.0);
    const double q = sp1_clampd((double)cfg->q, 0.1, 20.0);

    const double w0 = (2.0 * SP1_PI * fc) / fs;
    const double cos_w0 = cos(w0);
    const double sin_w0 = sin(w0);
    const double alpha = sin_w0 / (2.0 * q);
    const double A = (double)powf(10.0f, (float)(gain_db * (1.0 / 40.0)));

    double b0 = 1.0, b1 = 0.0, b2 = 0.0;
    double a0 = 1.0, a1 = 0.0, a2 = 0.0;

    switch (cfg->type) {
    case SP1_PEQ_PEAKING:
        b0 = 1.0 + alpha * A;
        b1 = -2.0 * cos_w0;
        b2 = 1.0 - alpha * A;
        a0 = 1.0 + alpha / A;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha / A;
        break;
    case SP1_PEQ_LOW_SHELF: {
        const double k = 2.0 * sqrt(A) * alpha;
        b0 = A * ((A + 1.0) - (A - 1.0) * cos_w0 + k);
        b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cos_w0);
        b2 = A * ((A + 1.0) - (A - 1.0) * cos_w0 - k);
        a0 = (A + 1.0) + (A - 1.0) * cos_w0 + k;
        a1 = -2.0 * ((A - 1.0) + (A + 1.0) * cos_w0);
        a2 = (A + 1.0) + (A - 1.0) * cos_w0 - k;
        break;
    }
    case SP1_PEQ_HIGH_SHELF: {
        const double k = 2.0 * sqrt(A) * alpha;
        b0 = A * ((A + 1.0) + (A - 1.0) * cos_w0 + k);
        b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cos_w0);
        b2 = A * ((A + 1.0) + (A - 1.0) * cos_w0 - k);
        a0 = (A + 1.0) - (A - 1.0) * cos_w0 + k;
        a1 = 2.0 * ((A - 1.0) - (A + 1.0) * cos_w0);
        a2 = (A + 1.0) - (A - 1.0) * cos_w0 - k;
        break;
    }
    case SP1_PEQ_LOW_PASS:
        b0 = (1.0 - cos_w0) * 0.5;
        b1 = 1.0 - cos_w0;
        b2 = b0;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;
    case SP1_PEQ_HIGH_PASS:
        b0 = (1.0 + cos_w0) * 0.5;
        b1 = -(1.0 + cos_w0);
        b2 = b0;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;
    default:
        return false;
    }

    if (fabs(a0) < 1.0e-18 || !isfinite(a0)) return false;

    const double inv_a0 = 1.0 / a0;
    const float fb0 = (float)(b0 * inv_a0);
    const float fb1 = (float)(b1 * inv_a0);
    const float fb2 = (float)(b2 * inv_a0);
    const float fa1_neg = (float)(-a1 * inv_a0);
    const float fa2_neg = (float)(-a2 * inv_a0);

    if (!isfinite(fb0) || !isfinite(fb1) || !isfinite(fb2) ||
        !isfinite(fa1_neg) || !isfinite(fa2_neg)) return false;

    // jury stability check: |a2| < 1 and 1 + a1 + a2 > 0 and 1 - a1 + a2 > 0
    const float a1_n = -fa1_neg;
    const float a2_n = -fa2_neg;
    if (fabsf(a2_n) >= 0.999999f || (1.0f + a1_n + a2_n) <= 0.0f || (1.0f - a1_n + a2_n) <= 0.0f) {
        return false;
    }

    out->b0 = fb0;
    out->b1 = fb1;
    out->b2 = fb2;
    out->a1_neg = fa1_neg;
    out->a2_neg = fa2_neg;
    return true;
}

void sp1_dsp_init(sp1_dsp_pipeline_t *p)
{
    if (!p) return;
    memset(p, 0, sizeof(*p));
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        p->peq_bq[b].b0 = 1.0f;
        p->peq_bq_prev[b].b0 = 1.0f;
    }
    for (uint32_t b = 0U; b < 3U; b++) {
        p->tone_bq[b].b0 = 1.0f;
    }
    p->peq_preamp_lin = p->preamp_set = 1.0f;
    p->peq_preamp_prev_lin = 1.0f;
    p->bypass_wet = 1.0f;
    p->digital_trim_target = 1.0f;
    p->digital_trim_cur = 1.0f;
    p->rng_state = 0x5EED1234U;
    p->rng_prev = 0U;
    p->asrc_step_q32 = (1ULL << 32);
}

void sp1_dsp_prepare_preamp(sp1_peq_prepared_t *out, float preamp_db)
{
    if (!out) return;
    float db = isfinite(preamp_db) ? preamp_db : 0.0f;
    out->preamp_lin = powf(10.0f, sp1_clampf(db, -24.0f, 12.0f) * 0.05f);
}

typedef struct { float dc, ny, slope; } sp1_mag_poly_t;

static sp1_mag_poly_t mag_poly(double a, double b, double c)
{
    return (sp1_mag_poly_t){ (float)(a + b + c), (float)(a - b + c), (float)(2 * (a - c)) };
}

static float mag_power(sp1_mag_poly_t p, float u)
{
    float x = p.dc - p.ny * u;
    return x * x + u * p.slope * p.slope;
}

static float cascade_power(const sp1_mag_poly_t *num, const sp1_mag_poly_t *den,
                           unsigned count, float u)
{
    float power = 1.0f;
    for (unsigned i = 0; i < count; ++i)
        power *= mag_power(num[i], u) / mag_power(den[i], u);
    return power;
}

static float profile_peak(const sp1_peq_prepared_t *p, const sp1_peq_profile_t *prof)
{
    sp1_mag_poly_t num[SP1_PEQ_MAX_BANDS], den[SP1_PEQ_MAX_BANDS];
    float max_q = 2.0f, nyquist = 1.0f;
    unsigned n = 0;
    for (unsigned i = 0; i < SP1_PEQ_MAX_BANDS; ++i) {
        if (!p->mask[i]) continue;
        const sp1_biquad_f32_t *b = &p->bq[i];
        den[n] = mag_poly(1, -b->a1_neg, -b->a2_neg);
        num[n] = mag_poly(b->b0, b->b1, b->b2);
        if (p->mask[i] == 2U) {
            num[n] = den[n];
            num[n].slope += 4.0f * (b->b0 - 1.0f);
        }
        max_q = fmaxf(max_q, fminf(prof->bands[i].q, 20.0f));
        nyquist *= num[n].ny / den[n].ny;
        ++n;
    }
    if (!n) return 0.0f;
    float best = fmaxf(nyquist * nyquist, cascade_power(num, den, n, 0));
    const float step = 1.0f + 0.12f / max_q;
    for (float u = 1.e-9f; u < 1.e7f; u *= step)
        best = fmaxf(best, cascade_power(num, den, n, u));
    for (unsigned i = 0; i < SP1_PEQ_MAX_BANDS; ++i) {
        if (!p->mask[i]) continue;
        float hz = sp1_clampf(prof->bands[i].freq_hz, 10, 23760);
        float t = tanf(hz * (3.14159265f / 48000.0f));
        best = fmaxf(best, cascade_power(num, den, n, t * t));
    }
    return 10.0f * log10f(fmaxf(1.0f, best));
}

void sp1_dsp_prepare_peq_profile(const sp1_peq_profile_t *prof, sp1_peq_prepared_t *out)
{
    if (!prof || !out) return;
    sp1_biquad_f32_t *new_bq = out->bq;
    uint8_t *new_mask = out->mask;
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        const sp1_peq_band_cfg_t *cfg = &prof->bands[b];
        const bool is_gain_band = cfg->type == SP1_PEQ_PEAKING ||
                                  cfg->type == SP1_PEQ_LOW_SHELF ||
                                  cfg->type == SP1_PEQ_HIGH_SHELF;
        if (cfg->enabled && cfg->type != SP1_PEQ_BYPASS &&
            !(is_gain_band && fabsf(cfg->gain_db) < 0.05f) &&
            sp1_peq_design_biquad(cfg, (float)SP1_SAMPLE_RATE_HZ, &new_bq[b])) {
            const sp1_biquad_f32_t *bq = &new_bq[b];
            const bool unity = bq->b0 == 1.0f && bq->b1 == -bq->a1_neg && bq->b2 == -bq->a2_neg;
            new_mask[b] = unity ? 0U : ((cfg->type == SP1_PEQ_PEAKING) ? 2U : 1U);
        } else {
            new_bq[b] = (sp1_biquad_f32_t){ 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
            new_mask[b] = 0U;
        }
    }

    out->peak_db = profile_peak(out, prof);
    sp1_dsp_prepare_preamp(out, prof->preamp_db);
    out->global_bypass = prof->global_bypass;
}

void sp1_dsp_apply_peq_profile(sp1_dsp_pipeline_t *p, const sp1_peq_prepared_t *prepared)
{
    if (!p || !prepared) return;
    if (p->profile_xfading && p->profile_xfade_pos) {
        p->queued = true;
        p->next = *prepared;
        p->peq_peak_db = fmaxf(p->peq_peak_db, prepared->peak_db);
        return;
    }
    if (p->has_profile && !p->profile_xfading) {
        memcpy(p->peq_bq_prev, p->peq_bq, sizeof(p->peq_bq));
        memcpy(p->peq_d1_prev, p->peq_d1, sizeof(p->peq_d1));
        memcpy(p->peq_d2_prev, p->peq_d2, sizeof(p->peq_d2));
        memcpy(p->peq_prev_mask, p->peq_active_mask, sizeof(p->peq_active_mask));
        memcpy(p->peq_prev_peak_idx, p->peq_peak_idx, sizeof(p->peq_peak_idx));
        memcpy(p->peq_prev_gen_idx, p->peq_gen_idx, sizeof(p->peq_gen_idx));
        p->peq_prev_n_peak = p->peq_n_peak;
        p->peq_prev_n_gen = p->peq_n_gen;
        p->peq_preamp_prev_lin = p->peq_preamp_lin;
    }

    memcpy(p->peq_bq, prepared->bq, sizeof(p->peq_bq));
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) sp1_peq_repair(&p->peq_bq[b]);
    memcpy(p->peq_active_mask, prepared->mask, sizeof(p->peq_active_mask));
    sp1_peq_rebuild_sched(p->peq_active_mask, p->peq_peak_idx, &p->peq_n_peak,
                          p->peq_gen_idx, &p->peq_n_gen);
    sp1_peq_prepare_runs(p);
    memset(p->peq_d1, 0, sizeof(p->peq_d1));
    memset(p->peq_d2, 0, sizeof(p->peq_d2));
    p->active_peak_db = prepared->peak_db;
    p->peq_peak_db = prepared->global_bypass ? 0 : prepared->peak_db;
    p->peq_preamp_lin = p->preamp_set = prepared->preamp_lin;
    p->profile_xfading = p->has_profile;
    p->profile_xfade_pos = 0U;
    if (p->has_profile) {
        sp1_dsp_set_bypass(p, prepared->global_bypass);
    } else {
        p->has_profile = true;
        p->bypass_target = prepared->global_bypass;
        p->bypass_ramping = false;
        p->bypass_wet = prepared->global_bypass ? 0.0f : 1.0f;
    }
}

void sp1_dsp_set_peq_profile(sp1_dsp_pipeline_t *p, const sp1_peq_profile_t *prof)
{
    if (!p || !prof) return;
    sp1_peq_prepared_t prepared;
    sp1_dsp_prepare_peq_profile(prof, &prepared);
    sp1_dsp_apply_peq_profile(p, &prepared);
}

void sp1_dsp_set_bypass(sp1_dsp_pipeline_t *p, bool bypass)
{
    if (!p || (bypass == p->bypass_target && !p->bypass_ramping)) return;
    p->peq_peak_db = bypass ? 0 : p->active_peak_db;
    p->bypass_target = bypass;
    p->bypass_ramp_start = p->bypass_wet;
    p->bypass_ramp_end = bypass ? 0.0f : 1.0f;
    p->bypass_ramp_pos = 0U;
    p->bypass_ramping = true;
}

void sp1_dsp_set_digital_trim(sp1_dsp_pipeline_t *p, float linear_gain)
{
    if (!p) return;
    if (!isfinite(linear_gain)) linear_gain = 0.0f;
    const float target = sp1_clampf(linear_gain, 0.0f, 1.0f);
    p->digital_trim_target = target;
    if (fabsf(target - p->digital_trim_cur) < 1.0e-7f) {
        p->digital_trim_cur = target;
        p->digital_trim_rem = 0U;
        p->digital_trim_step = 0.0f;
        return;
    }
    p->digital_trim_rem = SP1_XFADE_FRAMES;
    p->digital_trim_step = (target - p->digital_trim_cur) / (float)SP1_XFADE_FRAMES;
}

static float tone_peak_db(const float db[3])
{
    float l = fmaxf(0, db[0]);
    float m = fmaxf(0, db[1]);
    float h = fmaxf(0, db[2]);
    float mx = fmaxf(fmaxf(l, m), h);
    return mx + 0.012f * (l + m + h - mx);
}

float sp1_dsp_get_tone_target_peak_db(const sp1_dsp_pipeline_t *p)
{
    return p ? tone_peak_db(p->target_tone_db) : 0.0f;
}

float sp1_dsp_get_tone_peak_db(const sp1_dsp_pipeline_t *p)
{
    if (!p) return 0.0f;
    float peak = tone_peak_db(p->tone_db);
    if (!p->tone_fade) return peak;
    return fmaxf(p->old_tone_peak_db, fmaxf(peak, sp1_dsp_get_tone_target_peak_db(p)));
}

static void apply_tone_target(sp1_dsp_pipeline_t *p)
{
    if (p->tone_fade && p->tone_fade < SP1_XFADE_FRAMES) return;
    for (unsigned i = 0; i < 3; ++i) {
        float db = p->target_tone_db[i];
        if (db == p->tone_db[i]) continue;
        if (!p->tone_fade) {
            memcpy(p->old_tone, p->tone_bq, sizeof(p->old_tone));
            memcpy(p->old_d1, p->tone_d1, sizeof(p->old_d1));
            memcpy(p->old_d2, p->tone_d2, sizeof(p->old_d2));
            memcpy(p->old_mask, p->tone_active_mask, sizeof(p->old_mask));
            p->old_tone_peak_db = tone_peak_db(p->tone_db);
            p->tone_fade = SP1_XFADE_FRAMES;
        }
        p->tone_db[i] = db;
        p->tone_bq[i] = p->target_tone_bq[i];
        p->tone_active_mask[i] = (uint8_t)(db == 0.0f ? 0 : i == 1U ? 2 : 1);
        memset(p->tone_d1[i], 0, sizeof(p->tone_d1[i]));
        memset(p->tone_d2[i], 0, sizeof(p->tone_d2[i]));
    }
}

void sp1_dsp_set_tone_db(sp1_dsp_pipeline_t *p, uint8_t idx, float gain_db)
{
    if (!p || idx >= 3U) return;
    if (!isfinite(gain_db)) gain_db = 0.0f;
    const float limit = idx == 0U ? SP1_LOW_DB : SP1_TONE_DB;
    gain_db = sp1_clampf(gain_db, -limit, limit);
    float qdb = roundf(gain_db * 10.0f) * 0.1f;
    if (qdb == p->target_tone_db[idx]) return;
    static const sp1_peq_type_t types[3] = { SP1_PEQ_LOW_SHELF, SP1_PEQ_PEAKING, SP1_PEQ_HIGH_SHELF };
    static const float freqs[3] = { 140.0f, 1000.0f, 9000.0f };
    static const float qs[3] = { 0.70f, 0.7f, 0.707f };
    sp1_peq_band_cfg_t cfg = {
        .type = types[idx],
        .freq_hz = freqs[idx],
        .gain_db = qdb,
        .q = qs[idx],
        .enabled = qdb != 0.0f,
    };
    sp1_biquad_f32_t bq;
    if (!sp1_peq_design_biquad(&cfg, (float)SP1_SAMPLE_RATE_HZ, &bq)) return;
    p->target_tone_db[idx] = qdb;
    p->target_tone_bq[idx] = bq;
    apply_tone_target(p);
}

static __attribute__((noinline)) void sp1_peq_run_tone_block(
    sp1_dsp_pipeline_t *p, float *buf_l, float *buf_r, size_t frames)
{
    enum { TILE = 16 };
    float old_l[TILE], old_r[TILE];
    while (frames) {
        size_t n = frames;
        const bool fading = p->tone_fade != 0U;
        if (fading) {
            if (n > p->tone_fade) n = p->tone_fade;
            if (n > TILE) n = TILE;
            memcpy(old_l, buf_l, n * sizeof(float));
            memcpy(old_r, buf_r, n * sizeof(float));
            static const unsigned order[3] = {0, 2, 1};
            for (unsigned j = 0; j < 3; ++j) {
                unsigned i = order[j];
                if (!p->old_mask[i]) continue;
                float *a = p->old_d1[i], *b = p->old_d2[i];
                if (p->old_mask[i] == 2)
                    sp1_peq_peak_block_2x(&p->old_tone[i], old_l, old_r, a, b, a + 1, b + 1, n);
                else
                    sp1_peq_band_block_2x(&p->old_tone[i], old_l, old_r, a, b, a + 1, b + 1, n);
            }
        }
        const uint8_t *mask = p->tone_active_mask;
        float (*a)[2] = p->tone_d1, (*b)[2] = p->tone_d2;
        if (mask[0] && mask[2]) {
            sp1_peq_band_pair(&p->tone_bq[0], &p->tone_bq[2], buf_l, buf_r,
                              a[0], b[0], a[0] + 1, b[0] + 1,
                              a[2], b[2], a[2] + 1, b[2] + 1, n);
        } else if (mask[0] || mask[2]) {
            unsigned i = mask[0] ? 0U : 2U;
            sp1_peq_band_block_2x(&p->tone_bq[i], buf_l, buf_r,
                                  a[i], b[i], a[i] + 1, b[i] + 1, n);
        }
        if (mask[1]) {
            sp1_peq_peak_block_2x(&p->tone_bq[1], buf_l, buf_r,
                                  a[1], b[1], a[1] + 1, b[1] + 1, n);
        }
        if (!fading) return;
        for (size_t i = 0; i < n; ++i) {
            float w = sp1_xfade_weight(SP1_XFADE_FRAMES - p->tone_fade--);
            buf_l[i] = old_l[i] + w * (buf_l[i] - old_l[i]);
            buf_r[i] = old_r[i] + w * (buf_r[i] - old_r[i]);
        }
        if (!p->tone_fade) apply_tone_target(p);
        buf_l += n;
        buf_r += n;
        frames -= n;
    }
}

static void sp1_peq_run_bank_block(
    const sp1_biquad_f32_t bq[SP1_PEQ_MAX_BANDS],
    float d1[SP1_PEQ_MAX_BANDS][2],
    float d2[SP1_PEQ_MAX_BANDS][2],
    const uint8_t peaks[SP1_PEQ_MAX_BANDS], uint8_t n_peak,
    const uint8_t gens[SP1_PEQ_MAX_BANDS], uint8_t n_gen,
    float *buf_l, float *buf_r, size_t frames)
{
    uint32_t j = 0U;
    for (; j + 1U < n_peak; j += 2U) {
        const uint32_t a = peaks[j], b = peaks[j + 1U];
        sp1_peq_peak_pair(&bq[a], &bq[b], buf_l, buf_r,
                          &d1[a][0], &d2[a][0], &d1[a][1], &d2[a][1],
                          &d1[b][0], &d2[b][0], &d1[b][1], &d2[b][1], frames);
    }
    if (j < n_peak) {
        const uint32_t a = peaks[j];
        sp1_peq_peak_block_2x(&bq[a], buf_l, buf_r,
                              &d1[a][0], &d2[a][0], &d1[a][1], &d2[a][1], frames);
    }

    j = 0U;
    for (; j + 1U < n_gen; j += 2U) {
        const uint32_t a = gens[j], b = gens[j + 1U];
        sp1_peq_band_pair(&bq[a], &bq[b], buf_l, buf_r,
                          &d1[a][0], &d2[a][0], &d1[a][1], &d2[a][1],
                          &d1[b][0], &d2[b][0], &d1[b][1], &d2[b][1], frames);
    }
    if (j < n_gen) {
        const uint32_t a = gens[j];
        sp1_peq_band_block_2x(&bq[a], buf_l, buf_r,
                              &d1[a][0], &d2[a][0], &d1[a][1], &d2[a][1], frames);
    }
}

static inline void sp1_emit_frame(float l, float r, int32_t *out, uint32_t *rng, uint32_t *rng_prev)
{
    float dl, dr;
    if ((sp1_peq_over(l, r, SP1_SOFT_KNEE_START) >> 31) != 0U) {
        l = sp1_soft_ceiling(l);
        r = sp1_soft_ceiling(r);
    }
    sp1_tpdf_hp_pair(rng, rng_prev, &dl, &dr);
    out[0] = sp1_float_to_i24_d(l, dl);
    out[1] = sp1_float_to_i24_d(r, dr);
}

static bool sp1_tone_boosted(const sp1_dsp_pipeline_t *p)
{
    return p->tone_fade || p->tone_db[0] > 0.0f || p->tone_db[1] > 0.0f || p->tone_db[2] > 0.0f;
}

// false on a non-finite value anywhere in the block, the caller mutes and heals
static __attribute__((noinline)) bool sp1_dsp_process_slow(
    sp1_dsp_pipeline_t *p, const float *in_lr, int32_t *out_i2s_lr,
    size_t frames, bool loud_active, bool fault)
{
    float xl_b[SP1_BLOCK_FRAMES], xr_b[SP1_BLOCK_FRAMES];
    float cur_l[SP1_BLOCK_FRAMES], cur_r[SP1_BLOCK_FRAMES];
    float prev_l[SP1_BLOCK_FRAMES], prev_r[SP1_BLOCK_FRAMES];
    float wet_f[SP1_BLOCK_FRAMES];
    const bool need_cur = (p->bypass_wet > 0.0f || p->bypass_ramping || p->profile_xfading);
    const bool need_prev = p->profile_xfading;
    const float trim_step = p->digital_trim_rem ? p->digital_trim_step : 0.0f;

    for (size_t i = 0U; i < frames; i++) {
        const float xl = sp1_sanitize_finite(in_lr[2U * i]);
        const float xr = sp1_sanitize_finite(in_lr[2U * i + 1U]);
        xl_b[i] = sp1_clamp4(xl);
        xr_b[i] = sp1_clamp4(xr);
        if (need_cur) { cur_l[i] = xl_b[i]; cur_r[i] = xr_b[i]; }
        if (need_prev) { prev_l[i] = xl_b[i]; prev_r[i] = xr_b[i]; }
    }
    if (need_cur) {
        sp1_peq_run_bank_block(p->peq_bq, p->peq_d1, p->peq_d2,
                               p->peq_peak_idx, p->peq_n_peak,
                               p->peq_gen_idx, p->peq_n_gen,
                               cur_l, cur_r, frames);
    }
    if (need_prev) {
        sp1_peq_run_bank_block(p->peq_bq_prev, p->peq_d1_prev, p->peq_d2_prev,
                               p->peq_prev_peak_idx, p->peq_prev_n_peak,
                               p->peq_prev_gen_idx, p->peq_prev_n_gen,
                               prev_l, prev_r, frames);
    }
    const bool tone_any = p->tone_fade || p->tone_active_mask[0] || p->tone_active_mask[1] || p->tone_active_mask[2];
    sp1_ahead_t *const ahead = frames == SP1_BLOCK_FRAMES ? p->ahead : NULL;

    uint32_t rng = p->rng_state;
    for (size_t i = 0U; i < frames; i++) {
        float wet = p->bypass_wet;
        if (p->bypass_ramping) {
            const float w = sp1_xfade_weight(p->bypass_ramp_pos++);
            wet = p->bypass_ramp_start + (p->bypass_ramp_end - p->bypass_ramp_start) * w;
            if (p->bypass_ramp_pos >= SP1_XFADE_FRAMES) {
                wet = p->bypass_ramp_end;
                p->bypass_ramping = false;
            }
            p->bypass_wet = wet;
        }
        wet_f[i] = wet;
        float trim = p->digital_trim_cur;
        if (p->digital_trim_rem > 0U) {
            trim += p->digital_trim_step;
            if (--p->digital_trim_rem == 0U) trim = p->digital_trim_target;
            p->digital_trim_cur = trim;
        }
        float yl = xl_b[i], yr = xr_b[i];
        if (need_cur) {
            yl = cur_l[i] * p->peq_preamp_lin;
            yr = cur_r[i] * p->peq_preamp_lin;
            if (p->profile_xfading) {
                const float w = sp1_xfade_weight(p->profile_xfade_pos++);
                float pl = prev_l[i] * p->peq_preamp_prev_lin;
                float pr = prev_r[i] * p->peq_preamp_prev_lin;
                yl = pl + (yl - pl) * w;
                yr = pr + (yr - pr) * w;
                if (p->profile_xfade_pos >= SP1_XFADE_FRAMES) p->profile_xfading = false;
            }
        }
        xl_b[i] = xl_b[i] + (yl - xl_b[i]) * wet;
        xr_b[i] = xr_b[i] + (yr - xr_b[i]) * wet;
        cur_l[i] = trim;
    }
    const bool boosted = ahead && sp1_tone_boosted(p);
    if (boosted) {
        float *dry = ahead->dry[ahead->now];
        for (size_t i = 0U; i < frames; i++) {
            dry[2U * i] = xl_b[i] * cur_l[i];
            dry[2U * i + 1U] = xr_b[i] * cur_l[i];
        }
    }
    if (tone_any) {
        sp1_peq_run_tone_block(p, xl_b, xr_b, frames);
    }
    // a fade can end inside the block and hide a fault of the outgoing side, so every frame counts
    if (fault || sp1_any_nonfinite(xl_b, frames) || sp1_any_nonfinite(xr_b, frames) ||
        sp1_peq_nonfinite(cur_l[frames - 1U] + trim_step)) return false;
    if (ahead) {
        float *mix = ahead->mix[ahead->now];
        uint32_t dither = tone_any || loud_active;
        for (size_t i = 0U; i < frames; i++) {
            mix[2U * i] = xl_b[i] * cur_l[i];
            mix[2U * i + 1U] = xr_b[i] * cur_l[i];
            dither |= wet_f[i] != 0.0f || cur_l[i] != 1.0f;
        }
        float lr[SP1_BLOCK_FRAMES * 2U];
        const float *src = sp1_ahead_run(ahead, boosted, &dither, lr);
        SP1_ICODE(sp1_emit_i24_stereo)(src, out_i2s_lr, frames, 1.0f, dither, &p->rng_state, &p->rng_prev);
        return true;
    }
    uint32_t rng_prev = p->rng_prev;
    for (size_t i = 0U; i < frames; i++) {
        float out_l = xl_b[i] * cur_l[i];
        float out_r = xr_b[i] * cur_l[i];
        const bool is_unity_dry = (!tone_any && !loud_active && wet_f[i] == 0.0f && cur_l[i] == 1.0f);
        if (!is_unity_dry) {
            sp1_emit_frame(out_l, out_r, &out_i2s_lr[2U * i], &rng, &rng_prev);
        } else {
            out_i2s_lr[2U * i] = sp1_float_to_i24_d(sp1_sanitize_finite(out_l), 0.0f);
            out_i2s_lr[2U * i + 1U] = sp1_float_to_i24_d(sp1_sanitize_finite(out_r), 0.0f);
        }
    }
    p->rng_state = rng;
    p->rng_prev = rng_prev;
    return true;
}

// advance the output trim ramp by one chunk and apply it per frame, same steps as the slow path
// unity collects one bit per frame at exactly 1, false when the ramp itself is corrupt
static inline bool sp1_digital_trim_step_block(sp1_dsp_pipeline_t *p, const float *in_lr,
                                               float *out_lr, size_t chunk, uint32_t unity[2])
{
    float trim = p->digital_trim_cur;
    const float step = p->digital_trim_step;
    uint32_t rem = p->digital_trim_rem;
    for (size_t i = 0U; i < chunk; i++) {
        if (rem > 1U) {
            trim += step;
            rem--;
        } else {
            trim = p->digital_trim_target;
            rem = 0U;
        }
        if (trim == 1.0f) unity[i >> 5] |= 1U << (i & 31U);
        out_lr[2U * i] = in_lr[2U * i] * trim;
        out_lr[2U * i + 1U] = in_lr[2U * i + 1U] * trim;
    }
    p->digital_trim_rem = rem;
    p->digital_trim_cur = trim;
    return !sp1_peq_nonfinite(trim + step);
}

#if !defined(__ARM_ARCH_7EM__) || !defined(__ARM_FP)
void sp1_emit_i24_stereo(const float *in_lr, int32_t *out_i2s_lr, size_t frames, float gain,
                         uint32_t dither_flag, uint32_t *rng_io, uint32_t *rng_prev_io)
{
    for (size_t i = 0U; i < 2U * frames; i += 2U) {
        const float l = in_lr[i], r = in_lr[i + 1U];
        if (dither_flag) {
            sp1_emit_frame(l * gain, r * gain, &out_i2s_lr[i], rng_io, rng_prev_io);
        } else {
            out_i2s_lr[i] = sp1_float_to_i24_d(sp1_sanitize_finite(l) * gain, 0.0f);
            out_i2s_lr[i + 1U] = sp1_float_to_i24_d(sp1_sanitize_finite(r) * gain, 0.0f);
        }
    }
}

void sp1_scale_stereo_f32(float *lr, size_t frames, float gain)
{
    for (size_t i = 0U; i < 2U * frames; i++) lr[i] *= gain;
}
#endif

// a dry ramp: ceiling and dither pause on every frame that sits at exactly unity
static __attribute__((noinline)) void sp1_emit_ramp(sp1_dsp_pipeline_t *p, const float *lr,
                                                    int32_t *out, size_t frames, const uint32_t unity[2])
{
    for (size_t i = 0U; i < frames;) {
        const uint32_t pass = (unity[i >> 5] >> (i & 31U)) & 1U;
        size_t end = i + 1U;
        while (end < frames && ((unity[end >> 5] >> (end & 31U)) & 1U) == pass) end++;
        // the dithered kernel works on frame pairs
        const size_t even = (end - i) & ~(size_t)1U;
        SP1_ICODE(sp1_emit_i24_stereo)(lr + 2U * i, out + 2U * i, pass ? end - i : even, 1.0f, !pass,
                                       &p->rng_state, &p->rng_prev);
        i += even;
        if (!pass && i != end)
            sp1_emit_frame(lr[2U * i], lr[2U * i + 1U], &out[2U * i], &p->rng_state, &p->rng_prev);
        i = end;
    }
}

// bring the block to output level inside the lookahead slot and swap it for the previous one
// null when the trim ramp is corrupt
static __attribute__((noinline)) const float *sp1_peq_ahead(sp1_dsp_pipeline_t *p, const float *src,
                                                            float gain, bool boosted, uint32_t *dither, float *out)
{
    sp1_ahead_t *s = p->ahead;
    float *mix = s->mix[s->now], *dry = s->dry[s->now];
    const size_t frames = SP1_BLOCK_FRAMES;
    if (p->digital_trim_rem && sp1_peq_nonfinite(p->digital_trim_cur + p->digital_trim_step)) return NULL;
    if (src != mix) SP1_COPY(mix, src, 2U * frames * sizeof(float));
    if (p->digital_trim_rem) {
        uint32_t unity[2] = { 0U, 0U };
        const float cur = p->digital_trim_cur;
        const uint32_t rem = p->digital_trim_rem;
        if (boosted) {
            (void)sp1_digital_trim_step_block(p, dry, dry, frames, unity);
            p->digital_trim_cur = cur;
            p->digital_trim_rem = rem;
        }
        (void)sp1_digital_trim_step_block(p, mix, mix, frames, unity);
        *dither = 1U;
    } else {
        const float trim = p->digital_trim_cur;
        if (trim != 1.0f) {
            *dither = 1U;
            if (boosted) SP1_ICODE(sp1_scale_stereo_f32)(dry, frames, trim);
        }
        gain *= trim;
    }
    if (gain != 1.0f) SP1_ICODE(sp1_scale_stereo_f32)(mix, frames, gain);
    return sp1_ahead_run(s, boosted, dither, out);
}

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
static SP1_RAMFUNC __attribute__((noinline)) void sp1_peq_states(
    sp1_dsp_pipeline_t *p, const uint8_t *idx, uint32_t n, sp1_bq_st_t *st, bool store)
{
    for (; n; n--, st++) {
        float *d1 = p->peq_d1[*idx], *d2 = p->peq_d2[*idx++];
        if (store) {
            const sp1_bq_st_t t = *st;
            d1[0] = t.s1l; d2[0] = t.s2l; d1[1] = t.s1r; d2[1] = t.s2r;
        } else {
            *st = (sp1_bq_st_t){ d1[0], d2[0], d1[1], d2[1] };
        }
    }
}

// single authoritative state, canonical order: Loudness -> PEQ (peaks, gens) -> Tone (shelves, peak)
static SP1_RAMFUNC __attribute__((noinline)) void sp1_peq_fast(
    sp1_dsp_pipeline_t *p, sp1_loudness_state_t *loud,
    const float *in_lr, int32_t *out_i2s_lr, size_t frames, bool tone_any)
{
    float local[SP1_BLOCK_FRAMES * 2U];
    sp1_ahead_t *const ahead = frames == SP1_BLOCK_FRAMES ? p->ahead : NULL;
    float *const io_lr = ahead ? ahead->mix[ahead->now] : local;
    const bool boosted = ahead && tone_any && sp1_tone_boosted(p);
    float gain = p->bypass_target ? 1.0f : p->peq_preamp_lin;
    const float *src = in_lr;

    // coefficients glide in short tiles while the loudness target moves
    sp1_loudness_biquad_t from[2];
    size_t tile = frames;
    const bool landing = loud && sp1_loudness_landing(loud);
    if (landing) {
        sp1_loudness_process_f32(loud, in_lr, io_lr, frames);
        src = io_lr;
    } else if (loud && loud->ramping) {
        from[0] = loud->ls;
        from[1] = loud->hs;
        sp1_loudness_step_block(loud);
        tile = 8U;
    }
    const bool loud_active = (loud && !loud->bypass_active);
    if (loud_active) {
        const sp1_loudness_biquad_t *to[2] = { &loud->ls, &loud->hs };
        sp1_bq_gen_t lc[2];
        sp1_bq_st_t ls[2] = {
            { loud->z1_ls[0], loud->z2_ls[0], loud->z1_ls[1], loud->z2_ls[1] },
            { loud->z1_hs[0], loud->z2_hs[0], loud->z1_hs[1], loud->z2_hs[1] },
        };
        for (size_t pos = 0U; pos < frames; pos += tile) {
            const size_t n = frames - pos < tile ? frames - pos : tile;
            const float w = (float)(pos + n) / (float)frames;
            for (unsigned i = 0U; i < 2U; i++) {
                sp1_loudness_biquad_t c = *to[i];
                if (tile != frames) {
                    const sp1_loudness_biquad_t *f = &from[i];
                    c.b0 = f->b0 + (c.b0 - f->b0) * w;
                    c.b1 = f->b1 + (c.b1 - f->b1) * w;
                    c.b2 = f->b2 + (c.b2 - f->b2) * w;
                    c.a1 = f->a1 + (c.a1 - f->a1) * w;
                    c.a2 = f->a2 + (c.a2 - f->a2) * w;
                }
                lc[i] = (sp1_bq_gen_t){ c.b0, c.b1, c.b2, -c.a1, -c.a2 };
            }
            SP1_ICODE(sp1_bq_gen_stereo)(lc, ls, 2U, src + 2U * pos, io_lr + 2U * pos, n);
        }
        loud->z1_ls[0] = ls[0].s1l; loud->z2_ls[0] = ls[0].s2l;
        loud->z1_ls[1] = ls[0].s1r; loud->z2_ls[1] = ls[0].s2r;
        loud->z1_hs[0] = ls[1].s1l; loud->z2_hs[0] = ls[1].s2l;
        loud->z1_hs[1] = ls[1].s1r; loud->z2_hs[1] = ls[1].s2r;
        src = io_lr;
    }

    if (!p->bypass_target) {
        sp1_bq_st_t st[SP1_PEQ_MAX_BANDS];
        if (p->peq_n_peak) {
            sp1_peq_states(p, p->peq_peak_idx, p->peq_n_peak, st, false);
            SP1_ICODE(sp1_bq_peak_stereo)(p->peak_run, st, p->peq_n_peak, src, io_lr, frames);
            sp1_peq_states(p, p->peq_peak_idx, p->peq_n_peak, st, true);
            src = io_lr;
        }
        if (p->peq_n_gen) {
            sp1_peq_states(p, p->peq_gen_idx, p->peq_n_gen, st, false);
            SP1_ICODE(sp1_bq_gen_stereo)(p->gen_run, st, p->peq_n_gen, src, io_lr, frames);
            sp1_peq_states(p, p->peq_gen_idx, p->peq_n_gen, st, true);
            src = io_lr;
        }
    }

    if (tone_any) {
        // match slow path: apply peq preamp before tone so shared tone delay states keep one scale
        if (gain != 1.0f) {
            if (src != io_lr) SP1_COPY(io_lr, src, frames * 2U * sizeof(float));
            SP1_ICODE(sp1_scale_stereo_f32)(io_lr, frames, gain);
            src = io_lr;
            gain = 1.0f;
        }
        if (boosted) SP1_COPY(ahead->dry[ahead->now], src, frames * 2U * sizeof(float));
        sp1_bq_gen_t tc[2];
        sp1_bq_st_t  ts[2];
        uint8_t idx[2];
        uint32_t nt = 0U;
        for (uint8_t t = 0U; t < 3U; t += 2U) {
            if (!p->tone_active_mask[t]) continue;
            idx[nt] = t;
            tc[nt] = sp1_bq_prep_gen(p->tone_bq[t]);
            ts[nt] = (sp1_bq_st_t){ p->tone_d1[t][0], p->tone_d2[t][0], p->tone_d1[t][1], p->tone_d2[t][1] };
            nt++;
        }
        if (nt) {
            SP1_ICODE(sp1_bq_gen_stereo)(tc, ts, nt, src, io_lr, frames);
            for (uint32_t i = 0U; i < nt; i++) {
                uint8_t t = idx[i];
                p->tone_d1[t][0] = ts[i].s1l; p->tone_d2[t][0] = ts[i].s2l;
                p->tone_d1[t][1] = ts[i].s1r; p->tone_d2[t][1] = ts[i].s2r;
            }
            src = io_lr;
        }
        if (p->tone_active_mask[1]) {
            sp1_bq_peak_t tp = sp1_bq_prep_peak(p->tone_bq[1]);
            sp1_bq_st_t   tps = { p->tone_d1[1][0], p->tone_d2[1][0], p->tone_d1[1][1], p->tone_d2[1][1] };
            SP1_ICODE(sp1_bq_peak_stereo)(&tp, &tps, 1U, src, io_lr, frames);
            p->tone_d1[1][0] = tps.s1l; p->tone_d2[1][0] = tps.s2l;
            p->tone_d1[1][1] = tps.s1r; p->tone_d2[1][1] = tps.s2r;
            src = io_lr;
        }
    }
    // a poisoned recursion never recovers on its own, so the last frame reports the whole cascade
    // without a filter nothing carries a bad sample that far
    const bool fault = src == io_lr
        ? sp1_peq_nonfinite(io_lr[2U * frames - 2U]) || sp1_peq_nonfinite(io_lr[2U * frames - 1U])
        : !sp1_dry_unity(p, loud, tone_any) && sp1_any_nonfinite(src, 2U * frames);
    if (__builtin_expect(fault || sp1_peq_nonfinite(gain * p->digital_trim_cur), 0)) {
        sp1_peq_heal(p, loud, out_i2s_lr, frames);
        return;
    }

    uint32_t dither = (!p->bypass_target || tone_any || loud_active || landing) ? 1U : 0U;
    if (ahead) {
        src = sp1_peq_ahead(p, src, gain, boosted, &dither, local);
        if (!src) {
            sp1_peq_heal(p, loud, out_i2s_lr, frames);
            return;
        }
        gain = 1.0f;
    } else if (__builtin_expect(p->digital_trim_rem != 0U, 0)) {
        uint32_t unity[2] = { 0U, 0U };
        if (!sp1_digital_trim_step_block(p, src, io_lr, frames, unity)) {
            sp1_peq_heal(p, loud, out_i2s_lr, frames);
            return;
        }
        src = io_lr;
        if (!dither) {
            sp1_emit_ramp(p, io_lr, out_i2s_lr, frames, unity);
            return;
        }
    } else {
        const float trim = p->digital_trim_cur;
        if (trim != 1.0f) dither = 1U;
        gain *= trim;
    }
    SP1_ICODE(sp1_emit_i24_stereo)(src, out_i2s_lr, frames, gain, dither, &p->rng_state, &p->rng_prev);
}
#else
static void sp1_peq_fast(sp1_dsp_pipeline_t *p, sp1_loudness_state_t *loud,
                         const float *in_lr, int32_t *out_i2s_lr, size_t frames, bool tone_any)
{
    float buf_l[SP1_BLOCK_FRAMES];
    float buf_r[SP1_BLOCK_FRAMES];
    float tmp[SP1_BLOCK_FRAMES * 2U];
    const float *src = in_lr;
    const bool fault = (loud && sp1_loud_poisoned(loud)) ||
                       (!sp1_dry_unity(p, loud, tone_any) && sp1_any_nonfinite(in_lr, 2U * frames));
    const bool loud_active = loud && !loud->bypass_active;
    if (loud_active && sp1_loudness_process_f32) {
        sp1_loudness_process_f32(loud, in_lr, tmp, frames);
        src = tmp;
    }
    float gain = p->bypass_target ? 1.0f : p->peq_preamp_lin;
    uint32_t nonfin = 0U;

    for (size_t i = 0U; i < frames; i++) {
        const float xl = src[2U * i];
        const float xr = src[2U * i + 1U];
        nonfin |= sp1_peq_over(xl, xr, 1.0e38f);
        buf_l[i] = xl;
        buf_r[i] = xr;
    }
    if ((nonfin >> 31) != 0U) {
        for (size_t i = 0U; i < frames; i++) {
            buf_l[i] = sp1_clamp4(sp1_sanitize_finite(src[2U * i]));
            buf_r[i] = sp1_clamp4(sp1_sanitize_finite(src[2U * i + 1U]));
        }
    }
    if (!p->bypass_target) {
        sp1_peq_run_bank_block(p->peq_bq, p->peq_d1, p->peq_d2,
                               p->peq_peak_idx, p->peq_n_peak,
                               p->peq_gen_idx, p->peq_n_gen,
                               buf_l, buf_r, frames);
    }
    // match slow path: apply peq preamp before tone so shared tone delay states keep one scale
    if (tone_any && gain != 1.0f) {
        for (size_t i = 0U; i < frames; i++) {
            buf_l[i] *= gain;
            buf_r[i] *= gain;
        }
        gain = 1.0f;
    }
    sp1_ahead_t *const ahead = frames == SP1_BLOCK_FRAMES ? p->ahead : NULL;
    const bool boosted = ahead && tone_any && sp1_tone_boosted(p);
    if (boosted) {
        float *dry = ahead->dry[ahead->now];
        for (size_t i = 0U; i < frames; i++) {
            dry[2U * i] = buf_l[i];
            dry[2U * i + 1U] = buf_r[i];
        }
    }
    if (tone_any) {
        sp1_peq_run_tone_block(p, buf_l, buf_r, frames);
    }
    if (fault || sp1_peq_nonfinite(buf_l[frames - 1U]) || sp1_peq_nonfinite(buf_r[frames - 1U]) ||
        sp1_peq_nonfinite(gain * p->digital_trim_cur) || (loud && sp1_loud_corrupt(loud))) {
        sp1_peq_heal(p, loud, out_i2s_lr, frames);
        return;
    }
    for (size_t i = 0U; i < frames; i++) {
        tmp[2U * i] = buf_l[i];
        tmp[2U * i + 1U] = buf_r[i];
    }
    uint32_t dither = (!p->bypass_target || tone_any || loud_active) ? 1U : 0U;
    if (ahead) {
        float ahead_lr[SP1_BLOCK_FRAMES * 2U];
        const float *x = sp1_peq_ahead(p, tmp, gain, boosted, &dither, ahead_lr);
        if (!x) {
            sp1_peq_heal(p, loud, out_i2s_lr, frames);
            return;
        }
        sp1_emit_i24_stereo(x, out_i2s_lr, frames, 1.0f, dither, &p->rng_state, &p->rng_prev);
        return;
    }
    if (p->digital_trim_rem) {
        uint32_t unity[2] = { 0U, 0U };
        if (!sp1_digital_trim_step_block(p, tmp, tmp, frames, unity)) {
            sp1_peq_heal(p, loud, out_i2s_lr, frames);
            return;
        }
        if (!dither) {
            sp1_emit_ramp(p, tmp, out_i2s_lr, frames, unity);
            return;
        }
    } else {
        if (p->digital_trim_cur != 1.0f) dither = 1U;
        gain *= p->digital_trim_cur;
    }
    sp1_emit_i24_stereo(tmp, out_i2s_lr, frames, gain, dither, &p->rng_state, &p->rng_prev);
}
#endif

void sp1_dsp_process_unified(sp1_dsp_pipeline_t *p, sp1_loudness_state_t *loud,
                             const float *in_lr, int32_t *out_i2s_lr, size_t frames)
{
    if (p == NULL || in_lr == NULL || out_i2s_lr == NULL || frames == 0U) return;

    while (frames > 0U) {
        const size_t chunk = (frames > SP1_BLOCK_FRAMES) ? SP1_BLOCK_FRAMES : frames;
        const bool tone_any = p->tone_fade || p->tone_active_mask[0] || p->tone_active_mask[1] || p->tone_active_mask[2];
        // odd chunks take the scalar path, block kernels work on frame pairs
        if (!p->bypass_ramping && !p->profile_xfading && !p->tone_fade && !(chunk & 1U)) {
            SP1_ICODE(sp1_peq_fast)(p, loud, in_lr, out_i2s_lr, chunk, tone_any);
        } else {
            float tmp[SP1_BLOCK_FRAMES * 2U];
            const float *src = in_lr;
            const bool loud_active = (loud && (!loud->bypass_active || loud->ramping));
            // the c loudness filter also scrubs bad samples and states, look before it runs
            bool fault = (loud && sp1_loud_poisoned(loud)) ||
                         (!sp1_dry_unity(p, loud, tone_any) && sp1_any_nonfinite(in_lr, 2U * chunk));
            if (loud && sp1_loudness_process_f32) {
                sp1_loudness_process_f32(loud, in_lr, tmp, chunk);
                src = tmp;
                fault |= sp1_loud_corrupt(loud);
            }
            if (!sp1_dsp_process_slow(p, src, out_i2s_lr, chunk, loud_active, fault)) {
                sp1_peq_heal(p, loud, out_i2s_lr, chunk);
            }
            if (!p->profile_xfading && p->queued) {
                p->queued = false;
                sp1_dsp_apply_peq_profile(p, &p->next);
            }
        }
        in_lr += chunk * 2U;
        out_i2s_lr += chunk * 2U;
        frames -= chunk;
    }
}

void sp1_dsp_process_stereo_block(sp1_dsp_pipeline_t *p,
                                  const float *in_lr,
                                  int32_t *out_i2s_lr,
                                  size_t frames)
{
    sp1_dsp_process_unified(p, NULL, in_lr, out_i2s_lr, frames);
}
