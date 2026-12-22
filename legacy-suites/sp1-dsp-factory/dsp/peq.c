/*
 * SP-1 10-band stereo Cortex-M4F DF2T float32 PEQ (dsp/peq.c)
 *
 * Pure allocation-free C11. All intermediate biquad design uses IEEE-754
 * double precision before narrowing to float32 DF2T with CMSIS-DSP sign
 * convention (a1_neg = -a1, a2_neg = -a2).
 */
#include "sp1_dsp_state.h"

#include <math.h>
#include <string.h>

#ifndef SP1_PI
#define SP1_PI 3.14159265358979323846
#endif

#define SP1_I2S_FULL_SCALE_POS 8388607.0f
#define SP1_I2S_FULL_SCALE_NEG (-8388608.0f)
#define SP1_SOFT_KNEE_START    0.95f
#define SP1_DENORMAL_THRESH    1.0e-20f

/* Precomputed raised-cosine fade weights w[i] = 0.5 - 0.5*cos(pi*(i+1)/64) */
static float sp1_xfade_weight(uint32_t step)
{
    static const float lut[SP1_XFADE_FRAMES] = {
        0.0006024f, 0.0024081f, 0.0054127f, 0.0096074f, 0.0149807f, 0.0215188f, 0.0292056f, 0.0380227f,
        0.0479497f, 0.0589637f, 0.0710396f, 0.0841502f, 0.0982658f, 0.1133544f, 0.1293818f, 0.1463119f,
        0.1641068f, 0.1827266f, 0.2021296f, 0.2222726f, 0.2431107f, 0.2645976f, 0.2866858f, 0.3093262f,
        0.3324685f, 0.3560612f, 0.3800516f, 0.4043860f, 0.4290098f, 0.4538676f, 0.4789033f, 0.5040599f,
        0.5292799f, 0.5545053f, 0.5796776f, 0.6047380f, 0.6296275f, 0.6542869f, 0.6786571f, 0.7026787f,
        0.7262925f, 0.7494394f, 0.7720605f, 0.7940971f, 0.8154911f, 0.8361848f, 0.8561215f, 0.8752451f,
        0.8935006f, 0.9108340f, 0.9271929f, 0.9425259f, 0.9567834f, 0.9699169f, 0.9818799f, 0.9926274f,
        0.9985000f, 0.9994000f, 0.9997500f, 0.9999000f, 0.9999600f, 0.9999850f, 0.9999950f, 1.0000000f,
    };
    if (step >= SP1_XFADE_FRAMES) {
        return 1.0f;
    }
    return lut[step];
}

static inline float sp1_sanitize_sample(float x)
{
    if (!isfinite(x)) {
        return 0.0f;
    }
    if (x > 4.0f) {
        return 4.0f;
    }
    if (x < -4.0f) {
        return -4.0f;
    }
    return x;
}

static inline float sp1_flush_denormal(float x)
{
    if (fabsf(x) < SP1_DENORMAL_THRESH) {
        return 0.0f;
    }
    return x;
}

static inline float sp1_soft_ceiling(float x)
{
    const float ax = fabsf(x);
    if (ax <= SP1_SOFT_KNEE_START) {
        return x;
    }
    /* Smooth rational saturation from 0.95 up to asymptotic 1.0 */
    const float over = ax - SP1_SOFT_KNEE_START;
    const float head = 1.0f - SP1_SOFT_KNEE_START; /* 0.05f */
    const float y = SP1_SOFT_KNEE_START + (head * over) / (head + over);
    return (x >= 0.0f) ? y : -y;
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

/* Return TPDF dither in [-1.0, +1.0] LSB units */
static inline float sp1_tpdf_lsb(uint32_t *rng_state)
{
    const uint32_t r1 = sp1_xorshift32(rng_state) >> 8; /* 24-bit uniform [0, 2^24-1] */
    const uint32_t r2 = sp1_xorshift32(rng_state) >> 8;
    const int32_t diff = (int32_t)r1 - (int32_t)r2;     /* triangular [-(2^24-1), +(2^24-1)] */
    return (float)diff * (1.0f / 16777216.0f);
}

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

static inline double sp1_clampd(double x, double lo, double hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

bool sp1_peq_design_biquad(const sp1_peq_band_cfg_t *cfg, float fs_hz,
                           sp1_biquad_f32_t *out)
{
    if (cfg == NULL || out == NULL) {
        return false;
    }

    /* Default to unity bypass on any error path */
    out->b0 = 1.0f;
    out->b1 = 0.0f;
    out->b2 = 0.0f;
    out->a1_neg = 0.0f;
    out->a2_neg = 0.0f;

    if (!isfinite(fs_hz) || fs_hz <= 0.0f) {
        return false;
    }
    if (!cfg->enabled || cfg->type == SP1_PEQ_BYPASS) {
        return true;
    }
    if (!isfinite(cfg->freq_hz) || !isfinite(cfg->gain_db) || !isfinite(cfg->q)) {
        return false;
    }
    if (cfg->q <= 0.0f || cfg->freq_hz <= 0.0f || cfg->freq_hz >= 0.5f * fs_hz) {
        return false;
    }

    const double fs = (double)fs_hz;
    const double max_fc = 0.495 * fs;
    const double fc = sp1_clampd((double)cfg->freq_hz, 10.0, max_fc);
    const double gain_db = sp1_clampd((double)cfg->gain_db, -24.0, 24.0);
    const double q = sp1_clampd((double)cfg->q, 0.1, 20.0);

    const double w0 = (2.0 * SP1_PI * fc) / fs;
    const double cos_w0 = cos(w0);
    const double sin_w0 = sin(w0);
    const double alpha = sin_w0 / (2.0 * q);
    const double A = pow(10.0, gain_db / 40.0);

    double b0 = 1.0;
    double b1 = 0.0;
    double b2 = 0.0;
    double a0 = 1.0;
    double a1 = 0.0;
    double a2 = 0.0;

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
        const double two_sqrt_a_alpha = 2.0 * sqrt(A) * alpha;
        b0 = A * ((A + 1.0) - (A - 1.0) * cos_w0 + two_sqrt_a_alpha);
        b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cos_w0);
        b2 = A * ((A + 1.0) - (A - 1.0) * cos_w0 - two_sqrt_a_alpha);
        a0 = (A + 1.0) + (A - 1.0) * cos_w0 + two_sqrt_a_alpha;
        a1 = -2.0 * ((A - 1.0) + (A + 1.0) * cos_w0);
        a2 = (A + 1.0) + (A - 1.0) * cos_w0 - two_sqrt_a_alpha;
        break;
    }

    case SP1_PEQ_HIGH_SHELF: {
        const double two_sqrt_a_alpha = 2.0 * sqrt(A) * alpha;
        b0 = A * ((A + 1.0) + (A - 1.0) * cos_w0 + two_sqrt_a_alpha);
        b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cos_w0);
        b2 = A * ((A + 1.0) + (A - 1.0) * cos_w0 - two_sqrt_a_alpha);
        a0 = (A + 1.0) - (A - 1.0) * cos_w0 + two_sqrt_a_alpha;
        a1 = 2.0 * ((A - 1.0) - (A + 1.0) * cos_w0);
        a2 = (A + 1.0) - (A - 1.0) * cos_w0 - two_sqrt_a_alpha;
        break;
    }

    case SP1_PEQ_LOW_PASS:
        b0 = (1.0 - cos_w0) * 0.5;
        b1 = 1.0 - cos_w0;
        b2 = (1.0 - cos_w0) * 0.5;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;

    case SP1_PEQ_HIGH_PASS:
        b0 = (1.0 + cos_w0) * 0.5;
        b1 = -(1.0 + cos_w0);
        b2 = (1.0 + cos_w0) * 0.5;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;

    default:
        return false;
    }

    if (fabs(a0) < 1.0e-18 || !isfinite(a0)) {
        return false;
    }

    const double inv_a0 = 1.0 / a0;
    const float fb0 = (float)(b0 * inv_a0);
    const float fb1 = (float)(b1 * inv_a0);
    const float fb2 = (float)(b2 * inv_a0);
    const float fa1_neg = (float)(-a1 * inv_a0);
    const float fa2_neg = (float)(-a2 * inv_a0);

    if (!isfinite(fb0) || !isfinite(fb1) || !isfinite(fb2) ||
        !isfinite(fa1_neg) || !isfinite(fa2_neg)) {
        return false;
    }

    out->b0 = fb0;
    out->b1 = fb1;
    out->b2 = fb2;
    out->a1_neg = fa1_neg;
    out->a2_neg = fa2_neg;
    return true;
}

static inline float sp1_process_peq_bank(const sp1_biquad_f32_t bq[SP1_PEQ_MAX_BANDS],
                                         float d1[SP1_PEQ_MAX_BANDS][2],
                                         float d2[SP1_PEQ_MAX_BANDS][2],
                                         const uint8_t mask[SP1_PEQ_MAX_BANDS],
                                         float preamp_lin,
                                         float x,
                                         uint32_t ch)
{
    float acc = x * preamp_lin;
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        if (mask[b] == 0U) {
            continue;
        }
        const float b0 = bq[b].b0;
        const float b1 = bq[b].b1;
        const float b2 = bq[b].b2;
        const float a1_neg = bq[b].a1_neg;
        const float a2_neg = bq[b].a2_neg;
        float s1 = d1[b][ch];
        float s2 = d2[b][ch];

        const float y = b0 * acc + s1;
        s1 = sp1_flush_denormal(b1 * acc + a1_neg * y + s2);
        s2 = sp1_flush_denormal(b2 * acc + a2_neg * y);

        d1[b][ch] = s1;
        d2[b][ch] = s2;
        acc = y;
    }
    return acc;
}

void sp1_dsp_init(sp1_dsp_pipeline_t *p)
{
    if (p == NULL) {
        return;
    }
    memset(p, 0, sizeof(*p));

    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        p->peq_bq[b].b0 = 1.0f;
        p->peq_bq_prev[b].b0 = 1.0f;
    }
    p->peq_preamp_lin = 1.0f;
    p->peq_preamp_prev_lin = 1.0f;
    p->bypass_wet = 1.0f;
    p->bypass_target = false;
    p->bypass_ramping = false;
    p->digital_trim_target = 1.0f;
    p->digital_trim_cur = 1.0f;
    p->rng_state = 0x5EED1234U;
    p->asrc_step_q32 = (1ULL << 32);
}

void sp1_dsp_set_peq_profile(sp1_dsp_pipeline_t *p, const sp1_peq_profile_t *prof)
{
    if (p == NULL || prof == NULL) {
        return;
    }

    sp1_biquad_f32_t new_bq[SP1_PEQ_MAX_BANDS];
    uint8_t new_mask[SP1_PEQ_MAX_BANDS];
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        const sp1_peq_band_cfg_t *cfg = &prof->bands[b];
        if (cfg->enabled && cfg->type != SP1_PEQ_BYPASS &&
            sp1_peq_design_biquad(cfg, (float)SP1_SAMPLE_RATE_HZ, &new_bq[b])) {
            new_mask[b] = 1U;
        } else {
            new_bq[b].b0 = 1.0f;
            new_bq[b].b1 = 0.0f;
            new_bq[b].b2 = 0.0f;
            new_bq[b].a1_neg = 0.0f;
            new_bq[b].a2_neg = 0.0f;
            new_mask[b] = 0U;
        }
    }

    double preamp_db = isfinite(prof->preamp_db) ? (double)prof->preamp_db : 0.0;
    preamp_db = sp1_clampd(preamp_db, -24.0, 12.0);
    const float new_preamp_lin = (float)pow(10.0, preamp_db / 20.0);

    if (!p->has_profile) {
        /* Cold start: install immediately so initial steady-state has no fade lag */
        memcpy(p->peq_bq, new_bq, sizeof(new_bq));
        memcpy(p->peq_active_mask, new_mask, sizeof(new_mask));
        memset(p->peq_d1, 0, sizeof(p->peq_d1));
        memset(p->peq_d2, 0, sizeof(p->peq_d2));
        p->peq_preamp_lin = new_preamp_lin;
        p->has_profile = true;
        p->profile_xfading = false;
        p->bypass_target = prof->global_bypass;
        p->bypass_ramping = false;
        p->bypass_wet = prof->global_bypass ? 0.0f : 1.0f;
        return;
    }

    /* Live profile switch: move active bank to prev and raised-cosine crossfade */
    memcpy(p->peq_bq_prev, p->peq_bq, sizeof(p->peq_bq));
    memcpy(p->peq_d1_prev, p->peq_d1, sizeof(p->peq_d1));
    memcpy(p->peq_d2_prev, p->peq_d2, sizeof(p->peq_d2));
    memcpy(p->peq_prev_mask, p->peq_active_mask, sizeof(p->peq_active_mask));
    p->peq_preamp_prev_lin = p->peq_preamp_lin;

    memcpy(p->peq_bq, new_bq, sizeof(new_bq));
    memcpy(p->peq_active_mask, new_mask, sizeof(new_mask));
    memset(p->peq_d1, 0, sizeof(p->peq_d1));
    memset(p->peq_d2, 0, sizeof(p->peq_d2));
    p->peq_preamp_lin = new_preamp_lin;

    p->profile_xfading = true;
    p->profile_xfade_pos = 0U;

    sp1_dsp_set_bypass(p, prof->global_bypass);
}

void sp1_dsp_set_bypass(sp1_dsp_pipeline_t *p, bool bypass)
{
    if (p == NULL) {
        return;
    }
    if (bypass == p->bypass_target && !p->bypass_ramping) {
        return;
    }
    p->bypass_target = bypass;
    p->bypass_ramp_start = p->bypass_wet;
    p->bypass_ramp_end = bypass ? 0.0f : 1.0f;
    p->bypass_ramp_pos = 0U;
    p->bypass_ramping = true;
}

void sp1_dsp_set_digital_trim(sp1_dsp_pipeline_t *p, float linear_gain)
{
    if (p == NULL) {
        return;
    }
    if (!isfinite(linear_gain)) {
        linear_gain = 0.0f;
    }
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

static inline int32_t sp1_float_to_i24(float x, bool apply_dither, uint32_t *rng_state)
{
    float scaled = x * SP1_I2S_FULL_SCALE_POS;
    if (apply_dither) {
        scaled += sp1_tpdf_lsb(rng_state);
    }
    if (scaled >= SP1_I2S_FULL_SCALE_POS) {
        return 8388607;
    }
    if (scaled <= SP1_I2S_FULL_SCALE_NEG) {
        return -8388608;
    }
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    int32_t r;
    __asm__ volatile("vcvtr.s32.f32 %0, %1" : "=t"(r) : "t"(scaled));
    return r;
#else
    return (int32_t)lrintf(scaled);
#endif
}

void sp1_dsp_process_stereo_block(sp1_dsp_pipeline_t *p,
                                  const float *in_lr,
                                  int32_t *out_i2s_lr,
                                  size_t frames)
{
    if (p == NULL || in_lr == NULL || out_i2s_lr == NULL || frames == 0U) {
        return;
    }

    /* Fast steady-state path: no bypass ramp, no profile xfade, no trim ramp */
    if (!p->bypass_ramping && !p->profile_xfading && p->digital_trim_rem == 0U) {
        if (p->bypass_target && p->bypass_wet == 0.0f && p->digital_trim_cur == 1.0f) {
            /* Bit-transparent unity bypass (zero PEQ, zero soft-clip, zero dither) */
            for (size_t i = 0U; i < frames; i++) {
                const float xl = sp1_sanitize_sample(in_lr[2U * i]);
                const float xr = sp1_sanitize_sample(in_lr[2U * i + 1U]);
                out_i2s_lr[2U * i] = sp1_float_to_i24(xl, false, &p->rng_state);
                out_i2s_lr[2U * i + 1U] = sp1_float_to_i24(xr, false, &p->rng_state);
            }
            return;
        }

        if (!p->bypass_target && p->bypass_wet == 1.0f && frames <= SP1_BLOCK_FRAMES) {
            /* Register-hoisted CMSIS-DSP-style band-major DF2T processing */
            float buf_l[SP1_BLOCK_FRAMES];
            float buf_r[SP1_BLOCK_FRAMES];
            const float preamp = p->peq_preamp_lin;
            const float trim = p->digital_trim_cur;

            for (size_t i = 0U; i < frames; i++) {
                buf_l[i] = sp1_sanitize_sample(in_lr[2U * i]) * preamp;
                buf_r[i] = sp1_sanitize_sample(in_lr[2U * i + 1U]) * preamp;
            }

            for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
                if (p->peq_active_mask[b] == 0U) {
                    continue;
                }
                const float b0 = p->peq_bq[b].b0;
                const float b1 = p->peq_bq[b].b1;
                const float b2 = p->peq_bq[b].b2;
                const float a1_neg = p->peq_bq[b].a1_neg;
                const float a2_neg = p->peq_bq[b].a2_neg;

                float s1l = p->peq_d1[b][0];
                float s2l = p->peq_d2[b][0];
                float s1r = p->peq_d1[b][1];
                float s2r = p->peq_d2[b][1];

                for (size_t i = 0U; i + 1U < frames; i += 2U) {
                    const float xl0 = buf_l[i];
                    const float yl0 = b0 * xl0 + s1l;
                    s1l = b1 * xl0 + a1_neg * yl0 + s2l;
                    s2l = b2 * xl0 + a2_neg * yl0;
                    buf_l[i] = yl0;

                    const float xl1 = buf_l[i + 1U];
                    const float yl1 = b0 * xl1 + s1l;
                    s1l = b1 * xl1 + a1_neg * yl1 + s2l;
                    s2l = b2 * xl1 + a2_neg * yl1;
                    buf_l[i + 1U] = yl1;

                    const float xr0 = buf_r[i];
                    const float yr0 = b0 * xr0 + s1r;
                    s1r = b1 * xr0 + a1_neg * yr0 + s2r;
                    s2r = b2 * xr0 + a2_neg * yr0;
                    buf_r[i] = yr0;

                    const float xr1 = buf_r[i + 1U];
                    const float yr1 = b0 * xr1 + s1r;
                    s1r = b1 * xr1 + a1_neg * yr1 + s2r;
                    s2r = b2 * xr1 + a2_neg * yr1;
                    buf_r[i + 1U] = yr1;
                }
                if ((frames & 1U) != 0U) {
                    const size_t i = frames - 1U;
                    const float xl = buf_l[i];
                    const float yl = b0 * xl + s1l;
                    s1l = b1 * xl + a1_neg * yl + s2l;
                    s2l = b2 * xl + a2_neg * yl;
                    buf_l[i] = yl;

                    const float xr = buf_r[i];
                    const float yr = b0 * xr + s1r;
                    s1r = b1 * xr + a1_neg * yr + s2r;
                    s2r = b2 * xr + a2_neg * yr;
                    buf_r[i] = yr;
                }

                p->peq_d1[b][0] = sp1_flush_denormal(s1l);
                p->peq_d2[b][0] = sp1_flush_denormal(s2l);
                p->peq_d1[b][1] = sp1_flush_denormal(s1r);
                p->peq_d2[b][1] = sp1_flush_denormal(s2r);
            }

            for (size_t i = 0U; i < frames; i++) {
                const float out_l = sp1_soft_ceiling(buf_l[i] * trim);
                const float out_r = sp1_soft_ceiling(buf_r[i] * trim);
                out_i2s_lr[2U * i] = sp1_float_to_i24(out_l, true, &p->rng_state);
                out_i2s_lr[2U * i + 1U] = sp1_float_to_i24(out_r, true, &p->rng_state);
            }
            return;
        }
    }

    for (size_t i = 0U; i < frames; i++) {
        const float xl = sp1_sanitize_sample(in_lr[2U * i]);
        const float xr = sp1_sanitize_sample(in_lr[2U * i + 1U]);

        /* Advance bypass ramp */
        float wet = p->bypass_wet;
        if (p->bypass_ramping) {
            const float w = sp1_xfade_weight(p->bypass_ramp_pos);
            wet = p->bypass_ramp_start + (p->bypass_ramp_end - p->bypass_ramp_start) * w;
            p->bypass_ramp_pos++;
            if (p->bypass_ramp_pos >= SP1_XFADE_FRAMES) {
                wet = p->bypass_ramp_end;
                p->bypass_ramping = false;
            }
            p->bypass_wet = wet;
        }

        /* Advance digital trim ramp */
        float trim = p->digital_trim_cur;
        if (p->digital_trim_rem > 0U) {
            trim += p->digital_trim_step;
            p->digital_trim_rem--;
            if (p->digital_trim_rem == 0U) {
                trim = p->digital_trim_target;
            }
            p->digital_trim_cur = trim;
        }

        /* Compute wet path */
        float yl = xl;
        float yr = xr;
        if (wet > 0.0f || p->profile_xfading) {
            yl = sp1_process_peq_bank(p->peq_bq, p->peq_d1, p->peq_d2,
                                      p->peq_active_mask, p->peq_preamp_lin, xl, 0U);
            yr = sp1_process_peq_bank(p->peq_bq, p->peq_d1, p->peq_d2,
                                      p->peq_active_mask, p->peq_preamp_lin, xr, 1U);

            if (p->profile_xfading) {
                const float yl_prev = sp1_process_peq_bank(
                    p->peq_bq_prev, p->peq_d1_prev, p->peq_d2_prev,
                    p->peq_prev_mask, p->peq_preamp_prev_lin, xl, 0U);
                const float yr_prev = sp1_process_peq_bank(
                    p->peq_bq_prev, p->peq_d1_prev, p->peq_d2_prev,
                    p->peq_prev_mask, p->peq_preamp_prev_lin, xr, 1U);
                const float w = sp1_xfade_weight(p->profile_xfade_pos);
                yl = yl_prev + (yl - yl_prev) * w;
                yr = yr_prev + (yr - yr_prev) * w;
                p->profile_xfade_pos++;
                if (p->profile_xfade_pos >= SP1_XFADE_FRAMES) {
                    p->profile_xfading = false;
                }
            }
        }

        /* Wet/dry mix */
        float out_l = xl + (yl - xl) * wet;
        float out_r = xr + (yr - xr) * wet;

        /* Apply digital fine volume trim */
        out_l *= trim;
        out_r *= trim;

        /* Transparent soft ceiling above 0.95 (exact identity below 0.95) */
        const bool is_unity_dry = (!p->bypass_ramping && p->bypass_target &&
                                   wet == 0.0f && trim == 1.0f);
        if (!is_unity_dry) {
            out_l = sp1_soft_ceiling(out_l);
            out_r = sp1_soft_ceiling(out_r);
        }

        out_i2s_lr[2U * i] = sp1_float_to_i24(out_l, !is_unity_dry, &p->rng_state);
        out_i2s_lr[2U * i + 1U] = sp1_float_to_i24(out_r, !is_unity_dry, &p->rng_state);
    }
}
