#include "peq.h"
#include "inline/peq.h"

#include <math.h>
#include <string.h>

#ifndef SP1_PI
#define SP1_PI 3.14159265358979323846
#endif

// raised-cosine fade weights: 0.5 - 0.5*cos(pi*(i+1)/64)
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
    const double A = pow(10.0, gain_db / 40.0);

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
    p->peq_preamp_lin = 1.0f;
    p->peq_preamp_prev_lin = 1.0f;
    p->bypass_wet = 1.0f;
    p->digital_trim_target = 1.0f;
    p->digital_trim_cur = 1.0f;
    p->rng_state = 0x5EED1234U;
    p->asrc_step_q32 = (1ULL << 32);
}

void sp1_dsp_set_peq_profile(sp1_dsp_pipeline_t *p, const sp1_peq_profile_t *prof)
{
    if (!p || !prof) return;
    sp1_biquad_f32_t new_bq[SP1_PEQ_MAX_BANDS];
    uint8_t new_mask[SP1_PEQ_MAX_BANDS];
    for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
        const sp1_peq_band_cfg_t *cfg = &prof->bands[b];
        if (cfg->enabled && cfg->type != SP1_PEQ_BYPASS &&
            sp1_peq_design_biquad(cfg, (float)SP1_SAMPLE_RATE_HZ, &new_bq[b])) {
            const sp1_biquad_f32_t *bq = &new_bq[b];
            const bool unity = bq->b0 == 1.0f && bq->b1 == -bq->a1_neg && bq->b2 == -bq->a2_neg;
            new_mask[b] = (uint8_t)!unity;
        } else {
            new_bq[b] = (sp1_biquad_f32_t){ 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
            new_mask[b] = 0U;
        }
    }

    double preamp_db = isfinite(prof->preamp_db) ? (double)prof->preamp_db : 0.0;
    preamp_db = sp1_clampd(preamp_db, -24.0, 12.0);
    const float new_preamp_lin = (float)pow(10.0, preamp_db / 20.0);

    if (!p->has_profile) {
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
    if (!p || (bypass == p->bypass_target && !p->bypass_ramping)) return;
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

void sp1_dsp_process_stereo_block(sp1_dsp_pipeline_t *p,
                                  const float *in_lr,
                                  int32_t *out_i2s_lr,
                                  size_t frames)
{
    if (p == NULL || in_lr == NULL || out_i2s_lr == NULL || frames == 0U) return;

    // fast steady-state path
    if (!p->bypass_ramping && !p->profile_xfading && p->digital_trim_rem == 0U) {
        if (p->bypass_target && p->bypass_wet == 0.0f && p->digital_trim_cur == 1.0f) {
            for (size_t i = 0U; i < frames; i++) {
                out_i2s_lr[2U * i] = sp1_float_to_i24(sp1_sanitize_sample(in_lr[2U * i]), false, &p->rng_state);
                out_i2s_lr[2U * i + 1U] = sp1_float_to_i24(sp1_sanitize_sample(in_lr[2U * i + 1U]), false, &p->rng_state);
            }
            return;
        }

        if (!p->bypass_target && p->bypass_wet == 1.0f && frames <= SP1_BLOCK_FRAMES) {
            float buf_l[SP1_BLOCK_FRAMES];
            float buf_r[SP1_BLOCK_FRAMES];
            const float preamp = p->peq_preamp_lin;
            const float trim = p->digital_trim_cur;

            uint32_t over = 0U;
            for (size_t i = 0U; i < frames; i++) {
                over |= sp1_peq_over(in_lr[2U * i], in_lr[2U * i + 1U], 4.0f);
            }
            if ((over >> 31) == 0U) {
                for (size_t i = 0U; i < frames; i++) {
                    buf_l[i] = in_lr[2U * i] * preamp;
                    buf_r[i] = in_lr[2U * i + 1U] * preamp;
                }
            } else {
                for (size_t i = 0U; i < frames; i++) {
                    buf_l[i] = sp1_sanitize_sample(in_lr[2U * i]) * preamp;
                    buf_r[i] = sp1_sanitize_sample(in_lr[2U * i + 1U]) * preamp;
                }
            }

            for (uint32_t b = 0U; b < SP1_PEQ_MAX_BANDS; b++) {
                if (p->peq_active_mask[b] == 0U) continue;
                sp1_peq_band_block_2x(&p->peq_bq[b], buf_l, buf_r,
                                      &p->peq_d1[b][0], &p->peq_d2[b][0],
                                      &p->peq_d1[b][1], &p->peq_d2[b][1],
                                      frames);
            }

            uint32_t rng = p->rng_state;
            for (size_t i = 0U; i < frames; i++) {
                float l = buf_l[i] * trim;
                float r = buf_r[i] * trim;
                if ((sp1_peq_over(l, r, SP1_SOFT_KNEE_START) >> 31) != 0U) {
                    l = sp1_soft_ceiling(l);
                    r = sp1_soft_ceiling(r);
                }
                out_i2s_lr[2U * i] = sp1_float_to_i24(l, true, &rng);
                out_i2s_lr[2U * i + 1U] = sp1_float_to_i24(r, true, &rng);
            }
            p->rng_state = rng;
            return;
        }
    }

    for (size_t i = 0U; i < frames; i++) {
        const float xl = sp1_sanitize_sample(in_lr[2U * i]);
        const float xr = sp1_sanitize_sample(in_lr[2U * i + 1U]);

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

        float trim = p->digital_trim_cur;
        if (p->digital_trim_rem > 0U) {
            trim += p->digital_trim_step;
            if (--p->digital_trim_rem == 0U) trim = p->digital_trim_target;
            p->digital_trim_cur = trim;
        }

        float yl = xl, yr = xr;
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
                const float w = sp1_xfade_weight(p->profile_xfade_pos++);
                yl = yl_prev + (yl - yl_prev) * w;
                yr = yr_prev + (yr - yr_prev) * w;
                if (p->profile_xfade_pos >= SP1_XFADE_FRAMES) p->profile_xfading = false;
            }
        }

        float out_l = (xl + (yl - xl) * wet) * trim;
        float out_r = (xr + (yr - xr) * wet) * trim;
        const bool is_unity_dry = (!p->bypass_ramping && p->bypass_target &&
                                   wet == 0.0f && trim == 1.0f);
        if (!is_unity_dry && (sp1_peq_over(out_l, out_r, SP1_SOFT_KNEE_START) >> 31) != 0U) {
            out_l = sp1_soft_ceiling(out_l);
            out_r = sp1_soft_ceiling(out_r);
        }
        out_i2s_lr[2U * i] = sp1_float_to_i24(out_l, !is_unity_dry, &p->rng_state);
        out_i2s_lr[2U * i + 1U] = sp1_float_to_i24(out_r, !is_unity_dry, &p->rng_state);
    }
}
