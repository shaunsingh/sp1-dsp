#include "loudness.h"

#include <stdint.h>

/*
 * Fixed-corner 2-biquad ISO 226:2023 dynamic equal-loudness filter bank (48 kHz).
 *   Section 1 (Low-Shelf):  fc = 135.6 Hz, Q = 0.358
 *   Section 2 (High-Shelf): fc = 9526 Hz,  Q = 0.909
 *
 * Pole-matched 9-point LUT over attenuation V in {0, -5, -10, ..., -40} dB.
 * Because fc and Q are constant across the table, all poles remain strictly
 * inside the unit circle (r_ls <= 0.9956, r_hs <= 0.5608) under linear
 * coefficient interpolation, with midpoint RMSE <= 0.0056 dB on [0, -30] dB.
 *
 * Index 0 (-0 dB) stores the exact RBJ 0 dB identity filter at (fc, Q) so
 * linear interpolation from 0 dB to -5 dB never perturbs pole placement.
 */

#define SP1_LUT_SIZE 9u
#define SP1_LUT_STEP_DB 5.0f
#define SP1_LUT_INV_STEP 0.2f

/* Per-block smoothing factor for 64-frame blocks @ 48 kHz (1.333 ms/block).
 * alpha = 0.12 -> tau ~= 10.4 ms (~95% settled in 31 ms, zipper-free). */
#define SP1_DEFAULT_BLOCK_ALPHA 0.12f
#define SP1_RAMP_SETTLE_EPS 1e-4f
#define SP1_DENORMAL_THRESH 1e-18f
#define SP1_AUDIO_CLAMP 16.0f

typedef struct sp1_loudness_lut_entry {
    sp1_loudness_biquad_t ls;
    sp1_loudness_biquad_t hs;
    float peak_boost_db;
} sp1_loudness_lut_entry_t;

static const sp1_loudness_lut_entry_t k_lut_full[SP1_LUT_SIZE] = {
    /* - 0 dB */ { { +1.00000000f, -1.95131345f, +0.95162088f, -1.95131345f, +0.95162088f },
                  { +1.00000000f, -0.41830128f, +0.31452477f, -0.41830128f, +0.31452477f }, 0.000000f },
    /* - 5 dB */ { { +1.00397070f, -1.95500188f, +0.95139360f, -1.95505220f, +0.95531398f },
                  { +1.04521252f, -0.46874701f, +0.33256695f, -0.38790676f, +0.31110624f }, 2.530753f },
    /* -10 dB */ { { +1.00798217f, -1.95840618f, +0.95085117f, -1.95850831f, +0.95873120f },
                  { +1.09212511f, -0.52247300f, +0.35174023f, -0.35730164f, +0.30793121f }, 5.055841f },
    /* -15 dB */ { { +1.01206001f, -1.96154567f, +0.94998907f, -1.96170250f, +0.96189225f },
                  { +1.14042442f, -0.57942342f, +0.37198773f, -0.32650109f, +0.30500493f }, 7.569607f },
    /* -20 dB */ { { +1.01623050f, -1.96443821f, +0.94880090f, -1.96465405f, +0.96481556f },
                  { +1.18973471f, -0.63946756f, +0.39322732f, -0.29552075f, +0.30233228f }, 10.066418f },
    /* -25 dB */ { { +1.02052077f, -1.96710019f, +0.94727832f, -1.96738091f, +0.96751837f },
                  { +1.23961496f, -0.70238982f, +0.41534837f, -0.26437665f, +0.29991778f }, 12.540686f },
    /* -30 dB */ { { +1.02495892f, -1.96954657f, +0.94541102f, -1.96989977f, +0.97001675f },
                  { +1.28955872f, -0.76788140f, +0.43820926f, -0.23308525f, +0.29776552f }, 14.986908f },
    /* -35 dB */ { { +1.02727472f, -1.97070885f, +0.94432880f, -1.97110229f, +0.97121008f },
                  { +1.33468881f, -0.82368751f, +0.45853212f, -0.20926018f, +0.29631003f }, 16.215362f },
    /* -40 dB */ { { +1.02738295f, -1.97076136f, +0.94427652f, -1.97115673f, +0.97126410f },
                  { +1.34992332f, -0.84069679f, +0.46510883f, -0.20302286f, +0.29595509f }, 16.272416f },
};

static const sp1_loudness_lut_entry_t k_lut_apple[SP1_LUT_SIZE] = {
    /* - 0 dB */ { { +1.00000000f, -1.95131345f, +0.95162088f, -1.95131345f, +0.95162088f },
                  { +1.00000000f, -0.41830128f, +0.31452477f, -0.41830128f, +0.31452477f }, 0.000000f },
    /* - 5 dB */ { { +1.00257761f, -1.95374429f, +0.95150882f, -1.95377689f, +0.95405383f },
                  { +1.02918050f, -0.45071706f, +0.32612131f, -0.39856956f, +0.31227531f }, 1.645344f },
    /* -10 dB */ { { +1.00516870f, -1.95605210f, +0.95126413f, -1.95611774f, +0.95636720f },
                  { +1.05912088f, -0.48452158f, +0.33820230f, -0.37874665f, +0.31012792f }, 3.289132f },
    /* -15 dB */ { { +1.00778023f, -1.95824241f, +0.95088584f, -1.95834189f, +0.95856658f },
                  { +1.08974369f, -0.51970937f, +0.35075548f, -0.35883666f, +0.30808409f }, 4.929808f },
    /* -20 dB */ { { +1.01041924f, -1.96032047f, +0.95037263f, -1.96045499f, +0.96065736f },
                  { +1.12096090f, -0.55626289f, +0.36376447f, -0.33884377f, +0.30614527f }, 6.565820f },
    /* -25 dB */ { { +1.01309290f, -1.96229129f, +0.94972289f, -1.96246241f, +0.96264467f },
                  { +1.15267331f, -0.59415132f, +0.37720843f, -0.31877224f, +0.30431280f }, 8.195618f },
    /* -30 dB */ { { +1.01574509f, -1.96411744f, +0.94895445f, -1.96432623f, +0.96449076f },
                  { +1.18479267f, -0.63319472f, +0.39104693f, -0.29875756f, +0.30259886f }, 9.780219f },
    /* -35 dB */ { { +1.01701862f, -1.96495034f, +0.94854329f, -1.96517775f, +0.96533449f },
                  { +1.21456877f, -0.66705932f, +0.40362094f, -0.28303853f, +0.30133187f }, 10.529123f },
    /* -40 dB */ { { +1.01722721f, -1.96508410f, +0.94847341f, -1.96531461f, +0.96547011f },
                  { +1.23212515f, -0.68583383f, +0.41088251f, -0.27511136f, +0.30071926f }, 10.651458f },
};

static inline float sp1_clampf(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline float sp1_absf(float x) {
    return (x < 0.0f) ? -x : x;
}

/* Single-cycle IEEE-754 finite check: avoids libm isnan/isinf and FPU traps. */
static inline int sp1_is_finitef(float x) {
    union {
        float f;
        uint32_t u;
    } v;
    v.f = x;
    return (v.u & 0x7F800000u) != 0x7F800000u;
}

/* Single-cycle IEEE-754 bitwise sanitizer: finite AND |x| < 16.0f (exp < 131). */
static inline float sp1_sanitize_sample(float x) {
    union {
        float f;
        uint32_t u;
    } v;
    v.f = x;
    if ((v.u & 0x7F800000u) < 0x41800000u) {
        return x;
    }
    if ((v.u & 0x7F800000u) == 0x7F800000u) {
        return 0.0f;
    }
    return (v.u & 0x80000000u) ? -SP1_AUDIO_CLAMP : SP1_AUDIO_CLAMP;
}

/* Flush NaN, Inf, subnormals, and |x| < ~2^-60 (~8.7e-19f) using exponent bits only. */
static inline float sp1_flush_denormal(float x) {
    union {
        float f;
        uint32_t u;
    } v;
    v.f = x;
    const uint32_t exp = v.u & 0x7F800000u;
    if (exp < 0x21800000u || exp == 0x7F800000u) {
        return 0.0f;
    }
    return x;
}

static inline float sp1_lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

static void sp1_lerp_biquad(const sp1_loudness_biquad_t *a,
                            const sp1_loudness_biquad_t *b,
                            float t,
                            sp1_loudness_biquad_t *out) {
    out->b0 = sp1_lerpf(a->b0, b->b0, t);
    out->b1 = sp1_lerpf(a->b1, b->b1, t);
    out->b2 = sp1_lerpf(a->b2, b->b2, t);
    out->a1 = sp1_lerpf(a->a1, b->a1, t);
    out->a2 = sp1_lerpf(a->a2, b->a2, t);
}

static void sp1_eval_lut(uint8_t mode,
                         float att_db,
                         sp1_loudness_biquad_t *out_ls,
                         sp1_loudness_biquad_t *out_hs,
                         float *out_peak_db) {
    const sp1_loudness_lut_entry_t *lut =
        (mode == (uint8_t)SP1_LOUDNESS_APPLE) ? k_lut_apple : k_lut_full;

    if (mode == (uint8_t)SP1_LOUDNESS_OFF || att_db <= 0.0f) {
        *out_ls = lut[0].ls;
        *out_hs = lut[0].hs;
        *out_peak_db = 0.0f;
        return;
    }

    float clamped = sp1_clampf(att_db, 0.0f, SP1_LOUDNESS_MAX_ATT_DB);
    float pos = clamped * SP1_LUT_INV_STEP;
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
    *out_peak_db = sp1_lerpf(lut[idx].peak_boost_db, lut[idx + 1u].peak_boost_db, frac);
}

static float sp1_max_biquad_delta(const sp1_loudness_biquad_t *a,
                                  const sp1_loudness_biquad_t *b) {
    float d0 = sp1_absf(a->b0 - b->b0);
    float d1 = sp1_absf(a->b1 - b->b1);
    float d2 = sp1_absf(a->b2 - b->b2);
    float d3 = sp1_absf(a->a1 - b->a1);
    float d4 = sp1_absf(a->a2 - b->a2);
    float m = d0;
    if (d1 > m) { m = d1; }
    if (d2 > m) { m = d2; }
    if (d3 > m) { m = d3; }
    if (d4 > m) { m = d4; }
    return m;
}

static uint8_t sp1_sanitize_mode(sp1_loudness_mode_t mode) {
    if (mode == SP1_LOUDNESS_APPLE || mode == SP1_LOUDNESS_FULL) {
        return (uint8_t)mode;
    }
    return (uint8_t)SP1_LOUDNESS_OFF;
}

static void sp1_recompute_targets(sp1_loudness_state_t *s, int immediate) {
    float eff_att_db = 0.0f;
    if (s->mode != (uint8_t)SP1_LOUDNESS_OFF && s->volume_db < 0.0f) {
        /* Shift effective contour lookup relative to 80 phon reference */
        float eff_vol_db = s->volume_db + (s->ref_spl_db - SP1_LOUDNESS_DEFAULT_REF_SPL_DB);
        if (eff_vol_db < 0.0f) {
            eff_att_db = sp1_clampf(-eff_vol_db, 0.0f, SP1_LOUDNESS_MAX_ATT_DB);
        }
    }

    s->target_att_db = eff_att_db;
    sp1_eval_lut(s->mode, eff_att_db, &s->ls_target, &s->hs_target, &s->peak_boost_db);

    /* Zero-clipping invariant: volume_db + makeup_preamp_db + peak_boost_db <= 0.0f.
     * At default ref_spl_db = 80.0 dB, peak_boost_db < |volume_db| everywhere, so
     * makeup_preamp_db is identically 0.0f. */
    float headroom_excess = s->volume_db + s->peak_boost_db;
    if (s->volume_db <= 0.0f && headroom_excess > 0.0f) {
        s->makeup_preamp_db = -headroom_excess;
    } else {
        s->makeup_preamp_db = 0.0f;
    }

    if (immediate) {
        s->current_att_db = eff_att_db;
        s->ls = s->ls_target;
        s->hs = s->hs_target;
        s->ramping = 0u;
        s->bypass_active = (s->mode == (uint8_t)SP1_LOUDNESS_OFF || eff_att_db <= 0.0f) ? 1u : 0u;
    } else {
        float d_ls = sp1_max_biquad_delta(&s->ls, &s->ls_target);
        float d_hs = sp1_max_biquad_delta(&s->hs, &s->hs_target);
        float d_att = sp1_absf(s->current_att_db - s->target_att_db);
        if (d_ls > SP1_RAMP_SETTLE_EPS || d_hs > SP1_RAMP_SETTLE_EPS || d_att > 0.01f) {
            s->ramping = 1u;
            s->bypass_active = 0u;
        }
    }
}

void sp1_loudness_init(sp1_loudness_state_t *s, sp1_loudness_mode_t mode, float ref_spl_db) {
    if (s == NULL) {
        return;
    }

    s->z1_ls[0] = 0.0f;
    s->z2_ls[0] = 0.0f;
    s->z1_ls[1] = 0.0f;
    s->z2_ls[1] = 0.0f;
    s->z1_hs[0] = 0.0f;
    s->z2_hs[0] = 0.0f;
    s->z1_hs[1] = 0.0f;
    s->z2_hs[1] = 0.0f;

    s->mode = sp1_sanitize_mode(mode);
    s->ref_spl_db = sp1_is_finitef(ref_spl_db)
        ? sp1_clampf(ref_spl_db, SP1_LOUDNESS_MIN_REF_SPL_DB, SP1_LOUDNESS_MAX_REF_SPL_DB)
        : SP1_LOUDNESS_DEFAULT_REF_SPL_DB;
    s->volume_db = 0.0f;
    s->coeff_alpha = SP1_DEFAULT_BLOCK_ALPHA;
    s->reserved = 0u;

    sp1_recompute_targets(s, 1);
}

void sp1_loudness_reset(sp1_loudness_state_t *s) {
    if (s == NULL) {
        return;
    }
    s->z1_ls[0] = 0.0f;
    s->z2_ls[0] = 0.0f;
    s->z1_ls[1] = 0.0f;
    s->z2_ls[1] = 0.0f;
    s->z1_hs[0] = 0.0f;
    s->z2_hs[0] = 0.0f;
    s->z1_hs[1] = 0.0f;
    s->z2_hs[1] = 0.0f;
    sp1_recompute_targets(s, 1);
}

void sp1_loudness_set_mode(sp1_loudness_state_t *s, sp1_loudness_mode_t mode) {
    if (s == NULL) {
        return;
    }
    uint8_t next_mode = sp1_sanitize_mode(mode);
    if (next_mode == s->mode) {
        return;
    }
    s->mode = next_mode;
    sp1_recompute_targets(s, 0);
}

void sp1_loudness_set_ref_spl(sp1_loudness_state_t *s, float ref_spl_db) {
    if (s == NULL || !sp1_is_finitef(ref_spl_db)) {
        return;
    }
    s->ref_spl_db = sp1_clampf(ref_spl_db, SP1_LOUDNESS_MIN_REF_SPL_DB, SP1_LOUDNESS_MAX_REF_SPL_DB);
    sp1_recompute_targets(s, 0);
}

void sp1_loudness_update(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db) {
    if (s == NULL) {
        if (out_makeup_preamp_db != NULL) {
            *out_makeup_preamp_db = 0.0f;
        }
        return;
    }

    if (sp1_is_finitef(volume_db)) {
        s->volume_db = sp1_clampf(volume_db, -120.0f, 12.0f);
    }

    sp1_recompute_targets(s, 0);

    if (out_makeup_preamp_db != NULL) {
        *out_makeup_preamp_db = s->makeup_preamp_db;
    }
}

void sp1_loudness_update_immediate(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db) {
    if (s == NULL) {
        if (out_makeup_preamp_db != NULL) {
            *out_makeup_preamp_db = 0.0f;
        }
        return;
    }

    if (sp1_is_finitef(volume_db)) {
        s->volume_db = sp1_clampf(volume_db, -120.0f, 12.0f);
    }

    sp1_recompute_targets(s, 1);

    if (out_makeup_preamp_db != NULL) {
        *out_makeup_preamp_db = s->makeup_preamp_db;
    }
}

float sp1_loudness_get_peak_boost_db(const sp1_loudness_state_t *s) {
    return (s != NULL) ? s->peak_boost_db : 0.0f;
}

float sp1_loudness_get_current_att_db(const sp1_loudness_state_t *s) {
    return (s != NULL) ? s->current_att_db : 0.0f;
}

float sp1_loudness_get_makeup_preamp_db(const sp1_loudness_state_t *s) {
    return (s != NULL) ? s->makeup_preamp_db : 0.0f;
}

void sp1_loudness_get_coeffs(const sp1_loudness_state_t *s,
                             sp1_loudness_biquad_t *out_ls,
                             sp1_loudness_biquad_t *out_hs) {
    if (s == NULL) {
        return;
    }
    if (out_ls != NULL) {
        *out_ls = s->ls;
    }
    if (out_hs != NULL) {
        *out_hs = s->hs;
    }
}

void sp1_loudness_process_f32(sp1_loudness_state_t *s,
                              const float *in,
                              float *out,
                              size_t num_frames) {
    if (s == NULL || in == NULL || out == NULL || num_frames == 0u) {
        return;
    }

    /* Bit-transparent fast bypass when settled in OFF or unity (volume_db >= 0). */
    if (s->bypass_active != 0u && s->ramping == 0u) {
        if (in != out) {
            const size_t n_samples = num_frames * 2u;
            for (size_t i = 0u; i < n_samples; ++i) {
                out[i] = in[i];
            }
        }
        return;
    }

    /* Load delay states into local registers for Cortex-M4F FPU scheduling. */
    float z1_ls_l = sp1_flush_denormal(s->z1_ls[0]);
    float z2_ls_l = sp1_flush_denormal(s->z2_ls[0]);
    float z1_ls_r = sp1_flush_denormal(s->z1_ls[1]);
    float z2_ls_r = sp1_flush_denormal(s->z2_ls[1]);
    float z1_hs_l = sp1_flush_denormal(s->z1_hs[0]);
    float z2_hs_l = sp1_flush_denormal(s->z2_hs[0]);
    float z1_hs_r = sp1_flush_denormal(s->z1_hs[1]);
    float z2_hs_r = sp1_flush_denormal(s->z2_hs[1]);

    if (s->ramping != 0u) {
        /* Exponential per-block step toward target, linearly interpolated per sample
         * within this block for completely zipper-free sweeps and mode toggles. */
        const float alpha = s->coeff_alpha;
        sp1_loudness_biquad_t ls_end;
        sp1_loudness_biquad_t hs_end;

        sp1_lerp_biquad(&s->ls, &s->ls_target, alpha, &ls_end);
        sp1_lerp_biquad(&s->hs, &s->hs_target, alpha, &hs_end);
        s->current_att_db = sp1_lerpf(s->current_att_db, s->target_att_db, alpha);

        const float inv_n = 1.0f / (float)num_frames;
        const float d_ls_b0 = (ls_end.b0 - s->ls.b0) * inv_n;
        const float d_ls_b1 = (ls_end.b1 - s->ls.b1) * inv_n;
        const float d_ls_b2 = (ls_end.b2 - s->ls.b2) * inv_n;
        const float d_ls_a1 = (ls_end.a1 - s->ls.a1) * inv_n;
        const float d_ls_a2 = (ls_end.a2 - s->ls.a2) * inv_n;

        const float d_hs_b0 = (hs_end.b0 - s->hs.b0) * inv_n;
        const float d_hs_b1 = (hs_end.b1 - s->hs.b1) * inv_n;
        const float d_hs_b2 = (hs_end.b2 - s->hs.b2) * inv_n;
        const float d_hs_a1 = (hs_end.a1 - s->hs.a1) * inv_n;
        const float d_hs_a2 = (hs_end.a2 - s->hs.a2) * inv_n;

        float l_b0 = s->ls.b0, l_b1 = s->ls.b1, l_b2 = s->ls.b2, l_a1 = s->ls.a1, l_a2 = s->ls.a2;
        float h_b0 = s->hs.b0, h_b1 = s->hs.b1, h_b2 = s->hs.b2, h_a1 = s->hs.a1, h_a2 = s->hs.a2;

        for (size_t i = 0u; i < num_frames; ++i) {
            l_b0 += d_ls_b0; l_b1 += d_ls_b1; l_b2 += d_ls_b2; l_a1 += d_ls_a1; l_a2 += d_ls_a2;
            h_b0 += d_hs_b0; h_b1 += d_hs_b1; h_b2 += d_hs_b2; h_a1 += d_hs_a1; h_a2 += d_hs_a2;

            const float xl = sp1_sanitize_sample(in[i * 2u]);
            const float xr = sp1_sanitize_sample(in[i * 2u + 1u]);

            /* Low-Shelf DF2T */
            const float ml = l_b0 * xl + z1_ls_l;
            z1_ls_l = l_b1 * xl - l_a1 * ml + z2_ls_l;
            z2_ls_l = l_b2 * xl - l_a2 * ml;

            const float mr = l_b0 * xr + z1_ls_r;
            z1_ls_r = l_b1 * xr - l_a1 * mr + z2_ls_r;
            z2_ls_r = l_b2 * xr - l_a2 * mr;

            /* High-Shelf DF2T */
            const float yl = h_b0 * ml + z1_hs_l;
            z1_hs_l = h_b1 * ml - h_a1 * yl + z2_hs_l;
            z2_hs_l = h_b2 * ml - h_a2 * yl;

            const float yr = h_b0 * mr + z1_hs_r;
            z1_hs_r = h_b1 * mr - h_a1 * yr + z2_hs_r;
            z2_hs_r = h_b2 * mr - h_a2 * yr;

            out[i * 2u] = yl;
            out[i * 2u + 1u] = yr;
        }

        s->ls = ls_end;
        s->hs = hs_end;

        /* Check convergence to exact target */
        if (sp1_max_biquad_delta(&s->ls, &s->ls_target) <= SP1_RAMP_SETTLE_EPS &&
            sp1_max_biquad_delta(&s->hs, &s->hs_target) <= SP1_RAMP_SETTLE_EPS &&
            sp1_absf(s->current_att_db - s->target_att_db) <= 0.01f) {
            s->ls = s->ls_target;
            s->hs = s->hs_target;
            s->current_att_db = s->target_att_db;
            s->ramping = 0u;
            if (s->mode == (uint8_t)SP1_LOUDNESS_OFF || s->target_att_db <= 0.0f) {
                s->bypass_active = 1u;
                z1_ls_l = 0.0f; z2_ls_l = 0.0f;
                z1_ls_r = 0.0f; z2_ls_r = 0.0f;
                z1_hs_l = 0.0f; z2_hs_l = 0.0f;
                z1_hs_r = 0.0f; z2_hs_r = 0.0f;
            }
        }
    } else {
        /* Steady-state hot loop: all coefficients pinned in FPU registers. */
        const float l_b0 = s->ls.b0, l_b1 = s->ls.b1, l_b2 = s->ls.b2, l_a1 = s->ls.a1, l_a2 = s->ls.a2;
        const float h_b0 = s->hs.b0, h_b1 = s->hs.b1, h_b2 = s->hs.b2, h_a1 = s->hs.a1, h_a2 = s->hs.a2;

        for (size_t i = 0u; i < num_frames; ++i) {
            const float xl = sp1_sanitize_sample(in[i * 2u]);
            const float xr = sp1_sanitize_sample(in[i * 2u + 1u]);

            const float ml = l_b0 * xl + z1_ls_l;
            z1_ls_l = l_b1 * xl - l_a1 * ml + z2_ls_l;
            z2_ls_l = l_b2 * xl - l_a2 * ml;

            const float mr = l_b0 * xr + z1_ls_r;
            z1_ls_r = l_b1 * xr - l_a1 * mr + z2_ls_r;
            z2_ls_r = l_b2 * xr - l_a2 * mr;

            const float yl = h_b0 * ml + z1_hs_l;
            z1_hs_l = h_b1 * ml - h_a1 * yl + z2_hs_l;
            z2_hs_l = h_b2 * ml - h_a2 * yl;

            const float yr = h_b0 * mr + z1_hs_r;
            z1_hs_r = h_b1 * mr - h_a1 * yr + z2_hs_r;
            z2_hs_r = h_b2 * mr - h_a2 * yr;

            out[i * 2u] = yl;
            out[i * 2u + 1u] = yr;
        }
    }

    s->z1_ls[0] = sp1_flush_denormal(z1_ls_l);
    s->z2_ls[0] = sp1_flush_denormal(z2_ls_l);
    s->z1_ls[1] = sp1_flush_denormal(z1_ls_r);
    s->z2_ls[1] = sp1_flush_denormal(z2_ls_r);
    s->z1_hs[0] = sp1_flush_denormal(z1_hs_l);
    s->z2_hs[0] = sp1_flush_denormal(z2_hs_l);
    s->z1_hs[1] = sp1_flush_denormal(z1_hs_r);
    s->z2_hs[1] = sp1_flush_denormal(z2_hs_r);
}
