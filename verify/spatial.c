/*
 * SP-1 Spatial Upmixer — C11 Unit & ASan/UBSan Test Suite
 */
#include "../dsp/spatial.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_passed = 0;

#define CHECK(cond, msg) do {                                   \
    if (!(cond)) {                                              \
        fprintf(stderr, "FAIL: %s (%s:%d)\n",                   \
                (msg), __FILE__, __LINE__);                     \
        return 1;                                               \
    }                                                           \
} while (0)

static void run_block(sp1_spatial_state_t *s, const float *in, float *out, size_t n)
{
    sp1_spatial_process_stereo_block(s, in, out, n);
}

static int test_state_size_and_nulls(void)
{
    size_t sz = sizeof(sp1_spatial_state_t);
    printf("  sizeof(sp1_spatial_state_t) = %zu B (limit 24576 B)\n", sz);
    CHECK(sz <= 24576U, "state struct exceeds 24 KB SRAM budget");

    /* NULL guards must be no-ops without crashing */
    sp1_spatial_init(NULL);
    sp1_spatial_set_mode(NULL, SP1_SPATIAL_DOLBY);
    sp1_spatial_set_params(NULL, 0.5f, 0.5f, -6.0f);
    sp1_spatial_process_stereo_block(NULL, NULL, NULL, 64U);

    sp1_spatial_state_t s;
    sp1_spatial_init(&s);
    sp1_spatial_process_stereo_block(&s, NULL, NULL, 64U);
    float buf[128] = {0};
    sp1_spatial_process_stereo_block(&s, buf, buf, 0U);
    g_passed++;
    return 0;
}

static int test_off_bit_exact_bypass(void)
{
    sp1_spatial_state_t s;
    sp1_spatial_init(&s);
    float in[256], out[256];
    for (size_t i = 0; i < 256; i++) {
        in[i] = sinf((float)i * 0.137f) * 0.7f;
    }
    run_block(&s, in, out, 128U);
    for (size_t i = 0; i < 256; i++) {
        CHECK(memcmp(&in[i], &out[i], sizeof(float)) == 0,
              "OFF mode is not bit-exact bypass");
    }
    /* In-place OFF must preserve exact bits */
    float copy[256];
    memcpy(copy, in, sizeof(in));
    run_block(&s, copy, copy, 128U);
    CHECK(memcmp(copy, in, sizeof(in)) == 0, "OFF in-place not bit-exact");
    g_passed++;
    return 0;
}

static int test_silence_dc_nyquist_nan_subnormal(void)
{
    sp1_spatial_mode_t modes[] = {
        SP1_SPATIAL_CROSSFEED, SP1_SPATIAL_APPLE, SP1_SPATIAL_DOLBY
    };
    for (size_t m = 0; m < 3U; m++) {
        sp1_spatial_state_t s;
        sp1_spatial_init(&s);
        sp1_spatial_set_mode(&s, modes[m]);
        s.xfade_pos = SP1_SPATIAL_XFADE_FRAMES;

        float in[128], out[128];
        /* Silence */
        memset(in, 0, sizeof(in));
        run_block(&s, in, out, 64U);
        for (size_t i = 0; i < 128U; i++) {
            CHECK(out[i] == 0.0f, "silence produced nonzero output");
        }

        /* DC */
        for (size_t i = 0; i < 128U; i++) {
            in[i] = 0.25f;
        }
        for (int b = 0; b < 20; b++) {
            run_block(&s, in, out, 64U);
        }
        for (size_t i = 0; i < 128U; i++) {
            CHECK(isfinite(out[i]) && fabsf(out[i]) < 2.0f, "DC output unbounded");
        }

        /* Nyquist alternating */
        for (size_t i = 0; i < 64U; i++) {
            float v = (i & 1U) ? -0.5f : 0.5f;
            in[2U * i] = v;
            in[2U * i + 1U] = v;
        }
        for (int b = 0; b < 10; b++) {
            run_block(&s, in, out, 64U);
        }
        for (size_t i = 0; i < 128U; i++) {
            CHECK(isfinite(out[i]) && fabsf(out[i]) < 2.0f, "Nyquist output unbounded");
        }

        /* NaN / +Inf / -Inf / subnormal injection */
        in[0] = NAN;
        in[1] = INFINITY;
        in[2] = -INFINITY;
        in[3] = 1.0e-40f;
        in[4] = -1.0e-42f;
        for (size_t i = 5; i < 128U; i++) {
            in[i] = 0.0f;
        }
        for (int b = 0; b < 30; b++) {
            run_block(&s, in, out, 64U);
            for (size_t i = 0; i < 128U; i++) {
                CHECK(isfinite(out[i]), "non-finite output after NaN/Inf injection");
            }
            memset(in, 0, sizeof(in));
        }
    }
    g_passed++;
    return 0;
}

static int test_inplace_equals_outofplace(void)
{
    sp1_spatial_mode_t modes[] = {
        SP1_SPATIAL_OFF, SP1_SPATIAL_CROSSFEED, SP1_SPATIAL_APPLE, SP1_SPATIAL_DOLBY
    };
    for (size_t m = 0; m < 4U; m++) {
        sp1_spatial_state_t s1, s2;
        sp1_spatial_init(&s1);
        sp1_spatial_init(&s2);
        sp1_spatial_set_mode(&s1, modes[m]);
        sp1_spatial_set_mode(&s2, modes[m]);
        sp1_spatial_set_params(&s1, 0.85f, 0.4f, -6.5f);
        sp1_spatial_set_params(&s2, 0.85f, 0.4f, -6.5f);

        float in[128], out_oop[128], buf_ip[128];
        for (int b = 0; b < 10; b++) {
            for (size_t i = 0; i < 64U; i++) {
                float t = (float)(b * 64 + (int)i) / 48000.0f;
                in[2U * i] = 0.4f * sinf(2.0f * (float)M_PI * 440.0f * t);
                in[2U * i + 1U] = 0.4f * sinf(2.0f * (float)M_PI * 554.37f * t);
            }
            memcpy(buf_ip, in, sizeof(in));
            run_block(&s1, in, out_oop, 64U);
            run_block(&s2, buf_ip, buf_ip, 64U);
            CHECK(memcmp(out_oop, buf_ip, sizeof(in)) == 0,
                  "in-place and out-of-place outputs differ");
        }
    }
    g_passed++;
    return 0;
}

static int test_rapid_mode_switching_click_free(void)
{
    sp1_spatial_state_t s;
    sp1_spatial_init(&s);
    sp1_spatial_mode_t seq[] = {
        SP1_SPATIAL_OFF,
        SP1_SPATIAL_CROSSFEED,
        SP1_SPATIAL_APPLE,
        SP1_SPATIAL_DOLBY,
        SP1_SPATIAL_OFF,
        SP1_SPATIAL_DOLBY,
        SP1_SPATIAL_CROSSFEED,
        SP1_SPATIAL_OFF
    };

    float in[128], out[128];
    float prev_l = 0.0f, prev_r = 0.0f;
    float max_step = 0.0f;
    int global_i = 0;

    for (size_t k = 0; k < sizeof(seq) / sizeof(seq[0]); k++) {
        sp1_spatial_set_mode(&s, seq[k]);
        for (int b = 0; b < 8; b++) {
            for (size_t i = 0; i < 64U; i++) {
                float t = (float)global_i / 48000.0f;
                /* Smooth stereo dual-tone so max natural slope is tiny */
                in[2U * i] = 0.35f * sinf(2.0f * (float)M_PI * 220.0f * t);
                in[2U * i + 1U] = 0.35f * sinf(2.0f * (float)M_PI * 330.0f * t);
                global_i++;
            }
            run_block(&s, in, out, 64U);
            for (size_t i = 0; i < 64U; i++) {
                CHECK(isfinite(out[2U * i]) && isfinite(out[2U * i + 1U]),
                      "non-finite output during rapid mode switch");
                if (k > 0 || b > 0 || i > 0) {
                    float dl = fabsf(out[2U * i] - prev_l);
                    float dr = fabsf(out[2U * i + 1U] - prev_r);
                    if (dl > max_step) max_step = dl;
                    if (dr > max_step) max_step = dr;
                }
                prev_l = out[2U * i];
                prev_r = out[2U * i + 1U];
            }
        }
    }
    printf("  Rapid mode switch max sample-to-sample delta = %.5f\n", max_step);
    CHECK(max_step < 0.08f, "audible click detected during mode switch");
    g_passed++;
    return 0;
}

static int test_impulse_bounded_and_decays(void)
{
    sp1_spatial_state_t s;
    sp1_spatial_init(&s);
    sp1_spatial_set_mode(&s, SP1_SPATIAL_DOLBY);
    s.xfade_pos = SP1_SPATIAL_XFADE_FRAMES;

    float in[128] = {0}, out[128] = {0};
    in[0] = 0.9f; /* hard-panned L impulse */
    float peak_early = 0.0f, peak_late = 0.0f;

    for (int b = 0; b < 1500; b++) { /* 2.0 seconds @ 48 kHz */
        run_block(&s, in, out, 64U);
        for (size_t i = 0; i < 128U; i++) {
            float a = fabsf(out[i]);
            CHECK(isfinite(a) && a < 2.0f, "impulse blew up");
            if (b < 20 && a > peak_early) peak_early = a;
            if (b > 1200 && a > peak_late) peak_late = a;
        }
        in[0] = 0.0f;
    }
    printf("  Impulse decay: early=%.4f, late(1.6s)=%.6e\n", peak_early, peak_late);
    CHECK(peak_early > 0.1f, "impulse produced no significant output");
    CHECK(peak_late < 1.0e-3f, "FDN tail did not decay properly");
    g_passed++;
    return 0;
}

static int test_fader_high_2x_finite_and_louder_tail(void)
{
    sp1_spatial_state_t sm, sh;
    sp1_spatial_init(&sm);
    sp1_spatial_init(&sh);
    sp1_spatial_set_mode(&sm, SP1_SPATIAL_DOLBY);
    sp1_spatial_set_mode(&sh, SP1_SPATIAL_DOLBY);
    sp1_spatial_set_strength(&sm, 1.0f);
    sp1_spatial_set_strength(&sh, 2.0f);
    sm.mix = 1.0f;
    sh.mix = 2.0f;

    static float in[4096 * 2], om[4096 * 2], oh[4096 * 2];
    memset(in, 0, sizeof(in));
    in[0] = 0.5f;
    in[1] = -0.5f;
    sp1_spatial_process_stereo_block(&sm, in, om, 4096);
    sp1_spatial_process_stereo_block(&sh, in, oh, 4096);

    double em = 0.0, eh = 0.0;
    for (size_t i = 0; i < 4096 * 2; ++i) {
        CHECK(isfinite(om[i]) && isfinite(oh[i]), "non-finite output at 1x/2x");
        CHECK(fabsf(oh[i]) < 4.0f, "2x output exploded");
        if (i >= 1000 * 2) {
            em += (double)om[i] * (double)om[i];
            eh += (double)oh[i] * (double)oh[i];
        }
    }
    CHECK(eh > em * 1.5, "2x high spatial did not expand room tail energy");
    g_passed++;
    return 0;
}

int main(void)
{
    printf("Running SP-1 Spatial Upmixer C11 Unit Tests...\n");
    if (test_state_size_and_nulls()) return 1;
    if (test_off_bit_exact_bypass()) return 1;
    if (test_silence_dc_nyquist_nan_subnormal()) return 1;
    if (test_inplace_equals_outofplace()) return 1;
    if (test_rapid_mode_switching_click_free()) return 1;
    if (test_impulse_bounded_and_decays()) return 1;
    if (test_fader_high_2x_finite_and_louder_tail()) return 1;
    printf("ALL %d/7 C11 UNIT & ASAN/UBSAN TESTS PASSED\n", g_passed);
    return 0;
}
