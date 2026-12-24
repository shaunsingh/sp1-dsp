#include "../dsp/loudness.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define BLOCK_FRAMES 64u
#define TEST_PI 3.14159265358979323846

static int g_failures = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
        g_failures++; \
    } \
} while (0)

static void test_unity_bypass(void) {
    sp1_loudness_state_t s;
    float in[BLOCK_FRAMES * 2u];
    float out[BLOCK_FRAMES * 2u];
    float inplace[BLOCK_FRAMES * 2u];
    float preamp = -99.0f;

    for (size_t i = 0; i < BLOCK_FRAMES * 2u; ++i) {
        in[i] = (float)sin(0.11 * (double)i) * 0.5f;
        inplace[i] = in[i];
    }

    /* OFF mode: bit-exact bypass */
    sp1_loudness_init(&s, SP1_LOUDNESS_OFF, 80.0f);
    sp1_loudness_update_immediate(&s, -25.0f, &preamp);
    CHECK(preamp == 0.0f, "OFF preamp must be 0.0 dB");
    sp1_loudness_process_f32(&s, in, out, BLOCK_FRAMES);
    sp1_loudness_process_f32(&s, inplace, inplace, BLOCK_FRAMES);
    CHECK(memcmp(in, out, sizeof(in)) == 0, "OFF out-of-place must be bit-exact");
    CHECK(memcmp(in, inplace, sizeof(in)) == 0, "OFF in-place must be bit-exact");

    /* FULL mode at volume_db >= 0.0f: bit-exact bypass */
    sp1_loudness_init(&s, SP1_LOUDNESS_FULL, 80.0f);
    sp1_loudness_update_immediate(&s, 0.0f, &preamp);
    CHECK(preamp == 0.0f, "0 dB FULL preamp must be 0.0 dB");
    CHECK(sp1_loudness_get_peak_boost_db(&s) == 0.0f, "0 dB peak boost must be 0.0 dB");
    sp1_loudness_process_f32(&s, in, out, BLOCK_FRAMES);
    CHECK(memcmp(in, out, sizeof(in)) == 0, "FULL @ 0 dB must be bit-exact bypass");

    sp1_loudness_update_immediate(&s, +3.0f, &preamp);
    CHECK(preamp == 0.0f, "+3 dB FULL preamp must be 0.0 dB");
    CHECK(sp1_loudness_get_peak_boost_db(&s) == 0.0f, "+3 dB peak boost must be 0.0 dB");
    sp1_loudness_process_f32(&s, in, out, BLOCK_FRAMES);
    CHECK(memcmp(in, out, sizeof(in)) == 0, "FULL @ +3 dB must be bit-exact bypass");

    /* APPLE mode at volume_db >= 0.0f: bit-exact bypass */
    sp1_loudness_init(&s, SP1_LOUDNESS_APPLE, 80.0f);
    sp1_loudness_update_immediate(&s, 0.0f, &preamp);
    sp1_loudness_process_f32(&s, in, out, BLOCK_FRAMES);
    CHECK(memcmp(in, out, sizeof(in)) == 0, "APPLE @ 0 dB must be bit-exact bypass");

    printf("  [PASS] test_unity_bypass\n");
}

static void test_nan_inf_subnormal_immunity(void) {
    sp1_loudness_state_t s;
    float in[BLOCK_FRAMES * 2u];
    float out[BLOCK_FRAMES * 2u];
    float preamp = 0.0f;

    sp1_loudness_init(&s, SP1_LOUDNESS_FULL, 80.0f);
    sp1_loudness_update_immediate(&s, -30.0f, &preamp);

    for (size_t i = 0; i < BLOCK_FRAMES * 2u; ++i) {
        if (i % 7u == 0u) {
            in[i] = NAN;
        } else if (i % 7u == 1u) {
            in[i] = INFINITY;
        } else if (i % 7u == 2u) {
            in[i] = -INFINITY;
        } else if (i % 7u == 3u) {
            in[i] = 1e-40f; /* subnormal */
        } else if (i % 7u == 4u) {
            in[i] = 1e9f;   /* huge spike */
        } else {
            in[i] = 0.0f;
        }
    }

    sp1_loudness_process_f32(&s, in, out, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES * 2u; ++i) {
        CHECK(isfinite(out[i]), "Output must remain finite after NaN/Inf/subnormal injection");
    }

    /* NaN/Inf control inputs must not poison state */
    sp1_loudness_update(&s, NAN, &preamp);
    sp1_loudness_update(&s, INFINITY, &preamp);
    sp1_loudness_set_ref_spl(&s, NAN);
    sp1_loudness_process_f32(&s, in, out, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES * 2u; ++i) {
        CHECK(isfinite(out[i]), "Output must remain finite after NaN/Inf control inputs");
    }

    printf("  [PASS] test_nan_inf_subnormal_immunity\n");
}

static void test_inplace_equals_outofplace(void) {
    sp1_loudness_state_t s1, s2;
    float in[BLOCK_FRAMES * 2u];
    float out[BLOCK_FRAMES * 2u];
    float buf[BLOCK_FRAMES * 2u];

    sp1_loudness_init(&s1, SP1_LOUDNESS_FULL, 80.0f);
    sp1_loudness_init(&s2, SP1_LOUDNESS_FULL, 80.0f);
    sp1_loudness_update(&s1, -22.5f, NULL);
    sp1_loudness_update(&s2, -22.5f, NULL);

    float max_diff = 0.0f;
    for (int blk = 0; blk < 20; ++blk) {
        for (size_t i = 0; i < BLOCK_FRAMES; ++i) {
            float t = (float)(blk * (int)BLOCK_FRAMES + (int)i) / 48000.0f;
            float l = 0.25f * sinf(2.0f * (float)TEST_PI * 60.0f * t) + 0.1f * sinf(2.0f * (float)TEST_PI * 8000.0f * t);
            float r = 0.25f * cosf(2.0f * (float)TEST_PI * 80.0f * t) + 0.1f * cosf(2.0f * (float)TEST_PI * 10000.0f * t);
            in[i * 2u] = l;
            in[i * 2u + 1u] = r;
            buf[i * 2u] = l;
            buf[i * 2u + 1u] = r;
        }
        sp1_loudness_process_f32(&s1, in, out, BLOCK_FRAMES);
        sp1_loudness_process_f32(&s2, buf, buf, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES * 2u; ++i) {
            float d = fabsf(out[i] - buf[i]);
            if (d > max_diff) { max_diff = d; }
        }
    }
    CHECK(max_diff == 0.0f, "In-place and out-of-place outputs must be bit-identical");
    printf("  [PASS] test_inplace_equals_outofplace (max_diff=%.3e)\n", (double)max_diff);
}

static void test_zipper_free_sweep_and_mode_toggle(void) {
    sp1_loudness_state_t s;
    float in[BLOCK_FRAMES * 2u];
    float out[BLOCK_FRAMES * 2u];
    float prev_l = 0.0f, prev_r = 0.0f;
    float max_dy = 0.0f;
    int first = 1;

    sp1_loudness_init(&s, SP1_LOUDNESS_FULL, 80.0f);
    sp1_loudness_update_immediate(&s, 0.0f, NULL);

    /* Sweep 0 -> -40 -> 0 dB with rapid jumps and mode toggles over a 100 Hz sine */
    for (int blk = 0; blk < 200; ++blk) {
        if (blk == 10)  { sp1_loudness_update(&s, -40.0f, NULL); }
        if (blk == 60)  { sp1_loudness_set_mode(&s, SP1_LOUDNESS_APPLE); }
        if (blk == 100) { sp1_loudness_update(&s, 0.0f, NULL); }
        if (blk == 140) { sp1_loudness_set_mode(&s, SP1_LOUDNESS_FULL); sp1_loudness_update(&s, -25.0f, NULL); }
        if (blk == 170) { sp1_loudness_set_mode(&s, SP1_LOUDNESS_OFF); }

        for (size_t i = 0; i < BLOCK_FRAMES; ++i) {
            float t = (float)(blk * (int)BLOCK_FRAMES + (int)i) / 48000.0f;
            float v = 0.20f * sinf(2.0f * (float)TEST_PI * 100.0f * t);
            in[i * 2u] = v;
            in[i * 2u + 1u] = v;
        }
        sp1_loudness_process_f32(&s, in, out, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; ++i) {
            CHECK(isfinite(out[i * 2u]) && isfinite(out[i * 2u + 1u]), "Sweep output must be finite");
            if (!first) {
                float dyl = fabsf(out[i * 2u] - prev_l);
                float dyr = fabsf(out[i * 2u + 1u] - prev_r);
                if (dyl > max_dy) { max_dy = dyl; }
                if (dyr > max_dy) { max_dy = dyr; }
            }
            prev_l = out[i * 2u];
            prev_r = out[i * 2u + 1u];
            first = 0;
        }
    }
    /* At 100 Hz, peak 0.2 with +17 dB (~7x) boost is ~1.4; max sample delta = 1.4 * 2*pi*100/48000 ~ 0.018.
     * Any step click would easily exceed 0.10. */
    CHECK(max_dy < 0.05f, "Rapid sweep and mode toggles must be zipper-free (max |dy| < 0.05)");
    printf("  [PASS] test_zipper_free_sweep_and_mode_toggle (max |dy|=%.5f)\n", (double)max_dy);
}

static void test_headroom_and_state_size(void) {
    sp1_loudness_state_t s;
    CHECK(sizeof(sp1_loudness_state_t) <= 512u, "sizeof(sp1_loudness_state_t) must be <= 512 B");

    /* Default ref = 80 dB: zero-clipping invariant holds with 0.0 dB makeup preamp */
    sp1_loudness_init(&s, SP1_LOUDNESS_FULL, 80.0f);
    for (int step = -240; step <= 0; ++step) {
        float vol_db = (float)step * 0.25f;
        float preamp = 0.0f;
        sp1_loudness_update_immediate(&s, vol_db, &preamp);
        float pk = sp1_loudness_get_peak_boost_db(&s);
        CHECK(vol_db + preamp + pk <= 1e-4f, "Zero-clipping invariant violated (ref=80)");
        CHECK(preamp == 0.0f, "Expected 0.0 dB makeup preamp for ref=80");
    }

    /* Lower ref = 65 dB: makeup preamp automatically guarantees zero clipping */
    sp1_loudness_init(&s, SP1_LOUDNESS_FULL, 65.0f);
    for (int step = -240; step <= 0; ++step) {
        float vol_db = (float)step * 0.25f;
        float preamp = 0.0f;
        sp1_loudness_update_immediate(&s, vol_db, &preamp);
        float pk = sp1_loudness_get_peak_boost_db(&s);
        CHECK(vol_db + preamp + pk <= 1e-4f, "Zero-clipping invariant violated (ref=65)");
    }

    /* NULL safety */
    sp1_loudness_init(NULL, SP1_LOUDNESS_FULL, 80.0f);
    sp1_loudness_reset(NULL);
    sp1_loudness_set_mode(NULL, SP1_LOUDNESS_APPLE);
    sp1_loudness_set_ref_spl(NULL, 80.0f);
    sp1_loudness_update(NULL, -10.0f, NULL);
    sp1_loudness_process_f32(NULL, NULL, NULL, 64u);

    printf("  [PASS] test_headroom_and_state_size (sizeof=%zu B)\n", sizeof(sp1_loudness_state_t));
}

static double program_run(sp1_program_t *s, double level_db, double hz, double seconds, double *slew) {
    double t = 0.0;
    const double amp = pow(10.0, level_db / 20.0);
    const double before = (double)s->gain_db;
    for (unsigned b = 0; b < (unsigned)(seconds * 750.0); ++b) {
        float lr[2 * 64];
        for (unsigned i = 0; i < 64u; ++i) {
            lr[2 * i] = lr[2 * i + 1] = (float)(amp * sin(t));
            t += 6.283185307179586 * hz / 48000.0;
        }
        const float was = s->gain_db;
        (void)sp1_program_update(s, lr, 1.0f);
        *slew = fmax(*slew, fabs((double)(s->gain_db - was)) * 750.0 / 16.0);
    }
    return (double)s->gain_db - before;
}

static void test_program_loudness(void) {
    sp1_program_t s;
    double slew = 0.0;

    /* a stereo 997 hz sine at -20 dbfs reads -20 lufs per channel pair law: -20 - 3.01 + 3.01 */
    sp1_program_init(&s);
    CHECK(!s.on && s.gain == 1.0f, "adaptive loudness must start off");
    (void)program_run(&s, -20.0, 997.0, 12.0, &slew);
    CHECK(fabs((double)sp1_program_lufs(&s) + 20.0) < 0.2, "1 kHz calibration off by more than 0.2 LU");

    /* cinema dialogue level: boost settles at target, slower than 1 db/s */
    sp1_program_init(&s);
    (void)program_run(&s, -27.0, 997.0, 30.0, &slew);
    CHECK(fabs((double)s.gain_db - 9.0) < 0.2, "-27 LUFS must settle at +9 dB");
    CHECK(slew < 1.0, "gain must move slower than 1 dB/s");

    /* silence and a gated whisper freeze it */
    CHECK(fabs(program_run(&s, -140.0, 997.0, 20.0, &slew)) < 0.021, "gain must freeze on silence");
    (void)program_run(&s, -27.0, 997.0, 2.0, &slew);
    CHECK(fabs(program_run(&s, -45.0, 997.0, 5.0, &slew)) < 0.05, "a quiet passage must not raise the gain");

    /* clamps, both ways, and a programme that moves down for good is followed again */
    (void)program_run(&s, 0.0, 997.0, 60.0, &slew);
    CHECK(fabs((double)s.gain_db + 10.0) < 1e-3, "loud programme must clamp at -10 dB");
    (void)program_run(&s, -40.0, 997.0, 90.0, &slew);
    CHECK(fabs((double)s.gain_db - 10.0) < 1e-3, "quiet programme must clamp at +10 dB");
    CHECK(slew < 1.0, "gain must move slower than 1 dB/s");

    /* a bad sample only restarts the measurement */
    float bad[2 * 64] = {0};
    bad[8] = NAN;
    for (unsigned b = 0; b < 48u; ++b) {
        (void)sp1_program_update(&s, bad, 1.0f);
        bad[8] = 0.0f;
    }
    CHECK(isfinite(s.gain) && isfinite(s.slow) && s.z[0][0] == 0.0f, "NaN must not stick");

    /* 12 khz phase-0 sine must not alias to silence */
    sp1_program_init(&s);
    (void)program_run(&s, -6.0, 12000.0, 12.0, &slew);
    CHECK(s.seen > 100u && sp1_program_lufs(&s) > -10.0f && sp1_program_lufs(&s) < 2.0f,
          "12 kHz sine must be measured without decimation aliasing");
    printf("  [PASS] test_program_loudness (max slew %.2f dB/s)\n", slew);
}

int main(void) {
    printf("SP1 ISO 226:2023 Dynamic Loudness C11 Unit Suite\n");
    test_unity_bypass();
    test_nan_inf_subnormal_immunity();
    test_inplace_equals_outofplace();
    test_zipper_free_sweep_and_mode_toggle();
    test_headroom_and_state_size();
    test_program_loudness();
    if (g_failures != 0) {
        fprintf(stderr, "FAILED: %d assertion(s)\n", g_failures);
        return 1;
    }
    printf("ALL 6/6 C UNIT TESTS PASSED\n");
    return 0;
}
