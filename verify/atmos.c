/*
 * Tier 1 C11 Unit & ASan/UBSan Test Suite for SP-1 Atmos Binaural Renderer
 */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../dsp/atmos.h"

#define N_FRAMES 2048U

static int check_finite_buf(const float *buf, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (!isfinite(buf[i])) {
            return 0;
        }
    }
    return 1;
}

static void rms_lr(const float *lr, size_t frames, double *out_l, double *out_r)
{
    double sl = 0.0, sr = 0.0;
    for (size_t i = 0; i < frames; i++) {
        sl += (double)lr[2U * i] * (double)lr[2U * i];
        sr += (double)lr[2U * i + 1U] * (double)lr[2U * i + 1U];
    }
    *out_l = sqrt(sl / (double)frames);
    *out_r = sqrt(sr / (double)frames);
}

static void test_state_size_and_null_guards(void)
{
    size_t sz = sizeof(sp1_atmos_state_t);
    printf("  [1] sizeof(sp1_atmos_state_t) = %zu B (limit 20480 B)\n", sz);
    assert(sz <= 20480U);

    sp1_atmos_init(NULL);
    sp1_atmos_set_layout(NULL, SP1_LAYOUT_5_1_2);
    sp1_atmos_set_mode(NULL, SP1_ATMOS_FAR);
    sp1_atmos_set_lfe_gain_db(NULL, 10.0f);
    sp1_atmos_process_f32_to_stereo(NULL, NULL, NULL, 0U);
    sp1_atmos_process_i16_to_stereo(NULL, NULL, NULL, 0U);

    sp1_atmos_state_t s;
    sp1_atmos_init(&s);
    float dummy_out[16] = {0};
    float dummy_in[64] = {0};
    sp1_atmos_process_f32_to_stereo(&s, NULL, dummy_out, 8U);
    sp1_atmos_process_f32_to_stereo(&s, dummy_in, NULL, 8U);
    sp1_atmos_process_f32_to_stereo(&s, dummy_in, dummy_out, 0U);
    sp1_atmos_set_layout(&s, (sp1_atmos_layout_t)99);
    sp1_atmos_set_mode(&s, (sp1_atmos_binaural_mode_t)99);
    assert(s.layout == SP1_LAYOUT_7_1);
    assert(s.mode == SP1_ATMOS_MID);
    printf("  [1] PASS: state size & NULL/invalid-enum guards\n");
}

static void test_channel_isolation(void)
{
    static float in8[N_FRAMES * 8U];
    static float out2[N_FRAMES * 2U];
    sp1_atmos_state_t s;

    /* Test every one of the 8 channels in 7.1 and 5.1.2 */
    const sp1_atmos_layout_t layouts[2] = { SP1_LAYOUT_7_1, SP1_LAYOUT_5_1_2 };
    const char *names_71[8]  = {"FL","FR","FC","LFE","BL","BR","SL","SR"};
    const char *names_512[8] = {"FL","FR","FC","LFE","SL","SR","TFL","TFR"};

    for (int li = 0; li < 2; li++) {
        sp1_atmos_layout_t lay = layouts[li];
        const char **names = (li == 0) ? names_71 : names_512;
        for (int ch = 0; ch < 8; ch++) {
            sp1_atmos_init(&s);
            sp1_atmos_set_layout(&s, lay);
            sp1_atmos_set_mode(&s, SP1_ATMOS_MID);
            memset(in8, 0, sizeof(in8));
            double freq = (ch == 3) ? 60.0 : 1000.0;
            for (size_t i = 0; i < N_FRAMES; i++) {
                in8[i * 8U + (size_t)ch] = (float)(0.5 * sin(2.0 * 3.14159265358979 * freq * (double)i / 48000.0));
            }
            sp1_atmos_process_f32_to_stereo(&s, in8, out2, N_FRAMES);
            assert(check_finite_buf(out2, N_FRAMES * 2U));
            double rl = 0.0, rr = 0.0;
            rms_lr(out2, N_FRAMES, &rl, &rr);
            assert(rl > 0.01 && rr > 0.01);

            /* Left channels must be louder in L; right channels louder in R; FC/LFE symmetric */
            if (strcmp(names[ch], "FC") == 0 || strcmp(names[ch], "LFE") == 0) {
                if (strcmp(names[ch], "LFE") == 0) {
                    /* LFE bypasses FDN: exact L == R symmetry in MID */
                    double diff_db = fabs(20.0 * log10((rl + 1e-12) / (rr + 1e-12)));
                    assert(diff_db < 0.001);
                } else {
                    /* FC direct sound is symmetric; verify exact symmetry in OFF mode */
                    sp1_atmos_init(&s);
                    sp1_atmos_set_layout(&s, lay);
                    sp1_atmos_set_mode(&s, SP1_ATMOS_OFF);
                    sp1_atmos_process_f32_to_stereo(&s, in8, out2, N_FRAMES);
                    double ol = 0.0, or_ = 0.0;
                    rms_lr(out2, N_FRAMES, &ol, &or_);
                    double diff_db = fabs(20.0 * log10((ol + 1e-12) / (or_ + 1e-12)));
                    assert(diff_db < 0.001);
                }
            } else if (names[ch][strlen(names[ch]) - 1] == 'L') {
                assert(rl > rr * 1.15);
            } else {
                assert(rr > rl * 1.15);
            }
        }
    }
    printf("  [2] PASS: 8/8 channel isolation & polarity (7.1 and 5.1.2)\n");
}

static void test_i16_vs_f32_equivalence(void)
{
    static int16_t in_i16[N_FRAMES * 8U];
    static float in_f32[N_FRAMES * 8U];
    static float out_i16[N_FRAMES * 2U];
    static float out_f32[N_FRAMES * 2U];

    for (size_t i = 0; i < N_FRAMES; i++) {
        for (int ch = 0; ch < 8; ch++) {
            double v = 0.1 * sin(2.0 * 3.14159265358979 * (220.0 + 137.0 * ch) * (double)i / 48000.0);
            int16_t q = (int16_t)lrint(v * 32768.0);
            in_i16[i * 8U + (size_t)ch] = q;
            in_f32[i * 8U + (size_t)ch] = (float)q / 32768.0f;
        }
    }

    sp1_atmos_state_t s1, s2;
    sp1_atmos_init(&s1);
    sp1_atmos_init(&s2);
    const sp1_atmos_layout_t layouts[] = {SP1_LAYOUT_7_1, SP1_LAYOUT_5_1, SP1_LAYOUT_5_1_2};
    const size_t pieces[] = {1U, 63U, 17U, 96U, 31U};
    float max_diff = 0.0f;
    for (size_t j = 0; j < sizeof(layouts) / sizeof(layouts[0]); j++) {
        sp1_atmos_set_layout(&s1, layouts[j]);
        sp1_atmos_set_layout(&s2, layouts[j]);
        sp1_atmos_set_mode(&s1, SP1_ATMOS_OFF);
        sp1_atmos_set_mode(&s2, SP1_ATMOS_OFF);
        sp1_atmos_process_i16_to_stereo(&s1, in_i16, out_i16, 23U);
        sp1_atmos_process_f32_to_stereo(&s2, in_f32, out_f32, 23U);
        sp1_atmos_set_mode(&s1, SP1_ATMOS_MID);
        sp1_atmos_set_mode(&s2, SP1_ATMOS_MID);
        sp1_atmos_process_f32_to_stereo(&s2, in_f32 + 8U * 23U, out_f32 + 2U * 23U, N_FRAMES - 23U);
        // stagger the itd and fdn wraps against the call boundaries
        for (size_t pos = 23U, k = 0; pos < N_FRAMES; k++) {
            size_t n = pieces[k % (sizeof(pieces) / sizeof(pieces[0]))];
            if (n > N_FRAMES - pos) n = N_FRAMES - pos;
            sp1_atmos_process_i16_to_stereo(&s1, in_i16 + pos * 8U, out_i16 + pos * 2U, n);
            pos += n;
        }
        for (size_t i = 0; i < N_FRAMES * 2U; i++) {
            const float d = fabsf(out_i16[i] - out_f32[i]);
            assert(isfinite(d));
            if (d > max_diff) max_diff = d;
        }
    }
    assert(max_diff == 0.0f);
    printf("  [3] PASS: int16 vs float equivalence (max_diff = %.2e)\n", (double)max_diff);
}

static void test_nan_inf_subnormal_guards(void)
{
    static float in8[128 * 8U];
    static float out2[128 * 2U];
    sp1_atmos_state_t s;
    sp1_atmos_init(&s);
    sp1_atmos_set_lfe_gain_db(&s, NAN);
    assert(isfinite(s.lfe_gain_lin));
    sp1_atmos_set_lfe_gain_db(&s, INFINITY);
    assert(isfinite(s.lfe_gain_lin));
    sp1_atmos_set_lfe_gain_db(&s, 0.0f);

    for (size_t i = 0; i < 128U * 8U; i++) {
        if (i % 7U == 0U) in8[i] = NAN;
        else if (i % 11U == 0U) in8[i] = INFINITY;
        else if (i % 13U == 0U) in8[i] = -INFINITY;
        else if (i % 5U == 0U) in8[i] = 1.0e-42f; /* subnormal */
        else in8[i] = 0.05f;
    }
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, 128U);
    assert(check_finite_buf(out2, 128U * 2U));
    printf("  [4] PASS: NaN / +/-Inf / subnormal injection cleanly finite\n");
}

static void test_click_free_mode_switch(void)
{
    static float in8[64 * 8U];
    static float out2[64 * 2U];
    sp1_atmos_state_t s;
    sp1_atmos_init(&s);
    sp1_atmos_set_layout(&s, SP1_LAYOUT_7_1);

    const sp1_atmos_binaural_mode_t seq[] = {
        SP1_ATMOS_OFF, SP1_ATMOS_NEAR, SP1_ATMOS_MID, SP1_ATMOS_FAR,
        SP1_ATMOS_OFF, SP1_ATMOS_FAR, SP1_ATMOS_NEAR, SP1_ATMOS_MID
    };
    float prev_l = 0.0f, prev_r = 0.0f;
    float max_step = 0.0f;
    size_t sample_idx = 0U;

    for (size_t k = 0; k < sizeof(seq) / sizeof(seq[0]); k++) {
        sp1_atmos_set_mode(&s, seq[k]);
        for (int b = 0; b < 4; b++) {
            for (size_t i = 0; i < 64U; i++) {
                float v = (float)(0.18 * sin(2.0 * 3.14159265358979 * 440.0 * (double)(sample_idx + i) / 48000.0));
                in8[i * 8U + 0] = v;
                in8[i * 8U + 1] = v * 0.9f;
                in8[i * 8U + 2] = v * 0.5f;
                in8[i * 8U + 3] = 0.0f;
                in8[i * 8U + 4] = v * 0.3f;
                in8[i * 8U + 5] = v * 0.3f;
                in8[i * 8U + 6] = v * 0.25f;
                in8[i * 8U + 7] = v * 0.25f;
            }
            sp1_atmos_process_f32_to_stereo(&s, in8, out2, 64U);
            assert(check_finite_buf(out2, 128U));
            for (size_t i = 0; i < 64U; i++) {
                float dl = fabsf(out2[2U * i] - prev_l);
                float dr = fabsf(out2[2U * i + 1U] - prev_r);
                if (dl > max_step) max_step = dl;
                if (dr > max_step) max_step = dr;
                prev_l = out2[2U * i];
                prev_r = out2[2U * i + 1U];
            }
            sample_idx += 64U;
        }
    }
    printf("  [5] PASS: click-free mode switching (max |dy| = %.5f)\n", (double)max_step);
    assert(max_step < 0.20f);
}

int main(void)
{
    printf("=== Tier 1: SP-1 Atmos Binaural C11 Unit & Sanitizer Suite ===\n");
    test_state_size_and_null_guards();
    test_channel_isolation();
    test_i16_vs_f32_equivalence();
    test_nan_inf_subnormal_guards();
    test_click_free_mode_switch();
    printf("=== ALL 5 / 5 C UNIT TESTS PASS ===\n");
    return 0;
}
