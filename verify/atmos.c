/*
 * Tier 1 C11 Unit & ASan/UBSan Test Suite for SP1 Atmos Binaural Renderer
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

            /* Left channels must be louder in L; right channels louder in R; LFE exact mono; FC direct exact mono + balanced diffuse tail */
            if (strcmp(names[ch], "LFE") == 0) {
                for (size_t i = 0; i < N_FRAMES; ++i)
                    assert(out2[2U * i] == out2[2U * i + 1U]);
            } else if (strcmp(names[ch], "FC") == 0) {
                for (size_t i = 0; i < SP1_ATMOS_FDN_D0; ++i)
                    assert(out2[2U * i] == out2[2U * i + 1U]);
                assert(fabs(rl - rr) / (rl + rr) < 0.05);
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

// the shortest delay is 353 frames, a poisoned damping state is silent until then
static void test_poisoned_reverb_heals(void)
{
    static const int16_t silence[64 * 8];
    static int16_t tone[64 * 8];
    static sp1_atmos_state_t s, clean;
    float out[128], want[128];
    for (unsigned i = 0; i < 64 * 8; ++i) tone[i] = (int16_t)(8000.0 * sin(0.05 * (i / 8)));
    for (unsigned k = 0; k < 6; ++k) {
        sp1_atmos_init(&s);
        sp1_atmos_process_i16_to_stereo(&s, silence, out, 64);
        clean = s;
        if (k < 4) (&s.fdn.m0)[k] = k & 1U ? INFINITY : NAN;
        else if (k == 4) s.front.left[0].s1 = NAN;
        else s.fl_cfg.ab0 = NAN;
        sp1_atmos_process_i16_to_stereo(&s, silence, out, 64);
        for (unsigned i = 0; i < 128; ++i) assert(out[i] == 0.0f);
        const float *w = (const float *)(const void *)&s.fdn.m0;
        for (size_t i = 0; i < sizeof(s.fdn) / 4 - 4; ++i) assert(w[i] == 0.0f);
        // renders exactly like a state that never saw the fault
        for (unsigned b = 0; b < 40; ++b) {
            sp1_atmos_process_i16_to_stereo(&s, tone, out, 64);
            sp1_atmos_process_i16_to_stereo(&clean, tone, want, 64);
            for (unsigned i = 0; i < 128; ++i) assert(fabsf(out[i] - want[i]) < 1e-6f);
        }
    }
    sp1_atmos_init(&s);
    sp1_atmos_set_mode(&s, SP1_ATMOS_OFF);
    s.bq_lfe.s1 = NAN;
    sp1_atmos_process_i16_to_stereo(&s, tone, out, 64);
    sp1_atmos_process_i16_to_stereo(&s, tone, out, 64);
    assert(fabsf(out[100]) > 0.01f && s.bq_lfe.s1 == s.bq_lfe.s1);
    printf("  PASS: poisoned reverb and filter state healed on the first block\n");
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
    assert(max_step < 0.20f);
    printf("  [5] PASS: click-free mode switching (max |dy| = %.5f)\n", (double)max_step);
}

static void test_history_reset(void)
{
    static float in8[N_FRAMES * 8U], out2[N_FRAMES * 2U];
    for (int change_layout = 0; change_layout <= 1; ++change_layout) {
        sp1_atmos_state_t s;
        sp1_atmos_init(&s);
        in8[0] = in8[2] = in8[4] = in8[6] = 0.5f;
        if (change_layout) in8[3] = 0.5f;
        // exercise all four delay wraps, then leave fresh impulse in itd
        memcpy(in8 + 1536U * 8U, in8, 8U * sizeof(float));
        sp1_atmos_process_f32_to_stereo(&s, in8, out2, 1544U);
        assert(fabsf(out2[2U * (2U * SP1_ATMOS_FDN_D0)]) > 0.001f);
        assert(out2[0] > 0.5f);
        memset(in8, 0, sizeof(in8));
        if (change_layout) {
            sp1_atmos_set_layout(&s, SP1_LAYOUT_5_1_2);
        } else {
            sp1_atmos_set_mode(&s, SP1_ATMOS_OFF);
            sp1_atmos_process_f32_to_stereo(&s, in8, out2, N_FRAMES);
            sp1_atmos_set_mode(&s, SP1_ATMOS_MID);
        }
        sp1_atmos_process_f32_to_stereo(&s, in8, out2, N_FRAMES);
        for (size_t i = 2U * SP1_ATMOS_XFADE_FRAMES; i < 2U * N_FRAMES; ++i)
            assert(out2[i] == 0.0f);
    }
    printf("  [6] PASS: no delayed replay after downmix or layout switch\n");
}
static void test_lfe_gain(void)
{
    static float in8[N_FRAMES * 8U], out2[N_FRAMES * 2U];
    for (size_t i = 0; i < N_FRAMES; ++i) in8[8U * i + 3U] = 0.25f;
    sp1_atmos_state_t s;
    sp1_atmos_init(&s);
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, N_FRAMES);
    const float initial = 1.0f;
    assert(fabsf(out2[2U * N_FRAMES - 2U] - 0.25f * initial) < 0.001f);
    const float up = powf(10.0f, 3.5f / 20.0f);
    sp1_atmos_set_lfe_gain_db(&s, 3.5f);
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, 17U);
    sp1_atmos_set_lfe_gain_db(&s, 3.5f);
    sp1_atmos_process_f32_to_stereo(&s, in8, out2 + 34U, SP1_ATMOS_XFADE_FRAMES - 17U);
    for (size_t i = 0; i < SP1_ATMOS_XFADE_FRAMES; ++i) {
        const float t = (float)(i + 1U) / (float)SP1_ATMOS_XFADE_FRAMES;
        assert(fabsf(out2[2U * i] - 0.25f * (initial + t * (up - initial))) < 0.001f);
    }
    sp1_atmos_set_lfe_gain_db(&s, -6.0f);
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, 23U);
    const float current = s.lfe_current;
    sp1_atmos_set_lfe_gain_db(&s, 3.0f);
    sp1_atmos_set_mode(&s, SP1_ATMOS_OFF);
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, 1U);
    assert(s.lfe_current > current && s.lfe_current < current + 0.02f);
    sp1_atmos_set_layout(&s, SP1_LAYOUT_5_1);
    sp1_atmos_process_f32_to_stereo(&s, in8, out2, SP1_ATMOS_XFADE_FRAMES - 1U);
    assert(s.lfe_current == s.lfe_gain_lin && !s.lfe_remaining);
    printf("  [7] PASS: LFE default and gain ramp through retarget, downmix and layout change\n");
}

static void test_dual_target_and_pair_dist(void)
{
    static float in8[N_FRAMES * 8U], out_d[N_FRAMES * 2U], out_a[N_FRAMES * 2U];
    memset(in8, 0, sizeof(in8));
    for (size_t i = 0; i < N_FRAMES; ++i) {
        in8[8U * i + 4U] = (float)(0.25 * sin(2.0 * 3.14159265358979 * 1000.0 * (double)i / 48000.0));
    }
    sp1_atmos_state_t sd, sa;
    sp1_atmos_init(&sd);
    sp1_atmos_init(&sa);
    sp1_atmos_set_target(&sd, SP1_ATMOS_TARGET_DOLBY);
    sp1_atmos_set_target(&sa, SP1_ATMOS_TARGET_APPLE);
    sp1_atmos_process_f32_to_stereo(&sd, in8, out_d, N_FRAMES);
    sp1_atmos_process_f32_to_stereo(&sa, in8, out_a, N_FRAMES);
    assert(check_finite_buf(out_d, N_FRAMES * 2U) && check_finite_buf(out_a, N_FRAMES * 2U));
    assert(memcmp(out_d, out_a, sizeof(out_d)) != 0);

    // room_send off vs far changes tail energy cleanly
    sp1_atmos_init(&sd);
    sp1_atmos_init(&sa);
    sp1_atmos_set_pair_dist(&sd, SP1_ATMOS_PAIR_AUX, SP1_ATMOS_OFF);
    sp1_atmos_set_pair_dist(&sa, SP1_ATMOS_PAIR_AUX, SP1_ATMOS_FAR);
    memset(in8, 0, sizeof(in8));
    in8[4] = 0.5f;
    sp1_atmos_process_f32_to_stereo(&sd, in8, out_d, N_FRAMES);
    sp1_atmos_process_f32_to_stereo(&sa, in8, out_a, N_FRAMES);
    double ed = 0.0, ea = 0.0;
    for (size_t i = 800; i < 2U * N_FRAMES; ++i) {
        ed += (double)out_d[i] * (double)out_d[i];
        ea += (double)out_a[i] * (double)out_a[i];
    }
    assert(ea > ed * 4.0);
    // the distance stops at close and far and scales room tail energy cleanly
    sp1_atmos_init(&sd);
    sp1_atmos_init(&sa);
    sp1_atmos_set_distance(&sd, -1.0f);
    sp1_atmos_set_distance(&sa, 9.0f);
    assert(sd.distance == 0.0f && sa.distance == 2.0f);
    sp1_atmos_process_f32_to_stereo(&sd, in8, out_d, N_FRAMES);
    sp1_atmos_process_f32_to_stereo(&sa, in8, out_a, N_FRAMES);
    assert(check_finite_buf(out_d, N_FRAMES * 2U) && check_finite_buf(out_a, N_FRAMES * 2U));
    ed = 0.0; ea = 0.0;
    for (size_t i = 800; i < 2U * N_FRAMES; ++i) {
        ed += (double)out_d[i] * (double)out_d[i];
        ea += (double)out_a[i] * (double)out_a[i];
    }
    assert(ea > ed * 4.0);
    printf("  [8] PASS: dual dolby/apple target, pair weights, and distance close..far\n");
}

static double tail(const float *lr)
{
    double e = 0.0;
    for (size_t i = 800; i < 2U * N_FRAMES; ++i) e += (double)lr[i] * (double)lr[i];
    return e;
}

static void check_room(const sp1_atmos_room_t *r, float rt60, float damp, float wet, float dry, const float send[4])
{
    const unsigned delay[4] = { SP1_ATMOS_FDN_D0, SP1_ATMOS_FDN_D1, SP1_ATMOS_FDN_D2, SP1_ATMOS_FDN_D3 };
    // each delay line has to lose 60 db over rt60, the 0.5 is the hadamard scale
    double g[4];
    for (unsigned i = 0; i < 4U; ++i) g[i] = 0.5 * pow(10.0, -3.0 * delay[i] / (48000.0 * (double)rt60));
    // the outer pair comes down until both ears return the same energy
    const double even = sqrt((g[1] * g[1] + g[2] * g[2]) / (g[0] * g[0] + g[3] * g[3]));
    assert(even <= 1.01 && even > 0.6);
    for (unsigned i = 0; i < 4U; ++i) assert(fabs(r->g[i] - g[i] * (i == 0U || i == 3U ? even : 1.0)) < 1e-6);
    assert(fabsf(r->damp - damp) < 1e-6f && fabsf(r->wet - wet) < 1e-6f && fabsf(r->dry - dry) < 1e-6f);
    for (unsigned p = 0; p < 4U; ++p) assert(fabsf(r->send[p] - send[p]) < 1e-5f);
}

// the fader runs along close, mid and far and nothing is applied twice
static void test_distance(void)
{
    static float in8[N_FRAMES * 8U], fader[N_FRAMES * 2U], fixed[N_FRAMES * 2U];
    const sp1_atmos_binaural_mode_t N = SP1_ATMOS_NEAR, M = SP1_ATMOS_MID, F = SP1_ATMOS_FAR, O = SP1_ATMOS_OFF;
    const float c = 0.16667f, f = 2.4f;
    const sp1_atmos_binaural_mode_t mid[4] = { M, M, M, M }, mixed[4] = { N, M, F, O };
    sp1_atmos_room_t r, was;

    static const struct { float rt60, damp, wet, dry; } want[SP1_ATMOS_TARGET_COUNT][4] = {
        // close, mid, far and halfway from close to mid
        [SP1_ATMOS_TARGET_DOLBY] = { { 0.07f, 0.88f, 0.06f, 1.0f }, { 0.12f, 0.85f, 0.10f, 0.99f },
                                     { 0.20f, 0.82f, 0.17f, 0.97f }, { 0.095f, 0.865f, 0.08f, 0.995f } },
        [SP1_ATMOS_TARGET_APPLE] = { { 0.04f, 0.90f, 0.035f, 1.0f }, { 0.08f, 0.88f, 0.06f, 0.995f },
                                     { 0.14f, 0.85f, 0.10f, 0.98f }, { 0.06f, 0.89f, 0.0475f, 0.9975f } },
    };
    static const float at[4] = { 0.0f, 1.0f, 2.0f, 0.5f };

    for (unsigned t = 0; t < SP1_ATMOS_TARGET_COUNT; ++t) {
        const sp1_atmos_target_t target = (sp1_atmos_target_t)t;
        for (unsigned i = 0; i < 4U; ++i) {
            sp1_atmos_design_room(&r, target, at[i], mid);
            check_room(&r, want[t][i].rt60, want[t][i].damp, want[t][i].wet, want[t][i].dry, (const float[4]){ 1, 1, 1, 1 });
            // a pair keeps its send relative to mid all the way, off stays silent
            sp1_atmos_design_room(&r, target, at[i], mixed);
            check_room(&r, want[t][i].rt60, want[t][i].damp, want[t][i].wet, want[t][i].dry, (const float[4]){ c, 1, f, 0 });
        }
        // it only ever grows on the way and has no jump
        sp1_atmos_design_room(&was, target, 0.0f, mixed);
        for (unsigned i = 1; i <= 2000U; ++i) {
            sp1_atmos_design_room(&r, target, (float)i * 0.001f, mixed);
            assert(r.wet >= was.wet && r.wet - was.wet < 2e-4f && r.dry <= was.dry && was.dry - r.dry < 1e-4f);
            for (unsigned k = 0; k < 4U; ++k) {
                assert(r.g[k] >= was.g[k] && r.g[k] < 0.5f);
                assert(r.send[k] == was.send[k] && r.send[k] <= f);
            }
            was = r;
        }
        sp1_atmos_design_room(&r, target, NAN, mid);
        check_room(&r, want[t][0].rt60, want[t][0].damp, want[t][0].wet, want[t][0].dry, (const float[4]){ 1, 1, 1, 1 });
    }

    // what is heard at both ends and in the middle is exactly the fixed distance, for either target
    for (unsigned ch = 0; ch < 8U; ++ch) in8[ch] = 0.5f;
    for (unsigned target = 0; target < 2U; ++target) {
        double e[3];
        for (unsigned i = 0; i < 3U; ++i) {
            sp1_atmos_state_t a, b;
            sp1_atmos_init(&a);
            sp1_atmos_init(&b);
            sp1_atmos_set_target(&a, (sp1_atmos_target_t)target);
            sp1_atmos_set_target(&b, (sp1_atmos_target_t)target);
            sp1_atmos_set_distance(&a, (float)i);
            sp1_atmos_set_mode(&b, (sp1_atmos_binaural_mode_t)(SP1_ATMOS_NEAR + i));
            // the mode switch fades in from silence, that is not part of the room
            a.xfade_arm = b.xfade_arm = false;
            sp1_atmos_process_f32_to_stereo(&a, in8, fader, N_FRAMES);
            sp1_atmos_process_f32_to_stereo(&b, in8, fixed, N_FRAMES);
            assert(memcmp(fader, fixed, sizeof(fader)) == 0);
            e[i] = tail(fader);
        }
        assert(e[0] * 2.0 < e[1] && e[1] * 2.0 < e[2]);
    }

    // sweeping under a tone clicks no more than the tone itself moves, out of either end
    sp1_atmos_state_t s;
    sp1_atmos_init(&s);
    float last = 0.0f, step = 0.0f;
    for (unsigned b = 0; b < 800U; ++b) {
        sp1_atmos_set_distance(&s, 1.0f + (float)sin(b * 0.03));
        for (unsigned i = 0; i < 64U; ++i) {
            const float x = (float)(0.2 * sin(2.0 * 3.14159265358979 * 200.0 * (b * 64U + i) / 48000.0));
            for (unsigned ch = 0; ch < 8U; ++ch) in8[8U * i + ch] = ch == 3U ? 0.0f : x;
        }
        sp1_atmos_process_f32_to_stereo(&s, in8, fader, 64U);
        assert(check_finite_buf(fader, 128U));
        for (unsigned i = 0; i < 64U; ++i) {
            if (b > 40U && fabsf(fader[2U * i] - last) > step) step = fabsf(fader[2U * i] - last);
            last = fader[2U * i];
        }
    }
    assert(step < 0.05f);
    printf("  [10] PASS: fader 0/50/100%% is close/mid/far, pairs keep their offset, sweep |dy| = %.4f\n", (double)step);
}

// what comes back from the room after the direct sound, 60 hz against 1 khz
static double room_level(double hz)
{
    enum { ON = 24000, OFF_AT = 24000 + 353 };
    static float in8[(ON + N_FRAMES) * 8U], out[(ON + N_FRAMES) * 2U];
    sp1_atmos_state_t s;
    memset(in8, 0, sizeof(in8));
    for (size_t i = 0; i < ON; ++i) {
        const double fade = i < 4800U ? (double)i / 4800.0 : i > ON - 4800U ? (double)(ON - i) / 4800.0 : 1.0;
        in8[8U * i + 4U] = (float)(0.5 * fade * sin(2.0 * 3.14159265358979 * hz * (double)i / 48000.0));
    }
    double e[2];
    for (unsigned dry = 0; dry < 2U; ++dry) {
        sp1_atmos_init(&s);
        for (unsigned p = 0; p < SP1_ATMOS_PAIR_COUNT && dry; ++p)
            sp1_atmos_set_pair_dist(&s, (sp1_atmos_pair_id_t)p, SP1_ATMOS_OFF);
        static float ref[(ON + N_FRAMES) * 2U];
        sp1_atmos_process_f32_to_stereo(&s, in8, dry ? ref : out, ON + N_FRAMES);
        e[dry] = 0.0;
        for (size_t i = 9600; dry && i < 2U * OFF_AT; ++i) e[1] += (double)(out[i] - ref[i]) * (double)(out[i] - ref[i]);
    }
    return 10.0 * log10(e[1]);
}

static void test_room_low_cut(void)
{
    const double low = room_level(60.0), mid = room_level(1000.0), high = room_level(6000.0);
    printf("  [11] room return against 1 khz: 60 hz %+.1f dB, 6 khz %+.1f dB\n", low - mid, high - mid);
    assert(low - mid < -15.0 && high - mid > 3.0);
    printf("  [11] PASS: bass stays out of the room and the return stays bright\n");
}

static void put24(uint8_t *p, int32_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff);
}

// silent pairs on 24-bit beds are skipped, the output must match a renderer that never skips
static void test_i24_quiet_pairs(void)
{
    enum { FRAMES = 6144, CHUNK = 64 };
    static uint8_t pcm[FRAMES * 8U * 3U];
    static float out_a[FRAMES * 2U], out_b[FRAMES * 2U];
    const unsigned chans[2] = { 6U, 8U };
    const sp1_atmos_layout_t lays[2] = { SP1_LAYOUT_5_1, SP1_LAYOUT_5_1_2 };
    for (unsigned k = 0; k < 2U; ++k) {
        const unsigned ch = chans[k];
        memset(pcm, 0, sizeof(pcm));
        for (size_t i = 0; i < FRAMES; ++i) {
            // the side pair and the heights play only in short bursts
            const bool burst = (i >= 1024U && i < 1536U) || (i >= 4608U && i < 5120U);
            for (unsigned c = 0; c < ch; ++c) {
                if (c >= 4U && !burst) continue;
                double v = 0.2 * sin(2.0 * 3.14159265358979 * (180.0 + 97.0 * c) * (double)i / 48000.0);
                put24(pcm + 3U * (i * ch + c), (int32_t)lrint(v * 8388607.0));
            }
        }
        sp1_atmos_state_t a, b;
        sp1_atmos_init(&a);
        sp1_atmos_init(&b);
        sp1_atmos_set_layout(&a, lays[k]);
        sp1_atmos_set_layout(&b, lays[k]);
        sp1_atmos_set_mode(&a, SP1_ATMOS_MID);
        sp1_atmos_set_mode(&b, SP1_ATMOS_MID);
        unsigned skipped = 0U;
        for (size_t pos = 0; pos < FRAMES; pos += CHUNK) {
            if (((a.quiet_mask >> 4) & 0x0FU) == 0x0FU) ++skipped;
            b.quiet_mask = 0U;
            sp1_atmos_process_i24_to_stereo(&a, pcm + 3U * pos * ch, ch, out_a + 2U * pos, CHUNK);
            sp1_atmos_process_i24_to_stereo(&b, pcm + 3U * pos * ch, ch, out_b + 2U * pos, CHUNK);
        }
        assert(skipped > 0U);
        for (size_t i = 0; i < FRAMES * 2U; ++i) assert(out_a[i] == out_b[i]);
        printf("  [9] %u ch: side pair skipped for %u chunks, output identical\n", ch, skipped);
    }
    printf("  [9] PASS: 24-bit quiet pair skip is bit-exact\n");
}

int main(void)
{
    printf("=== Tier 1: SP1 Atmos Binaural C11 Unit & Sanitizer Suite ===\n");
    test_state_size_and_null_guards();
    test_channel_isolation();
    test_i16_vs_f32_equivalence();
    test_nan_inf_subnormal_guards();
    test_poisoned_reverb_heals();
    test_click_free_mode_switch();
    test_history_reset();
    test_lfe_gain();
    test_dual_target_and_pair_dist();
    test_i24_quiet_pairs();
    test_distance();
    test_room_low_cut();
    printf("=== ALL C UNIT TESTS PASS ===\n");
    return 0;
}
