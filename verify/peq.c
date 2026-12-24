/*
 * SP1 C11 Unit & Sanitizer Test Suite (tests/c_unit/test_sp1_dsp.c)
 *
 * Compiled with:
 *   -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion
 *   -fsanitize=address,undefined -fno-omit-frame-pointer
 */
#include "resample.h"
#include "loudness.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_tests_run = 0;

#define RUN_TEST(fn)                                                           \
    do {                                                                       \
        fn();                                                                  \
        g_tests_run++;                                                         \
        printf("  [PASS] %s\n", #fn);                                          \
    } while (0)

static void test_silence_and_zero_dc(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);

    sp1_peq_profile_t prof;
    memset(&prof, 0, sizeof(prof));
    prof.preamp_db = 0.0f;
    prof.global_bypass = false;
    prof.bands[0] = (sp1_peq_band_cfg_t){
        .type = SP1_PEQ_PEAKING, .freq_hz = 1000.0f, .gain_db = 6.0f, .q = 1.0f, .enabled = true
    };
    sp1_dsp_set_peq_profile(&p, &prof);

    float in_lr[SP1_BLOCK_FRAMES * 2U];
    int32_t out_lr[SP1_BLOCK_FRAMES * 2U];
    memset(in_lr, 0, sizeof(in_lr));

    sp1_dsp_process_stereo_block(&p, in_lr, out_lr, SP1_BLOCK_FRAMES);
    for (size_t i = 0; i < SP1_BLOCK_FRAMES * 2U; i++) {
        /* Silence + +/-1 LSB TPDF dither only */
        assert(out_lr[i] >= -1 && out_lr[i] <= 1);
    }

    /* Unity bypass on silence must be EXACTLY 0 */
    sp1_dsp_init(&p);
    prof.global_bypass = true;
    sp1_dsp_set_peq_profile(&p, &prof);
    sp1_dsp_process_stereo_block(&p, in_lr, out_lr, SP1_BLOCK_FRAMES);
    for (size_t i = 0; i < SP1_BLOCK_FRAMES * 2U; i++) {
        assert(out_lr[i] == 0);
    }
}

static void test_nan_inf_subnormal_injection(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);

    sp1_peq_profile_t prof;
    memset(&prof, 0, sizeof(prof));
    for (size_t b = 0; b < SP1_PEQ_MAX_BANDS; b++) {
        prof.bands[b] = (sp1_peq_band_cfg_t){
            .type = SP1_PEQ_PEAKING,
            .freq_hz = 60.0f * (float)(b + 1U),
            .gain_db = (b % 2U == 0U) ? 12.0f : -12.0f,
            .q = 8.0f,
            .enabled = true,
        };
    }
    sp1_dsp_set_peq_profile(&p, &prof);

    float in_lr[SP1_BLOCK_FRAMES * 2U];
    int32_t out_lr[SP1_BLOCK_FRAMES * 2U];
    const float subnormal = 1.0e-42f;
    for (size_t i = 0; i < SP1_BLOCK_FRAMES; i++) {
        float v = 0.0f;
        if (i == 0) v = NAN;
        else if (i == 1) v = INFINITY;
        else if (i == 2) v = -INFINITY;
        else if (i == 3) v = subnormal;
        else if (i == 4) v = -subnormal;
        else if (i == 5) v = 100.0f;
        else if (i == 6) v = -100.0f;
        in_lr[2U * i] = v;
        in_lr[2U * i + 1U] = -v;
    }

    sp1_dsp_process_stereo_block(&p, in_lr, out_lr, SP1_BLOCK_FRAMES);
    for (size_t i = 0; i < SP1_BLOCK_FRAMES * 2U; i++) {
        assert(out_lr[i] >= -8388608 && out_lr[i] <= 8388607);
    }

    /* Confirm state stays finite and flushes subnormals on long silence decay */
    memset(in_lr, 0, sizeof(in_lr));
    for (int blk = 0; blk < 200; blk++) {
        sp1_dsp_process_stereo_block(&p, in_lr, out_lr, SP1_BLOCK_FRAMES);
    }
    for (size_t b = 0; b < SP1_PEQ_MAX_BANDS; b++) {
        for (size_t ch = 0; ch < 2; ch++) {
            assert(isfinite(p.peq_d1[b][ch]));
            assert(isfinite(p.peq_d2[b][ch]));
            assert(fabsf(p.peq_d1[b][ch]) == 0.0f || fabsf(p.peq_d1[b][ch]) >= 1.0e-20f);
            assert(fabsf(p.peq_d2[b][ch]) == 0.0f || fabsf(p.peq_d2[b][ch]) >= 1.0e-20f);
        }
    }
}

static void test_dc_nyquist_impulse_and_full_scale(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);

    sp1_peq_profile_t prof;
    memset(&prof, 0, sizeof(prof));
    prof.preamp_db = 12.0f; /* force full-scale saturation check */
    prof.bands[0] = (sp1_peq_band_cfg_t){
        .type = SP1_PEQ_LOW_SHELF, .freq_hz = 100.0f, .gain_db = 24.0f, .q = 0.707f, .enabled = true
    };
    sp1_dsp_set_peq_profile(&p, &prof);

    float in_lr[SP1_BLOCK_FRAMES * 2U];
    int32_t out_lr[SP1_BLOCK_FRAMES * 2U];

    /* DC + Nyquist alternation + full-scale */
    for (size_t i = 0; i < SP1_BLOCK_FRAMES; i++) {
        in_lr[2U * i] = 1.0f;
        in_lr[2U * i + 1U] = (i % 2U == 0U) ? 1.0f : -1.0f;
    }
    sp1_dsp_process_stereo_block(&p, in_lr, out_lr, SP1_BLOCK_FRAMES);
    for (size_t i = 0; i < SP1_BLOCK_FRAMES * 2U; i++) {
        assert(out_lr[i] >= -8388608 && out_lr[i] <= 8388607);
    }
    /* High DC + boost must saturate cleanly to +8388607 without wrap */
    assert(out_lr[2U * (SP1_BLOCK_FRAMES - 1U)] > 8000000);

    /* Impulse response check */
    sp1_dsp_init(&p);
    prof.preamp_db = 0.0f;
    prof.global_bypass = true;
    sp1_dsp_set_peq_profile(&p, &prof);
    memset(in_lr, 0, sizeof(in_lr));
    in_lr[0] = 0.5f;
    in_lr[1] = -0.5f;
    sp1_dsp_process_stereo_block(&p, in_lr, out_lr, SP1_BLOCK_FRAMES);
    assert(abs(out_lr[0] - (int32_t)llround(0.5 * 8388607.0)) <= 1);
    assert(abs(out_lr[1] - (int32_t)llround(-0.5 * 8388607.0)) <= 1);
    for (size_t i = 2; i < SP1_BLOCK_FRAMES * 2U; i++) {
        assert(out_lr[i] == 0);
    }
}

static void test_rapid_bypass_toggle_click_free(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);

    sp1_peq_profile_t prof;
    memset(&prof, 0, sizeof(prof));
    prof.preamp_db = -6.0f;
    prof.bands[0] = (sp1_peq_band_cfg_t){
        .type = SP1_PEQ_LOW_SHELF, .freq_hz = 200.0f, .gain_db = 6.0f, .q = 0.707f, .enabled = true
    };
    sp1_dsp_set_peq_profile(&p, &prof);

    float max_step_norm = 0.0f;
    int32_t prev_l = 0;
    bool have_prev = false;
    const double fs = 48000.0;
    const double freq = 440.0;
    size_t n = 0;

    float in_lr[SP1_BLOCK_FRAMES * 2U];
    int32_t out_lr[SP1_BLOCK_FRAMES * 2U];

    for (int blk = 0; blk < 40; blk++) {
        /* Toggle bypass rapidly every block */
        sp1_dsp_set_bypass(&p, (blk % 2) == 1);
        for (size_t i = 0; i < SP1_BLOCK_FRAMES; i++, n++) {
            float s = 0.5f * (float)sin(2.0 * 3.14159265358979323846 * freq * (double)n / fs);
            in_lr[2U * i] = s;
            in_lr[2U * i + 1U] = s;
        }
        sp1_dsp_process_stereo_block(&p, in_lr, out_lr, SP1_BLOCK_FRAMES);
        for (size_t i = 0; i < SP1_BLOCK_FRAMES; i++) {
            int32_t cur_l = out_lr[2U * i];
            if (have_prev) {
                float step = fabsf((float)(cur_l - prev_l)) / 8388607.0f;
                if (step > max_step_norm) {
                    max_step_norm = step;
                }
            }
            prev_l = cur_l;
            have_prev = true;
        }
    }
    /* A click/hard switch between 0 dB and -6 dB at peak 0.5 would jump ~0.25 FS.
     * Raised-cosine 64-frame crossfade keeps max sample-to-sample step well below 0.05 FS. */
    assert(max_step_norm < 0.05f);
}

static void test_extreme_biquad_params_and_null_guards(void)
{
    sp1_biquad_f32_t bq;
    assert(!sp1_peq_design_biquad(NULL, 48000.0f, &bq));

    sp1_peq_band_cfg_t cfg = {
        .type = SP1_PEQ_PEAKING, .freq_hz = 1000.0f, .gain_db = 24.0f, .q = 20.0f, .enabled = true
    };
    assert(sp1_peq_design_biquad(&cfg, 48000.0f, &bq));
    assert(isfinite(bq.b0) && isfinite(bq.a1_neg) && isfinite(bq.a2_neg));

    /* Out-of-range frequency/Q/NaN safely rejected with unity bypass */
    cfg.freq_hz = 25000.0f;
    assert(!sp1_peq_design_biquad(&cfg, 48000.0f, &bq));
    assert(bq.b0 == 1.0f && bq.b1 == 0.0f && bq.a1_neg == 0.0f);

    cfg.freq_hz = 1000.0f;
    cfg.q = NAN;
    assert(!sp1_peq_design_biquad(&cfg, 48000.0f, &bq));

    /* Null pointer guards */
    sp1_dsp_init(NULL);
    sp1_dsp_set_peq_profile(NULL, NULL);
    sp1_dsp_set_bypass(NULL, true);
    sp1_dsp_set_digital_trim(NULL, 0.5f);
    sp1_dsp_process_stereo_block(NULL, NULL, NULL, 64);
    sp1_cs42l42_split_volume(-10.0f, false, false, NULL);
    sp1_asrc_reset(NULL);
    sp1_asrc_set_ratio(NULL, 1.0);
    assert(sp1_asrc_process_q31(NULL, NULL, 0, NULL, 0, NULL) == 0U);
}

static void test_codec_math_and_tas2505_encoding(void)
{
    sp1_cs42l42_vol_split_t v;
    sp1_cs42l42_split_volume(-12.25f, false, false, &v);
    assert(v.mixer_vol_reg == 12U);
    assert(!v.hp_full_scale_minus6);
    assert(!v.analog_mute);
    assert(fabs(20.0 * log10((double)v.digital_trim_lin) - (-0.25)) < 1.0e-5);

    sp1_cs42l42_split_volume(-12.25f, false, true, &v);
    assert(v.hp_full_scale_minus6);
    assert(v.mixer_vol_reg == 6U); /* -6 dB FS + -6 dB mixer = -12 dB */
    assert(fabs(20.0 * log10((double)v.digital_trim_lin) - (-0.25)) < 1.0e-5);

    sp1_cs42l42_split_volume(-96.0f, false, false, &v);
    assert(v.analog_mute && v.mixer_vol_reg == 0x3FU && v.digital_trim_lin == 0.0f);

    /* TAS2505 Q1.23 unity bypass -> 0x7FFFFF, 0, 0, 0, 0 */
    sp1_biquad_f32_t unity = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    sp1_tas2505_bq_q23_t q23;
    assert(sp1_tas2505_pack_biquad_q23(&unity, &q23));
    assert(q23.n0 == 0x7FFFFF && q23.n1 == 0 && q23.n2 == 0 && q23.d1 == 0 && q23.d2 == 0);

    uint8_t bytes[15];
    sp1_tas2505_encode_reg_bytes(&q23, bytes);
    assert(bytes[0] == 0x7F && bytes[1] == 0xFF && bytes[2] == 0xFF);
    for (size_t i = 3; i < 15; i++) {
        assert(bytes[i] == 0x00);
    }

    /* Stock speaker EQ table sanity */
    sp1_tas2505_bq_q23_t stock[5];
    sp1_tas2505_stock_speaker_eq(stock);
    for (size_t i = 0; i < 5; i++) {
        assert(stock[i].n0 >= -8388608 && stock[i].n0 <= 8388607);
        assert(stock[i].d2 >= -8388608 && stock[i].d2 <= 8388607);
    }
}

static void test_asrc_nonfinite_lane(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);
    float in[2U * SP1_BLOCK_FRAMES], out[2U * SP1_BLOCK_FRAMES];
    for (size_t i = 0; i < SP1_BLOCK_FRAMES; i++) {
        in[2U * i] = (i & 1U) ? NAN : -INFINITY;
        in[2U * i + 1U] = 0.25f;
    }
    size_t consumed;
    int32_t x[2 * (SP1_ASRC_TAPS + SP1_BLOCK_FRAMES)] = {0};
    for (size_t i = 0; i < 2 * SP1_BLOCK_FRAMES; ++i)
        x[2 * SP1_ASRC_TAPS + i] = sp1_asrc_f32_to_q31(in[i]);
    size_t n = sp1_asrc_process_q31(&p, x, SP1_BLOCK_FRAMES, out, SP1_BLOCK_FRAMES, &consumed);
    assert(n == SP1_BLOCK_FRAMES);
    for (size_t i = 0; i < n; i++) {
        assert(out[2U * i] == 0.0f);
        if (i >= SP1_ASRC_TAPS) assert(fabsf(out[2U * i + 1U] - 0.25f) < 1.0e-6f);
    }
}

static void test_unity_and_ceiling(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);
    sp1_peq_profile_t prof = {0};
    prof.bands[0] = (sp1_peq_band_cfg_t){SP1_PEQ_PEAKING, 1000.0f, 0.0f, 1.0f, true};
    prof.bands[1] = (sp1_peq_band_cfg_t){SP1_PEQ_LOW_SHELF, 300.0f, 0.0f, 1.0f, true};
    sp1_dsp_set_peq_profile(&p, &prof);
    assert(!p.peq_active_mask[0] && !p.peq_active_mask[1]);
    const float in[] = {0.95f, -0.5f, 0.25f, -1.0f, 1.0f, 0.0f};
    int32_t out[6];
    sp1_dsp_process_stereo_block(&p, in, out, 3U);
    // c2 quartic knee: at |x|=1.0f (u=0.5005005), y = 0.95 + 0.0999*p(u) = 0.9906094f
    const float expected[] = {0.95f, -0.5f, 0.25f, -0.9906094f, 0.9906094f, 0.0f};
    for (size_t i = 0; i < 6U; i++) {
        assert(fabsf((float)out[i] - expected[i] * 8388607.0f) <= 2.0f);
    }
}

static void test_prepared_profile(void)
{
    sp1_dsp_pipeline_t p, reference;
    sp1_dsp_init(&p);
    sp1_dsp_init(&reference);
    sp1_peq_profile_t prof = {0};
    sp1_peq_prepared_t prepared;
    sp1_dsp_prepare_peq_profile(&prof, &prepared);
    sp1_dsp_apply_peq_profile(&p, &prepared);
    sp1_dsp_set_peq_profile(&reference, &prof);
    assert(!p.profile_xfading);
    for (unsigned i = 0; i < SP1_PEQ_MAX_BANDS; ++i) {
        prof.bands[i] = (sp1_peq_band_cfg_t){
            i == 0 ? SP1_PEQ_LOW_SHELF : SP1_PEQ_PEAKING,
            100.0f * (float)(i+1U), 0.5f, 0.7f, true
        };
    }
    sp1_dsp_prepare_peq_profile(&prof, &prepared);
    sp1_dsp_prepare_preamp(&prepared, -6.0f);
    assert(fabsf(prepared.preamp_lin - 0.5011872f) < 1e-6f);
    prof.preamp_db = -6.0f;
    sp1_dsp_set_peq_profile(&reference, &prof);
    sp1_dsp_apply_peq_profile(&p, &prepared);
    memset(&prepared, 0, sizeof(prepared));
    assert(p.profile_xfading && p.peq_n_gen == 1 && p.peq_n_peak == 9);
    float in[256] = {0.25f, -0.125f};
    int32_t out[256], expected[256];
    sp1_dsp_process_stereo_block(&p, in, out, 128);
    sp1_dsp_process_stereo_block(&reference, in, expected, 128);
    assert(memcmp(out, expected, sizeof(out)) == 0);
}

static void test_rapid_tone_drag(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);
    float in[128];
    int32_t out[128], expected[128];
    for (unsigned i = 0; i < 128; ++i) in[i] = 0.125f * sinf(0.17f * (float)i);
    sp1_dsp_set_tone_db(&p, 0, 8.0f);
    sp1_dsp_process_stereo_block(&p, in, out, 17);
    sp1_dsp_pipeline_t reference = p;
    sp1_dsp_set_tone_db(&p, 0, 12.0f);
    assert(sp1_dsp_get_tone_peak_db(&p) == 9.0f);
    sp1_dsp_set_tone_db(&p, 0, -4.0f);
    sp1_dsp_set_tone_db(&p, 1, 3.0f);
    assert(sp1_dsp_get_tone_target_peak_db(&p) == 3.0f);
    assert(sp1_dsp_get_tone_peak_db(&p) == 8.0f);
    // compare to submitting only final control values at exact boundary
    sp1_dsp_process_stereo_block(&p, in, out, 64);
    sp1_dsp_process_stereo_block(&reference, in, expected, 47);
    sp1_dsp_set_tone_db(&reference, 0, -4.0f);
    sp1_dsp_set_tone_db(&reference, 1, 3.0f);
    sp1_dsp_process_stereo_block(&reference, in+94, expected+94, 17);
    assert(memcmp(out, expected, sizeof(out)) == 0);
    assert(p.tone_db[0] == -4.0f && p.tone_db[1] == 3.0f && p.tone_fade == 47);
    assert(sp1_dsp_get_tone_peak_db(&p) == 8.0f);
    sp1_dsp_set_tone_db(&p, 2, 10.0f);
    sp1_dsp_set_tone_db(&p, 2, 0.0f);
    sp1_dsp_process_stereo_block(&p, in, out, 47);
    assert(!p.tone_fade && sp1_dsp_get_tone_peak_db(&p) == 3.0f);
}

static void test_unfactored_lp_and_loud_ramp(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);
    sp1_peq_profile_t prof = {0};
    prof.bands[0] = (sp1_peq_band_cfg_t){SP1_PEQ_LOW_PASS, 100.0f, 0.0f, 181.0f / 256.0f, true};
    sp1_dsp_set_peq_profile(&p, &prof);
    float in[128];
    int32_t out[128];
    for (unsigned i = 0; i < 128; ++i) in[i] = 0.1f;
    // settle on steady path then trigger trim transition
    for (unsigned b = 0; b < 32; ++b)
        sp1_dsp_process_stereo_block(&p, in, out, 64);
    sp1_dsp_set_digital_trim(&p, 0.9f);
    sp1_dsp_process_stereo_block(&p, in, out, 64);
    for (unsigned i = 0; i < 128; ++i) {
        float y = (float)out[i] / 8388607.0f;
        assert(isfinite(y) && fabsf(y) < 0.25f);
    }

    // 10x cascaded 100 Hz LP must not underflow cumulative gain or go nonfinite
    sp1_dsp_init(&p);
    for (unsigned b = 0; b < 10; ++b)
        prof.bands[b] = (sp1_peq_band_cfg_t){SP1_PEQ_LOW_PASS, 100.0f, 0.0f, 181.0f / 256.0f, true};
    sp1_dsp_set_peq_profile(&p, &prof);
    for (unsigned b = 0; b < 64; ++b) {
        sp1_dsp_process_stereo_block(&p, in, out, 64);
        for (unsigned i = 0; i < 128; ++i) {
            float y = (float)out[i] / 8388607.0f;
            assert(isfinite(y) && fabsf(y) < 0.25f);
        }
    }
    float tail = (float)out[126] / 8388607.0f;
    assert(tail > 0.095f && tail < 0.105f);

    // bypassed PEQ with active loudness ramp must keep soft ceiling & dither active
    sp1_dsp_init(&p);
    prof = (sp1_peq_profile_t){0};
    prof.global_bypass = true;
    sp1_dsp_set_peq_profile(&p, &prof);
    sp1_loudness_state_t loud;
    sp1_loudness_init(&loud, SP1_LOUDNESS_FULL, 80.0f);
    sp1_loudness_update(&loud, -20.0f, NULL);
    assert(loud.ramping);
    memset(in, 0, sizeof(in));
    sp1_dsp_process_unified(&p, &loud, in, out, 64);
    int nonzero = 0;
    for (unsigned i = 0; i < 128; ++i) nonzero += (out[i] != 0);
    assert(nonzero > 0);
    // verify soft ceiling clamps over-unity signal during loudness ramp
    for (unsigned i = 0; i < 128; ++i) in[i] = 1.5f;
    sp1_dsp_process_unified(&p, &loud, in, out, 64);
    for (unsigned i = 0; i < 128; ++i) assert(out[i] <= 8388200 && out[i] >= -8388200);
}

// block kernels take even chunks, odd splits force the scalar path over the same frames
static void test_trim_ramp_paths_agree(void)
{
    static const float drag[] = {0.8f, 0.35f, 0.36f, 0.05f, 0.0f, 1.0f};
    sp1_dsp_pipeline_t fast, slow;
    sp1_dsp_init(&fast);
    sp1_peq_profile_t prof = {.preamp_db = -3.0f};
    prof.bands[0] = (sp1_peq_band_cfg_t){SP1_PEQ_LOW_SHELF, 120.0f, 4.0f, 0.7f, true};
    prof.bands[1] = (sp1_peq_band_cfg_t){SP1_PEQ_PEAKING, 1500.0f, -3.0f, 1.2f, true};
    sp1_dsp_set_peq_profile(&fast, &prof);
    float in[128];
    int32_t a[128], b[128];
    for (unsigned i = 0; i < 128; ++i) in[i] = 0.3f * sinf(0.11f * (float)i);
    sp1_dsp_process_stereo_block(&fast, in, a, 64);
    slow = fast;
    for (unsigned d = 0; d < sizeof(drag) / sizeof(drag[0]); ++d) {
        sp1_dsp_set_digital_trim(&fast, drag[d]);
        sp1_dsp_set_digital_trim(&slow, drag[d]);
        // every other move lands on a half finished ramp
        const size_t n = d & 1U ? 64U : 32U;
        sp1_dsp_process_stereo_block(&fast, in, a, n);
        sp1_dsp_process_stereo_block(&slow, in, b, 15);
        sp1_dsp_process_stereo_block(&slow, in + 30, b + 30, n - 15U);
        for (unsigned i = 0; i < 2U * n; ++i) assert(abs(a[i] - b[i]) <= 1);
        assert(fast.digital_trim_rem == 64U - n && slow.digital_trim_rem == 64U - n);
        assert(fast.digital_trim_cur == slow.digital_trim_cur);
        if (n == 64U) assert(fast.digital_trim_cur == drag[d]);
    }
}

// drive both paths through one ramp, odd splits take the scalar path
static void compare_ramp(sp1_dsp_pipeline_t *fast, const float *in, float target, float boost)
{
    sp1_dsp_pipeline_t slow = *fast;
    sp1_dsp_pipeline_t *both[2] = { fast, &slow };
    for (unsigned i = 0; i < 2; ++i) {
        // the firmware installs trims above unity directly
        if (boost > 1.0f) {
            both[i]->digital_trim_target = boost;
            both[i]->digital_trim_rem = SP1_XFADE_FRAMES;
            both[i]->digital_trim_step = (boost - both[i]->digital_trim_cur) / SP1_XFADE_FRAMES;
        } else {
            sp1_dsp_set_digital_trim(both[i], target);
        }
    }
    int32_t a[256], b[256];
    sp1_dsp_process_stereo_block(fast, in, a, 40);
    sp1_dsp_process_stereo_block(fast, in + 80, a + 80, 64);
    sp1_dsp_process_stereo_block(fast, in + 208, a + 208, 24);
    for (unsigned pos = 0; pos < 128; ) {
        unsigned n = pos == 127 ? 1 : 63;
        if (pos + n > 128) n = 128 - pos;
        if (!(n & 1U)) --n;
        sp1_dsp_process_stereo_block(&slow, in + 2 * pos, b + 2 * pos, n);
        pos += n;
    }
    for (unsigned i = 0; i < 256; ++i) assert(abs(a[i] - b[i]) <= 1);
    assert(fast->rng_state == slow.rng_state && fast->rng_prev == slow.rng_prev);
    assert(fast->digital_trim_cur == slow.digital_trim_cur && !fast->digital_trim_rem);
}

static void test_unity_ramp_endpoint(void)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);
    sp1_peq_profile_t prof = {.global_bypass = true};
    sp1_dsp_set_peq_profile(&p, &prof);
    float in[256];
    int32_t out[256];
    for (unsigned i = 0; i < 256; ++i) in[i] = 1.0f;
    p.digital_trim_cur = p.digital_trim_target = 0.5f;
    sp1_dsp_pipeline_t start = p;
    sp1_dsp_set_digital_trim(&p, 1.0f);
    sp1_dsp_process_stereo_block(&p, in, out, 64);
    assert(out[126] == 8388607 && out[127] == 8388607 && out[124] < 8388607);
    // one dither draw per scaled frame, none for the frame at unity
    sp1_dsp_pipeline_t count = start;
    sp1_dsp_process_stereo_block(&count, in, out, 63);
    assert(p.rng_state == count.rng_state && p.rng_prev == count.rng_prev);
    sp1_dsp_process_stereo_block(&p, in, out, 64);
    for (unsigned i = 0; i < 128; ++i) assert(out[i] == 8388607);

    p = start;
    compare_ramp(&p, in, 1.0f, 0);
    compare_ramp(&p, in, 0.25f, 0);
    for (unsigned i = 0; i < 256; ++i) in[i] = (i & 2U ? -1.0f : 1.0f) * (0.93f + 0.0005f * (float)i);
    compare_ramp(&p, in, 1.0f, 0);
    compare_ramp(&p, in, 0, 1.4f);
    compare_ramp(&p, in, 1.0f, 0);
    // so close to unity that rounding can land there early
    p.digital_trim_cur = p.digital_trim_target = 0.9999f;
    compare_ramp(&p, in, 1.0f, 0);
}

static unsigned rng_draws(uint32_t from, uint32_t to)
{
    unsigned n = 0;
    for (; from != to; ++n) {
        assert(n < 1000);
        from ^= from << 13;
        from ^= from >> 17;
        from ^= from << 5;
    }
    return n;
}

static void test_unity_crossing(void)
{
    static const struct { float from, to; unsigned draws, first, last; } ramps[] = {
        {0.5f, 1.5f, 63, 32, 32}, {1.5f, 0.5f, 63, 32, 32}, {0.75f, 1.25f, 63, 32, 32}, {1.0f, 0x1.fffff8p-1f, 1, 1, 63},
    };
    float in[256];
    int32_t out[256];
    for (unsigned i = 0; i < 256; ++i) in[i] = 1.0f;
    for (unsigned k = 0; k < sizeof(ramps) / sizeof(ramps[0]); ++k) {
        // whole block, even splits and odd splits must all agree
        for (unsigned split = 64; split; split = split == 64 ? 32 : split == 32 ? 31 : 0) {
            sp1_dsp_pipeline_t p;
            sp1_dsp_init(&p);
            sp1_peq_profile_t prof = {.global_bypass = true};
            sp1_dsp_set_peq_profile(&p, &prof);
            p.digital_trim_cur = ramps[k].from;
            p.digital_trim_target = ramps[k].to;
            p.digital_trim_rem = SP1_XFADE_FRAMES;
            p.digital_trim_step = (ramps[k].to - ramps[k].from) / SP1_XFADE_FRAMES;
            sp1_dsp_pipeline_t check = p;
            const uint32_t rng = p.rng_state;
            for (unsigned pos = 0; pos < 64; ) {
                unsigned n = split < 64 - pos ? split : 64 - pos;
                sp1_dsp_process_stereo_block(&p, in, out + 2 * pos, n);
                pos += n;
            }
            assert(rng_draws(rng, p.rng_state) == ramps[k].draws);
            for (unsigned f = 1; f <= 64; ++f) {
                const bool unity = f >= ramps[k].first && f <= ramps[k].last;
                assert((out[2 * f - 2] == 8388607) == unity && (out[2 * f - 1] == 8388607) == unity);
            }
            compare_ramp(&check, in, ramps[k].to, ramps[k].to);
        }
    }
}

static void test_exact_fault_silence(void)
{
    static const float bad[] = { NAN, INFINITY, -INFINITY };
    sp1_peq_profile_t empty = {0}, dry = {.global_bypass = true}, wet = {.preamp_db = -3.0f};
    wet.bands[0] = (sp1_peq_band_cfg_t){SP1_PEQ_LOW_SHELF, 120.0f, 4.0f, 0.7f, true};
    for (unsigned fault = 0; fault < 11; ++fault) {
        for (unsigned k = 0; k < 3; ++k) {
            for (unsigned n = 63; n <= 64; ++n) {
                sp1_dsp_pipeline_t p;
                sp1_loudness_state_t loud;
                float in[128] = {0};
                int32_t out[128];
                sp1_dsp_init(&p);
                sp1_loudness_init(&loud, SP1_LOUDNESS_FULL, 80.0f);
                sp1_dsp_set_peq_profile(&p, fault == 6 || fault == 7 ? &dry : &empty);
                if (fault > 2 && fault < 6) sp1_loudness_update_immediate(&loud, -20.0f, NULL);
                switch (fault) {
                case 0: in[20] = bad[k]; break;
                case 1: sp1_dsp_set_peq_profile(&p, &wet); in[21] = bad[k]; break;
                case 2: sp1_dsp_set_digital_trim(&p, 0.5f); in[0] = bad[k]; break;
                case 3: sp1_dsp_set_peq_profile(&p, &wet); loud.z1_ls[0] = bad[k]; break;
                case 4: loud.z2_hs[1] = bad[k]; break;
                case 5: in[127 - 2 * (64 - n)] = bad[k]; break;
                case 6: sp1_dsp_set_digital_trim(&p, 0.5f); in[9] = bad[k]; break;
                // only one frame is left, so the target is reached inside the block
                case 7: p.digital_trim_rem = 1; p.digital_trim_target = bad[k]; break;
                case 8: p.digital_trim_rem = 1; p.digital_trim_target = bad[k]; break;
                case 9: p.digital_trim_cur = 0.5f; p.digital_trim_rem = 40; p.digital_trim_step = bad[k]; break;
                // the outgoing profile fades out before the block ends
                default: sp1_dsp_set_peq_profile(&p, &wet); p.profile_xfade_pos = 40; p.peq_preamp_prev_lin = bad[k]; break;
                }
                const uint32_t rng = p.rng_state, prev = p.rng_prev;
                sp1_dsp_process_unified(&p, &loud, in, out, n);
                for (unsigned i = 0; i < 2 * n; ++i) assert(out[i] == 0);
                assert(p.rng_state == rng && p.rng_prev == prev);
                sp1_dsp_set_digital_trim(&p, 1.0f);
                for (unsigned i = 0; i < 128; ++i) in[i] = 0.1f;
                for (unsigned b = 0; b < 40; ++b) sp1_dsp_process_unified(&p, &loud, in, out, n);
                assert(out[0] > 500000 && out[0] < 8000000 && isfinite(p.digital_trim_cur));
            }
        }
    }
}

static void test_nonfinite_recovery(void)
{
    const float bad[3] = { NAN, INFINITY, -INFINITY };
    sp1_peq_profile_t wet = {.preamp_db = -3.0f};
    wet.bands[0] = (sp1_peq_band_cfg_t){SP1_PEQ_LOW_SHELF, 120.0f, 4.0f, 0.7f, true};
    wet.bands[1] = (sp1_peq_band_cfg_t){SP1_PEQ_PEAKING, 1500.0f, -3.0f, 1.2f, true};
    sp1_peq_profile_t dry = {.global_bypass = true};
    float in[128];
    int32_t out[128];
    for (unsigned k = 0; k < 3; ++k) {
        for (unsigned n = 63; n <= 64; ++n) {
            sp1_dsp_pipeline_t p;
            sp1_dsp_init(&p);
            sp1_dsp_set_peq_profile(&p, &dry);
            for (unsigned i = 0; i < 128; ++i) in[i] = bad[k];
            sp1_dsp_process_stereo_block(&p, in, out, n);
            for (unsigned i = 0; i < 2 * n; ++i) assert(out[i] == 0);
            // finite overs still saturate
            for (unsigned i = 0; i < 128; ++i) in[i] = i & 1U ? -1.0e30f : 3.0f;
            sp1_dsp_process_stereo_block(&p, in, out, n);
            for (unsigned i = 0; i < 2 * n; ++i) assert(out[i] == (i & 1U ? -8388608 : 8388607));

            sp1_dsp_init(&p);
            sp1_dsp_set_peq_profile(&p, &wet);
            for (unsigned i = 0; i < 128; ++i) in[i] = bad[k];
            sp1_dsp_process_stereo_block(&p, in, out, n);
            for (unsigned i = 0; i < 2 * n; ++i) assert(out[i] == 0);
            assert(p.rng_state == 0x5EED1234U);
            for (unsigned i = 0; i < 128; ++i) in[i] = 0.25f;
            for (unsigned b = 0; b < 40; ++b) sp1_dsp_process_stereo_block(&p, in, out, n);
            assert(out[2 * n - 1] > 1000000 && out[2 * n - 1] < 8000000);
        }
    }

    // corrupt state and coefficients, on both paths: one exactly silent block, then audio again
    for (unsigned n = 63; n <= 64; ++n) {
        for (unsigned fault = 0; fault < 8; ++fault) {
            sp1_dsp_pipeline_t p;
            sp1_loudness_state_t loud;
            sp1_dsp_init(&p);
            sp1_loudness_init(&loud, SP1_LOUDNESS_FULL, 80.0f);
            sp1_loudness_update_immediate(&loud, -20.0f, NULL);
            sp1_dsp_set_peq_profile(&p, &wet);
            sp1_dsp_set_tone_db(&p, 0, 3.0f);
            for (unsigned i = 0; i < 128; ++i) in[i] = 0.1f;
            for (unsigned b = 0; b < 4; ++b) sp1_dsp_process_unified(&p, &loud, in, out, 64);
            const uint32_t rng = p.rng_state;
            switch (fault) {
            case 0: p.peq_d1[0][0] = NAN; break;
            case 1: p.peq_d2[1][1] = INFINITY; break;
            case 2: p.tone_d2[0][0] = NAN; break;
            case 3: p.peq_bq[0].a1_neg = NAN; p.gen_run[0].a1n = NAN; break;
            case 4: p.tone_bq[0].b0 = INFINITY; break;
            case 5: loud.ls.b1 = NAN; break;
            case 6: p.peq_preamp_lin = NAN; break;
            default: p.digital_trim_cur = NAN; break;
            }
            sp1_dsp_process_unified(&p, &loud, in, out, n);
            for (unsigned i = 0; i < 2 * n; ++i) assert(out[i] == 0);
            assert(p.rng_state == rng);
            for (unsigned b = 0; b < 40; ++b) sp1_dsp_process_unified(&p, &loud, in, out, n);
            assert(p.peq_preamp_lin == p.preamp_set && !memcmp(&loud.ls, &loud.ls_target, sizeof(loud.ls)));
            assert(out[0] > 100000 && out[0] < 8000000 && isfinite(p.peq_bq[0].a1_neg) && isfinite(loud.ls.b1));
        }
    }
}

static void test_preamp_before_tone_continuity(void)
{
    sp1_dsp_pipeline_t a, b;
    sp1_dsp_init(&a);
    sp1_peq_profile_t prof = {0};
    prof.preamp_db = -6.0f;
    sp1_dsp_set_peq_profile(&a, &prof);
    sp1_dsp_set_tone_db(&a, 1, 6.0f);
    float imp[128] = {0}, zero[128] = {0};
    imp[126] = 1.0f; imp[127] = 1.0f;
    int32_t oa[128], ob[128];
    // run slow path through impulse, then compare fast-path silence vs slow-path silence
    sp1_dsp_set_digital_trim(&a, 0.9f);
    sp1_dsp_process_stereo_block(&a, imp, oa, 64);
    b = a;
    a.digital_trim_rem = 0U;
    a.digital_trim_cur = a.digital_trim_target;
    a.tone_fade = 0U;
    b.tone_fade = 0U;
    sp1_dsp_process_stereo_block(&a, zero, oa, 64);
    sp1_dsp_process_stereo_block(&b, zero, ob, 64);
    // first frame after impulse must match within trim step (~10%), not drop 2x (-6 dB)
    float fa = (float)oa[0] / 8388607.0f;
    float fb = (float)ob[0] / 8388607.0f;
    assert(fabsf(fa) > 0.04f && fabsf(fb) > 0.04f && fabsf(fa - fb) < 0.01f);
}

int main(void)
{
    printf("SP1 C11 Unit & Sanitizer Suite\n");
    printf("sizeof(sp1_dsp_pipeline_t) = %zu bytes\n", sizeof(sp1_dsp_pipeline_t));

    RUN_TEST(test_silence_and_zero_dc);
    RUN_TEST(test_nan_inf_subnormal_injection);
    RUN_TEST(test_asrc_nonfinite_lane);
    RUN_TEST(test_unity_and_ceiling);
    RUN_TEST(test_prepared_profile);
    RUN_TEST(test_rapid_tone_drag);
    RUN_TEST(test_dc_nyquist_impulse_and_full_scale);
    RUN_TEST(test_rapid_bypass_toggle_click_free);
    RUN_TEST(test_extreme_biquad_params_and_null_guards);
    RUN_TEST(test_codec_math_and_tas2505_encoding);
    RUN_TEST(test_unfactored_lp_and_loud_ramp);
    RUN_TEST(test_trim_ramp_paths_agree);
    RUN_TEST(test_unity_ramp_endpoint);
    RUN_TEST(test_unity_crossing);
    RUN_TEST(test_exact_fault_silence);
    RUN_TEST(test_nonfinite_recovery);
    RUN_TEST(test_preamp_before_tone_continuity);

    printf("ALL %d C UNIT TESTS PASSED\n", g_tests_run);
    return 0;
}
