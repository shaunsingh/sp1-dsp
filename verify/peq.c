/*
 * SP-1 C11 Unit & Sanitizer Test Suite (tests/c_unit/test_sp1_dsp.c)
 *
 * Compiled with:
 *   -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion
 *   -fsanitize=address,undefined -fno-omit-frame-pointer
 */
#include "peq.h"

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
    assert(sp1_asrc_process_stereo(NULL, NULL, 0, NULL, 0, NULL) == 0U);
    assert(!sp1_emmc_decode_sector(NULL, NULL, NULL));
    assert(!sp1_emmc_encode_sector(NULL, NULL, NULL));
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

static void test_emmc_sector_round_trip(void)
{
    int32_t pcm[SP1_EMMC_SECTOR_FRAMES * 8U];
    int32_t dec[SP1_EMMC_SECTOR_FRAMES * 8U];
    uint8_t trailers[4][8];
    uint8_t dec_trailers[4][8];
    uint8_t sector[SP1_EMMC_SECTOR_BYTES];

    for (size_t i = 0; i < SP1_EMMC_SECTOR_FRAMES * 8U; i++) {
        if (i == 0) pcm[i] = -8388608;
        else if (i == 1) pcm[i] = 8388607;
        else if (i == 2) pcm[i] = -1;
        else if (i == 3) pcm[i] = 0;
        else pcm[i] = (int32_t)(((i * 2654435761U) >> 8) & 0x00FFFFFFU) - 8388608;
    }
    for (size_t sb = 0; sb < 4; sb++) {
        for (size_t t = 0; t < 8; t++) {
            trailers[sb][t] = (uint8_t)(sb * 31U + t * 7U + 0xA5U);
        }
    }

    assert(sp1_emmc_encode_sector(pcm, (const uint8_t (*)[8])trailers, sector));
    assert(sp1_emmc_decode_sector(sector, dec, dec_trailers));
    assert(memcmp(pcm, dec, sizeof(pcm)) == 0);
    assert(memcmp(trailers, dec_trailers, sizeof(trailers)) == 0);

    /* Out-of-range 25-bit sample rejected */
    pcm[10] = 8388608;
    assert(!sp1_emmc_encode_sector(pcm, (const uint8_t (*)[8])trailers, sector));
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
    size_t n = sp1_asrc_process_stereo(&p, in, SP1_BLOCK_FRAMES, out, SP1_BLOCK_FRAMES, &consumed);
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
    const float expected[] = {0.95f, -0.5f, 0.25f, -0.975f, 0.975f, 0.0f};
    for (size_t i = 0; i < 6U; i++) {
        assert(fabsf((float)out[i] - expected[i] * 8388607.0f) <= 2.0f);
    }
}

int main(void)
{
    printf("SP-1 C11 Unit & Sanitizer Suite\n");
    printf("sizeof(sp1_dsp_pipeline_t) = %zu bytes\n", sizeof(sp1_dsp_pipeline_t));

    RUN_TEST(test_silence_and_zero_dc);
    RUN_TEST(test_nan_inf_subnormal_injection);
    RUN_TEST(test_asrc_nonfinite_lane);
    RUN_TEST(test_unity_and_ceiling);
    RUN_TEST(test_dc_nyquist_impulse_and_full_scale);
    RUN_TEST(test_rapid_bypass_toggle_click_free);
    RUN_TEST(test_extreme_biquad_params_and_null_guards);
    RUN_TEST(test_codec_math_and_tas2505_encoding);
    RUN_TEST(test_emmc_sector_round_trip);

    printf("ALL %d C UNIT TESTS PASSED\n", g_tests_run);
    return 0;
}
